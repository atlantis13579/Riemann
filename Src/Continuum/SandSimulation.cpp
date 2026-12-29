#include "SandSimulation.h"
#include "../RigidBodyDynamics/WorldState.h"
#include "SandGPUBackend.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

#if defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#define SAND_SSE 1
#elif defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define SAND_NEON 1
#endif

namespace Riemann
{
	namespace
	{
		const int OffsetX[8] = {-1,1,0,0,-1,1,-1,1};
		const int OffsetZ[8] = {0,0,-1,1,-1,1,1,-1};
		const int Opposite[8] = {1,0,3,2,5,4,7,6};
		float Clamp(float V,float A,float B) { return std::max(A,std::min(B,V)); }
	}
	SandSimulation::SandSimulation() = default;
	SandSimulation::~SandSimulation() = default;
	void SandSimulation::CaptureState(PhysicsStateRecorder& state)
	{
		state.Save(m_Settings, m_Capsule, m_Target, m_Heights, m_Moisture, m_Resolution, m_Backend, m_GPU, m_BackendError);
		state.AfterRestore([this]()
		{
			// Displacement and flux passes overwrite every scratch cell on the next step.
			m_Limits.resize(m_Heights.size());
			m_Flux.resize(m_Heights.size() * 8);
			m_Next.resize(m_Heights.size());
			m_Weights.resize(m_Heights.size());
			m_WaterFlux.resize(m_Heights.size() * 8);
			m_NextMoisture.resize(m_Heights.size());
		});
	}

	bool SandSimulation::IsBackendAvailable(SnowBackend Backend) { return Backend <= SnowBackend::SIMD ? SnowSimulation::IsBackendAvailable(Backend) : IsSandGPUBackendAvailable(Backend); }
	bool SandSimulation::SetBackend(SnowBackend Backend)
	{
	    if (!IsBackendAvailable(Backend))
	    {
		m_BackendError = "Requested sand backend is unavailable";
		return false;
	    }
		std::unique_ptr<Riemann::SandGPUBackend> GPU=Backend==SnowBackend::CUDA ? CreateSandCUDA() :
			(Backend==SnowBackend::ComputeShader ? CreateSandDX11() : Backend==SnowBackend::Metal ? CreateSandMetal() : nullptr);
		if(Backend!=SnowBackend::CPU && Backend!=SnowBackend::SIMD && !GPU)
		{ m_BackendError="Requested sand backend was not built";return false; }
		m_GPU=std::move(GPU);m_Backend=Backend;m_BackendError.clear();return true;
	}
	void SandSimulation::Reset(SnowQuality Quality)
	{
		m_Resolution=Quality==SnowQuality::Realtime ? 64 : 128;
		const int Count=m_Resolution*m_Resolution;
		m_Heights.resize(Count);m_Limits.assign(Count,1.5f);m_Flux.resize(Count*8);m_Next.resize(Count);m_Weights.resize(Count);
		m_Moisture.resize(Count);m_WaterFlux.resize(Count*8);m_NextMoisture.resize(Count);
		const float Dx=GetCellSize();
		for (int Z = 0; Z < m_Resolution; ++Z)
		    for (int X = 0; X < m_Resolution; ++X)
		    {
			const float PX=-4+(X+0.5f)*Dx,PZ=-4+(Z+0.5f)*Dx;
			const float wetDistance = (PX - 1.2f) * (PX - 1.2f) + (PZ + 0.6f) * (PZ + 0.6f);
			m_Heights[Z*m_Resolution+X]=1.0f+0.015f*sinf(PX*4+PZ*2)*sinf(PZ*3)
				+ 0.45f * expf(-wetDistance * 2.2f);
			m_Moisture[Z*m_Resolution+X] = 0.08f + 0.84f * expf(-wetDistance * 0.55f);
		}
		m_Capsule={};m_Capsule.HalfLength=0.85f;m_Capsule.Radius=0.45f;
		m_Capsule.Center={-1.5f,2.05f,-0.6f};m_Target={1.8f,2.05f,-0.6f};
		Displace();m_BackendError.clear();
	}
	void SandSimulation::SetCapsuleTarget(float X,float Z)
	{
	    if (std::isfinite(X + Z))
		m_Target = {X, 0, Z};
	}
	double SandSimulation::GetVolume() const
	{
	    double Volume = 0;
	    for (float H : m_Heights)
		Volume += H;
	    return Volume * GetCellSize() * GetCellSize();
	}
	void SandSimulation::Displace()
	{
		const float Dx = GetCellSize();
		const float Radius = m_Capsule.Radius;
		const float Speed = sqrtf(m_Capsule.Velocity.x * m_Capsule.Velocity.x + m_Capsule.Velocity.z * m_Capsule.Velocity.z);
		double Removed = 0.0;
		double RemovedWater = 0.0;
		double Weights = 0.0;
		for (int Z = 0; Z < m_Resolution; ++Z)
		{
			for (int X = 0; X < m_Resolution; ++X)
			{
				const int I = Z * m_Resolution + X;
				const float RX = -4.0f + (X + 0.5f) * Dx - m_Capsule.Center.x;
				const float RZ = -4.0f + (Z + 0.5f) * Dx - m_Capsule.Center.z;
				const float Distance = sqrtf(RX * RX + RZ * RZ);
				float Limit = 1.5f;
				if (m_Capsule.Enabled && Distance < Radius)
				{
					Limit = Clamp(m_Capsule.Center.y - m_Capsule.HalfLength - sqrtf(Radius * Radius - Distance * Distance), 0.0f, Limit);
				}
				m_Limits[I] = Limit;
				const float Excess = std::max(0.0f, m_Heights[I] - Limit);
				m_Heights[I] -= Excess;
				Removed += Excess;
				RemovedWater += (double)Excess * (double)m_Moisture[I];
				const float Direction = Speed > 0.001f && Distance > 0.0f
					? (RX * m_Capsule.Velocity.x + RZ * m_Capsule.Velocity.z) / (Distance * Speed)
					: 0.0f;
				// A swept tool moves grains forward and sideways, never into an adjacent tray.
				const float Weight = m_Capsule.Enabled && Distance > Radius + Dx && Distance < Radius + 0.65f
					? (0.15f + std::max(0.0f, Direction)) * std::max(0.0f, 1.5f - m_Heights[I])
					: 0.0f;
				m_Weights[I] = Weight;
				Weights += Weight;
			}
		}
		const float RemovedMoistureAvg = Removed > 1.0e-9 ? Clamp((float)(RemovedWater / Removed), 0.0f, 1.0f) : 0.0f;
		// Redistribute only into available capacity; no mass is discarded at walls or under the tool.
		for (int Pass = 0; Removed > 1.0e-9 && Pass < 4; ++Pass)
		{
			if (Weights < 1.0e-9 || Pass > 0)
			{
				Weights = 0.0;
				for (size_t I = 0; I < m_Heights.size(); ++I)
				{
					m_Weights[I] = std::max(0.0f, m_Limits[I] - m_Heights[I]);
					Weights += m_Weights[I];
				}
			}
			if (Weights < Removed - 1.0e-5)
			{
				if (Pass > 0)
				{
					throw std::runtime_error("Sand tray capacity exceeded");
				}
			}
			if (Weights <= 0.0)
			{
				continue;
			}
			double Deposited = 0.0;
			for (size_t I = 0; I < m_Heights.size(); ++I)
			{
				const float OldH = m_Heights[I];
				const float Add = std::min(m_Limits[I] - OldH, (float)(Removed * m_Weights[I] / Weights));
				if (Add > 0.0f)
				{
					const float NewH = OldH + Add;
					m_Moisture[I] = Clamp((OldH * m_Moisture[I] + Add * RemovedMoistureAvg) / NewH, 0.0f, 1.0f);
					m_Heights[I] = NewH;
					Deposited += Add;
				}
			}
			Removed = std::max(0.0, Removed - Deposited);
		}
	}
	void SandSimulation::RelaxCPU(int Iterations, float Rate, bool Simd)
	{
		const int N = m_Resolution;
		const float Slope = tanf(m_Settings.ReposeAngle * 3.14159265359f / 180.0f) * GetCellSize();
		for (int Iteration = 0; Iteration < Iterations; ++Iteration)
		{
			for (int Z = 0; Z < N; ++Z)
			{
				for (int X = 0; X < N; ++X)
				{
					const int I = Z * N + X;
					alignas(16) float Difference[8];
					alignas(16) float Flow[8];
					float Sum = 0.0f;
					for (int K = 0; K < 8; ++K)
					{
						const int NX = X + OffsetX[K];
						const int NZ = Z + OffsetZ[K];
						if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
						{
							const int J = NZ * N + NX;
							const float Capacity = m_Limits[J] - m_Heights[J];
							if (Capacity > 1.0e-6f)
							{
								const float Wet = std::max(m_Moisture[I], m_Moisture[J]);
								const float Yield = std::max(0.25f, 1.0f + 0.45f * Wet - 1.2f * Wet * Wet);
								const float FlowRate = Rate * (1.0f - 0.7f * Wet + 1.5f * Wet * Wet * Wet * Wet);
								const float Raw = (m_Heights[I] - m_Heights[J] - Slope * Yield * (K < 4 ? 1.0f : 1.41421356237f)) * FlowRate;
								Difference[K] = std::min(Raw, Capacity * 0.125f);
							}
							else
							{
								Difference[K] = 0.0f;
							}
						}
						else
						{
							Difference[K] = 0.0f;
						}
					}
					if (Simd)
					{
						for (int K = 0; K < 8; K += 4)
						{
#if SAND_SSE
							_mm_store_ps(Flow + K, _mm_max_ps(_mm_load_ps(Difference + K), _mm_setzero_ps()));
#elif SAND_NEON
							vst1q_f32(Flow + K, vmaxq_f32(vld1q_f32(Difference + K), vdupq_n_f32(0)));
#else
							for (int L = 0; L < 4; ++L)
							{
								Flow[K + L] = std::max(0.0f, Difference[K + L]);
							}
#endif
						}
					}
					else
					{
						for (int K = 0; K < 8; ++K)
						{
							Flow[K] = std::max(0.0f, Difference[K]);
						}
					}
					for (int K = 0; K < 8; ++K)
					{
						Sum += Flow[K];
					}
					const float Scale = Sum > m_Heights[I] ? m_Heights[I] / Sum : 1.0f;
					for (int K = 0; K < 8; ++K)
					{
						m_Flux[I * 8 + K] = Flow[K] * Scale;
					}
				}
			}
			for (int Z = 0; Z < N; ++Z)
			{
				for (int X = 0; X < N; ++X)
				{
					const int I = Z * N + X;
					float H = m_Heights[I];
					for (int K = 0; K < 8; ++K)
					{
						H -= m_Flux[I * 8 + K];
						const int NX = X + OffsetX[K];
						const int NZ = Z + OffsetZ[K];
						if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
						{
							H += m_Flux[(NZ * N + NX) * 8 + Opposite[K]];
						}
					}
					m_Next[I] = std::max(0.0f, H);
				}
			}
			SeepCPU(m_Settings.Seepage);
			m_Heights.swap(m_Next);
		}
	}
	void SandSimulation::SeepCPU(float Rate)
	{
		const int N = m_Resolution;
		for (int Z = 0; Z < N; ++Z)
		{
			for (int X = 0; X < N; ++X)
			{
				const int I = Z * N + X;
				float Total = 0;
				for (int K = 0; K < 8; ++K)
				{
					const int NX = X + OffsetX[K], NZ = Z + OffsetZ[K];
					float Flow = 0;
					if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
					{
						const int J = NZ * N + NX;
						const float Head = m_Moisture[I] - m_Moisture[J] + 0.08f * (m_Heights[I] - m_Heights[J]);
						Flow = std::min(std::max(0.0f, Head) * Rate, (1.0f - m_Moisture[J]) * 0.125f);
					}
					m_WaterFlux[I * 8 + K] = Flow;
					Total += Flow;
				}
				const float Scale = Total > m_Moisture[I] ? m_Moisture[I] / Total : 1.0f;
				for (int K = 0; K < 8; ++K)
				{
					m_WaterFlux[I * 8 + K] *= Scale;
				}
			}
		}
		for (int Z = 0; Z < N; ++Z)
		{
			for (int X = 0; X < N; ++X)
			{
				const int I = Z * N + X;
				float Water = m_Moisture[I];
				for (int K = 0; K < 8; ++K)
				{
					Water -= m_WaterFlux[I * 8 + K];
					const int NX = X + OffsetX[K], NZ = Z + OffsetZ[K];
					if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
					{
						Water += m_WaterFlux[(NZ * N + NX) * 8 + Opposite[K]];
					}
				}
				m_NextMoisture[I] = Water;
			}
		}
		m_Moisture.swap(m_NextMoisture);
	}
	void SandSimulation::Step(float DeltaTime)
	{
	    if (!std::isfinite(DeltaTime) || DeltaTime <= 0 || m_Heights.empty())
		return;
	    if (!std::isfinite(m_Settings.ReposeAngle + m_Settings.Viscosity + m_Settings.Seepage)
		|| m_Settings.ReposeAngle < 1 || m_Settings.ReposeAngle > 60 || m_Settings.Viscosity < 0
		|| m_Settings.Seepage < 0 || m_Settings.Seepage > 0.125f)
		throw std::invalid_argument("Invalid sand friction or viscosity");
	    const float Dt = std::min(DeltaTime, 1.0f / 15), Dx = GetCellSize(), Margin = m_Capsule.Radius + Dx;
	    const MPM::Vector Target(Clamp(m_Target.x, -4 + Margin, 4 - Margin), m_Capsule.Center.y, Clamp(m_Target.z, -4 + Margin, 4 - Margin));
	    MPM::Vector Delta = Target - m_Capsule.Center;
	    const float Distance = Delta.Length();
	    if (Distance > 5 * Dt)
		Delta = Delta * (5 * Dt / Distance);
	    const int Steps = std::max(1, (int)ceilf(Delta.Length() / (Dx * 0.5f)));
	    m_Capsule.Velocity = Delta / Dt;
	    for (int I = 0; I < Steps; ++I)
	    {
		m_Capsule.Center = m_Capsule.Center + Delta / (float)Steps;
		Displace();
	    }
		// Explicit transport scales with dx squared, keeping relaxation speed consistent across quality levels.
		const float Frequency=m_Resolution==64 ? 120.0f : 480.0f;
		const int Iterations=std::max(1,(int)ceilf(Dt*Frequency));
		const float Rate=0.12f*std::min(1.0f,Dt*Frequency/Iterations)/(1+0.25f*m_Settings.Viscosity);
		if(m_GPU)
		{
			const float Slope=tanf(m_Settings.ReposeAngle*3.14159265359f/180)*Dx;
			if(!m_GPU->Relax(m_Heights,m_Limits,m_Moisture,m_Resolution,Slope,Rate,m_Settings.Seepage,Iterations,m_BackendError))
			{ m_GPU.reset();m_Backend=SnowBackend::CPU;RelaxCPU(Iterations,Rate,false); }
		}
		else
			RelaxCPU(Iterations,Rate,m_Backend==SnowBackend::SIMD);
		Displace();
	}
#if !defined(RIEMANN_SNOW_CUDA)
	std::unique_ptr<SandGPUBackend> CreateSandCUDA() { return {}; }
#endif
}
