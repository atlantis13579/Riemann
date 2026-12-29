#include "../Core/GPUCompute.h"
#include "FluidBackend.h"
#include "FluidFlipGPU.h"

#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <d3d11.h>
#include <d3dcompiler.h>
#pragma comment(lib, "d3d11.lib")
#pragma comment(lib, "d3dcompiler.lib")

namespace Riemann
{
	namespace
	{
		template <class T>
		void SafeRelease(T*& Object)
		{
			if (Object != nullptr)
			{
				Object->Release();
				Object = nullptr;
			}
		}

		const char* LegacyVelocityDeltaShader = R"HLSL(
ByteAddressBuffer InputData : register(t0);
RWByteAddressBuffer OutputData : register(u0);
cbuffer Constants : register(b0) { uint VectorCount; uint3 Padding; };
[numthreads(256, 1, 1)] void ApplyVelocityDelta(uint3 Id : SV_DispatchThreadID)
{
    if (Id.x >= VectorCount)
        return;
    uint Base = Id.x * 12;
    uint DeltaBase = VectorCount * 12 + Base;
    OutputData.Store(Base + 0, asuint(asfloat(InputData.Load(Base + 0)) + asfloat(InputData.Load(DeltaBase + 0))));
    OutputData.Store(Base + 4, asuint(asfloat(InputData.Load(Base + 4)) + asfloat(InputData.Load(DeltaBase + 4))));
    OutputData.Store(Base + 8, asuint(asfloat(InputData.Load(Base + 8)) + asfloat(InputData.Load(DeltaBase + 8))));
}
)HLSL";

		struct LegacyContext
		{
			ID3D11Device* Device = nullptr;
			ID3D11DeviceContext* DeviceContext = nullptr;
			ID3D11ComputeShader* Shader = nullptr;
			std::mutex Mutex;
			bool Attempted = false;
			bool Available = false;

			~LegacyContext()
			{
				SafeRelease(Shader);
				SafeRelease(DeviceContext);
				SafeRelease(Device);
			}

			bool Initialize()
			{
				if (Attempted)
				{
					return Available;
				}
				Attempted = true;
				D3D_FEATURE_LEVEL Level;
				if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
					nullptr, 0, D3D11_SDK_VERSION, &Device, &Level, &DeviceContext)))
				{
					return false;
				}
				ID3DBlob* Code = nullptr;
				ID3DBlob* Errors = nullptr;
				const HRESULT Compiled = D3DCompile(LegacyVelocityDeltaShader,
					std::strlen(LegacyVelocityDeltaShader), nullptr, nullptr, nullptr,
					"ApplyVelocityDelta", "cs_5_0", 0, 0, &Code, &Errors);
				SafeRelease(Errors);
				if (FAILED(Compiled))
				{
					SafeRelease(Code);
					return false;
				}
				Available = SUCCEEDED(Device->CreateComputeShader(Code->GetBufferPointer(),
					Code->GetBufferSize(), nullptr, &Shader));
				SafeRelease(Code);
				return Available;
			}
		};

		LegacyContext& GetLegacyContext()
		{
			static LegacyContext Value;
			return Value;
		}

		std::string BuildFluidFlipHLSL()
		{
			const char* Parts[] = {
#include "FluidFlipDX11Kernels.h"
			};
			std::string Result;
			for (size_t I = 0; I < sizeof(Parts) / sizeof(Parts[0]); ++I)
			{
				Result += Parts[I];
			}
			return Result;
		}

		struct DX11ParticlePacked
		{
			float PX, PY, PZ, Foam;
			float VX, VY, VZ, Density;
		};

		class DX11FluidFlip final : public FluidFlipGPUBackend
		{
		public:
			bool Initialize(const FluidFlipGridParams& Params, std::string& Error) override
			{
				try
				{
					if (!m_Device)
					{
						m_Device = DX11Compute::CreateDX11Device();
						if (!m_Device)
						{
							Error = "DirectCompute device unavailable";
							return false;
						}
						const std::string KernelSource = BuildFluidFlipHLSL();
						const char* FluidFlipHLSL = KernelSource.c_str();
						m_Clear = m_Device->CreateProgram(FluidFlipHLSL, "FlipClearBuffer");
						m_ApplyImpulses = m_Device->CreateProgram(FluidFlipHLSL, "FlipApplyImpulses");
						m_P2G = m_Device->CreateProgram(FluidFlipHLSL, "FlipP2G");
						m_FinalizeDensity = m_Device->CreateProgram(FluidFlipHLSL, "FlipFinalizeDensityAndSolids");
						m_NormalizeForces = m_Device->CreateProgram(FluidFlipHLSL, "FlipNormalizeForces");
						m_Divergence = m_Device->CreateProgram(FluidFlipHLSL, "FlipDivergence");
						m_CoarsenType = m_Device->CreateProgram(FluidFlipHLSL, "FlipCoarsenType");
						m_SmoothRB = m_Device->CreateProgram(FluidFlipHLSL, "FlipSmoothRB");
						m_Restrict = m_Device->CreateProgram(FluidFlipHLSL, "FlipRestrict");
						m_Prolongate = m_Device->CreateProgram(FluidFlipHLSL, "FlipProlongate");
						m_Project = m_Device->CreateProgram(FluidFlipHLSL, "FlipProject");
						m_Extrapolate = m_Device->CreateProgram(FluidFlipHLSL, "FlipExtrapolate");
						m_G2PAdvect = m_Device->CreateProgram(FluidFlipHLSL, "FlipG2PAdvect");
						m_InitCouplingFill = m_Device->CreateProgram(FluidFlipHLSL, "FlipInitCouplingFill");
						m_FloodSolidFill = m_Device->CreateProgram(FluidFlipHLSL, "FlipFloodSolidFill");
						m_Downsample = m_Device->CreateProgram(FluidFlipHLSL, "FlipDownsampleCoupling");
					}

					m_Grid = Params;
					const uint32_t NX = (uint32_t)Params.Resolution.x;
					const uint32_t NY = (uint32_t)Params.Resolution.y;
					const uint32_t NZ = (uint32_t)Params.Resolution.z;
					const uint32_t CellCount = NX * NY * NZ;
					const uint32_t UCount = (NX + 1u) * NY * NZ;
					const uint32_t VCount = NX * (NY + 1u) * NZ;
					const uint32_t WCount = NX * NY * (NZ + 1u);
					m_VOffset = UCount;
					m_WOffset = UCount + VCount;
					m_TotalFaces = UCount + VCount + WCount;

					DX11Compute::ReserveDX11Buffer(*m_Device, m_Faces, (size_t)m_TotalFaces * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_OldFaces, (size_t)m_TotalFaces * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_WeightFaces, (size_t)m_TotalFaces * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_ValidFaces, (size_t)m_TotalFaces * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_FacesScratch, (size_t)m_TotalFaces * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_ValidScratch, (size_t)m_TotalFaces * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_CellDensity, (size_t)CellCount * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_Obstacles, 96u * 16u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_Impulses, 32u * 16u);

					m_NumLevels = 0;
					Vector3i Res = Params.Resolution;
					Vector3 Cell = Params.CellSize;
					for (int L = 0; L < 4; ++L)
					{
						m_LevelRes[L] = Res;
						m_LevelCell[L] = Cell;
						const size_t LCount = (size_t)Res.x * (size_t)Res.y * (size_t)Res.z;
						DX11Compute::ReserveDX11Buffer(*m_Device, m_LevelType[L], LCount * 4u);
						DX11Compute::ReserveDX11Buffer(*m_Device, m_LevelP[L], LCount * 4u);
						DX11Compute::ReserveDX11Buffer(*m_Device, m_LevelRhs[L], LCount * 4u);
						++m_NumLevels;
						if (Res.x < 8 || Res.y < 8 || Res.z < 8
							|| (Res.x % 2) != 0 || (Res.y % 2) != 0 || (Res.z % 2) != 0)
						{
							break;
						}
						Res = Vector3i(Res.x / 2, Res.y / 2, Res.z / 2);
						Cell = Cell * 2.0f;
					}

					m_CouplingRes = Vector3i(
						std::max(1, Params.Resolution.x / 2),
						std::max(1, Params.Resolution.y / 2),
						std::max(1, Params.Resolution.z / 2));
					const size_t CouplingCount = (size_t)m_CouplingRes.x
						* (size_t)m_CouplingRes.y * (size_t)m_CouplingRes.z;
					DX11Compute::ReserveDX11Buffer(*m_Device, m_CouplingDensity, CouplingCount * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_CouplingVelocity, CouplingCount * 12u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_KnownA, (size_t)CellCount * 4u);
					DX11Compute::ReserveDX11Buffer(*m_Device, m_KnownB, (size_t)CellCount * 4u);
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					Error = Ex.what();
					return false;
				}
			}

			bool UploadParticles(const std::vector<FluidParticle>& Particles, std::string& Error) override
			{
				try
				{
					m_ParticleCount = (int)Particles.size();
					if (m_ParticleCount == 0)
					{
						return true;
					}
					std::vector<DX11ParticlePacked> Packed((size_t)m_ParticleCount);
					for (size_t I = 0; I < Particles.size(); ++I)
					{
						Packed[I].PX = Particles[I].Position.x;
						Packed[I].PY = Particles[I].Position.y;
						Packed[I].PZ = Particles[I].Position.z;
						Packed[I].Foam = Particles[I].Foam;
						Packed[I].VX = Particles[I].Velocity.x;
						Packed[I].VY = Particles[I].Velocity.y;
						Packed[I].VZ = Particles[I].Velocity.z;
						Packed[I].Density = Particles[I].DensityRatio;
					}
					DX11Compute::ReserveDX11Buffer(*m_Device, m_Particles, (size_t)m_ParticleCount * sizeof(DX11ParticlePacked));
					DX11Compute::ReserveDX11Buffer(*m_Device, m_RenderParticles, (size_t)m_ParticleCount * sizeof(FluidRenderParticle));
					m_Device->Upload(m_Particles, Packed.data(), Packed.size() * sizeof(DX11ParticlePacked));
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					Error = Ex.what();
					return false;
				}
			}

			bool DownloadParticles(std::vector<FluidParticle>& OutParticles, std::string& Error) override
			{
				try
				{
					if (m_ParticleCount <= 0)
					{
						OutParticles.clear();
						return true;
					}
					std::vector<DX11ParticlePacked> Packed((size_t)m_ParticleCount);
					m_Device->Download({ { m_Particles, Packed.data(), Packed.size() * sizeof(DX11ParticlePacked) } });
					const float S = m_Grid.ParticleSpacing;
					const float Mass = m_Grid.RestDensity * S * S * S;
					OutParticles.resize((size_t)m_ParticleCount);
					for (size_t I = 0; I < Packed.size(); ++I)
					{
						OutParticles[I].Position = Vector3(Packed[I].PX, Packed[I].PY, Packed[I].PZ);
						OutParticles[I].Velocity = Vector3(Packed[I].VX, Packed[I].VY, Packed[I].VZ);
						OutParticles[I].Foam = Packed[I].Foam;
						OutParticles[I].DensityRatio = Packed[I].Density;
						OutParticles[I].Density = Packed[I].Density * m_Grid.RestDensity;
						OutParticles[I].Mass = Mass;
					}
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					Error = Ex.what();
					return false;
				}
			}

			bool Step(const FluidFlipStepParams& Params,
				const std::vector<FluidFlipLocalObstacle>& Obstacles,
				const std::vector<FluidFlipImpulse>& Impulses,
				std::vector<FluidRenderParticle>& OutRenderParticles,
				std::vector<float>& OutCouplingDensity,
				std::vector<Vector3>& OutCouplingVelocity,
				Vector3i& OutCouplingResolution,
				float& OutMaxDivergence,
				std::string& Error) override
			{
				try
				{
					if (m_ParticleCount <= 0)
					{
						OutRenderParticles.clear();
						return true;
					}

					const int NX = m_Grid.Resolution.x;
					const int NY = m_Grid.Resolution.y;
					const int NZ = m_Grid.Resolution.z;
					const int CellCount = NX * NY * NZ;
					const int ObsCount = (int)Obstacles.size();
					if (ObsCount > 0)
					{
						DX11Compute::ReserveDX11Buffer(*m_Device, m_Obstacles, (size_t)ObsCount * sizeof(FluidFlipLocalObstacle));
						m_Device->Upload(m_Obstacles, Obstacles.data(), (size_t)ObsCount * sizeof(FluidFlipLocalObstacle));
					}
					const int ImpCount = (int)Impulses.size();
					if (ImpCount > 0)
					{
						DX11Compute::ReserveDX11Buffer(*m_Device, m_Impulses, (size_t)ImpCount * sizeof(FluidFlipImpulse));
						m_Device->Upload(m_Impulses, Impulses.data(), (size_t)ImpCount * sizeof(FluidFlipImpulse));
					}

					const Vector3 InvCell(1.0f / m_Grid.CellSize.x, 1.0f / m_Grid.CellSize.y, 1.0f / m_Grid.CellSize.z);
					const float InvTarget = 1.0f / std::max(m_Grid.TargetParticlesPerCell, 1.0f);
					const float Dt = Params.DeltaTime;
					const int OpenTop = Params.OpenTopBoundary ? 1 : 0;
					const float WallMargin = 0.25f * m_Grid.ParticleSpacing;
					const float ObsMargin = 0.25f * std::min(m_Grid.CellSize.x, std::min(m_Grid.CellSize.y, m_Grid.CellSize.z));
					const float TangentialKeep = std::max(0.0f, std::min(1.0f, 1.0f - Params.BoundaryFriction));
					const float WallFilmDrag = std::max(0.4f, std::min(1.0f, 1.0f - Params.WallAdhesion * Dt * 8.0f));
					const float FoamDecayFactor = std::exp(-Dt * Params.FoamDecay);
					const float KinematicVisc = Params.DynamicViscosity / m_Grid.RestDensity;
					const float ViscDamp = KinematicVisc > 1.0e-4f ? std::exp(-KinematicVisc * Dt * 25.0f) : 1.0f;
					const float InvSubsteps = 1.0f / (float)std::max(1, Params.Substeps);
					const Vector3 SubAngular = Params.AngularVelocity * InvSubsteps;
					const int VCycles = std::max(3, std::min(Params.PressureIterations, 6));

					for (int Sub = 0; Sub < Params.Substeps; ++Sub)
					{
						const int SubImp = (Sub == 0) ? ImpCount : 0;
						if (SubImp > 0 || SubAngular.SquareLength() > 1.0e-8f)
						{
							DX11Compute::Constants C;
							C.Integer(0, m_ParticleCount);
							C.Integer(1, SubImp);
							C.Float(4, SubAngular.x);
							C.Float(5, SubAngular.y);
							C.Float(6, SubAngular.z);
							C.Float(8, Params.PivotLocal.x);
							C.Float(9, Params.PivotLocal.y);
							C.Float(10, Params.PivotLocal.z);
							DX11Compute::Bindings B = { m_Particles, m_Impulses };
							m_Device->Dispatch(m_ApplyImpulses, B, C, m_ParticleCount);
						}

						ClearBuffer(m_Faces, (int)m_TotalFaces);
						ClearBuffer(m_WeightFaces, (int)m_TotalFaces);
						ClearBuffer(m_CellDensity, CellCount);
						ClearBuffer(m_LevelType[0], CellCount);

						// P2G
						{
							DX11Compute::Constants C;
							C.Integer(0, m_ParticleCount);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Float(4, m_Grid.BoundsMin.x);
							C.Float(5, m_Grid.BoundsMin.y);
							C.Float(6, m_Grid.BoundsMin.z);
							C.Float(8, InvCell.x);
							C.Float(9, InvCell.y);
							C.Float(10, InvCell.z);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							DX11Compute::Bindings B = { m_Particles, m_Faces, m_WeightFaces, m_CellDensity, m_LevelType[0] };
							m_Device->Dispatch(m_P2G, B, C, m_ParticleCount);
						}

						// Finalize cell density & mark solid cells
						{
							DX11Compute::Constants C;
							C.Integer(0, ObsCount);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Float(4, m_Grid.BoundsMin.x);
							C.Float(5, m_Grid.BoundsMin.y);
							C.Float(6, m_Grid.BoundsMin.z);
							C.Float(8, m_Grid.CellSize.x);
							C.Float(9, m_Grid.CellSize.y);
							C.Float(10, m_Grid.CellSize.z);
							DX11Compute::Bindings B = { m_CellDensity, m_LevelType[0], m_Obstacles };
							m_Device->Dispatch(m_FinalizeDensity, B, C, CellCount);
						}

						// Normalize MAC faces, save OldFaces, apply gravity and obstacle velocities
						{
							DX11Compute::Constants C;
							C.Integer(0, (int)m_TotalFaces);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Float(4, m_Grid.BoundsMin.x);
							C.Float(5, m_Grid.BoundsMin.y);
							C.Float(6, m_Grid.BoundsMin.z);
							C.Float(8, m_Grid.CellSize.x);
							C.Float(9, m_Grid.CellSize.y);
							C.Float(10, m_Grid.CellSize.z);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							C.Integer(14, ObsCount);
							C.Float(16, Params.LocalGravity.x * Dt);
							C.Float(17, Params.LocalGravity.y * Dt);
							C.Float(18, Params.LocalGravity.z * Dt);
							C.Integer(19, OpenTop);
							DX11Compute::Bindings B = { m_Faces, m_OldFaces, m_WeightFaces, m_ValidFaces, m_LevelType[0], m_Obstacles };
							m_Device->Dispatch(m_NormalizeForces, B, C, (int)m_TotalFaces);
						}

						// Divergence + density drift correction
						{
							DX11Compute::Constants C;
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Float(8, InvCell.x);
							C.Float(9, InvCell.y);
							C.Float(10, InvCell.z);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							C.Float(14, InvTarget);
							C.Float(15, Params.DensityCorrectionStiffness / std::max(Dt, 1.0e-5f));
							DX11Compute::Bindings B = { m_Faces, m_CellDensity, m_LevelType[0], m_LevelRhs[0], m_LevelP[0] };
							m_Device->Dispatch(m_Divergence, B, C, CellCount);
						}

						// Build coarse cell types
						for (int L = 1; L < m_NumLevels; ++L)
						{
							const int CCount = m_LevelRes[L].x * m_LevelRes[L].y * m_LevelRes[L].z;
							DX11Compute::Constants C;
							C.Integer(0, m_LevelRes[L - 1].x);
							C.Integer(1, m_LevelRes[L - 1].y);
							C.Integer(2, m_LevelRes[L].x);
							C.Integer(3, m_LevelRes[L].y);
							C.Integer(4, m_LevelRes[L].z);
							DX11Compute::Bindings B = { m_LevelType[L - 1], m_LevelType[L] };
							m_Device->Dispatch(m_CoarsenType, B, C, CCount);
						}

						// Geometric Multigrid V-cycles
						for (int Cycle = 0; Cycle < VCycles; ++Cycle)
						{
							RunMultigridVCycle(OpenTop);
						}

						// Project pressure gradient onto MAC faces
						{
							DX11Compute::Constants C;
							C.Integer(0, (int)m_TotalFaces);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Float(8, InvCell.x);
							C.Float(9, InvCell.y);
							C.Float(10, InvCell.z);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							C.Integer(19, OpenTop);
							DX11Compute::Bindings B = { m_Faces, m_ValidFaces, m_LevelP[0], m_LevelType[0] };
							m_Device->Dispatch(m_Project, B, C, (int)m_TotalFaces);
						}

						// Extrapolate velocities into air (4 layers)
						for (int Layer = 0; Layer < 4; ++Layer)
						{
							DX11Compute::Constants C;
							C.Integer(0, (int)m_TotalFaces);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							DX11Compute::Bindings B = { m_Faces, m_ValidFaces, m_FacesScratch, m_ValidScratch };
							m_Device->Dispatch(m_Extrapolate, B, C, (int)m_TotalFaces);
							std::swap(m_Faces, m_FacesScratch);
							std::swap(m_ValidFaces, m_ValidScratch);
						}

						// G2P + RK2 Advect + Rigid/Wall Collision
						{
							DX11Compute::Constants C;
							C.Integer(0, m_ParticleCount);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Float(4, m_Grid.BoundsMin.x);
							C.Float(5, m_Grid.BoundsMin.y);
							C.Float(6, m_Grid.BoundsMin.z);
							C.Float(8, InvCell.x);
							C.Float(9, InvCell.y);
							C.Float(10, InvCell.z);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							C.Integer(14, ObsCount);
							C.Integer(15, (Sub + 1 == Params.Substeps) ? 1 : 0);
							C.Float(16, Params.LocalGravity.x);
							C.Float(17, Params.LocalGravity.y);
							C.Float(18, Params.LocalGravity.z);
							C.Float(19, Dt);
							C.Float(20, m_Grid.BoundsMax.x);
							C.Float(21, m_Grid.BoundsMax.y);
							C.Float(22, m_Grid.BoundsMax.z);
							C.Float(23, Params.FlipRatio);
							C.Float(24, InvTarget);
							C.Float(25, FoamDecayFactor);
							C.Float(26, WallMargin);
							C.Float(27, ObsMargin);
							C.Float(28, Params.BoundaryRestitution);
							C.Float(29, TangentialKeep);
							C.Float(30, WallFilmDrag);
							C.Float(31, ViscDamp);
							C.Integer(32, OpenTop);
							DX11Compute::Bindings B = { m_Particles, m_RenderParticles, m_Faces, m_OldFaces, m_CellDensity, m_Obstacles };
							m_Device->Dispatch(m_G2PAdvect, B, C, m_ParticleCount);
						}
					}

					// Horizontally flood fluid occupancy across SOLID rigid-body cells for exact buoyancy
					{
						DX11Compute::Constants C;
						C.Integer(0, CellCount);
						C.Float(1, InvTarget);
						DX11Compute::Bindings B = { m_CellDensity, m_LevelType[0], m_LevelRhs[0], m_KnownA };
						m_Device->Dispatch(m_InitCouplingFill, B, C, CellCount);
					}
					DX11Compute::SharedBuffer FillSrc = m_LevelRhs[0];
					DX11Compute::SharedBuffer FillDst = m_LevelP[0];
					DX11Compute::SharedBuffer KnownSrc = m_KnownA;
					DX11Compute::SharedBuffer KnownDst = m_KnownB;
					if (ObsCount > 0)
					{
						for (int Pass = 0; Pass < 10; ++Pass)
						{
							DX11Compute::Constants C;
							C.Integer(0, NX);
							C.Integer(1, NY);
							C.Integer(2, NZ);
							DX11Compute::Bindings B = { m_LevelType[0], FillSrc, KnownSrc, FillDst, KnownDst };
							m_Device->Dispatch(m_FloodSolidFill, B, C, CellCount);
							std::swap(FillSrc, FillDst);
							std::swap(KnownSrc, KnownDst);
						}
					}

					// Downsample coupling grid
					const int CouplingCount = m_CouplingRes.x * m_CouplingRes.y * m_CouplingRes.z;
					{
						DX11Compute::Constants C;
						C.Integer(0, NX);
						C.Integer(1, NY);
						C.Integer(2, NZ);
						C.Integer(3, m_CouplingRes.x);
						C.Integer(4, m_CouplingRes.y);
						C.Integer(5, m_CouplingRes.z);
						C.Integer(6, (int)m_VOffset);
						C.Integer(7, (int)m_WOffset);
						C.Float(8, InvTarget);
						C.Float(9, m_Grid.RestDensity);
						DX11Compute::Bindings B = { FillSrc, m_Faces, m_CouplingDensity, m_CouplingVelocity, m_LevelType[0] };
						m_Device->Dispatch(m_Downsample, B, C, CouplingCount);
					}

					OutRenderParticles.resize((size_t)m_ParticleCount);
					OutCouplingDensity.resize((size_t)CouplingCount);
					OutCouplingVelocity.resize((size_t)CouplingCount);
					OutCouplingResolution = m_CouplingRes;

					m_Device->Download({
						{ m_RenderParticles, OutRenderParticles.data(), OutRenderParticles.size() * sizeof(FluidRenderParticle) },
						{ m_CouplingDensity, OutCouplingDensity.data(), OutCouplingDensity.size() * sizeof(float) },
						{ m_CouplingVelocity, OutCouplingVelocity.data(), OutCouplingVelocity.size() * sizeof(Vector3) }
					});

					OutMaxDivergence = 0.0f;
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					if (m_Device)
					{
						m_Device->Finish();
					}
					Error = Ex.what();
					return false;
				}
			}

		private:
			void ClearBuffer(const DX11Compute::SharedBuffer& Buf, int Count)
			{
				DX11Compute::Constants C;
				C.Integer(0, Count);
				DX11Compute::Bindings B = { Buf };
				m_Device->Dispatch(m_Clear, B, C, Count);
			}

			void SmoothLevel(int L, int Iterations, int OpenTop, bool ReverseOrder)
			{
				const int LX = m_LevelRes[L].x;
				const int LY = m_LevelRes[L].y;
				const int LZ = m_LevelRes[L].z;
				const int Count = LX * LY * LZ;
				DX11Compute::Constants C;
				C.Integer(0, LX);
				C.Integer(1, LY);
				C.Integer(2, LZ);
				C.Float(3, 1.0f / (m_LevelCell[L].x * m_LevelCell[L].x));
				C.Float(4, 1.0f / (m_LevelCell[L].y * m_LevelCell[L].y));
				C.Float(5, 1.0f / (m_LevelCell[L].z * m_LevelCell[L].z));
				C.Integer(6, OpenTop);
				DX11Compute::Bindings B = { m_LevelType[L], m_LevelRhs[L], m_LevelP[L] };
				for (int Iter = 0; Iter < Iterations; ++Iter)
				{
					C.Integer(7, ReverseOrder ? 1 : 0);
					m_Device->Dispatch(m_SmoothRB, B, C, Count);
					C.Integer(7, ReverseOrder ? 0 : 1);
					m_Device->Dispatch(m_SmoothRB, B, C, Count);
				}
			}

			void RunMultigridVCycle(int OpenTop)
			{
				for (int L = 0; L + 1 < m_NumLevels; ++L)
				{
					SmoothLevel(L, 2, OpenTop, false);
					const int CX = m_LevelRes[L + 1].x;
					const int CY = m_LevelRes[L + 1].y;
					const int CZ = m_LevelRes[L + 1].z;
					DX11Compute::Constants C;
					C.Integer(0, m_LevelRes[L].x);
					C.Integer(1, m_LevelRes[L].y);
					C.Integer(2, m_LevelRes[L].z);
					C.Integer(3, CX);
					C.Integer(4, CY);
					C.Integer(5, CZ);
					C.Float(6, 1.0f / (m_LevelCell[L].x * m_LevelCell[L].x));
					C.Float(7, 1.0f / (m_LevelCell[L].y * m_LevelCell[L].y));
					C.Float(8, 1.0f / (m_LevelCell[L].z * m_LevelCell[L].z));
					C.Integer(9, OpenTop);
					DX11Compute::Bindings B = {
						m_LevelType[L], m_LevelRhs[L], m_LevelP[L],
						m_LevelType[L + 1], m_LevelRhs[L + 1], m_LevelP[L + 1]
					};
					m_Device->Dispatch(m_Restrict, B, C, CX * CY * CZ);
				}

				SmoothLevel(m_NumLevels - 1, 20, OpenTop, false);

				for (int L = m_NumLevels - 2; L >= 0; --L)
				{
					const int FX = m_LevelRes[L].x;
					const int FY = m_LevelRes[L].y;
					const int FZ = m_LevelRes[L].z;
					DX11Compute::Constants C;
					C.Integer(0, FX);
					C.Integer(1, FY);
					C.Integer(2, FZ);
					C.Integer(3, m_LevelRes[L + 1].x);
					C.Integer(4, m_LevelRes[L + 1].y);
					DX11Compute::Bindings B = { m_LevelType[L], m_LevelP[L], m_LevelType[L + 1], m_LevelP[L + 1] };
					m_Device->Dispatch(m_Prolongate, B, C, FX * FY * FZ);
					SmoothLevel(L, 2, OpenTop, true);
				}
			}

			std::unique_ptr<DX11Compute::DX11Device> m_Device;
			FluidFlipGridParams m_Grid;
			int m_ParticleCount = 0;
			int m_NumLevels = 0;
			uint32_t m_VOffset = 0;
			uint32_t m_WOffset = 0;
			uint32_t m_TotalFaces = 0;
			Vector3i m_LevelRes[4];
			Vector3 m_LevelCell[4];
			Vector3i m_CouplingRes;

			DX11Compute::SharedProgram m_Clear, m_ApplyImpulses, m_P2G, m_FinalizeDensity;
			DX11Compute::SharedProgram m_NormalizeForces, m_Divergence, m_CoarsenType;
			DX11Compute::SharedProgram m_SmoothRB, m_Restrict, m_Prolongate;
			DX11Compute::SharedProgram m_Project, m_Extrapolate, m_G2PAdvect, m_InitCouplingFill, m_FloodSolidFill, m_Downsample;

			DX11Compute::SharedBuffer m_Particles, m_RenderParticles, m_Obstacles, m_Impulses;
			DX11Compute::SharedBuffer m_Faces, m_OldFaces, m_WeightFaces, m_ValidFaces;
			DX11Compute::SharedBuffer m_FacesScratch, m_ValidScratch, m_CellDensity;
			DX11Compute::SharedBuffer m_LevelType[4], m_LevelP[4], m_LevelRhs[4];
			DX11Compute::SharedBuffer m_CouplingDensity, m_CouplingVelocity;
			DX11Compute::SharedBuffer m_KnownA, m_KnownB;
		};
	}

	bool IsFluidComputeShaderBackendAvailable()
	{
		return IsDirectComputeAvailable();
	}

	bool ApplyFluidVelocityDeltaComputeShader(const Vector3* Velocity,
		const Vector3* Delta, size_t Count, Vector3* Output)
	{
		if (Count == 0)
		{
			return true;
		}
		if (Count > UINT32_MAX)
		{
			return false;
		}
		LegacyContext& Value = GetLegacyContext();
		std::lock_guard<std::mutex> Lock(Value.Mutex);
		if (!Value.Initialize())
		{
			return false;
		}
		const UINT VectorBytes = (UINT)(Count * sizeof(Vector3));
		const UINT InputBytes = VectorBytes * 2;
		D3D11_BUFFER_DESC InputDesc = {};
		InputDesc.ByteWidth = InputBytes;
		InputDesc.Usage = D3D11_USAGE_IMMUTABLE;
		InputDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
		InputDesc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
		std::vector<uint8_t> Input(InputBytes);
		std::memcpy(Input.data(), Velocity, VectorBytes);
		std::memcpy(Input.data() + VectorBytes, Delta, VectorBytes);
		D3D11_SUBRESOURCE_DATA Initial = { Input.data(), 0, 0 };
		ID3D11Buffer* InputBuffer = nullptr;
		if (FAILED(Value.Device->CreateBuffer(&InputDesc, &Initial, &InputBuffer)))
		{
			return false;
		}
		D3D11_SHADER_RESOURCE_VIEW_DESC SRVDesc = {};
		SRVDesc.Format = DXGI_FORMAT_R32_TYPELESS;
		SRVDesc.ViewDimension = D3D11_SRV_DIMENSION_BUFFEREX;
		SRVDesc.BufferEx.NumElements = InputBytes / 4;
		SRVDesc.BufferEx.Flags = D3D11_BUFFEREX_SRV_FLAG_RAW;
		ID3D11ShaderResourceView* SRV = nullptr;
		if (FAILED(Value.Device->CreateShaderResourceView(InputBuffer, &SRVDesc, &SRV)))
		{
			SafeRelease(InputBuffer);
			return false;
		}

		D3D11_BUFFER_DESC OutputDesc = {};
		OutputDesc.ByteWidth = VectorBytes;
		OutputDesc.Usage = D3D11_USAGE_DEFAULT;
		OutputDesc.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
		OutputDesc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
		ID3D11Buffer* OutputBuffer = nullptr;
		if (FAILED(Value.Device->CreateBuffer(&OutputDesc, nullptr, &OutputBuffer)))
		{
			SafeRelease(SRV);
			SafeRelease(InputBuffer);
			return false;
		}
		D3D11_UNORDERED_ACCESS_VIEW_DESC UAVDesc = {};
		UAVDesc.Format = DXGI_FORMAT_R32_TYPELESS;
		UAVDesc.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
		UAVDesc.Buffer.NumElements = VectorBytes / 4;
		UAVDesc.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
		ID3D11UnorderedAccessView* UAV = nullptr;
		if (FAILED(Value.Device->CreateUnorderedAccessView(OutputBuffer, &UAVDesc, &UAV)))
		{
			SafeRelease(OutputBuffer);
			SafeRelease(SRV);
			SafeRelease(InputBuffer);
			return false;
		}

		D3D11_BUFFER_DESC ConstantDesc = {};
		ConstantDesc.ByteWidth = 16;
		ConstantDesc.Usage = D3D11_USAGE_IMMUTABLE;
		ConstantDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		const uint32_t Constants[4] = { (uint32_t)Count, 0, 0, 0 };
		D3D11_SUBRESOURCE_DATA ConstantData = { Constants, 0, 0 };
		ID3D11Buffer* ConstantBuffer = nullptr;
		if (FAILED(Value.Device->CreateBuffer(&ConstantDesc, &ConstantData, &ConstantBuffer)))
		{
			SafeRelease(UAV);
			SafeRelease(OutputBuffer);
			SafeRelease(SRV);
			SafeRelease(InputBuffer);
			return false;
		}

		Value.DeviceContext->CSSetShader(Value.Shader, nullptr, 0);
		Value.DeviceContext->CSSetShaderResources(0, 1, &SRV);
		Value.DeviceContext->CSSetUnorderedAccessViews(0, 1, &UAV, nullptr);
		Value.DeviceContext->CSSetConstantBuffers(0, 1, &ConstantBuffer);
		Value.DeviceContext->Dispatch(((UINT)Count + 255) / 256, 1, 1);
		ID3D11ShaderResourceView* NullSRV = nullptr;
		ID3D11UnorderedAccessView* NullUAV = nullptr;
		Value.DeviceContext->CSSetShaderResources(0, 1, &NullSRV);
		Value.DeviceContext->CSSetUnorderedAccessViews(0, 1, &NullUAV, nullptr);

		D3D11_BUFFER_DESC StagingDesc = OutputDesc;
		StagingDesc.Usage = D3D11_USAGE_STAGING;
		StagingDesc.BindFlags = 0;
		StagingDesc.MiscFlags = 0;
		StagingDesc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		ID3D11Buffer* Staging = nullptr;
		bool Success = SUCCEEDED(Value.Device->CreateBuffer(&StagingDesc, nullptr, &Staging));
		if (Success)
		{
			Value.DeviceContext->CopyResource(Staging, OutputBuffer);
			D3D11_MAPPED_SUBRESOURCE Mapped = {};
			Success = SUCCEEDED(Value.DeviceContext->Map(Staging, 0, D3D11_MAP_READ, 0, &Mapped));
			if (Success)
			{
				std::memcpy(Output, Mapped.pData, VectorBytes);
				Value.DeviceContext->Unmap(Staging, 0);
			}
		}
		SafeRelease(Staging);
		SafeRelease(ConstantBuffer);
		SafeRelease(UAV);
		SafeRelease(OutputBuffer);
		SafeRelease(SRV);
		SafeRelease(InputBuffer);
		return Success;
	}

	bool IsFluidFlipDX11Available()
	{
		return IsDirectComputeAvailable();
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipDX11()
	{
		return std::make_unique<DX11FluidFlip>();
	}
}

#else

namespace Riemann
{
	bool IsFluidComputeShaderBackendAvailable()
	{
		return false;
	}

	bool ApplyFluidVelocityDeltaComputeShader(const Vector3*, const Vector3*, size_t, Vector3*)
	{
		return false;
	}

	bool IsFluidFlipDX11Available()
	{
		return false;
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipDX11()
	{
		return nullptr;
	}
}

#endif
