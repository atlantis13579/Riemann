#include "FluidSimulation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

#include "../RigidBodyDynamics/WorldState.h"
#include "FluidFlipGPU.h"
#include "FluidParallelFor.h"

namespace Riemann
{
	namespace
	{
		constexpr float kPi = 3.14159265358979323846f;
		constexpr uint8_t kCellAir = 0;
		constexpr uint8_t kCellFluid = 1;
		constexpr uint8_t kCellSolid = 2;

		float ClampFloat(float Value, float MinValue, float MaxValue)
		{
			return std::max(MinValue, std::min(MaxValue, Value));
		}

		int ClampInt(int Value, int MinValue, int MaxValue)
		{
			return std::max(MinValue, std::min(MaxValue, Value));
		}

		bool IsFiniteFloat(float Value)
		{
			return std::isfinite(Value);
		}

		bool IsFiniteVector(const Vector3& Value)
		{
			return std::isfinite(Value.x) && std::isfinite(Value.y) && std::isfinite(Value.z);
		}

		float HashJitter(size_t X, size_t Y, size_t Z, uint32_t Channel)
		{
			uint64_t H = (uint64_t)X * 73856093ULL ^ (uint64_t)Y * 19349663ULL
				^ (uint64_t)Z * 83492791ULL ^ (uint64_t)Channel * 2654435761ULL;
			H ^= H >> 33;
			H *= 0xff51afd7ed558ccdULL;
			H ^= H >> 33;
			H *= 0xc4ceb9fe1a85ec53ULL;
			H ^= H >> 33;
			const float Unit = (float)(H & 0x00ffffffULL) / 16777216.0f;
			return (Unit * 2.0f - 1.0f) * 0.42f;
		}

		bool CalculateLatticeCounts(const Vector3& Start, const Vector3& End, float Spacing,
			size_t ExistingCount, size_t* CountX, size_t* CountY, size_t* CountZ)
		{
			*CountX = 0;
			*CountY = 0;
			*CountZ = 0;
			if (Start.x > End.x || Start.y > End.y || Start.z > End.z)
			{
				return true;
			}
			const double RatioX = ((double)End.x - (double)Start.x) / (double)Spacing;
			const double RatioY = ((double)End.y - (double)Start.y) / (double)Spacing;
			const double RatioZ = ((double)End.z - (double)Start.z) / (double)Spacing;
			const size_t MaxParticleCount = (size_t)4 * 1024 * 1024;
			const double CX = std::floor(RatioX + 1.0e-5) + 1.0;
			const double CY = std::floor(RatioY + 1.0e-5) + 1.0;
			const double CZ = std::floor(RatioZ + 1.0e-5) + 1.0;
			if (CX < 0.0 || CY < 0.0 || CZ < 0.0
				|| CX > (double)MaxParticleCount || CY > (double)MaxParticleCount
				|| CZ > (double)MaxParticleCount)
			{
				return false;
			}
			*CountX = (size_t)CX;
			*CountY = (size_t)CY;
			*CountZ = (size_t)CZ;
			if (*CountX != 0 && *CountY > MaxParticleCount / *CountX)
			{
				return false;
			}
			const size_t CountXY = *CountX * *CountY;
			if (CountXY != 0 && *CountZ > MaxParticleCount / CountXY)
			{
				return false;
			}
			const size_t NewCount = CountXY * *CountZ;
			return ExistingCount <= MaxParticleCount && NewCount <= MaxParticleCount - ExistingCount;
		}

		Vector3 ExtractRotationVector(const Quaternion& DeltaRotation)
		{
			Quaternion Q = DeltaRotation.Unit();
			if (Q.w < 0.0f)
			{
				Q.x = -Q.x;
				Q.y = -Q.y;
				Q.z = -Q.z;
				Q.w = -Q.w;
			}
			const Vector3 Axis(Q.x, Q.y, Q.z);
			const float SinHalf = Axis.Length();
			if (SinHalf <= 1.0e-6f)
			{
				return Vector3::Zero();
			}
			const float Angle = 2.0f * std::atan2(SinHalf, ClampFloat(Q.w, -1.0f, 1.0f));
			return Axis * (Angle / SinHalf);
		}
	}

	FluidSimulationSettings::FluidSimulationSettings()
		: Method(FluidSimulationMethod::Lagrangian)
		, Backend(FluidBackend::CUDA)
		, AllowBackendFallback(true)
		, BoundsMin(-5.0f, 0.0f, -3.0f)
		, BoundsMax(5.0f, 6.0f, 3.0f)
		, Resolution(80, 48, 48)
		, Gravity(0.0f, -9.81f, 0.0f)
		, RestDensity(1000.0f)
		, DynamicViscosity(0.001f)
		, PressureStiffness(2000.0f)
		, ParticleSpacing(0.08f)
		, SmoothingRadius(0.16f)
		, BoundaryRestitution(0.05f)
		, BoundaryFriction(0.005f)
		, OpenTopBoundary(false)
		, MaxTimeStep(1.0f / 120.0f)
		, MaxSubsteps(8)
		, PressureIterations(10)
		, FlipRatio(0.97f)
		, DensityCorrectionStiffness(0.38f)
		, WallAdhesion(0.35f)
		, FoamDecay(1.65f)
	{
	}

	FluidParticle::FluidParticle()
		: Position(Vector3::Zero())
		, Velocity(Vector3::Zero())
		, Acceleration(Vector3::Zero())
		, Mass(0.0f)
		, Density(0.0f)
		, Pressure(0.0f)
		, Foam(0.0f)
		, DensityRatio(1.0f)
	{
	}

	FluidParticle::FluidParticle(const Vector3& InPosition, const Vector3& InVelocity, float InMass)
		: Position(InPosition)
		, Velocity(InVelocity)
		, Acceleration(Vector3::Zero())
		, Mass(InMass)
		, Density(1000.0f)
		, Pressure(0.0f)
		, Foam(0.0f)
		, DensityRatio(1.0f)
	{
	}

	FluidRigidObstacle::FluidRigidObstacle()
		: Type(Box)
		, Position(Vector3::Zero())
		, Rotation(Quaternion::One())
		, HalfExtent(Vector3::One() * 0.5f)
		, LinearVelocity(Vector3::Zero())
		, AngularVelocity(Vector3::Zero())
		, Radius(0.5f)
	{
	}

	uint32_t FluidSimulation::PackParticleAttributes(float Foam, float DensityRatio)
	{
		const uint32_t FoamBits = (uint32_t)ClampFloat(Foam * 65535.0f, 0.0f, 65535.0f);
		const uint32_t DensityBits = (uint32_t)ClampFloat(DensityRatio * 0.5f * 65535.0f, 0.0f, 65535.0f);
		return (FoamBits & 0xffffu) | ((DensityBits & 0xffffu) << 16);
	}

	FluidSimulation::FluidSimulation()
		: m_CellSize(Vector3::Zero())
		, m_ContainerTransform(Transform::Identity())
		, m_PreviousContainerTransform(Transform::Identity())
		, m_PendingAngularDelta(Vector3::Zero())
		, m_PendingLinearDelta(Vector3::Zero())
		, m_PreviousAngularVelocity(Vector3::Zero())
		, m_PreviousLinearVelocity(Vector3::Zero())
		, m_HasPreviousContainerTransform(false)
		, m_Initialized(false)
		, m_TimeRemainder(0.0f)
		, m_TargetParticlesPerCell(4.0f)
		, m_LastMaxDivergence(0.0f)
		, m_LastSolveMilliseconds(0.0f)
		, m_ParticleCount(0)
		, m_CouplingResolution(0, 0, 0)
		, m_GPUParticlesDirty(true)
		, m_CPUParticlesStale(false)
	{
	}

	FluidSimulation::FluidSimulation(const FluidSimulationSettings& Settings)
		: FluidSimulation()
	{
		Initialize(Settings);
	}

	FluidSimulation::~FluidSimulation()
	{
	}

	void FluidSimulation::CaptureState(PhysicsStateRecorder& state)
	{
		SyncParticlesFromGPU();
		state.Save(m_Settings, m_CellSize, m_ContainerTransform, m_Initialized,
			m_TimeRemainder, m_BackendResult, m_Particles, m_CouplingResolution,
			m_CouplingDensity, m_CouplingVelocity);
		state.AfterRestore([this]()
		{
			m_PreviousContainerTransform = m_ContainerTransform;
			m_HasPreviousContainerTransform = true;
			m_PendingAngularDelta = Vector3::Zero();
			m_PendingLinearDelta = Vector3::Zero();
			m_PreviousAngularVelocity = Vector3::Zero();
			m_PreviousLinearVelocity = Vector3::Zero();
			m_ParticleCount = m_Particles.size();
			m_GPUParticlesDirty = true;
			m_CPUParticlesStale = false;
			RebuildRenderParticlesFromCPU();
			if (m_GPUBackend)
			{
				SyncParticlesToGPU();
			}
		});
	}

	bool FluidSimulation::Initialize(const FluidSimulationSettings& Settings)
	{
		const Vector3 Extent = Settings.BoundsMax - Settings.BoundsMin;
		if (!IsFiniteVector(Settings.BoundsMin) || !IsFiniteVector(Settings.BoundsMax)
			|| !IsFiniteVector(Extent) || !IsFiniteVector(Settings.Gravity)
			|| !IsFiniteFloat(Settings.RestDensity) || !IsFiniteFloat(Settings.DynamicViscosity)
			|| !IsFiniteFloat(Settings.ParticleSpacing) || !IsFiniteFloat(Settings.MaxTimeStep)
			|| !(Extent.x > 0.0f && Extent.y > 0.0f && Extent.z > 0.0f)
			|| Settings.Resolution.x < 4 || Settings.Resolution.y < 4 || Settings.Resolution.z < 4
			|| Settings.Resolution.x > 512 || Settings.Resolution.y > 512 || Settings.Resolution.z > 512
			|| Settings.RestDensity <= 0.0f || Settings.DynamicViscosity < 0.0f
			|| Settings.ParticleSpacing <= 0.0f || Settings.MaxTimeStep < 1.0e-5f
			|| Settings.MaxSubsteps < 1 || Settings.MaxSubsteps > 128
			|| Settings.PressureIterations < 1 || Settings.PressureIterations > 256)
		{
			return false;
		}

		const size_t NX = (size_t)Settings.Resolution.x;
		const size_t NY = (size_t)Settings.Resolution.y;
		const size_t NZ = (size_t)Settings.Resolution.z;
		const size_t MaxCells = (size_t)4 * 1024 * 1024;
		if (NX > MaxCells / NY || NX * NY > MaxCells / NZ)
		{
			return false;
		}

		m_Settings = Settings;
		m_Settings.FlipRatio = ClampFloat(Settings.FlipRatio, 0.0f, 0.995f);
		m_Settings.DensityCorrectionStiffness = ClampFloat(Settings.DensityCorrectionStiffness, 0.0f, 1.5f);
		m_Settings.WallAdhesion = ClampFloat(Settings.WallAdhesion, 0.0f, 1.0f);
		m_Settings.FoamDecay = std::max(0.05f, Settings.FoamDecay);
		m_Settings.BoundaryRestitution = ClampFloat(Settings.BoundaryRestitution, 0.0f, 1.0f);
		m_Settings.BoundaryFriction = ClampFloat(Settings.BoundaryFriction, 0.0f, 1.0f);

		m_CellSize = Vector3(
			Extent.x / (float)Settings.Resolution.x,
			Extent.y / (float)Settings.Resolution.y,
			Extent.z / (float)Settings.Resolution.z);
		const float CellVolume = m_CellSize.x * m_CellSize.y * m_CellSize.z;
		const float SpacingVolume = Settings.ParticleSpacing * Settings.ParticleSpacing * Settings.ParticleSpacing;
		m_TargetParticlesPerCell = std::max(1.0f, CellVolume / std::max(SpacingVolume, 1.0e-8f));

		m_ContainerTransform = Transform::Identity();
		m_PreviousContainerTransform = Transform::Identity();
		m_HasPreviousContainerTransform = false;
		m_PendingAngularDelta = Vector3::Zero();
		m_PendingLinearDelta = Vector3::Zero();
		m_PreviousAngularVelocity = Vector3::Zero();
		m_PreviousLinearVelocity = Vector3::Zero();
		m_TimeRemainder = 0.0f;
		m_LastMaxDivergence = 0.0f;
		m_LastSolveMilliseconds = 0.0f;
		m_ParticleCount = 0;
		m_BackendError.clear();
		m_Particles.clear();
		m_RenderParticles.clear();
		m_RigidObstacles.clear();
		m_PendingImpulses.clear();

		// Allocate CPU MAC grid buffers
		const size_t CellCount = NX * NY * NZ;
		const size_t UCount = (NX + 1) * NY * NZ;
		const size_t VCount = NX * (NY + 1) * NZ;
		const size_t WCount = NX * NY * (NZ + 1);
		m_U.assign(UCount, 0.0f);
		m_V.assign(VCount, 0.0f);
		m_W.assign(WCount, 0.0f);
		m_OldU.assign(UCount, 0.0f);
		m_OldV.assign(VCount, 0.0f);
		m_OldW.assign(WCount, 0.0f);
		m_WeightU.assign(UCount, 0.0f);
		m_WeightV.assign(VCount, 0.0f);
		m_WeightW.assign(WCount, 0.0f);
		m_ValidU.assign(UCount, 0);
		m_ValidV.assign(VCount, 0);
		m_ValidW.assign(WCount, 0);
		m_CellType.assign(CellCount, kCellAir);
		m_CellDensity.assign(CellCount, 0.0f);
		m_Divergence.assign(CellCount, 0.0f);
		m_Pressure.assign(CellCount, 0.0f);
		m_CgResidual.assign(CellCount, 0.0f);
		m_CgPreconditioned.assign(CellCount, 0.0f);
		m_CgSearch.assign(CellCount, 0.0f);
		m_CgProduct.assign(CellCount, 0.0f);

		// Build multigrid level dimensions
		m_MultigridLevels.clear();
		Vector3i LevelRes = Settings.Resolution;
		Vector3 LevelCell = m_CellSize;
		for (int Level = 0; Level < 4; ++Level)
		{
			MultigridLevel Data;
			Data.Resolution = LevelRes;
			Data.CellSize = LevelCell;
			const size_t LevelCount = (size_t)LevelRes.x * (size_t)LevelRes.y * (size_t)LevelRes.z;
			Data.CellType.assign(LevelCount, kCellAir);
			Data.Pressure.assign(LevelCount, 0.0f);
			Data.Rhs.assign(LevelCount, 0.0f);
			Data.Residual.assign(LevelCount, 0.0f);
			m_MultigridLevels.push_back(std::move(Data));
			if (LevelRes.x < 8 || LevelRes.y < 8 || LevelRes.z < 8
				|| (LevelRes.x % 2) != 0 || (LevelRes.y % 2) != 0 || (LevelRes.z % 2) != 0)
			{
				break;
			}
			LevelRes = Vector3i(LevelRes.x / 2, LevelRes.y / 2, LevelRes.z / 2);
			LevelCell = LevelCell * 2.0f;
		}

		m_CouplingResolution = Vector3i(
			std::max(1, Settings.Resolution.x / 2),
			std::max(1, Settings.Resolution.y / 2),
			std::max(1, Settings.Resolution.z / 2));
		const size_t CouplingCount = (size_t)m_CouplingResolution.x
			* (size_t)m_CouplingResolution.y * (size_t)m_CouplingResolution.z;
		m_CouplingDensity.assign(CouplingCount, 0.0f);
		m_CouplingVelocity.assign(CouplingCount, Vector3::Zero());

		SetupGPUBackend();
		if (m_BackendResult.UsedFallback && !Settings.AllowBackendFallback)
		{
			m_Initialized = false;
			return false;
		}

		m_GPUParticlesDirty = true;
		m_CPUParticlesStale = false;
		m_Initialized = true;
		return true;
	}

	void FluidSimulation::SetupGPUBackend()
	{
		m_GPUBackend.reset();
		m_BackendResult.RequestedBackend = m_Settings.Backend;
		m_BackendResult.Backend = FluidBackend::CPU;
		m_BackendResult.UsedFallback = false;
		m_BackendError.clear();

		FluidFlipGridParams GridParams;
		GridParams.BoundsMin = m_Settings.BoundsMin;
		GridParams.BoundsMax = m_Settings.BoundsMax;
		GridParams.Resolution = m_Settings.Resolution;
		GridParams.CellSize = m_CellSize;
		GridParams.RestDensity = m_Settings.RestDensity;
		GridParams.ParticleSpacing = m_Settings.ParticleSpacing;
		GridParams.TargetParticlesPerCell = m_TargetParticlesPerCell;

		struct TryBackendCallable
		{
			FluidSimulation* Owner;
			const FluidFlipGridParams& GridParams;
			std::unique_ptr<FluidFlipGPUBackend>& Backend;
			FluidBackendResult& Result;
			std::string& ErrorOut;
			FluidBackend Requested;

			bool operator()(FluidBackend Candidate) const
			{
				std::unique_ptr<FluidFlipGPUBackend> Instance;
				if (Candidate == FluidBackend::CUDA && IsFluidFlipCUDAAvailable())
				{
					Instance = CreateFluidFlipCUDA();
				}
				else if (Candidate == FluidBackend::ComputeShader && IsFluidFlipDX11Available())
				{
					Instance = CreateFluidFlipDX11();
				}
				else if (Candidate == FluidBackend::Metal && IsFluidFlipMetalAvailable())
				{
					Instance = CreateFluidFlipMetal();
				}
				if (!Instance)
				{
					return false;
				}
				std::string Error;
				if (!Instance->Initialize(GridParams, Error))
				{
					ErrorOut = Error;
					return false;
				}
				Backend = std::move(Instance);
				Result.Backend = Candidate;
				Result.UsedFallback = (Candidate != Requested);
				return true;
			}
		};
		TryBackendCallable TryBackend{ this, GridParams, m_GPUBackend, m_BackendResult, m_BackendError, m_Settings.Backend };

		if (m_Settings.Backend == FluidBackend::CUDA
			|| m_Settings.Backend == FluidBackend::ComputeShader
			|| m_Settings.Backend == FluidBackend::Metal)
		{
			if (TryBackend(m_Settings.Backend))
			{
				return;
			}
			if (m_Settings.AllowBackendFallback)
			{
				const FluidBackend Fallbacks[3] = {
					FluidBackend::CUDA,
					FluidBackend::ComputeShader,
					FluidBackend::Metal
				};
				for (int Index = 0; Index < 3; ++Index)
				{
					if (Fallbacks[Index] != m_Settings.Backend && TryBackend(Fallbacks[Index]))
					{
						return;
					}
				}
			}
			m_BackendResult.Backend = FluidBackend::CPU;
			m_BackendResult.UsedFallback = true;
			return;
		}

		if (m_Settings.Backend == FluidBackend::SIMD)
		{
			m_BackendResult.Backend = FluidBackend::SIMD;
			m_BackendResult.UsedFallback = false;
			return;
		}

		m_BackendResult.Backend = FluidBackend::CPU;
		m_BackendResult.UsedFallback = (m_Settings.Backend != FluidBackend::CPU);
	}

	void FluidSimulation::Reset()
	{
		std::fill(m_U.begin(), m_U.end(), 0.0f);
		std::fill(m_V.begin(), m_V.end(), 0.0f);
		std::fill(m_W.begin(), m_W.end(), 0.0f);
		std::fill(m_CellDensity.begin(), m_CellDensity.end(), 0.0f);
		std::fill(m_CellType.begin(), m_CellType.end(), kCellAir);
		std::fill(m_CouplingDensity.begin(), m_CouplingDensity.end(), 0.0f);
		std::fill(m_CouplingVelocity.begin(), m_CouplingVelocity.end(), Vector3::Zero());
		m_Particles.clear();
		m_RenderParticles.clear();
		m_PendingImpulses.clear();
		m_PreviousAngularVelocity = Vector3::Zero();
		m_PreviousLinearVelocity = Vector3::Zero();
		m_ParticleCount = 0;
		m_TimeRemainder = 0.0f;
		m_LastMaxDivergence = 0.0f;
		m_GPUParticlesDirty = true;
		m_CPUParticlesStale = false;
	}

	bool FluidSimulation::SetMethod(FluidSimulationMethod Method, bool PreserveState)
	{
		if (!m_Initialized)
		{
			return false;
		}
		if (!PreserveState)
		{
			Reset();
		}
		m_Settings.Method = Method;
		return true;
	}

	int FluidSimulation::CellIndex(int X, int Y, int Z) const
	{
		return X + m_Settings.Resolution.x * (Y + m_Settings.Resolution.y * Z);
	}

	int FluidSimulation::UFaceIndex(int X, int Y, int Z) const
	{
		return X + (m_Settings.Resolution.x + 1) * (Y + m_Settings.Resolution.y * Z);
	}

	int FluidSimulation::VFaceIndex(int X, int Y, int Z) const
	{
		return X + m_Settings.Resolution.x * (Y + (m_Settings.Resolution.y + 1) * Z);
	}

	int FluidSimulation::WFaceIndex(int X, int Y, int Z) const
	{
		return X + m_Settings.Resolution.x * (Y + m_Settings.Resolution.y * Z);
	}

	void FluidSimulation::AddFluidBox(const Vector3& Min, const Vector3& Max,
		const Vector3& InitialVelocity)
	{
		if (!m_Initialized || !IsFiniteVector(Min) || !IsFiniteVector(Max)
			|| !IsFiniteVector(InitialVelocity))
		{
			return;
		}

		SyncParticlesFromGPU();

		const float Margin = 0.5f * m_Settings.ParticleSpacing;
		const Vector3 ClippedMin = Min.Max(m_Settings.BoundsMin + Vector3(Margin));
		const Vector3 ClippedMax = Max.Min(m_Settings.BoundsMax - Vector3(Margin));
		if (!(ClippedMin.x < ClippedMax.x && ClippedMin.y < ClippedMax.y && ClippedMin.z < ClippedMax.z))
		{
			return;
		}

		const float Spacing = m_Settings.ParticleSpacing;
		const float ParticleMass = m_Settings.RestDensity * Spacing * Spacing * Spacing;
		size_t CountX = 0;
		size_t CountY = 0;
		size_t CountZ = 0;
		if (!CalculateLatticeCounts(ClippedMin, ClippedMax, Spacing, m_Particles.size(),
			&CountX, &CountY, &CountZ))
		{
			return;
		}

		m_Particles.reserve(m_Particles.size() + CountX * CountY * CountZ);
		const Vector3 DomainMin = m_Settings.BoundsMin + Vector3(Margin);
		const Vector3 DomainMax = m_Settings.BoundsMax - Vector3(Margin);
		for (size_t IZ = 0; IZ < CountZ; ++IZ)
		{
			const float BaseZ = ClippedMin.z + (float)IZ * Spacing;
			for (size_t IY = 0; IY < CountY; ++IY)
			{
				const float BaseY = ClippedMin.y + (float)IY * Spacing;
				for (size_t IX = 0; IX < CountX; ++IX)
				{
					const float BaseX = ClippedMin.x + (float)IX * Spacing;
					const float JitterX = HashJitter(IX, IY, IZ, 0) * Spacing;
					const float JitterY = HashJitter(IX, IY, IZ, 1) * Spacing;
					const float JitterZ = HashJitter(IX, IY, IZ, 2) * Spacing;
					const Vector3 Pos(
						ClampFloat(BaseX + JitterX, DomainMin.x, DomainMax.x),
						ClampFloat(BaseY + JitterY, DomainMin.y, DomainMax.y),
						ClampFloat(BaseZ + JitterZ, DomainMin.z, DomainMax.z));
					m_Particles.push_back(FluidParticle(Pos, InitialVelocity, ParticleMass));
				}
			}
		}

		m_ParticleCount = m_Particles.size();
		m_GPUParticlesDirty = true;
		m_CPUParticlesStale = false;
		TransferParticlesToGridCPU();
		RebuildCouplingGridFromCPU();
		RebuildRenderParticlesFromCPU();
	}

	void FluidSimulation::AddFluidSphere(const Vector3& Center, float Radius,
		const Vector3& InitialVelocity)
	{
		if (!m_Initialized || !IsFiniteVector(Center) || !IsFiniteFloat(Radius)
			|| !IsFiniteVector(InitialVelocity) || Radius <= 0.0f)
		{
			return;
		}

		SyncParticlesFromGPU();

		const float Spacing = m_Settings.ParticleSpacing;
		const float Margin = 0.5f * Spacing;
		const float RadiusSquared = Radius * Radius;
		const float ParticleMass = m_Settings.RestDensity * Spacing * Spacing * Spacing;
		const Vector3 Start = (Center - Vector3(Radius)).Max(m_Settings.BoundsMin + Vector3(Margin));
		const Vector3 End = (Center + Vector3(Radius)).Min(m_Settings.BoundsMax - Vector3(Margin));
		size_t CountX = 0;
		size_t CountY = 0;
		size_t CountZ = 0;
		if (!CalculateLatticeCounts(Start, End, Spacing, m_Particles.size(), &CountX, &CountY, &CountZ))
		{
			return;
		}

		m_Particles.reserve(m_Particles.size() + CountX * CountY * CountZ);
		for (size_t IZ = 0; IZ < CountZ; ++IZ)
		{
			const float Z = Start.z + (float)IZ * Spacing;
			for (size_t IY = 0; IY < CountY; ++IY)
			{
				const float Y = Start.y + (float)IY * Spacing;
				for (size_t IX = 0; IX < CountX; ++IX)
				{
					const float X = Start.x + (float)IX * Spacing;
					const Vector3 Pos(X, Y, Z);
					if ((Pos - Center).SquareLength() <= RadiusSquared)
					{
						m_Particles.push_back(FluidParticle(Pos, InitialVelocity, ParticleMass));
					}
				}
			}
		}

		m_ParticleCount = m_Particles.size();
		m_GPUParticlesDirty = true;
		m_CPUParticlesStale = false;
		TransferParticlesToGridCPU();
		RebuildCouplingGridFromCPU();
		RebuildRenderParticlesFromCPU();
	}

	bool FluidSimulation::SetContainerTransform(const Transform& ContainerTransform)
	{
		if (!IsFiniteVector(ContainerTransform.pos)
			|| !std::isfinite(ContainerTransform.quat.x)
			|| !std::isfinite(ContainerTransform.quat.y)
			|| !std::isfinite(ContainerTransform.quat.z)
			|| !std::isfinite(ContainerTransform.quat.w)
			|| ContainerTransform.quat.SquareLength() <= 1.0e-12f)
		{
			return false;
		}

		const Transform Normalized(ContainerTransform.pos, ContainerTransform.quat.Unit());
		if (m_HasPreviousContainerTransform)
		{
			const Quaternion DeltaLocal = (m_ContainerTransform.quat.Conjugate() * Normalized.quat).Unit();
			m_PendingAngularDelta += ExtractRotationVector(DeltaLocal);
			const Vector3 WorldDeltaPos = Normalized.pos - m_ContainerTransform.pos;
			m_PendingLinearDelta += Normalized.WorldToLocalDirection(WorldDeltaPos);
		}
		m_PreviousContainerTransform = m_ContainerTransform;
		m_ContainerTransform = Normalized;
		m_HasPreviousContainerTransform = true;
		return true;
	}

	void FluidSimulation::SetRigidObstacles(const std::vector<FluidRigidObstacle>& Obstacles)
	{
		m_RigidObstacles = Obstacles;
	}

	bool FluidSimulation::ApplyImpulse(const Vector3& Position, float Radius, const Vector3& Impulse)
	{
		if (!m_Initialized || !IsFiniteVector(Position) || !IsFiniteFloat(Radius)
			|| !IsFiniteVector(Impulse) || !(Radius > 0.0f) || m_ParticleCount == 0)
		{
			return false;
		}
		if (Impulse.IsZero())
		{
			return true;
		}

		const Vector3 LocalPos = m_ContainerTransform.WorldToLocal(Position);
		const Vector3 LocalImpulse = m_ContainerTransform.WorldToLocalDirection(Impulse);
		const float SphereVolume = (4.0f / 3.0f) * kPi * Radius * Radius * Radius;
		const float EffectiveMass = std::max(m_Settings.RestDensity * SphereVolume * 0.35f, 1.0f);
		Vector3 VelocityDelta = LocalImpulse / EffectiveMass;
		const float Speed = VelocityDelta.Length();
		const float MaxKick = 16.0f;
		if (Speed > MaxKick)
		{
			VelocityDelta *= (MaxKick / Speed);
		}

		PendingLocalImpulse Item;
		Item.Position = LocalPos;
		Item.VelocityDelta = VelocityDelta;
		Item.Radius = Radius;
		m_PendingImpulses.push_back(Item);
		return true;
	}

	void FluidSimulation::SyncParticlesToGPU()
	{
		if (!m_GPUBackend || !m_GPUParticlesDirty)
		{
			return;
		}
		std::string Error;
		if (!m_GPUBackend->UploadParticles(m_Particles, Error))
		{
			m_BackendError = Error;
			m_GPUBackend.reset();
			m_BackendResult.Backend = FluidBackend::CPU;
			m_BackendResult.UsedFallback = true;
			m_CPUParticlesStale = false;
			return;
		}
		m_GPUParticlesDirty = false;
		m_CPUParticlesStale = false;
	}

	void FluidSimulation::SyncParticlesFromGPU() const
	{
		if (!m_GPUBackend || !m_CPUParticlesStale)
		{
			return;
		}
		std::string Error;
		if (m_GPUBackend->DownloadParticles(m_Particles, Error))
		{
			m_ParticleCount = m_Particles.size();
			m_CPUParticlesStale = false;
		}
	}

	const std::vector<FluidParticle>& FluidSimulation::GetParticles() const
	{
		SyncParticlesFromGPU();
		return m_Particles;
	}

	void FluidSimulation::BuildLocalObstacles(std::vector<LocalObstacle>* OutObstacles) const
	{
		OutObstacles->clear();
		OutObstacles->reserve(m_RigidObstacles.size());
		for (size_t Index = 0; Index < m_RigidObstacles.size(); ++Index)
		{
			const FluidRigidObstacle& Src = m_RigidObstacles[Index];
			LocalObstacle Dst;
			Dst.Type = (int)Src.Type;
			Dst.Position = m_ContainerTransform.WorldToLocal(Src.Position);
			Dst.Rotation = (m_ContainerTransform.quat.Conjugate() * Src.Rotation).Unit();
			Dst.HalfExtent = Src.HalfExtent;
			Dst.LinearVelocity = m_ContainerTransform.WorldToLocalDirection(Src.LinearVelocity);
			Dst.AngularVelocity = m_ContainerTransform.WorldToLocalDirection(Src.AngularVelocity);
			Dst.Radius = Src.Radius;
			OutObstacles->push_back(Dst);
		}
	}

	float FluidSimulation::EvaluateObstacleSDF(const LocalObstacle& Obstacle, const Vector3& Point,
		Vector3* OutNormal, Vector3* OutSurfaceVelocity) const
	{
		const Vector3 Rel = Point - Obstacle.Position;
		if (OutSurfaceVelocity != nullptr)
		{
			*OutSurfaceVelocity = Obstacle.LinearVelocity + Obstacle.AngularVelocity.Cross(Rel);
		}

		if (Obstacle.Type == (int)FluidRigidObstacle::Sphere)
		{
			const float Dist = Rel.Length();
			if (OutNormal != nullptr)
			{
				*OutNormal = Dist > 1.0e-6f ? (Rel / Dist) : Vector3::UnitY();
			}
			return Dist - Obstacle.Radius;
		}

		// Oriented box SDF in obstacle local frame
		const Vector3 LocalP = Obstacle.Rotation.Conjugate() * Rel;
		const Vector3 Q(
			std::fabs(LocalP.x) - Obstacle.HalfExtent.x,
			std::fabs(LocalP.y) - Obstacle.HalfExtent.y,
			std::fabs(LocalP.z) - Obstacle.HalfExtent.z);
		const Vector3 Outside(std::max(Q.x, 0.0f), std::max(Q.y, 0.0f), std::max(Q.z, 0.0f));
		const float OutsideDist = Outside.Length();
		const float InsideDist = std::min(std::max(Q.x, std::max(Q.y, Q.z)), 0.0f);
		const float SignedDist = OutsideDist + InsideDist;

		if (OutNormal != nullptr)
		{
			Vector3 LocalNormal = Vector3::UnitY();
			if (OutsideDist > 1.0e-6f)
			{
				LocalNormal = Vector3(
					LocalP.x >= 0.0f ? Outside.x : -Outside.x,
					LocalP.y >= 0.0f ? Outside.y : -Outside.y,
					LocalP.z >= 0.0f ? Outside.z : -Outside.z) / OutsideDist;
			}
			else
			{
				if (Q.x >= Q.y && Q.x >= Q.z)
				{
					LocalNormal = Vector3(LocalP.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
				}
				else if (Q.y >= Q.z)
				{
					LocalNormal = Vector3(0.0f, LocalP.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
				}
				else
				{
					LocalNormal = Vector3(0.0f, 0.0f, LocalP.z >= 0.0f ? 1.0f : -1.0f);
				}
			}
			*OutNormal = (Obstacle.Rotation * LocalNormal).SafeUnit();
		}
		return SignedDist;
	}

	void FluidSimulation::Step(float DeltaTime)
	{
		if (!m_Initialized || !(DeltaTime > 0.0f) || !std::isfinite(DeltaTime) || m_ParticleCount == 0)
		{
			m_PendingAngularDelta = Vector3::Zero();
			m_PendingLinearDelta = Vector3::Zero();
			m_PendingImpulses.clear();
			return;
		}

		const std::chrono::steady_clock::time_point StartClock = std::chrono::steady_clock::now();

		m_TimeRemainder += DeltaTime;
		const float MaxDuration = m_Settings.MaxTimeStep * (float)m_Settings.MaxSubsteps;
		const float SimulatedDuration = std::min(m_TimeRemainder, MaxDuration);
		const int SubstepCount = std::max(1, std::min(m_Settings.MaxSubsteps,
			(int)std::ceil(SimulatedDuration / m_Settings.MaxTimeStep)));
		const float SubDt = SimulatedDuration / (float)SubstepCount;
		m_TimeRemainder = std::max(0.0f, m_TimeRemainder - SimulatedDuration);

		Vector3 AngularVelocity = m_PendingAngularDelta / std::max(SimulatedDuration, 1.0e-4f);
		const float AngularSpeed = AngularVelocity.Length();
		const float MaxAngularSpeed = 6.5f;
		if (AngularSpeed > MaxAngularSpeed)
		{
			AngularVelocity *= (MaxAngularSpeed / AngularSpeed);
		}
		Vector3 DeltaAngularVelocity = AngularVelocity - m_PreviousAngularVelocity;
		m_PreviousAngularVelocity = AngularVelocity;
		const float DeltaAngSpeed = DeltaAngularVelocity.Length();
		const float MaxDeltaAngSpeed = 3.5f;
		if (DeltaAngSpeed > MaxDeltaAngSpeed)
		{
			DeltaAngularVelocity *= (MaxDeltaAngSpeed / DeltaAngSpeed);
		}

		const float SafeDuration = std::max(SimulatedDuration, 1.0e-4f);
		Vector3 LinearVelocity = m_PendingLinearDelta / SafeDuration;
		const float LinearSpeed = LinearVelocity.Length();
		const float MaxLinearSpeed = 25.0f;
		if (LinearSpeed > MaxLinearSpeed)
		{
			LinearVelocity *= (MaxLinearSpeed / LinearSpeed);
		}
		Vector3 DeltaLinearVelocity = LinearVelocity - m_PreviousLinearVelocity;
		m_PreviousLinearVelocity = LinearVelocity;
		const float DeltaLinSpeed = DeltaLinearVelocity.Length();
		const float MaxDeltaLinSpeed = 12.0f;
		if (DeltaLinSpeed > MaxDeltaLinSpeed)
		{
			DeltaLinearVelocity *= (MaxDeltaLinSpeed / DeltaLinSpeed);
		}
		const Vector3 LinearAcceleration = -DeltaLinearVelocity / SafeDuration;
		m_PendingAngularDelta = Vector3::Zero();
		m_PendingLinearDelta = Vector3::Zero();

		std::vector<LocalObstacle> LocalObstacles;
		BuildLocalObstacles(&LocalObstacles);

		if (m_GPUBackend)
		{
			SyncParticlesToGPU();
		}

		if (m_GPUBackend)
		{
			FluidFlipStepParams StepParams;
			StepParams.DeltaTime = SubDt;
			StepParams.Substeps = SubstepCount;
			StepParams.LocalGravity = m_ContainerTransform.WorldToLocalDirection(m_Settings.Gravity) + LinearAcceleration;
			StepParams.AngularVelocity = DeltaAngularVelocity;
			StepParams.PivotLocal = (m_Settings.BoundsMin + m_Settings.BoundsMax) * 0.5f;
			StepParams.DynamicViscosity = m_Settings.DynamicViscosity;
			StepParams.FlipRatio = m_Settings.FlipRatio;
			StepParams.DensityCorrectionStiffness = m_Settings.DensityCorrectionStiffness;
			StepParams.BoundaryRestitution = m_Settings.BoundaryRestitution;
			StepParams.BoundaryFriction = m_Settings.BoundaryFriction;
			StepParams.WallAdhesion = m_Settings.WallAdhesion;
			StepParams.FoamDecay = m_Settings.FoamDecay;
			StepParams.PressureIterations = m_Settings.PressureIterations;
			StepParams.OpenTopBoundary = m_Settings.OpenTopBoundary;

			std::vector<FluidFlipLocalObstacle> GPUObstacles;
			GPUObstacles.reserve(LocalObstacles.size());
			for (size_t Index = 0; Index < LocalObstacles.size(); ++Index)
			{
				const LocalObstacle& Src = LocalObstacles[Index];
				FluidFlipLocalObstacle Dst = {};
				Dst.Type = Src.Type;
				Dst.Radius = Src.Radius;
				Dst.Position = Src.Position;
				Dst.Rotation = Src.Rotation;
				Dst.HalfExtent = Src.HalfExtent;
				Dst.LinearVelocity = Src.LinearVelocity;
				Dst.AngularVelocity = Src.AngularVelocity;
				GPUObstacles.push_back(Dst);
			}

			std::vector<FluidFlipImpulse> GPUImpulses;
			GPUImpulses.reserve(m_PendingImpulses.size());
			for (size_t Index = 0; Index < m_PendingImpulses.size(); ++Index)
			{
				FluidFlipImpulse Dst = {};
				Dst.Position = m_PendingImpulses[Index].Position;
				Dst.Radius = m_PendingImpulses[Index].Radius;
				Dst.VelocityDelta = m_PendingImpulses[Index].VelocityDelta;
				GPUImpulses.push_back(Dst);
			}
			m_PendingImpulses.clear();

			std::string Error;
			if (m_GPUBackend->Step(StepParams, GPUObstacles, GPUImpulses,
				m_RenderParticles, m_CouplingDensity, m_CouplingVelocity,
				m_CouplingResolution, m_LastMaxDivergence, Error))
			{
				m_ParticleCount = m_RenderParticles.size();
				m_CPUParticlesStale = true;
				m_BackendError.clear();
				const std::chrono::steady_clock::time_point EndClock = std::chrono::steady_clock::now();
				m_LastSolveMilliseconds = std::chrono::duration<float, std::milli>(EndClock - StartClock).count();
				return;
			}

			m_BackendError = Error;
			if (!m_Settings.AllowBackendFallback)
			{
				m_Initialized = false;
				return;
			}
			SyncParticlesFromGPU();
			m_CPUParticlesStale = false;
			m_GPUBackend.reset();
			m_BackendResult.Backend = FluidBackend::CPU;
			m_BackendResult.UsedFallback = true;
		}

		// CPU / SIMD path
		const Vector3 SubDeltaAngular = DeltaAngularVelocity / (float)SubstepCount;
		for (int Substep = 0; Substep < SubstepCount; ++Substep)
		{
			StepFlipCPU(SubDt, AngularVelocity, SubDeltaAngular, LinearAcceleration, LocalObstacles);
			m_PendingImpulses.clear();
		}
		m_CPUParticlesStale = false;
		RebuildCouplingGridFromCPU();
		RebuildRenderParticlesFromCPU();

		const std::chrono::steady_clock::time_point EndClock = std::chrono::steady_clock::now();
		m_LastSolveMilliseconds = std::chrono::duration<float, std::milli>(EndClock - StartClock).count();
	}

	void FluidSimulation::StepFlipCPU(float DeltaTime, const Vector3& AngularVelocity,
		const Vector3& DeltaAngularVelocity, const Vector3& LinearAcceleration,
		const std::vector<LocalObstacle>& Obstacles)
	{
		const Vector3 Pivot = (m_Settings.BoundsMin + m_Settings.BoundsMax) * 0.5f;
		const bool HasAngularSpeed = AngularVelocity.SquareLength() > 1.0e-8f;
		const bool HasAngularDelta = DeltaAngularVelocity.SquareLength() > 1.0e-8f;
		const bool HasInertia = HasAngularSpeed || HasAngularDelta;
		const bool HasImpulses = !m_PendingImpulses.empty();
		if (HasInertia || HasImpulses)
		{
			FluidParallelFor((int)m_Particles.size(), [&](int Index)
			{
				FluidParticle& P = m_Particles[(size_t)Index];
				if (HasInertia)
				{
					const Vector3 Rel = P.Position - Pivot;
					Vector3 InertialKick = Vector3::Zero();
					if (HasAngularDelta)
					{
						InertialKick -= DeltaAngularVelocity.Cross(Rel) * 0.65f;
					}
					if (HasAngularSpeed)
					{
						const Vector3 Centrifugal = -AngularVelocity.Cross(AngularVelocity.Cross(Rel));
						const Vector3 Coriolis = -2.0f * AngularVelocity.Cross(P.Velocity);
						InertialKick += (Centrifugal + Coriolis) * DeltaTime;
					}
					P.Velocity += InertialKick;
				}
				if (HasImpulses)
				{
					for (size_t ImpIdx = 0; ImpIdx < m_PendingImpulses.size(); ++ImpIdx)
					{
						const PendingLocalImpulse& Imp = m_PendingImpulses[ImpIdx];
						const Vector3 Diff = P.Position - Imp.Position;
						const float DistSq = Diff.SquareLength();
						const float RadSq = Imp.Radius * Imp.Radius;
						if (DistSq < RadSq)
						{
							const float W = 1.0f - std::sqrt(DistSq) / Imp.Radius;
							const float SmoothW = W * W * (3.0f - 2.0f * W);
							P.Velocity += Imp.VelocityDelta * SmoothW;
							const float ImpSpeedSq = Imp.VelocityDelta.SquareLength();
							if (SmoothW > 0.25f && ImpSpeedSq > 6.25f)
							{
								const float FoamKick = std::min(0.75f, (std::sqrt(ImpSpeedSq) - 2.5f) * 0.20f);
								P.Foam = std::min(1.0f, P.Foam + SmoothW * FoamKick);
							}
						}
					}
				}
			});
		}

		const Vector3 LocalGravity = m_ContainerTransform.WorldToLocalDirection(m_Settings.Gravity) + LinearAcceleration;
		TransferParticlesToGridCPU();
		ApplyForcesAndBoundariesCPU(DeltaTime, LocalGravity, Obstacles);
		SolvePressureMGPCGCPU(DeltaTime);
		ProjectVelocitiesCPU();
		ExtrapolateVelocitiesCPU(4);
		TransferGridToParticlesAndAdvectCPU(DeltaTime, LocalGravity, Obstacles);
	}

	void FluidSimulation::TransferParticlesToGridCPU()
	{
		std::fill(m_U.begin(), m_U.end(), 0.0f);
		std::fill(m_V.begin(), m_V.end(), 0.0f);
		std::fill(m_W.begin(), m_W.end(), 0.0f);
		std::fill(m_WeightU.begin(), m_WeightU.end(), 0.0f);
		std::fill(m_WeightV.begin(), m_WeightV.end(), 0.0f);
		std::fill(m_WeightW.begin(), m_WeightW.end(), 0.0f);
		std::fill(m_CellDensity.begin(), m_CellDensity.end(), 0.0f);
		std::fill(m_CellType.begin(), m_CellType.end(), kCellAir);

		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const float InvDX = 1.0f / m_CellSize.x;
		const float InvDY = 1.0f / m_CellSize.y;
		const float InvDZ = 1.0f / m_CellSize.z;

		for (size_t Index = 0; Index < m_Particles.size(); ++Index)
		{
			const FluidParticle& P = m_Particles[Index];
			const float GX = (P.Position.x - m_Settings.BoundsMin.x) * InvDX;
			const float GY = (P.Position.y - m_Settings.BoundsMin.y) * InvDY;
			const float GZ = (P.Position.z - m_Settings.BoundsMin.z) * InvDZ;

			const int CX = ClampInt((int)std::floor(GX), 0, NX - 1);
			const int CY = ClampInt((int)std::floor(GY), 0, NY - 1);
			const int CZ = ClampInt((int)std::floor(GZ), 0, NZ - 1);
			m_CellType[(size_t)CellIndex(CX, CY, CZ)] = kCellFluid;

			// Cell density trilinear scatter
			{
				const float FX = ClampFloat(GX - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
				const float FY = ClampFloat(GY - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
				const float FZ = ClampFloat(GZ - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
				const int X0 = (int)std::floor(FX);
				const int Y0 = (int)std::floor(FY);
				const int Z0 = (int)std::floor(FZ);
				const int X1 = std::min(X0 + 1, NX - 1);
				const int Y1 = std::min(Y0 + 1, NY - 1);
				const int Z1 = std::min(Z0 + 1, NZ - 1);
				const float TX = FX - (float)X0;
				const float TY = FY - (float)Y0;
				const float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					const int ZZ = DZ == 0 ? Z0 : Z1;
					const float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						const int YY = DY == 0 ? Y0 : Y1;
						const float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						m_CellDensity[(size_t)CellIndex(X0, YY, ZZ)] += WYZ * (1.0f - TX);
						m_CellDensity[(size_t)CellIndex(X1, YY, ZZ)] += WYZ * TX;
					}
				}
			}

			// U face trilinear scatter
			{
				const float FX = ClampFloat(GX, 0.0f, (float)NX - 1.0e-4f);
				const float FY = ClampFloat(GY - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
				const float FZ = ClampFloat(GZ - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
				const int X0 = (int)std::floor(FX);
				const int Y0 = (int)std::floor(FY);
				const int Z0 = (int)std::floor(FZ);
				const int X1 = std::min(X0 + 1, NX);
				const int Y1 = std::min(Y0 + 1, NY - 1);
				const int Z1 = std::min(Z0 + 1, NZ - 1);
				const float TX = FX - (float)X0;
				const float TY = FY - (float)Y0;
				const float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					const int ZZ = DZ == 0 ? Z0 : Z1;
					const float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						const int YY = DY == 0 ? Y0 : Y1;
						const float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						const float W0 = WYZ * (1.0f - TX);
						const float W1 = WYZ * TX;
						const int Idx0 = UFaceIndex(X0, YY, ZZ);
						const int Idx1 = UFaceIndex(X1, YY, ZZ);
						m_U[(size_t)Idx0] += P.Velocity.x * W0;
						m_WeightU[(size_t)Idx0] += W0;
						m_U[(size_t)Idx1] += P.Velocity.x * W1;
						m_WeightU[(size_t)Idx1] += W1;
					}
				}
			}

			// V face trilinear scatter
			{
				const float FX = ClampFloat(GX - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
				const float FY = ClampFloat(GY, 0.0f, (float)NY - 1.0e-4f);
				const float FZ = ClampFloat(GZ - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
				const int X0 = (int)std::floor(FX);
				const int Y0 = (int)std::floor(FY);
				const int Z0 = (int)std::floor(FZ);
				const int X1 = std::min(X0 + 1, NX - 1);
				const int Y1 = std::min(Y0 + 1, NY);
				const int Z1 = std::min(Z0 + 1, NZ - 1);
				const float TX = FX - (float)X0;
				const float TY = FY - (float)Y0;
				const float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					const int ZZ = DZ == 0 ? Z0 : Z1;
					const float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						const int YY = DY == 0 ? Y0 : Y1;
						const float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						const float W0 = WYZ * (1.0f - TX);
						const float W1 = WYZ * TX;
						const int Idx0 = VFaceIndex(X0, YY, ZZ);
						const int Idx1 = VFaceIndex(X1, YY, ZZ);
						m_V[(size_t)Idx0] += P.Velocity.y * W0;
						m_WeightV[(size_t)Idx0] += W0;
						m_V[(size_t)Idx1] += P.Velocity.y * W1;
						m_WeightV[(size_t)Idx1] += W1;
					}
				}
			}

			// W face trilinear scatter
			{
				const float FX = ClampFloat(GX - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
				const float FY = ClampFloat(GY - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
				const float FZ = ClampFloat(GZ, 0.0f, (float)NZ - 1.0e-4f);
				const int X0 = (int)std::floor(FX);
				const int Y0 = (int)std::floor(FY);
				const int Z0 = (int)std::floor(FZ);
				const int X1 = std::min(X0 + 1, NX - 1);
				const int Y1 = std::min(Y0 + 1, NY - 1);
				const int Z1 = std::min(Z0 + 1, NZ);
				const float TX = FX - (float)X0;
				const float TY = FY - (float)Y0;
				const float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					const int ZZ = DZ == 0 ? Z0 : Z1;
					const float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						const int YY = DY == 0 ? Y0 : Y1;
						const float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						const float W0 = WYZ * (1.0f - TX);
						const float W1 = WYZ * TX;
						const int Idx0 = WFaceIndex(X0, YY, ZZ);
						const int Idx1 = WFaceIndex(X1, YY, ZZ);
						m_W[(size_t)Idx0] += P.Velocity.z * W0;
						m_WeightW[(size_t)Idx0] += W0;
						m_W[(size_t)Idx1] += P.Velocity.z * W1;
						m_WeightW[(size_t)Idx1] += W1;
					}
				}
			}
		}

		// Normalize face velocities and save pre-force OldU/V/W for FLIP delta
		FluidParallelFor((int)m_U.size(), [&](int Index)
		{
			if (m_WeightU[(size_t)Index] > 1.0e-6f)
			{
				const float Vel = m_U[(size_t)Index] / m_WeightU[(size_t)Index];
				m_U[(size_t)Index] = Vel;
				m_OldU[(size_t)Index] = Vel;
				m_ValidU[(size_t)Index] = 1;
			}
			else
			{
				m_U[(size_t)Index] = 0.0f;
				m_OldU[(size_t)Index] = 0.0f;
				m_ValidU[(size_t)Index] = 0;
			}
		});
		FluidParallelFor((int)m_V.size(), [&](int Index)
		{
			if (m_WeightV[(size_t)Index] > 1.0e-6f)
			{
				const float Vel = m_V[(size_t)Index] / m_WeightV[(size_t)Index];
				m_V[(size_t)Index] = Vel;
				m_OldV[(size_t)Index] = Vel;
				m_ValidV[(size_t)Index] = 1;
			}
			else
			{
				m_V[(size_t)Index] = 0.0f;
				m_OldV[(size_t)Index] = 0.0f;
				m_ValidV[(size_t)Index] = 0;
			}
		});
		FluidParallelFor((int)m_W.size(), [&](int Index)
		{
			if (m_WeightW[(size_t)Index] > 1.0e-6f)
			{
				const float Vel = m_W[(size_t)Index] / m_WeightW[(size_t)Index];
				m_W[(size_t)Index] = Vel;
				m_OldW[(size_t)Index] = Vel;
				m_ValidW[(size_t)Index] = 1;
			}
			else
			{
				m_W[(size_t)Index] = 0.0f;
				m_OldW[(size_t)Index] = 0.0f;
				m_ValidW[(size_t)Index] = 0;
			}
		});
	}

	void FluidSimulation::ApplyForcesAndBoundariesCPU(float DeltaTime, const Vector3& LocalGravity,
		const std::vector<LocalObstacle>& Obstacles)
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;

		// Mark cells inside rigid obstacles as solid
		if (!Obstacles.empty())
		{
			FluidParallelFor(NX * NY * NZ, [&](int Index)
			{
				const int X = Index % NX;
				const int Y = (Index / NX) % NY;
				const int Z = Index / (NX * NY);
				const Vector3 Pos = m_Settings.BoundsMin + Vector3(
					((float)X + 0.5f) * m_CellSize.x,
					((float)Y + 0.5f) * m_CellSize.y,
					((float)Z + 0.5f) * m_CellSize.z);
				for (size_t ObsIdx = 0; ObsIdx < Obstacles.size(); ++ObsIdx)
				{
					const float Sdf = EvaluateObstacleSDF(Obstacles[ObsIdx], Pos, nullptr, nullptr);
					if (Sdf < 0.0f)
					{
						m_CellType[(size_t)Index] = kCellSolid;
						break;
					}
				}
			});
		}

		// Apply gravity and solid boundary velocities on U faces
		FluidParallelFor((int)m_U.size(), [&](int Index)
		{
			const int X = Index % (NX + 1);
			const int Y = (Index / (NX + 1)) % NY;
			const int Z = Index / ((NX + 1) * NY);
			if (X == 0 || X == NX)
			{
				m_U[(size_t)Index] = 0.0f;
				m_ValidU[(size_t)Index] = 1;
				return;
			}
			const uint8_t LeftType = m_CellType[(size_t)CellIndex(X - 1, Y, Z)];
			const uint8_t RightType = m_CellType[(size_t)CellIndex(X, Y, Z)];
			if (LeftType == kCellSolid || RightType == kCellSolid)
			{
				if (LeftType != kCellFluid && RightType != kCellFluid)
				{
					m_U[(size_t)Index] = 0.0f;
					m_ValidU[(size_t)Index] = 0;
					return;
				}
				const Vector3 FacePos = m_Settings.BoundsMin + Vector3(
					(float)X * m_CellSize.x,
					((float)Y + 0.5f) * m_CellSize.y,
					((float)Z + 0.5f) * m_CellSize.z);
				float BestSdf = 1.0e9f;
				float SolidU = 0.0f;
				for (size_t ObsIdx = 0; ObsIdx < Obstacles.size(); ++ObsIdx)
				{
					Vector3 SurfaceVel = Vector3::Zero();
					const float Sdf = EvaluateObstacleSDF(Obstacles[ObsIdx], FacePos, nullptr, &SurfaceVel);
					if (Sdf < BestSdf)
					{
						BestSdf = Sdf;
						SolidU = SurfaceVel.x;
					}
				}
				const float FreeU = m_ValidU[(size_t)Index] != 0
					? (m_U[(size_t)Index] + LocalGravity.x * DeltaTime) : SolidU;
				m_U[(size_t)Index] = LeftType == kCellSolid
					? std::max(FreeU, SolidU) : std::min(FreeU, SolidU);
				m_ValidU[(size_t)Index] = 1;
				return;
			}
			if (m_ValidU[(size_t)Index] != 0)
			{
				m_U[(size_t)Index] += LocalGravity.x * DeltaTime;
			}
		});

		// Apply gravity and solid boundary velocities on V faces
		FluidParallelFor((int)m_V.size(), [&](int Index)
		{
			const int X = Index % NX;
			const int Y = (Index / NX) % (NY + 1);
			const int Z = Index / (NX * (NY + 1));
			if (Y == 0 || (!m_Settings.OpenTopBoundary && Y == NY))
			{
				m_V[(size_t)Index] = 0.0f;
				m_ValidV[(size_t)Index] = 1;
				return;
			}
			if (Y == NY)
			{
				if (m_ValidV[(size_t)Index] != 0)
				{
					m_V[(size_t)Index] += LocalGravity.y * DeltaTime;
				}
				return;
			}
			const uint8_t BottomType = m_CellType[(size_t)CellIndex(X, Y - 1, Z)];
			const uint8_t TopType = m_CellType[(size_t)CellIndex(X, Y, Z)];
			if (BottomType == kCellSolid || TopType == kCellSolid)
			{
				if (BottomType != kCellFluid && TopType != kCellFluid)
				{
					m_V[(size_t)Index] = 0.0f;
					m_ValidV[(size_t)Index] = 0;
					return;
				}
				const Vector3 FacePos = m_Settings.BoundsMin + Vector3(
					((float)X + 0.5f) * m_CellSize.x,
					(float)Y * m_CellSize.y,
					((float)Z + 0.5f) * m_CellSize.z);
				float BestSdf = 1.0e9f;
				float SolidV = 0.0f;
				for (size_t ObsIdx = 0; ObsIdx < Obstacles.size(); ++ObsIdx)
				{
					Vector3 SurfaceVel = Vector3::Zero();
					const float Sdf = EvaluateObstacleSDF(Obstacles[ObsIdx], FacePos, nullptr, &SurfaceVel);
					if (Sdf < BestSdf)
					{
						BestSdf = Sdf;
						SolidV = SurfaceVel.y;
					}
				}
				const float FreeV = m_ValidV[(size_t)Index] != 0
					? (m_V[(size_t)Index] + LocalGravity.y * DeltaTime) : SolidV;
				m_V[(size_t)Index] = BottomType == kCellSolid
					? std::max(FreeV, SolidV) : std::min(FreeV, SolidV);
				m_ValidV[(size_t)Index] = 1;
				return;
			}
			if (m_ValidV[(size_t)Index] != 0)
			{
				m_V[(size_t)Index] += LocalGravity.y * DeltaTime;
			}
		});

		// Apply gravity and solid boundary velocities on W faces
		FluidParallelFor((int)m_W.size(), [&](int Index)
		{
			const int X = Index % NX;
			const int Y = (Index / NX) % NY;
			const int Z = Index / (NX * NY);
			if (Z == 0 || Z == NZ)
			{
				m_W[(size_t)Index] = 0.0f;
				m_ValidW[(size_t)Index] = 1;
				return;
			}
			const uint8_t BackType = m_CellType[(size_t)CellIndex(X, Y, Z - 1)];
			const uint8_t FrontType = m_CellType[(size_t)CellIndex(X, Y, Z)];
			if (BackType == kCellSolid || FrontType == kCellSolid)
			{
				if (BackType != kCellFluid && FrontType != kCellFluid)
				{
					m_W[(size_t)Index] = 0.0f;
					m_ValidW[(size_t)Index] = 0;
					return;
				}
				const Vector3 FacePos = m_Settings.BoundsMin + Vector3(
					((float)X + 0.5f) * m_CellSize.x,
					((float)Y + 0.5f) * m_CellSize.y,
					(float)Z * m_CellSize.z);
				float BestSdf = 1.0e9f;
				float SolidW = 0.0f;
				for (size_t ObsIdx = 0; ObsIdx < Obstacles.size(); ++ObsIdx)
				{
					Vector3 SurfaceVel = Vector3::Zero();
					const float Sdf = EvaluateObstacleSDF(Obstacles[ObsIdx], FacePos, nullptr, &SurfaceVel);
					if (Sdf < BestSdf)
					{
						BestSdf = Sdf;
						SolidW = SurfaceVel.z;
					}
				}
				const float FreeW = m_ValidW[(size_t)Index] != 0
					? (m_W[(size_t)Index] + LocalGravity.z * DeltaTime) : SolidW;
				m_W[(size_t)Index] = BackType == kCellSolid
					? std::max(FreeW, SolidW) : std::min(FreeW, SolidW);
				m_ValidW[(size_t)Index] = 1;
				return;
			}
			if (m_ValidW[(size_t)Index] != 0)
			{
				m_W[(size_t)Index] += LocalGravity.z * DeltaTime;
			}
		});
	}

	void FluidSimulation::BuildMultigridHierarchyCPU()
	{
		if (m_MultigridLevels.empty())
		{
			return;
		}
		m_MultigridLevels[0].CellType = m_CellType;
		for (size_t Level = 1; Level < m_MultigridLevels.size(); ++Level)
		{
			const MultigridLevel& Fine = m_MultigridLevels[Level - 1];
			MultigridLevel& Coarse = m_MultigridLevels[Level];
			const int CX = Coarse.Resolution.x;
			const int CY = Coarse.Resolution.y;
			const int CZ = Coarse.Resolution.z;
			const int FX = Fine.Resolution.x;
			const int FY = Fine.Resolution.y;
			FluidParallelFor(CX * CY * CZ, [&](int Index)
			{
				const int X = Index % CX;
				const int Y = (Index / CX) % CY;
				const int Z = Index / (CX * CY);
				bool HasAir = false;
				bool HasFluid = false;
				for (int DZ = 0; DZ < 2; ++DZ)
				{
					for (int DY = 0; DY < 2; ++DY)
					{
						for (int DX = 0; DX < 2; ++DX)
						{
							const int FineIdx = (X * 2 + DX) + FX * ((Y * 2 + DY) + FY * (Z * 2 + DZ));
							const uint8_t T = Fine.CellType[(size_t)FineIdx];
							if (T == kCellAir)
							{
								HasAir = true;
							}
							else if (T == kCellFluid)
							{
								HasFluid = true;
							}
						}
					}
				}
				Coarse.CellType[(size_t)Index] = HasAir ? kCellAir : (HasFluid ? kCellFluid : kCellSolid);
			});
		}
	}

	void FluidSimulation::ApplyFineLaplacianCPU(const std::vector<float>& Input,
		std::vector<float>& Output) const
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const float WX = 1.0f / (m_CellSize.x * m_CellSize.x);
		const float WY = 1.0f / (m_CellSize.y * m_CellSize.y);
		const float WZ = 1.0f / (m_CellSize.z * m_CellSize.z);
		const int Slice = NX * NY;
		const bool OpenTop = m_Settings.OpenTopBoundary;

		FluidParallelFor(NX * NY * NZ, [&](int Index)
		{
			if (m_CellType[(size_t)Index] != kCellFluid)
			{
				Output[(size_t)Index] = 0.0f;
				return;
			}
			const int X = Index % NX;
			const int Y = (Index / NX) % NY;
			const int Z = Index / Slice;
			const float Center = Input[(size_t)Index];
			float Diag = 0.0f;
			float Sum = 0.0f;

			if (X > 0)
			{
				const uint8_t T = m_CellType[(size_t)(Index - 1)];
				if (T != kCellSolid)
				{
					Diag += WX;
					if (T == kCellFluid)
					{
						Sum += WX * Input[(size_t)(Index - 1)];
					}
				}
			}
			if (X + 1 < NX)
			{
				const uint8_t T = m_CellType[(size_t)(Index + 1)];
				if (T != kCellSolid)
				{
					Diag += WX;
					if (T == kCellFluid)
					{
						Sum += WX * Input[(size_t)(Index + 1)];
					}
				}
			}
			if (Y > 0)
			{
				const uint8_t T = m_CellType[(size_t)(Index - NX)];
				if (T != kCellSolid)
				{
					Diag += WY;
					if (T == kCellFluid)
					{
						Sum += WY * Input[(size_t)(Index - NX)];
					}
				}
			}
			if (Y + 1 < NY)
			{
				const uint8_t T = m_CellType[(size_t)(Index + NX)];
				if (T != kCellSolid)
				{
					Diag += WY;
					if (T == kCellFluid)
					{
						Sum += WY * Input[(size_t)(Index + NX)];
					}
				}
			}
			else if (OpenTop)
			{
				Diag += WY;
			}
			if (Z > 0)
			{
				const uint8_t T = m_CellType[(size_t)(Index - Slice)];
				if (T != kCellSolid)
				{
					Diag += WZ;
					if (T == kCellFluid)
					{
						Sum += WZ * Input[(size_t)(Index - Slice)];
					}
				}
			}
			if (Z + 1 < NZ)
			{
				const uint8_t T = m_CellType[(size_t)(Index + Slice)];
				if (T != kCellSolid)
				{
					Diag += WZ;
					if (T == kCellFluid)
					{
						Sum += WZ * Input[(size_t)(Index + Slice)];
					}
				}
			}
			Output[(size_t)Index] = Diag * Center - Sum;
		});
	}

	void FluidSimulation::SmoothRedBlackCPU(int LevelIndex, int Iterations, bool ReverseOrder)
	{
		MultigridLevel& Level = m_MultigridLevels[(size_t)LevelIndex];
		const int NX = Level.Resolution.x;
		const int NY = Level.Resolution.y;
		const int NZ = Level.Resolution.z;
		const int Slice = NX * NY;
		const float WX = 1.0f / (Level.CellSize.x * Level.CellSize.x);
		const float WY = 1.0f / (Level.CellSize.y * Level.CellSize.y);
		const float WZ = 1.0f / (Level.CellSize.z * Level.CellSize.z);
		const bool OpenTop = m_Settings.OpenTopBoundary;

		for (int Iter = 0; Iter < Iterations; ++Iter)
		{
			for (int Pass = 0; Pass < 2; ++Pass)
			{
				const int Parity = ReverseOrder ? (1 - Pass) : Pass;
				FluidParallelFor(NX * NY * NZ, [&](int Index)
				{
					if (Level.CellType[(size_t)Index] != kCellFluid)
					{
						return;
					}
					const int X = Index % NX;
					const int Y = (Index / NX) % NY;
					const int Z = Index / Slice;
					if (((X + Y + Z) & 1) != Parity)
					{
						return;
					}
					float Diag = 0.0f;
					float Sum = 0.0f;
					if (X > 0)
					{
						const uint8_t T = Level.CellType[(size_t)(Index - 1)];
						if (T != kCellSolid)
						{
							Diag += WX;
							if (T == kCellFluid)
							{
								Sum += WX * Level.Pressure[(size_t)(Index - 1)];
							}
						}
					}
					if (X + 1 < NX)
					{
						const uint8_t T = Level.CellType[(size_t)(Index + 1)];
						if (T != kCellSolid)
						{
							Diag += WX;
							if (T == kCellFluid)
							{
								Sum += WX * Level.Pressure[(size_t)(Index + 1)];
							}
						}
					}
					if (Y > 0)
					{
						const uint8_t T = Level.CellType[(size_t)(Index - NX)];
						if (T != kCellSolid)
						{
							Diag += WY;
							if (T == kCellFluid)
							{
								Sum += WY * Level.Pressure[(size_t)(Index - NX)];
							}
						}
					}
					if (Y + 1 < NY)
					{
						const uint8_t T = Level.CellType[(size_t)(Index + NX)];
						if (T != kCellSolid)
						{
							Diag += WY;
							if (T == kCellFluid)
							{
								Sum += WY * Level.Pressure[(size_t)(Index + NX)];
							}
						}
					}
					else if (OpenTop)
					{
						Diag += WY;
					}
					if (Z > 0)
					{
						const uint8_t T = Level.CellType[(size_t)(Index - Slice)];
						if (T != kCellSolid)
						{
							Diag += WZ;
							if (T == kCellFluid)
							{
								Sum += WZ * Level.Pressure[(size_t)(Index - Slice)];
							}
						}
					}
					if (Z + 1 < NZ)
					{
						const uint8_t T = Level.CellType[(size_t)(Index + Slice)];
						if (T != kCellSolid)
						{
							Diag += WZ;
							if (T == kCellFluid)
							{
								Sum += WZ * Level.Pressure[(size_t)(Index + Slice)];
							}
						}
					}
					if (Diag > 1.0e-12f)
					{
						Level.Pressure[(size_t)Index] = (Level.Rhs[(size_t)Index] + Sum) / Diag;
					}
				});
			}
		}
	}

	void FluidSimulation::ApplyVCyclePreconditionerCPU(const std::vector<float>& FineRhs,
		std::vector<float>& OutSolution)
	{
		const int NumLevels = (int)m_MultigridLevels.size();
		m_MultigridLevels[0].Rhs = FineRhs;
		std::fill(m_MultigridLevels[0].Pressure.begin(), m_MultigridLevels[0].Pressure.end(), 0.0f);

		// Downward sweep
		for (int L = 0; L + 1 < NumLevels; ++L)
		{
			SmoothRedBlackCPU(L, 2, false);

			MultigridLevel& Fine = m_MultigridLevels[(size_t)L];
			MultigridLevel& Coarse = m_MultigridLevels[(size_t)(L + 1)];
			const int FX = Fine.Resolution.x;
			const int FY = Fine.Resolution.y;
			const int FZ = Fine.Resolution.z;
			const int FSlice = FX * FY;
			const float WX = 1.0f / (Fine.CellSize.x * Fine.CellSize.x);
			const float WY = 1.0f / (Fine.CellSize.y * Fine.CellSize.y);
			const float WZ = 1.0f / (Fine.CellSize.z * Fine.CellSize.z);
			const bool OpenTop = m_Settings.OpenTopBoundary;

			FluidParallelFor(FX * FY * FZ, [&](int Index)
			{
				if (Fine.CellType[(size_t)Index] != kCellFluid)
				{
					Fine.Residual[(size_t)Index] = 0.0f;
					return;
				}
				const int X = Index % FX;
				const int Y = (Index / FX) % FY;
				const int Z = Index / FSlice;
				float Diag = 0.0f;
				float Sum = 0.0f;
				if (X > 0 && Fine.CellType[(size_t)(Index - 1)] != kCellSolid)
				{
					Diag += WX;
					if (Fine.CellType[(size_t)(Index - 1)] == kCellFluid)
					{
						Sum += WX * Fine.Pressure[(size_t)(Index - 1)];
					}
				}
				if (X + 1 < FX && Fine.CellType[(size_t)(Index + 1)] != kCellSolid)
				{
					Diag += WX;
					if (Fine.CellType[(size_t)(Index + 1)] == kCellFluid)
					{
						Sum += WX * Fine.Pressure[(size_t)(Index + 1)];
					}
				}
				if (Y > 0 && Fine.CellType[(size_t)(Index - FX)] != kCellSolid)
				{
					Diag += WY;
					if (Fine.CellType[(size_t)(Index - FX)] == kCellFluid)
					{
						Sum += WY * Fine.Pressure[(size_t)(Index - FX)];
					}
				}
				if (Y + 1 < FY)
				{
					if (Fine.CellType[(size_t)(Index + FX)] != kCellSolid)
					{
						Diag += WY;
						if (Fine.CellType[(size_t)(Index + FX)] == kCellFluid)
						{
							Sum += WY * Fine.Pressure[(size_t)(Index + FX)];
						}
					}
				}
				else if (OpenTop)
				{
					Diag += WY;
				}
				if (Z > 0 && Fine.CellType[(size_t)(Index - FSlice)] != kCellSolid)
				{
					Diag += WZ;
					if (Fine.CellType[(size_t)(Index - FSlice)] == kCellFluid)
					{
						Sum += WZ * Fine.Pressure[(size_t)(Index - FSlice)];
					}
				}
				if (Z + 1 < FZ && Fine.CellType[(size_t)(Index + FSlice)] != kCellSolid)
				{
					Diag += WZ;
					if (Fine.CellType[(size_t)(Index + FSlice)] == kCellFluid)
					{
						Sum += WZ * Fine.Pressure[(size_t)(Index + FSlice)];
					}
				}
				Fine.Residual[(size_t)Index] = Fine.Rhs[(size_t)Index] - (Diag * Fine.Pressure[(size_t)Index] - Sum);
			});

			const int CX = Coarse.Resolution.x;
			const int CY = Coarse.Resolution.y;
			const int CZ = Coarse.Resolution.z;
			FluidParallelFor(CX * CY * CZ, [&](int Index)
			{
				Coarse.Pressure[(size_t)Index] = 0.0f;
				if (Coarse.CellType[(size_t)Index] != kCellFluid)
				{
					Coarse.Rhs[(size_t)Index] = 0.0f;
					return;
				}
				const int X = Index % CX;
				const int Y = (Index / CX) % CY;
				const int Z = Index / (CX * CY);
				float SumRes = 0.0f;
				for (int DZ = 0; DZ < 2; ++DZ)
				{
					for (int DY = 0; DY < 2; ++DY)
					{
						for (int DX = 0; DX < 2; ++DX)
						{
							const int FineIdx = (X * 2 + DX) + FX * ((Y * 2 + DY) + FY * (Z * 2 + DZ));
							if (Fine.CellType[(size_t)FineIdx] == kCellFluid)
							{
								SumRes += Fine.Residual[(size_t)FineIdx];
							}
						}
					}
				}
				Coarse.Rhs[(size_t)Index] = SumRes * 0.125f;
			});
		}

		// Coarse solve
		SmoothRedBlackCPU(NumLevels - 1, 16, false);

		// Upward sweep
		for (int L = NumLevels - 2; L >= 0; --L)
		{
			MultigridLevel& Fine = m_MultigridLevels[(size_t)L];
			const MultigridLevel& Coarse = m_MultigridLevels[(size_t)(L + 1)];
			const int FX = Fine.Resolution.x;
			const int FY = Fine.Resolution.y;
			const int FZ = Fine.Resolution.z;
			const int CX = Coarse.Resolution.x;
			const int CY = Coarse.Resolution.y;
			FluidParallelFor(FX * FY * FZ, [&](int Index)
			{
				if (Fine.CellType[(size_t)Index] != kCellFluid)
				{
					return;
				}
				const int X = Index % FX;
				const int Y = (Index / FX) % FY;
				const int Z = Index / (FX * FY);
				const int CoarseIdx = (X / 2) + CX * ((Y / 2) + CY * (Z / 2));
				if (Coarse.CellType[(size_t)CoarseIdx] == kCellFluid)
				{
					Fine.Pressure[(size_t)Index] += Coarse.Pressure[(size_t)CoarseIdx];
				}
			});
			SmoothRedBlackCPU(L, 2, true);
		}

		OutSolution = m_MultigridLevels[0].Pressure;
	}

	void FluidSimulation::SolvePressureMGPCGCPU(float DeltaTime)
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const int Count = NX * NY * NZ;
		const float InvDX = 1.0f / m_CellSize.x;
		const float InvDY = 1.0f / m_CellSize.y;
		const float InvDZ = 1.0f / m_CellSize.z;
		const float InvTarget = 1.0f / std::max(m_TargetParticlesPerCell, 1.0f);
		const float InvDt = 1.0f / std::max(DeltaTime, 1.0e-5f);
		const float Stiffness = m_Settings.DensityCorrectionStiffness;

		FluidParallelFor(Count, [&](int Index)
		{
			m_Pressure[(size_t)Index] = 0.0f;
			if (m_CellType[(size_t)Index] != kCellFluid)
			{
				m_Divergence[(size_t)Index] = 0.0f;
				m_CgResidual[(size_t)Index] = 0.0f;
				return;
			}
			const int X = Index % NX;
			const int Y = (Index / NX) % NY;
			const int Z = Index / (NX * NY);
			float Div = (m_U[(size_t)UFaceIndex(X + 1, Y, Z)] - m_U[(size_t)UFaceIndex(X, Y, Z)]) * InvDX
				+ (m_V[(size_t)VFaceIndex(X, Y + 1, Z)] - m_V[(size_t)VFaceIndex(X, Y, Z)]) * InvDY
				+ (m_W[(size_t)WFaceIndex(X, Y, Z + 1)] - m_W[(size_t)WFaceIndex(X, Y, Z)]) * InvDZ;

			// Volume-preserving density drift correction
			const float DensityNorm = m_CellDensity[(size_t)Index] * InvTarget;
			const bool TouchesAir = (X > 0 && m_CellType[(size_t)CellIndex(X - 1, Y, Z)] == kCellAir)
				|| (X + 1 < NX && m_CellType[(size_t)CellIndex(X + 1, Y, Z)] == kCellAir)
				|| (Y > 0 && m_CellType[(size_t)CellIndex(X, Y - 1, Z)] == kCellAir)
				|| (Y + 1 < NY && m_CellType[(size_t)CellIndex(X, Y + 1, Z)] == kCellAir)
				|| (Z > 0 && m_CellType[(size_t)CellIndex(X, Y, Z - 1)] == kCellAir)
				|| (Z + 1 < NZ && m_CellType[(size_t)CellIndex(X, Y, Z + 1)] == kCellAir);
			if (Stiffness > 0.0f)
			{
				float DensityError = 0.0f;
				if (TouchesAir)
				{
					DensityError = std::max(0.0f, std::min(0.45f, DensityNorm - 1.05f));
				}
				else
				{
					DensityError = ClampFloat(DensityNorm - 1.0f, -0.25f, 0.55f);
				}
				Div -= Stiffness * DensityError * InvDt;
			}
			m_Divergence[(size_t)Index] = Div;
			m_CgResidual[(size_t)Index] = -Div;
		});

		BuildMultigridHierarchyCPU();
		ApplyVCyclePreconditionerCPU(m_CgResidual, m_CgPreconditioned);
		m_CgSearch = m_CgPreconditioned;

		double RzOld = 0.0;
		float MaxResidual = 0.0f;
		for (int Index = 0; Index < Count; ++Index)
		{
			if (m_CellType[(size_t)Index] == kCellFluid)
			{
				RzOld += (double)m_CgResidual[(size_t)Index] * (double)m_CgPreconditioned[(size_t)Index];
				MaxResidual = std::max(MaxResidual, std::fabs(m_CgResidual[(size_t)Index]));
			}
		}

		const float Tolerance = std::max(1.0e-4f * MaxResidual, 1.0e-4f);
		const int MaxIters = std::max(2, std::min(m_Settings.PressureIterations, 16));
		for (int Iter = 0; Iter < MaxIters && MaxResidual > Tolerance && RzOld > 1.0e-20; ++Iter)
		{
			ApplyFineLaplacianCPU(m_CgSearch, m_CgProduct);
			double PAp = 0.0;
			for (int Index = 0; Index < Count; ++Index)
			{
				if (m_CellType[(size_t)Index] == kCellFluid)
				{
					PAp += (double)m_CgSearch[(size_t)Index] * (double)m_CgProduct[(size_t)Index];
				}
			}
			if (!(PAp > 1.0e-20))
			{
				break;
			}
			const float Alpha = (float)(RzOld / PAp);
			MaxResidual = 0.0f;
			for (int Index = 0; Index < Count; ++Index)
			{
				if (m_CellType[(size_t)Index] == kCellFluid)
				{
					m_Pressure[(size_t)Index] += Alpha * m_CgSearch[(size_t)Index];
					m_CgResidual[(size_t)Index] -= Alpha * m_CgProduct[(size_t)Index];
					MaxResidual = std::max(MaxResidual, std::fabs(m_CgResidual[(size_t)Index]));
				}
			}
			if (MaxResidual <= Tolerance)
			{
				break;
			}

			ApplyVCyclePreconditionerCPU(m_CgResidual, m_CgPreconditioned);
			double RzNew = 0.0;
			for (int Index = 0; Index < Count; ++Index)
			{
				if (m_CellType[(size_t)Index] == kCellFluid)
				{
					RzNew += (double)m_CgResidual[(size_t)Index] * (double)m_CgPreconditioned[(size_t)Index];
				}
			}
			if (!(RzNew > 1.0e-20))
			{
				break;
			}
			const float Beta = (float)(RzNew / RzOld);
			FluidParallelFor(Count, [&](int Index)
			{
				if (m_CellType[(size_t)Index] == kCellFluid)
				{
					m_CgSearch[(size_t)Index] = m_CgPreconditioned[(size_t)Index] + Beta * m_CgSearch[(size_t)Index];
				}
			});
			RzOld = RzNew;
		}
		m_LastMaxDivergence = MaxResidual;
	}

	void FluidSimulation::ProjectVelocitiesCPU()
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const float InvDX = 1.0f / m_CellSize.x;
		const float InvDY = 1.0f / m_CellSize.y;
		const float InvDZ = 1.0f / m_CellSize.z;

		FluidParallelFor((int)m_U.size(), [&](int Index)
		{
			const int X = Index % (NX + 1);
			const int Y = (Index / (NX + 1)) % NY;
			const int Z = Index / ((NX + 1) * NY);
			if (X == 0 || X == NX)
			{
				m_ValidU[(size_t)Index] = 1;
				return;
			}
			const int LeftIdx = CellIndex(X - 1, Y, Z);
			const int RightIdx = CellIndex(X, Y, Z);
			const uint8_t LT = m_CellType[(size_t)LeftIdx];
			const uint8_t RT = m_CellType[(size_t)RightIdx];
			if (LT == kCellSolid || RT == kCellSolid)
			{
				m_ValidU[(size_t)Index] = (LT == kCellFluid || RT == kCellFluid) ? 1 : 0;
				return;
			}
			if (LT == kCellFluid || RT == kCellFluid)
			{
				const float PL = LT == kCellFluid ? m_Pressure[(size_t)LeftIdx] : 0.0f;
				const float PR = RT == kCellFluid ? m_Pressure[(size_t)RightIdx] : 0.0f;
				m_U[(size_t)Index] -= (PR - PL) * InvDX;
				m_ValidU[(size_t)Index] = 1;
			}
			else
			{
				m_ValidU[(size_t)Index] = 0;
			}
		});

		FluidParallelFor((int)m_V.size(), [&](int Index)
		{
			const int X = Index % NX;
			const int Y = (Index / NX) % (NY + 1);
			const int Z = Index / (NX * (NY + 1));
			if (Y == 0 || (!m_Settings.OpenTopBoundary && Y == NY))
			{
				m_ValidV[(size_t)Index] = 1;
				return;
			}
			if (Y == NY)
			{
				const int BotIdx = CellIndex(X, NY - 1, Z);
				if (m_CellType[(size_t)BotIdx] == kCellFluid)
				{
					m_V[(size_t)Index] += m_Pressure[(size_t)BotIdx] * InvDY;
					m_ValidV[(size_t)Index] = 1;
				}
				return;
			}
			const int BotIdx = CellIndex(X, Y - 1, Z);
			const int TopIdx = CellIndex(X, Y, Z);
			const uint8_t BT = m_CellType[(size_t)BotIdx];
			const uint8_t TT = m_CellType[(size_t)TopIdx];
			if (BT == kCellSolid || TT == kCellSolid)
			{
				m_ValidV[(size_t)Index] = (BT == kCellFluid || TT == kCellFluid) ? 1 : 0;
				return;
			}
			if (BT == kCellFluid || TT == kCellFluid)
			{
				const float PB = BT == kCellFluid ? m_Pressure[(size_t)BotIdx] : 0.0f;
				const float PT = TT == kCellFluid ? m_Pressure[(size_t)TopIdx] : 0.0f;
				m_V[(size_t)Index] -= (PT - PB) * InvDY;
				m_ValidV[(size_t)Index] = 1;
			}
			else
			{
				m_ValidV[(size_t)Index] = 0;
			}
		});

		FluidParallelFor((int)m_W.size(), [&](int Index)
		{
			const int X = Index % NX;
			const int Y = (Index / NX) % NY;
			const int Z = Index / (NX * NY);
			if (Z == 0 || Z == NZ)
			{
				m_ValidW[(size_t)Index] = 1;
				return;
			}
			const int BackIdx = CellIndex(X, Y, Z - 1);
			const int FrontIdx = CellIndex(X, Y, Z);
			const uint8_t BT = m_CellType[(size_t)BackIdx];
			const uint8_t FT = m_CellType[(size_t)FrontIdx];
			if (BT == kCellSolid || FT == kCellSolid)
			{
				m_ValidW[(size_t)Index] = (BT == kCellFluid || FT == kCellFluid) ? 1 : 0;
				return;
			}
			if (BT == kCellFluid || FT == kCellFluid)
			{
				const float PB = BT == kCellFluid ? m_Pressure[(size_t)BackIdx] : 0.0f;
				const float PF = FT == kCellFluid ? m_Pressure[(size_t)FrontIdx] : 0.0f;
				m_W[(size_t)Index] -= (PF - PB) * InvDZ;
				m_ValidW[(size_t)Index] = 1;
			}
			else
			{
				m_ValidW[(size_t)Index] = 0;
			}
		});
	}

	void FluidSimulation::ExtrapolateVelocitiesCPU(int Layers)
	{
		struct ExtrapolateArrayCallable
		{
			std::vector<float>& VelScratch;
			std::vector<uint8_t>& ValScratch;
			int Layers;

			void operator()(std::vector<float>& Field, std::vector<uint8_t>& Valid,
				int DimX, int DimY, int DimZ) const
			{
				const int Count = DimX * DimY * DimZ;
				VelScratch.resize((size_t)Count);
				ValScratch.resize((size_t)Count);
				const int Slice = DimX * DimY;
				for (int Layer = 0; Layer < Layers; ++Layer)
				{
					FluidParallelFor(Count, [&](int Index)
					{
						if (Valid[(size_t)Index] != 0)
						{
							VelScratch[(size_t)Index] = Field[(size_t)Index];
							ValScratch[(size_t)Index] = 1;
							return;
						}
						const int X = Index % DimX;
						const int Y = (Index / DimX) % DimY;
						const int Z = Index / Slice;
						float Sum = 0.0f;
						int NbrCount = 0;
						if (X > 0 && Valid[(size_t)(Index - 1)] != 0)
						{
							Sum += Field[(size_t)(Index - 1)];
							++NbrCount;
						}
						if (X + 1 < DimX && Valid[(size_t)(Index + 1)] != 0)
						{
							Sum += Field[(size_t)(Index + 1)];
							++NbrCount;
						}
						if (Y > 0 && Valid[(size_t)(Index - DimX)] != 0)
						{
							Sum += Field[(size_t)(Index - DimX)];
							++NbrCount;
						}
						if (Y + 1 < DimY && Valid[(size_t)(Index + DimX)] != 0)
						{
							Sum += Field[(size_t)(Index + DimX)];
							++NbrCount;
						}
						if (Z > 0 && Valid[(size_t)(Index - Slice)] != 0)
						{
							Sum += Field[(size_t)(Index - Slice)];
							++NbrCount;
						}
						if (Z + 1 < DimZ && Valid[(size_t)(Index + Slice)] != 0)
						{
							Sum += Field[(size_t)(Index + Slice)];
							++NbrCount;
						}
						if (NbrCount > 0)
						{
							VelScratch[(size_t)Index] = Sum / (float)NbrCount;
							ValScratch[(size_t)Index] = 1;
						}
						else
						{
							VelScratch[(size_t)Index] = 0.0f;
							ValScratch[(size_t)Index] = 0;
						}
					});
					Field.swap(VelScratch);
					Valid.swap(ValScratch);
				}
			}
		};
		ExtrapolateArrayCallable ExtrapolateArray{ m_VelocityScratch, m_ValidScratch, Layers };

		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		ExtrapolateArray(m_U, m_ValidU, NX + 1, NY, NZ);
		ExtrapolateArray(m_V, m_ValidV, NX, NY + 1, NZ);
		ExtrapolateArray(m_W, m_ValidW, NX, NY, NZ + 1);
	}

	float FluidSimulation::SampleMACU(const std::vector<float>& Field, const Vector3& LocalPos) const
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const float FX = ClampFloat((LocalPos.x - m_Settings.BoundsMin.x) / m_CellSize.x, 0.0f, (float)NX - 1.0e-4f);
		const float FY = ClampFloat((LocalPos.y - m_Settings.BoundsMin.y) / m_CellSize.y - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
		const float FZ = ClampFloat((LocalPos.z - m_Settings.BoundsMin.z) / m_CellSize.z - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
		const int X0 = (int)std::floor(FX);
		const int Y0 = (int)std::floor(FY);
		const int Z0 = (int)std::floor(FZ);
		const int X1 = std::min(X0 + 1, NX);
		const int Y1 = std::min(Y0 + 1, NY - 1);
		const int Z1 = std::min(Z0 + 1, NZ - 1);
		const float TX = FX - (float)X0;
		const float TY = FY - (float)Y0;
		const float TZ = FZ - (float)Z0;
		const float C00 = Field[(size_t)UFaceIndex(X0, Y0, Z0)] * (1.0f - TX) + Field[(size_t)UFaceIndex(X1, Y0, Z0)] * TX;
		const float C10 = Field[(size_t)UFaceIndex(X0, Y1, Z0)] * (1.0f - TX) + Field[(size_t)UFaceIndex(X1, Y1, Z0)] * TX;
		const float C01 = Field[(size_t)UFaceIndex(X0, Y0, Z1)] * (1.0f - TX) + Field[(size_t)UFaceIndex(X1, Y0, Z1)] * TX;
		const float C11 = Field[(size_t)UFaceIndex(X0, Y1, Z1)] * (1.0f - TX) + Field[(size_t)UFaceIndex(X1, Y1, Z1)] * TX;
		return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
	}

	float FluidSimulation::SampleMACV(const std::vector<float>& Field, const Vector3& LocalPos) const
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const float FX = ClampFloat((LocalPos.x - m_Settings.BoundsMin.x) / m_CellSize.x - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
		const float FY = ClampFloat((LocalPos.y - m_Settings.BoundsMin.y) / m_CellSize.y, 0.0f, (float)NY - 1.0e-4f);
		const float FZ = ClampFloat((LocalPos.z - m_Settings.BoundsMin.z) / m_CellSize.z - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
		const int X0 = (int)std::floor(FX);
		const int Y0 = (int)std::floor(FY);
		const int Z0 = (int)std::floor(FZ);
		const int X1 = std::min(X0 + 1, NX - 1);
		const int Y1 = std::min(Y0 + 1, NY);
		const int Z1 = std::min(Z0 + 1, NZ - 1);
		const float TX = FX - (float)X0;
		const float TY = FY - (float)Y0;
		const float TZ = FZ - (float)Z0;
		const float C00 = Field[(size_t)VFaceIndex(X0, Y0, Z0)] * (1.0f - TX) + Field[(size_t)VFaceIndex(X1, Y0, Z0)] * TX;
		const float C10 = Field[(size_t)VFaceIndex(X0, Y1, Z0)] * (1.0f - TX) + Field[(size_t)VFaceIndex(X1, Y1, Z0)] * TX;
		const float C01 = Field[(size_t)VFaceIndex(X0, Y0, Z1)] * (1.0f - TX) + Field[(size_t)VFaceIndex(X1, Y0, Z1)] * TX;
		const float C11 = Field[(size_t)VFaceIndex(X0, Y1, Z1)] * (1.0f - TX) + Field[(size_t)VFaceIndex(X1, Y1, Z1)] * TX;
		return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
	}

	float FluidSimulation::SampleMACW(const std::vector<float>& Field, const Vector3& LocalPos) const
	{
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const float FX = ClampFloat((LocalPos.x - m_Settings.BoundsMin.x) / m_CellSize.x - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
		const float FY = ClampFloat((LocalPos.y - m_Settings.BoundsMin.y) / m_CellSize.y - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
		const float FZ = ClampFloat((LocalPos.z - m_Settings.BoundsMin.z) / m_CellSize.z, 0.0f, (float)NZ - 1.0e-4f);
		const int X0 = (int)std::floor(FX);
		const int Y0 = (int)std::floor(FY);
		const int Z0 = (int)std::floor(FZ);
		const int X1 = std::min(X0 + 1, NX - 1);
		const int Y1 = std::min(Y0 + 1, NY - 1);
		const int Z1 = std::min(Z0 + 1, NZ);
		const float TX = FX - (float)X0;
		const float TY = FY - (float)Y0;
		const float TZ = FZ - (float)Z0;
		const float C00 = Field[(size_t)WFaceIndex(X0, Y0, Z0)] * (1.0f - TX) + Field[(size_t)WFaceIndex(X1, Y0, Z0)] * TX;
		const float C10 = Field[(size_t)WFaceIndex(X0, Y1, Z0)] * (1.0f - TX) + Field[(size_t)WFaceIndex(X1, Y1, Z0)] * TX;
		const float C01 = Field[(size_t)WFaceIndex(X0, Y0, Z1)] * (1.0f - TX) + Field[(size_t)WFaceIndex(X1, Y0, Z1)] * TX;
		const float C11 = Field[(size_t)WFaceIndex(X0, Y1, Z1)] * (1.0f - TX) + Field[(size_t)WFaceIndex(X1, Y1, Z1)] * TX;
		return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
	}

	Vector3 FluidSimulation::SampleMACVelocityAt(const std::vector<float>& U, const std::vector<float>& V,
		const std::vector<float>& W, const Vector3& LocalPos) const
	{
		return Vector3(SampleMACU(U, LocalPos), SampleMACV(V, LocalPos), SampleMACW(W, LocalPos));
	}

	void FluidSimulation::TransferGridToParticlesAndAdvectCPU(float DeltaTime, const Vector3& LocalGravity,
		const std::vector<LocalObstacle>& Obstacles)
	{
		const float FlipRatio = m_Settings.FlipRatio;
		const float InvTarget = 1.0f / std::max(m_TargetParticlesPerCell, 1.0f);
		const float FoamDecayFactor = std::exp(-DeltaTime * m_Settings.FoamDecay);
		const float WallMargin = 0.25f * m_Settings.ParticleSpacing;
		const Vector3 MinBound = m_Settings.BoundsMin + Vector3(WallMargin);
		const Vector3 MaxBound = m_Settings.BoundsMax - Vector3(WallMargin);
		const float TangentialKeep = ClampFloat(1.0f - m_Settings.BoundaryFriction, 0.0f, 1.0f);
		const float Restitution = m_Settings.BoundaryRestitution;
		const float ObsMargin = 0.25f * std::min(m_CellSize.x, std::min(m_CellSize.y, m_CellSize.z));
		const float WallFilmDrag = ClampFloat(1.0f - m_Settings.WallAdhesion * DeltaTime * 8.0f, 0.4f, 1.0f);
		const float KinematicVisc = m_Settings.DynamicViscosity / m_Settings.RestDensity;
		const float ViscDamp = KinematicVisc > 1.0e-4f ? std::exp(-KinematicVisc * DeltaTime * 25.0f) : 1.0f;

		FluidParallelFor((int)m_Particles.size(), [&](int Index)
		{
			FluidParticle& P = m_Particles[(size_t)Index];
			const Vector3 NewGridVel = SampleMACVelocityAt(m_U, m_V, m_W, P.Position);
			const Vector3 OldGridVel = SampleMACVelocityAt(m_OldU, m_OldV, m_OldW, P.Position);
			const float DensityRatio = SampleCellScalar(m_CellDensity, m_Settings.Resolution, P.Position) * InvTarget;
			P.DensityRatio = DensityRatio;
			P.Density = DensityRatio * m_Settings.RestDensity;

			const bool Airborne = DensityRatio < 0.14f;
			Vector3 NextVel = P.Velocity;
			if (Airborne)
			{
				NextVel = P.Velocity + LocalGravity * DeltaTime;
			}
			else
			{
				const Vector3 FlipVel = P.Velocity + (NewGridVel - OldGridVel);
				NextVel = NewGridVel * (1.0f - FlipRatio) + FlipVel * FlipRatio;
				if (ViscDamp < 1.0f)
				{
					NextVel = NewGridVel + (NextVel - NewGridVel) * ViscDamp;
				}
			}

			// Clamp extreme velocity spikes for unconditional stability
			const float SpeedSq = NextVel.SquareLength();
			const float MaxSpeed = 28.0f;
			if (SpeedSq > MaxSpeed * MaxSpeed)
			{
				NextVel *= (MaxSpeed / std::sqrt(SpeedSq));
			}
			P.Velocity = NextVel;

			// Aerated foam generation at energetic crests, turbulence, and splashes
			const float Speed = std::sqrt(std::min(SpeedSq, MaxSpeed * MaxSpeed));
			const float SurfaceWeight = ClampFloat((0.74f - DensityRatio) * 2.2f, 0.0f, 1.0f);
			const float VelocityDiff = (NextVel - NewGridVel).Length();
			float GeneratedFoam = SurfaceWeight * ClampFloat((Speed - 2.45f) * 0.36f, 0.0f, 1.0f)
				+ ClampFloat((VelocityDiff - 1.35f) * 0.45f, 0.0f, 0.85f) * (0.30f + 0.70f * SurfaceWeight);
			if (Airborne && Speed > 1.2f)
			{
				GeneratedFoam = std::max(GeneratedFoam, 0.72f);
			}
			P.Foam = ClampFloat(std::max(P.Foam * FoamDecayFactor, GeneratedFoam), 0.0f, 1.0f);

			// Midpoint RK2 advection using divergence-free grid flow
			Vector3 AdvectVel = NextVel;
			if (!Airborne)
			{
				const Vector3 MidPos = P.Position + NewGridVel * (0.5f * DeltaTime);
				const Vector3 MidVel = SampleMACVelocityAt(m_U, m_V, m_W, MidPos);
				AdvectVel = MidVel * 0.70f + NextVel * 0.30f;
			}
			P.Position += AdvectVel * DeltaTime;

			// Rigid obstacle collisions
			for (size_t ObsIdx = 0; ObsIdx < Obstacles.size(); ++ObsIdx)
			{
				Vector3 Normal = Vector3::UnitY();
				Vector3 SurfaceVel = Vector3::Zero();
				const float Sdf = EvaluateObstacleSDF(Obstacles[ObsIdx], P.Position, &Normal, &SurfaceVel);
				if (Sdf < ObsMargin)
				{
					P.Position += Normal * (ObsMargin - Sdf);
					const float RelVn = (P.Velocity - SurfaceVel).Dot(Normal);
					if (RelVn < 0.0f)
					{
						P.Velocity -= Normal * ((1.0f + Restitution) * RelVn);
						if (-RelVn > 2.4f)
						{
							P.Foam = std::min(1.0f, P.Foam + ClampFloat((-RelVn - 2.4f) * 0.22f, 0.0f, 0.65f));
						}
					}
				}
			}

			// Tank boundary collision with subtle wall-film clinging for isolated droplets only
			bool TouchedSideWall = false;
			if (P.Position.x < MinBound.x)
			{
				P.Position.x = MinBound.x;
				if (P.Velocity.x < 0.0f)
				{
					P.Velocity.x *= -Restitution;
				}
				P.Velocity.y *= TangentialKeep;
				P.Velocity.z *= TangentialKeep;
				TouchedSideWall = true;
			}
			else if (P.Position.x > MaxBound.x)
			{
				P.Position.x = MaxBound.x;
				if (P.Velocity.x > 0.0f)
				{
					P.Velocity.x *= -Restitution;
				}
				P.Velocity.y *= TangentialKeep;
				P.Velocity.z *= TangentialKeep;
				TouchedSideWall = true;
			}
			if (P.Position.y < MinBound.y)
			{
				P.Position.y = MinBound.y;
				if (P.Velocity.y < 0.0f)
				{
					P.Velocity.y *= -Restitution;
				}
				P.Velocity.x *= TangentialKeep;
				P.Velocity.z *= TangentialKeep;
			}
			else if (!m_Settings.OpenTopBoundary && P.Position.y > MaxBound.y)
			{
				P.Position.y = MaxBound.y;
				if (P.Velocity.y > 0.0f)
				{
					P.Velocity.y *= -Restitution;
				}
				P.Velocity.x *= TangentialKeep;
				P.Velocity.z *= TangentialKeep;
			}
			if (P.Position.z < MinBound.z)
			{
				P.Position.z = MinBound.z;
				if (P.Velocity.z < 0.0f)
				{
					P.Velocity.z *= -Restitution;
				}
				P.Velocity.x *= TangentialKeep;
				P.Velocity.y *= TangentialKeep;
				TouchedSideWall = true;
			}
			else if (P.Position.z > MaxBound.z)
			{
				P.Position.z = MaxBound.z;
				if (P.Velocity.z > 0.0f)
				{
					P.Velocity.z *= -Restitution;
				}
				P.Velocity.x *= TangentialKeep;
				P.Velocity.y *= TangentialKeep;
				TouchedSideWall = true;
			}
			if (TouchedSideWall && DensityRatio < 0.22f)
			{
				P.Velocity.y *= WallFilmDrag;
			}
		});
	}

	void FluidSimulation::RebuildCouplingGridFromCPU()
	{
		const int CX = m_CouplingResolution.x;
		const int CY = m_CouplingResolution.y;
		const int CZ = m_CouplingResolution.z;
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		const int CellCount = NX * NY * NZ;
		const float InvTarget = 1.0f / std::max(m_TargetParticlesPerCell, 1.0f);

		// Horizontally flood fluid occupancy across SOLID rigid-body cells for exact Archimedes buoyancy
		std::vector<float> FillA((size_t)CellCount, 0.0f);
		std::vector<float> FillB((size_t)CellCount, 0.0f);
		std::vector<uint8_t> KnownA((size_t)CellCount, 0);
		std::vector<uint8_t> KnownB((size_t)CellCount, 0);
		FluidParallelFor(CellCount, [&](int Index)
		{
			const uint8_t T = m_CellType[(size_t)Index];
			if (T == kCellFluid)
			{
				FillA[(size_t)Index] = ClampFloat((m_CellDensity[(size_t)Index] * InvTarget - 0.30f) / 0.65f, 0.0f, 1.0f);
				KnownA[(size_t)Index] = 1;
			}
			else if (T == kCellAir)
			{
				FillA[(size_t)Index] = 0.0f;
				KnownA[(size_t)Index] = 1;
			}
		});

		if (!m_RigidObstacles.empty())
		{
			const int Slice = NX * NY;
			for (int Pass = 0; Pass < 10; ++Pass)
			{
				FluidParallelFor(CellCount, [&](int Index)
				{
					if (m_CellType[(size_t)Index] != kCellSolid)
					{
						FillB[(size_t)Index] = FillA[(size_t)Index];
						KnownB[(size_t)Index] = 1;
						return;
					}
					const int X = Index % NX;
					const int Y = (Index / NX) % NY;
					const int Z = Index / Slice;
					float Sum = 0.0f;
					int Nbr = 0;
					if (X > 0 && KnownA[(size_t)(Index - 1)] != 0)
					{
						Sum += FillA[(size_t)(Index - 1)];
						++Nbr;
					}
					if (X + 1 < NX && KnownA[(size_t)(Index + 1)] != 0)
					{
						Sum += FillA[(size_t)(Index + 1)];
						++Nbr;
					}
					if (Z > 0 && KnownA[(size_t)(Index - Slice)] != 0)
					{
						Sum += FillA[(size_t)(Index - Slice)];
						++Nbr;
					}
					if (Z + 1 < NZ && KnownA[(size_t)(Index + Slice)] != 0)
					{
						Sum += FillA[(size_t)(Index + Slice)];
						++Nbr;
					}
					if (Nbr == 0)
					{
						if (Y + 1 < NY && KnownA[(size_t)(Index + NX)] != 0)
						{
							Sum += FillA[(size_t)(Index + NX)];
							++Nbr;
						}
						else if (Y > 0 && KnownA[(size_t)(Index - NX)] != 0)
						{
							Sum += FillA[(size_t)(Index - NX)];
							++Nbr;
						}
					}
					if (Nbr > 0)
					{
						FillB[(size_t)Index] = Sum / (float)Nbr;
						KnownB[(size_t)Index] = 1;
					}
					else
					{
						FillB[(size_t)Index] = 0.0f;
						KnownB[(size_t)Index] = 0;
					}
				});
				FillA.swap(FillB);
				KnownA.swap(KnownB);
			}
		}

		FluidParallelFor(CX * CY * CZ, [&](int Index)
		{
			const int X = Index % CX;
			const int Y = (Index / CX) % CY;
			const int Z = Index / (CX * CY);
			float SumDensity = 0.0f;
			Vector3 SumVel = Vector3::Zero();
			float VelWeightSum = 0.0f;
			int Samples = 0;
			for (int DZ = 0; DZ < 2; ++DZ)
			{
				const int FZ = std::min(Z * 2 + DZ, NZ - 1);
				for (int DY = 0; DY < 2; ++DY)
				{
					const int FY = std::min(Y * 2 + DY, NY - 1);
					for (int DX = 0; DX < 2; ++DX)
					{
						const int FX = std::min(X * 2 + DX, NX - 1);
						const size_t CIdx = (size_t)CellIndex(FX, FY, FZ);
						const float Fill = ClampFloat(FillA[CIdx], 0.0f, 1.0f);
						SumDensity += Fill * m_Settings.RestDensity;
						const float VelW = m_CellType[CIdx] == kCellSolid ? 0.2f : 1.0f;
						const float UVal = 0.5f * (m_U[(size_t)UFaceIndex(FX, FY, FZ)] + m_U[(size_t)UFaceIndex(FX + 1, FY, FZ)]);
						const float VVal = 0.5f * (m_V[(size_t)VFaceIndex(FX, FY, FZ)] + m_V[(size_t)VFaceIndex(FX, FY + 1, FZ)]);
						const float WVal = 0.5f * (m_W[(size_t)WFaceIndex(FX, FY, FZ)] + m_W[(size_t)WFaceIndex(FX, FY, FZ + 1)]);
						SumVel += Vector3(UVal, VVal, WVal) * VelW;
						VelWeightSum += VelW;
						++Samples;
					}
				}
			}
			const float InvSamples = Samples > 0 ? (1.0f / (float)Samples) : 0.0f;
			const float InvVelW = VelWeightSum > 1.0e-6f ? (1.0f / VelWeightSum) : 0.0f;
			m_CouplingDensity[(size_t)Index] = SumDensity * InvSamples;
			m_CouplingVelocity[(size_t)Index] = SumVel * InvVelW;
		});
	}

	void FluidSimulation::RebuildRenderParticlesFromCPU()
	{
		m_RenderParticles.resize(m_Particles.size());
		FluidParallelFor((int)m_Particles.size(), [&](int Index)
		{
			const FluidParticle& P = m_Particles[(size_t)Index];
			FluidRenderParticle& Out = m_RenderParticles[(size_t)Index];
			Out.X = P.Position.x;
			Out.Y = P.Position.y;
			Out.Z = P.Position.z;
			Out.PackedAttr = PackParticleAttributes(P.Foam, P.DensityRatio);
		});
	}

	float FluidSimulation::SampleCellScalar(const std::vector<float>& Field, const Vector3i& Resolution,
		const Vector3& LocalPos) const
	{
		if (Field.empty() || Resolution.x <= 0 || Resolution.y <= 0 || Resolution.z <= 0)
		{
			return 0.0f;
		}
		const Vector3 Extent = m_Settings.BoundsMax - m_Settings.BoundsMin;
		const float FX = ClampFloat((LocalPos.x - m_Settings.BoundsMin.x) / Extent.x * (float)Resolution.x - 0.5f,
			0.0f, (float)(Resolution.x - 1));
		const float FY = ClampFloat((LocalPos.y - m_Settings.BoundsMin.y) / Extent.y * (float)Resolution.y - 0.5f,
			0.0f, (float)(Resolution.y - 1));
		const float FZ = ClampFloat((LocalPos.z - m_Settings.BoundsMin.z) / Extent.z * (float)Resolution.z - 0.5f,
			0.0f, (float)(Resolution.z - 1));
		const int X0 = ClampInt((int)std::floor(FX), 0, Resolution.x - 1);
		const int Y0 = ClampInt((int)std::floor(FY), 0, Resolution.y - 1);
		const int Z0 = ClampInt((int)std::floor(FZ), 0, Resolution.z - 1);
		const int X1 = std::min(X0 + 1, Resolution.x - 1);
		const int Y1 = std::min(Y0 + 1, Resolution.y - 1);
		const int Z1 = std::min(Z0 + 1, Resolution.z - 1);
		const float TX = FX - (float)X0;
		const float TY = FY - (float)Y0;
		const float TZ = FZ - (float)Z0;
		const int StrideY = Resolution.x;
		const int StrideZ = Resolution.x * Resolution.y;
		const float C00 = Field[(size_t)(X0 + Y0 * StrideY + Z0 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y0 * StrideY + Z0 * StrideZ)] * TX;
		const float C10 = Field[(size_t)(X0 + Y1 * StrideY + Z0 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y1 * StrideY + Z0 * StrideZ)] * TX;
		const float C01 = Field[(size_t)(X0 + Y0 * StrideY + Z1 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y0 * StrideY + Z1 * StrideZ)] * TX;
		const float C11 = Field[(size_t)(X0 + Y1 * StrideY + Z1 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y1 * StrideY + Z1 * StrideZ)] * TX;
		return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
	}

	Vector3 FluidSimulation::SampleCellVector(const std::vector<Vector3>& Field, const Vector3i& Resolution,
		const Vector3& LocalPos) const
	{
		if (Field.empty() || Resolution.x <= 0 || Resolution.y <= 0 || Resolution.z <= 0)
		{
			return Vector3::Zero();
		}
		const Vector3 Extent = m_Settings.BoundsMax - m_Settings.BoundsMin;
		const float FX = ClampFloat((LocalPos.x - m_Settings.BoundsMin.x) / Extent.x * (float)Resolution.x - 0.5f,
			0.0f, (float)(Resolution.x - 1));
		const float FY = ClampFloat((LocalPos.y - m_Settings.BoundsMin.y) / Extent.y * (float)Resolution.y - 0.5f,
			0.0f, (float)(Resolution.y - 1));
		const float FZ = ClampFloat((LocalPos.z - m_Settings.BoundsMin.z) / Extent.z * (float)Resolution.z - 0.5f,
			0.0f, (float)(Resolution.z - 1));
		const int X0 = ClampInt((int)std::floor(FX), 0, Resolution.x - 1);
		const int Y0 = ClampInt((int)std::floor(FY), 0, Resolution.y - 1);
		const int Z0 = ClampInt((int)std::floor(FZ), 0, Resolution.z - 1);
		const int X1 = std::min(X0 + 1, Resolution.x - 1);
		const int Y1 = std::min(Y0 + 1, Resolution.y - 1);
		const int Z1 = std::min(Z0 + 1, Resolution.z - 1);
		const float TX = FX - (float)X0;
		const float TY = FY - (float)Y0;
		const float TZ = FZ - (float)Z0;
		const int StrideY = Resolution.x;
		const int StrideZ = Resolution.x * Resolution.y;
		const Vector3 C00 = Field[(size_t)(X0 + Y0 * StrideY + Z0 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y0 * StrideY + Z0 * StrideZ)] * TX;
		const Vector3 C10 = Field[(size_t)(X0 + Y1 * StrideY + Z0 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y1 * StrideY + Z0 * StrideZ)] * TX;
		const Vector3 C01 = Field[(size_t)(X0 + Y0 * StrideY + Z1 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y0 * StrideY + Z1 * StrideZ)] * TX;
		const Vector3 C11 = Field[(size_t)(X0 + Y1 * StrideY + Z1 * StrideZ)] * (1.0f - TX)
			+ Field[(size_t)(X1 + Y1 * StrideY + Z1 * StrideZ)] * TX;
		return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
	}

	float FluidSimulation::SampleDensity(const Vector3& Position) const
	{
		return SampleLocalDensity(m_ContainerTransform.WorldToLocal(Position));
	}

	float FluidSimulation::SampleLocalDensity(const Vector3& Position) const
	{
		if (!m_Initialized || !IsFiniteVector(Position)
			|| Position.x < m_Settings.BoundsMin.x || Position.x > m_Settings.BoundsMax.x
			|| Position.y < m_Settings.BoundsMin.y || Position.y > m_Settings.BoundsMax.y
			|| Position.z < m_Settings.BoundsMin.z || Position.z > m_Settings.BoundsMax.z)
		{
			return 0.0f;
		}
		return SampleCellScalar(m_CouplingDensity, m_CouplingResolution, Position);
	}

	Vector3 FluidSimulation::SampleVelocity(const Vector3& Position) const
	{
		return m_ContainerTransform.LocalToWorldDirection(SampleLocalVelocity(
			m_ContainerTransform.WorldToLocal(Position)));
	}

	Vector3 FluidSimulation::SampleLocalVelocity(const Vector3& Position) const
	{
		if (!m_Initialized || !IsFiniteVector(Position)
			|| Position.x < m_Settings.BoundsMin.x || Position.x > m_Settings.BoundsMax.x
			|| Position.y < m_Settings.BoundsMin.y || Position.y > m_Settings.BoundsMax.y
			|| Position.z < m_Settings.BoundsMin.z || Position.z > m_Settings.BoundsMax.z)
		{
			return Vector3::Zero();
		}
		return SampleCellVector(m_CouplingVelocity, m_CouplingResolution, Position);
	}

	float FluidSimulation::GetTotalMass() const
	{
		const float Spacing = m_Settings.ParticleSpacing;
		return (float)m_ParticleCount * m_Settings.RestDensity * Spacing * Spacing * Spacing;
	}

	float FluidSimulation::GetMaxDivergence() const
	{
		return m_LastMaxDivergence;
	}

	bool FluidSimulation::BuildDensityField(std::vector<float>* DensityField) const
	{
		if (!m_Initialized || DensityField == nullptr)
		{
			return false;
		}
		const int NX = m_Settings.Resolution.x;
		const int NY = m_Settings.Resolution.y;
		const int NZ = m_Settings.Resolution.z;
		DensityField->resize((size_t)NX * (size_t)NY * (size_t)NZ);
		const Vector3 Extent = m_Settings.BoundsMax - m_Settings.BoundsMin;
		FluidParallelFor(NX * NY * NZ, [&](int Index)
		{
			const int X = Index % NX;
			const int Y = (Index / NX) % NY;
			const int Z = Index / (NX * NY);
			const Vector3 Pos = m_Settings.BoundsMin + Vector3(
				((float)X + 0.5f) / (float)NX * Extent.x,
				((float)Y + 0.5f) / (float)NY * Extent.y,
				((float)Z + 0.5f) / (float)NZ * Extent.z);
			(*DensityField)[(size_t)Index] = SampleCellScalar(m_CouplingDensity, m_CouplingResolution, Pos);
		});
		return true;
	}

	bool FluidSimulation::BuildRenderParticles(std::vector<FluidRenderParticle>* OutParticles) const
	{
		if (!m_Initialized || OutParticles == nullptr)
		{
			return false;
		}
		*OutParticles = m_RenderParticles;
		return true;
	}

#if !defined(RIEMANN_ENABLE_CUDA)
	bool IsFluidFlipCUDAAvailable()
	{
		return false;
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipCUDA()
	{
		return nullptr;
	}
#endif

#if !defined(RIEMANN_ENABLE_METAL)
	bool IsFluidFlipMetalAvailable()
	{
		return false;
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipMetal()
	{
		return nullptr;
	}
#endif
}
