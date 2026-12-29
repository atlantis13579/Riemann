#include "../Core/GPUCompute.h"
#include "FluidBackend.h"
#include "FluidFlipGPU.h"

#if defined(__APPLE__) && defined(RIEMANN_ENABLE_METAL)

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace Riemann
{
	namespace
	{
		using namespace MetalCompute;

		// Legacy velocity-delta kernel kept for AerodynamicsBarotropicSolver
		const char* VelocityKernel = R"SHADER(
#include <metal_stdlib>
using namespace metal;

float ReadFloat(device uint* b, uint i) { return as_type<float>(b[i]); }
void WriteFloat(device uint* b, uint i, float v) { b[i] = as_type<uint>(v); }
int PI(constant uint4* data, uint i) { return (int)data[i / 4][i % 4]; }

kernel void ApplyVelocityDelta(
    device uint* b0 [[buffer(0)]],
    device uint* b1 [[buffer(1)]],
    device uint* b2 [[buffer(2)]],
    device uint* b3 [[buffer(3)]],
    device uint* b4 [[buffer(4)]],
    device uint* b5 [[buffer(5)]],
    device uint* b6 [[buffer(6)]],
    device uint* b7 [[buffer(7)]],
    constant uint4* constants [[buffer(8)]],
    threadgroup float* shared0 [[threadgroup(0)]],
    uint3 tid [[thread_position_in_grid]],
    uint3 lid [[thread_position_in_threadgroup]],
    uint3 gid [[threadgroup_position_in_grid]])
{
    uint I = tid.x;
    if (I >= (uint)PI(constants, 0))
    {
        return;
    }
    WriteFloat(b2, I, ReadFloat(b0, I) + ReadFloat(b1, I));
}
)SHADER";

		struct LegacyContext
		{
			std::unique_ptr<MetalDevice> Compute;
			SharedProgram Kernel;
			SharedBuffer Velocity;
			SharedBuffer Delta;
			SharedBuffer Output;
			std::mutex Mutex;
			bool Attempted = false;

			bool Initialize()
			{
				if (Attempted)
				{
					return Kernel != nullptr;
				}
				Attempted = true;
				try
				{
					Compute = CreateMetalDevice();
					if (!Compute)
					{
						return false;
					}
					Kernel = Compute->CreateProgram(VelocityKernel, "ApplyVelocityDelta");
					return true;
				}
				catch (const std::exception&)
				{
					return false;
				}
			}
		};

		LegacyContext& GetLegacyContext()
		{
			static LegacyContext Value;
			return Value;
		}

		std::string BuildFluidFlipMSL()
		{
			const char* Parts[] = {
#include "FluidFlipMetalKernels.h"
			};
			std::string Result;
			for (size_t I = 0; I < sizeof(Parts) / sizeof(Parts[0]); ++I)
			{
				Result += Parts[I];
			}
			return Result;
		}

		struct MetalParticlePacked
		{
			float PX;
			float PY;
			float PZ;
			float Foam;
			float VX;
			float VY;
			float VZ;
			float Density;
		};

		class MetalFluidFlip final : public FluidFlipGPUBackend
		{
		public:
			bool Initialize(const FluidFlipGridParams& Params, std::string& Error) override
			{
				try
				{
					if (!m_Device)
					{
						m_Device = CreateMetalDevice();
						if (!m_Device)
						{
							Error = "Metal compute device unavailable";
							return false;
						}
						const std::string KernelSource = BuildFluidFlipMSL();
						const char* FluidFlipMSL = KernelSource.c_str();
						m_Clear = m_Device->CreateProgram(FluidFlipMSL, "FlipClearBuffer");
						m_ApplyImpulses = m_Device->CreateProgram(FluidFlipMSL, "FlipApplyImpulses");
						m_P2G = m_Device->CreateProgram(FluidFlipMSL, "FlipP2G");
						m_FinalizeDensity = m_Device->CreateProgram(FluidFlipMSL, "FlipFinalizeDensityAndSolids");
						m_NormalizeForces = m_Device->CreateProgram(FluidFlipMSL, "FlipNormalizeForces");
						m_Divergence = m_Device->CreateProgram(FluidFlipMSL, "FlipDivergence");
						m_CoarsenType = m_Device->CreateProgram(FluidFlipMSL, "FlipCoarsenType");
						m_SmoothRB = m_Device->CreateProgram(FluidFlipMSL, "FlipSmoothRB");
						m_Restrict = m_Device->CreateProgram(FluidFlipMSL, "FlipRestrict");
						m_Prolongate = m_Device->CreateProgram(FluidFlipMSL, "FlipProlongate");
						m_Project = m_Device->CreateProgram(FluidFlipMSL, "FlipProject");
						m_Extrapolate = m_Device->CreateProgram(FluidFlipMSL, "FlipExtrapolate");
						m_G2PAdvect = m_Device->CreateProgram(FluidFlipMSL, "FlipG2PAdvect");
						m_InitCouplingFill = m_Device->CreateProgram(FluidFlipMSL, "FlipInitCouplingFill");
						m_FloodSolidFill = m_Device->CreateProgram(FluidFlipMSL, "FlipFloodSolidFill");
						m_Downsample = m_Device->CreateProgram(FluidFlipMSL, "FlipDownsampleCoupling");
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

					ReserveMetalBuffer(*m_Device, m_Faces, (size_t)m_TotalFaces * 4u);
					ReserveMetalBuffer(*m_Device, m_OldFaces, (size_t)m_TotalFaces * 4u);
					ReserveMetalBuffer(*m_Device, m_WeightFaces, (size_t)m_TotalFaces * 4u);
					ReserveMetalBuffer(*m_Device, m_ValidFaces, (size_t)m_TotalFaces * 4u);
					ReserveMetalBuffer(*m_Device, m_FacesScratch, (size_t)m_TotalFaces * 4u);
					ReserveMetalBuffer(*m_Device, m_ValidScratch, (size_t)m_TotalFaces * 4u);
					ReserveMetalBuffer(*m_Device, m_CellDensity, (size_t)CellCount * 4u);
					ReserveMetalBuffer(*m_Device, m_Obstacles, 96u * 16u);
					ReserveMetalBuffer(*m_Device, m_Impulses, 32u * 16u);

					m_NumLevels = 0;
					Vector3i Res = Params.Resolution;
					Vector3 Cell = Params.CellSize;
					for (int L = 0; L < 4; ++L)
					{
						m_LevelRes[L] = Res;
						m_LevelCell[L] = Cell;
						const size_t LCount = (size_t)Res.x * (size_t)Res.y * (size_t)Res.z;
						ReserveMetalBuffer(*m_Device, m_LevelType[L], LCount * 4u);
						ReserveMetalBuffer(*m_Device, m_LevelP[L], LCount * 4u);
						ReserveMetalBuffer(*m_Device, m_LevelRhs[L], LCount * 4u);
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
					ReserveMetalBuffer(*m_Device, m_CouplingDensity, CouplingCount * 4u);
					ReserveMetalBuffer(*m_Device, m_CouplingVelocity, CouplingCount * 12u);
					ReserveMetalBuffer(*m_Device, m_KnownA, (size_t)CellCount * 4u);
					ReserveMetalBuffer(*m_Device, m_KnownB, (size_t)CellCount * 4u);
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
					std::vector<MetalParticlePacked> Packed((size_t)m_ParticleCount);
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
					ReserveMetalBuffer(*m_Device, m_Particles, (size_t)m_ParticleCount * sizeof(MetalParticlePacked));
					ReserveMetalBuffer(*m_Device, m_RenderParticles, (size_t)m_ParticleCount * sizeof(FluidRenderParticle));
					m_Device->Upload(m_Particles, Packed.data(), Packed.size() * sizeof(MetalParticlePacked));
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
					std::vector<MetalParticlePacked> Packed((size_t)m_ParticleCount);
					m_Device->Download({ { m_Particles, Packed.data(), Packed.size() * sizeof(MetalParticlePacked) } });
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
						ReserveMetalBuffer(*m_Device, m_Obstacles, (size_t)ObsCount * sizeof(FluidFlipLocalObstacle));
						m_Device->Upload(m_Obstacles, Obstacles.data(), (size_t)ObsCount * sizeof(FluidFlipLocalObstacle));
					}
					const int ImpCount = (int)Impulses.size();
					if (ImpCount > 0)
					{
						ReserveMetalBuffer(*m_Device, m_Impulses, (size_t)ImpCount * sizeof(FluidFlipImpulse));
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
							Constants C;
							C.Integer(0, m_ParticleCount);
							C.Integer(1, SubImp);
							C.Float(4, SubAngular.x);
							C.Float(5, SubAngular.y);
							C.Float(6, SubAngular.z);
							C.Float(8, Params.PivotLocal.x);
							C.Float(9, Params.PivotLocal.y);
							C.Float(10, Params.PivotLocal.z);
							Bindings B = { m_Particles, m_Impulses };
							m_Device->Dispatch(m_ApplyImpulses, B, C, m_ParticleCount);
						}

						ClearBuffer(m_Faces, (int)m_TotalFaces);
						ClearBuffer(m_WeightFaces, (int)m_TotalFaces);
						ClearBuffer(m_CellDensity, CellCount);
						ClearBuffer(m_LevelType[0], CellCount);

						// P2G
						{
							Constants C;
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
							Bindings B = { m_Particles, m_Faces, m_WeightFaces, m_CellDensity, m_LevelType[0] };
							m_Device->Dispatch(m_P2G, B, C, m_ParticleCount);
						}

						// Finalize cell density & mark moving rigid obstacles as SOLID
						{
							Constants C;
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
							Bindings B = { m_CellDensity, m_LevelType[0], m_Obstacles };
							m_Device->Dispatch(m_FinalizeDensity, B, C, CellCount);
						}

						// Normalize MAC velocities + apply gravity + one-sided solid boundaries
						{
							Constants C;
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
							Bindings B = { m_Faces, m_OldFaces, m_WeightFaces, m_ValidFaces, m_LevelType[0], m_Obstacles };
							m_Device->Dispatch(m_NormalizeForces, B, C, (int)m_TotalFaces);
						}

						// Divergence + density drift correction
						{
							Constants C;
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
							Bindings B = { m_Faces, m_CellDensity, m_LevelType[0], m_LevelRhs[0], m_LevelP[0] };
							m_Device->Dispatch(m_Divergence, B, C, CellCount);
						}

						// Build coarse cell types
						for (int L = 1; L < m_NumLevels; ++L)
						{
							const int CCount = m_LevelRes[L].x * m_LevelRes[L].y * m_LevelRes[L].z;
							Constants C;
							C.Integer(0, m_LevelRes[L - 1].x);
							C.Integer(1, m_LevelRes[L - 1].y);
							C.Integer(2, m_LevelRes[L].x);
							C.Integer(3, m_LevelRes[L].y);
							C.Integer(4, m_LevelRes[L].z);
							Bindings B = { m_LevelType[L - 1], m_LevelType[L] };
							m_Device->Dispatch(m_CoarsenType, B, C, CCount);
						}

						// Geometric Multigrid V-cycles
						for (int Cycle = 0; Cycle < VCycles; ++Cycle)
						{
							RunMultigridVCycle(OpenTop);
						}

						// Project pressure gradient onto MAC faces
						{
							Constants C;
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
							Bindings B = { m_Faces, m_ValidFaces, m_LevelP[0], m_LevelType[0] };
							m_Device->Dispatch(m_Project, B, C, (int)m_TotalFaces);
						}

						// Extrapolate velocities into air (4 layers)
						for (int Layer = 0; Layer < 4; ++Layer)
						{
							Constants C;
							C.Integer(0, (int)m_TotalFaces);
							C.Integer(1, NX);
							C.Integer(2, NY);
							C.Integer(3, NZ);
							C.Integer(12, (int)m_VOffset);
							C.Integer(13, (int)m_WOffset);
							Bindings B = { m_Faces, m_ValidFaces, m_FacesScratch, m_ValidScratch };
							m_Device->Dispatch(m_Extrapolate, B, C, (int)m_TotalFaces);
							std::swap(m_Faces, m_FacesScratch);
							std::swap(m_ValidFaces, m_ValidScratch);
						}

						// G2P + RK2 Advect + Rigid/Wall Collision
						{
							Constants C;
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
							Bindings B = { m_Particles, m_RenderParticles, m_Faces, m_OldFaces, m_CellDensity, m_Obstacles };
							m_Device->Dispatch(m_G2PAdvect, B, C, m_ParticleCount);
						}
					}

					// Horizontally flood fluid occupancy across SOLID rigid-body cells for exact buoyancy
					{
						Constants C;
						C.Integer(0, CellCount);
						C.Float(1, InvTarget);
						Bindings B = { m_CellDensity, m_LevelType[0], m_LevelRhs[0], m_KnownA };
						m_Device->Dispatch(m_InitCouplingFill, B, C, CellCount);
					}
					SharedBuffer FillSrc = m_LevelRhs[0];
					SharedBuffer FillDst = m_LevelP[0];
					SharedBuffer KnownSrc = m_KnownA;
					SharedBuffer KnownDst = m_KnownB;
					if (ObsCount > 0)
					{
						for (int Pass = 0; Pass < 10; ++Pass)
						{
							Constants C;
							C.Integer(0, NX);
							C.Integer(1, NY);
							C.Integer(2, NZ);
							Bindings B = { m_LevelType[0], FillSrc, KnownSrc, FillDst, KnownDst };
							m_Device->Dispatch(m_FloodSolidFill, B, C, CellCount);
							std::swap(FillSrc, FillDst);
							std::swap(KnownSrc, KnownDst);
						}
					}

					// Downsample coupling grid
					const int CouplingCount = m_CouplingRes.x * m_CouplingRes.y * m_CouplingRes.z;
					{
						Constants C;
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
						Bindings B = { FillSrc, m_Faces, m_CouplingDensity, m_CouplingVelocity, m_LevelType[0] };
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
			void ClearBuffer(const SharedBuffer& Buf, int Count)
			{
				Constants C;
				C.Integer(0, Count);
				Bindings B = { Buf };
				m_Device->Dispatch(m_Clear, B, C, Count);
			}

			void SmoothLevel(int L, int Iterations, int OpenTop, bool ReverseOrder)
			{
				const int LX = m_LevelRes[L].x;
				const int LY = m_LevelRes[L].y;
				const int LZ = m_LevelRes[L].z;
				const int Count = LX * LY * LZ;
				Constants C;
				C.Integer(0, LX);
				C.Integer(1, LY);
				C.Integer(2, LZ);
				C.Float(3, 1.0f / (m_LevelCell[L].x * m_LevelCell[L].x));
				C.Float(4, 1.0f / (m_LevelCell[L].y * m_LevelCell[L].y));
				C.Float(5, 1.0f / (m_LevelCell[L].z * m_LevelCell[L].z));
				C.Integer(6, OpenTop);
				Bindings B = { m_LevelType[L], m_LevelRhs[L], m_LevelP[L] };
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
					Constants C;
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
					Bindings B = {
						m_LevelType[L], m_LevelRhs[L], m_LevelP[L],
						m_LevelType[L + 1], m_LevelRhs[L + 1], m_LevelP[L + 1]
					};
					m_Device->Dispatch(m_Restrict, B, C, CX * CY * CZ);
				}

				SmoothLevel(m_NumLevels - 1, 16, OpenTop, false);

				for (int L = m_NumLevels - 2; L >= 0; --L)
				{
					const int FX = m_LevelRes[L].x;
					const int FY = m_LevelRes[L].y;
					const int FZ = m_LevelRes[L].z;
					Constants C;
					C.Integer(0, FX);
					C.Integer(1, FY);
					C.Integer(2, FZ);
					C.Integer(3, m_LevelRes[L + 1].x);
					C.Integer(4, m_LevelRes[L + 1].y);
					Bindings B = { m_LevelType[L], m_LevelP[L], m_LevelType[L + 1], m_LevelP[L + 1] };
					m_Device->Dispatch(m_Prolongate, B, C, FX * FY * FZ);
					SmoothLevel(L, 2, OpenTop, true);
				}
			}

			std::unique_ptr<MetalDevice> m_Device;
			FluidFlipGridParams m_Grid;
			int m_ParticleCount = 0;
			int m_NumLevels = 0;
			uint32_t m_VOffset = 0;
			uint32_t m_WOffset = 0;
			uint32_t m_TotalFaces = 0;
			Vector3i m_LevelRes[4];
			Vector3 m_LevelCell[4];
			Vector3i m_CouplingRes;

			SharedProgram m_Clear, m_ApplyImpulses, m_P2G, m_FinalizeDensity;
			SharedProgram m_NormalizeForces, m_Divergence, m_CoarsenType;
			SharedProgram m_SmoothRB, m_Restrict, m_Prolongate;
			SharedProgram m_Project, m_Extrapolate, m_G2PAdvect;
			SharedProgram m_InitCouplingFill, m_FloodSolidFill, m_Downsample;

			SharedBuffer m_Particles, m_RenderParticles, m_Obstacles, m_Impulses;
			SharedBuffer m_Faces, m_OldFaces, m_WeightFaces, m_ValidFaces;
			SharedBuffer m_FacesScratch, m_ValidScratch, m_CellDensity;
			SharedBuffer m_LevelType[4], m_LevelP[4], m_LevelRhs[4];
			SharedBuffer m_CouplingDensity, m_CouplingVelocity;
			SharedBuffer m_KnownA, m_KnownB;
		};
	}

	bool IsFluidMetalBackendAvailable()
	{
		return IsMetalComputeAvailable();
	}

	bool ApplyFluidVelocityDeltaMetal(const Vector3* Velocity, const Vector3* Delta,
		size_t Count, Vector3* Output)
	{
		if (!Count)
		{
			return true;
		}
		if (!Velocity || !Delta || !Output || Count > (65535u * 256u) / 3u)
		{
			return false;
		}
		LegacyContext& Value = GetLegacyContext();
		std::lock_guard<std::mutex> Lock(Value.Mutex);
		if (!Value.Initialize())
		{
			return false;
		}
		try
		{
			const size_t Bytes = Count * sizeof(Vector3);
			ReserveMetalBuffer(*Value.Compute, Value.Velocity, Bytes);
			ReserveMetalBuffer(*Value.Compute, Value.Delta, Bytes);
			ReserveMetalBuffer(*Value.Compute, Value.Output, Bytes);
			Value.Compute->Upload(Value.Velocity, Velocity, Bytes);
			Value.Compute->Upload(Value.Delta, Delta, Bytes);
			Constants P;
			P.Integer(0, static_cast<int>(Count * 3));
			Value.Compute->Dispatch(Value.Kernel, { Value.Velocity, Value.Delta, Value.Output }, P,
				static_cast<int>(Count * 3));
			Value.Compute->Download({ { Value.Output, Output, Bytes } });
			return true;
		}
		catch (const std::exception&)
		{
			Value.Compute->Finish();
			return false;
		}
	}

	bool IsFluidFlipMetalAvailable()
	{
		return IsMetalComputeAvailable();
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipMetal()
	{
		return std::make_unique<MetalFluidFlip>();
	}
}

#else

namespace Riemann
{
	bool IsFluidFlipMetalAvailable()
	{
		return false;
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipMetal()
	{
		return nullptr;
	}
}

#endif
