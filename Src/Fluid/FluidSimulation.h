#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "../Maths/Quaternion.h"
#include "../Maths/Transform.h"
#include "../Maths/Vector3.h"
#include "FluidBackend.h"

namespace Riemann
{
	class PhysicsStateRecorder;
	class FluidFlipGPUBackend;

	struct FluidSimulationSettings
	{
		FluidSimulationSettings();

		FluidSimulationMethod Method;
		FluidBackend Backend;
		bool AllowBackendFallback;
		Vector3 BoundsMin;
		Vector3 BoundsMax;
		Vector3i Resolution;
		Vector3 Gravity;
		float RestDensity;
		float DynamicViscosity;
		float PressureStiffness;
		float ParticleSpacing;
		float SmoothingRadius;
		float BoundaryRestitution;
		float BoundaryFriction;
		bool OpenTopBoundary;
		float MaxTimeStep;
		int MaxSubsteps;
		int PressureIterations;
		float FlipRatio;
		float DensityCorrectionStiffness;
		float WallAdhesion;
		float FoamDecay;
	};

	struct FluidParticle
	{
		FluidParticle();
		FluidParticle(const Vector3& InPosition, const Vector3& InVelocity, float InMass);

		Vector3 Position;
		Vector3 Velocity;
		Vector3 Acceleration;
		float Mass;
		float Density;
		float Pressure;
		float Foam;
		float DensityRatio;
	};

	struct FluidRenderParticle
	{
		float X;
		float Y;
		float Z;
		uint32_t PackedAttr;
	};

	struct FluidRigidObstacle
	{
		enum ShapeType : int
		{
			Box = 0,
			Sphere = 1,
		};

		FluidRigidObstacle();

		ShapeType Type;
		Vector3 Position;
		Quaternion Rotation;
		Vector3 HalfExtent;
		Vector3 LinearVelocity;
		Vector3 AngularVelocity;
		float Radius;
	};

	// Hybrid PIC/FLIP incompressible fluid simulator with geometric multigrid
	// pressure projection (MGPCG), free-surface velocity extrapolation, two-way
	// rigid obstacle coupling, container sloshing inertia, and foam tracking.
	class FluidSimulation
	{
	public:
		FluidSimulation();
		explicit FluidSimulation(const FluidSimulationSettings& Settings);
		~FluidSimulation();

		bool Initialize(const FluidSimulationSettings& Settings);
		void CaptureState(PhysicsStateRecorder& state);
		void Reset();
		bool SetMethod(FluidSimulationMethod Method, bool PreserveState = true);
		void Step(float DeltaTime);

		void AddFluidBox(const Vector3& Min, const Vector3& Max,
			const Vector3& InitialVelocity = Vector3::Zero());
		void AddFluidSphere(const Vector3& Center, float Radius,
			const Vector3& InitialVelocity = Vector3::Zero());
		bool ApplyImpulse(const Vector3& Position, float Radius, const Vector3& Impulse);
		bool SetContainerTransform(const Transform& ContainerTransform);
		void SetRigidObstacles(const std::vector<FluidRigidObstacle>& Obstacles);

		float SampleDensity(const Vector3& Position) const;
		Vector3 SampleVelocity(const Vector3& Position) const;
		float GetTotalMass() const;
		float GetMaxDivergence() const;
		bool BuildDensityField(std::vector<float>* DensityField) const;
		bool BuildRenderParticles(std::vector<FluidRenderParticle>* OutParticles) const;

		bool IsInitialized() const { return m_Initialized; }
		FluidSimulationMethod GetMethod() const { return m_Settings.Method; }
		FluidBackend GetBackend() const { return m_BackendResult.Backend; }
		FluidBackend GetRequestedBackend() const { return m_BackendResult.RequestedBackend; }
		bool UsedBackendFallback() const { return m_BackendResult.UsedFallback; }
		const FluidSimulationSettings& GetSettings() const { return m_Settings; }
		FluidSimulationSettings& GetMutableSettings() { return m_Settings; }
		const Vector3& GetCellSize() const { return m_CellSize; }
		const Transform& GetContainerTransform() const { return m_ContainerTransform; }
		const std::vector<float>& GetGridDensity() const { return m_CouplingDensity; }
		const std::vector<Vector3>& GetGridVelocity() const { return m_CouplingVelocity; }
		const std::vector<FluidParticle>& GetParticles() const;
		size_t GetParticleCount() const { return m_ParticleCount; }
		float GetLastSolveMilliseconds() const { return m_LastSolveMilliseconds; }
		const std::string& GetBackendError() const { return m_BackendError; }

		static uint32_t PackParticleAttributes(float Foam, float DensityRatio);

	private:
		struct LocalObstacle
		{
			int Type;
			Vector3 Position;
			Quaternion Rotation;
			Vector3 HalfExtent;
			Vector3 LinearVelocity;
			Vector3 AngularVelocity;
			float Radius;
		};

		struct PendingLocalImpulse
		{
			Vector3 Position;
			Vector3 VelocityDelta;
			float Radius;
		};

		struct MultigridLevel
		{
			Vector3i Resolution;
			Vector3 CellSize;
			std::vector<uint8_t> CellType;
			std::vector<float> Pressure;
			std::vector<float> Rhs;
			std::vector<float> Residual;
		};

		int CellIndex(int X, int Y, int Z) const;
		int UFaceIndex(int X, int Y, int Z) const;
		int VFaceIndex(int X, int Y, int Z) const;
		int WFaceIndex(int X, int Y, int Z) const;

		float SampleLocalDensity(const Vector3& Position) const;
		Vector3 SampleLocalVelocity(const Vector3& Position) const;
		float SampleMACU(const std::vector<float>& Field, const Vector3& LocalPos) const;
		float SampleMACV(const std::vector<float>& Field, const Vector3& LocalPos) const;
		float SampleMACW(const std::vector<float>& Field, const Vector3& LocalPos) const;
		Vector3 SampleMACVelocityAt(const std::vector<float>& U, const std::vector<float>& V,
			const std::vector<float>& W, const Vector3& LocalPos) const;
		float SampleCellScalar(const std::vector<float>& Field, const Vector3i& Resolution,
			const Vector3& LocalPos) const;
		Vector3 SampleCellVector(const std::vector<Vector3>& Field, const Vector3i& Resolution,
			const Vector3& LocalPos) const;

		void BuildLocalObstacles(std::vector<LocalObstacle>* OutObstacles) const;
		float EvaluateObstacleSDF(const LocalObstacle& Obstacle, const Vector3& Point,
			Vector3* OutNormal, Vector3* OutSurfaceVelocity) const;

		void SetupGPUBackend();
		void SyncParticlesToGPU();
		void SyncParticlesFromGPU() const;
		void RebuildCouplingGridFromCPU();
		void RebuildRenderParticlesFromCPU();

		void StepFlipCPU(float DeltaTime, const Vector3& AngularVelocity,
			const Vector3& DeltaAngularVelocity, const Vector3& LinearAcceleration,
			const std::vector<LocalObstacle>& Obstacles);
		void TransferParticlesToGridCPU();
		void ApplyForcesAndBoundariesCPU(float DeltaTime, const Vector3& LocalGravity,
			const std::vector<LocalObstacle>& Obstacles);
		void SolvePressureMGPCGCPU(float DeltaTime);
		void BuildMultigridHierarchyCPU();
		void ApplyFineLaplacianCPU(const std::vector<float>& Input, std::vector<float>& Output) const;
		void SmoothRedBlackCPU(int LevelIndex, int Iterations, bool ReverseOrder);
		void ApplyVCyclePreconditionerCPU(const std::vector<float>& FineRhs, std::vector<float>& OutSolution);
		void ProjectVelocitiesCPU();
		void ExtrapolateVelocitiesCPU(int Layers);
		void TransferGridToParticlesAndAdvectCPU(float DeltaTime, const Vector3& LocalGravity,
			const std::vector<LocalObstacle>& Obstacles);

		FluidSimulationSettings m_Settings;
		Vector3 m_CellSize;
		Transform m_ContainerTransform;
		Transform m_PreviousContainerTransform;
		Vector3 m_PendingAngularDelta;
		Vector3 m_PendingLinearDelta;
		Vector3 m_PreviousAngularVelocity;
		Vector3 m_PreviousLinearVelocity;
		bool m_HasPreviousContainerTransform;
		bool m_Initialized;
		float m_TimeRemainder;
		float m_TargetParticlesPerCell;
		float m_LastMaxDivergence;
		float m_LastSolveMilliseconds;
		mutable size_t m_ParticleCount;
		FluidBackendResult m_BackendResult;
		std::string m_BackendError;

		mutable std::vector<FluidParticle> m_Particles;
		std::vector<FluidRenderParticle> m_RenderParticles;
		std::vector<FluidRigidObstacle> m_RigidObstacles;
		std::vector<PendingLocalImpulse> m_PendingImpulses;

		// Staggered MAC grid buffers (CPU path)
		std::vector<float> m_U;
		std::vector<float> m_V;
		std::vector<float> m_W;
		std::vector<float> m_OldU;
		std::vector<float> m_OldV;
		std::vector<float> m_OldW;
		std::vector<float> m_WeightU;
		std::vector<float> m_WeightV;
		std::vector<float> m_WeightW;
		std::vector<uint8_t> m_ValidU;
		std::vector<uint8_t> m_ValidV;
		std::vector<uint8_t> m_ValidW;
		std::vector<uint8_t> m_ValidScratch;
		std::vector<float> m_VelocityScratch;
		std::vector<uint8_t> m_CellType;
		std::vector<float> m_CellDensity;
		std::vector<float> m_Divergence;
		std::vector<float> m_Pressure;
		std::vector<float> m_CgResidual;
		std::vector<float> m_CgPreconditioned;
		std::vector<float> m_CgSearch;
		std::vector<float> m_CgProduct;
		std::vector<MultigridLevel> m_MultigridLevels;

		// Downsampled or matching coupling grid used by FluidRigidCoupling and ray queries
		Vector3i m_CouplingResolution;
		std::vector<float> m_CouplingDensity;
		std::vector<Vector3> m_CouplingVelocity;

		// Optional GPU FLIP backend (CUDA, DirectCompute, or Metal)
		std::unique_ptr<FluidFlipGPUBackend> m_GPUBackend;
		bool m_GPUParticlesDirty;
		mutable bool m_CPUParticlesStale;
	};
}
