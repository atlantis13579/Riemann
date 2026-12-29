#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "../Maths/Quaternion.h"
#include "../Maths/Vector3.h"
#include "FluidSimulation.h"

namespace Riemann
{
	struct FluidFlipGridParams
	{
		Vector3 BoundsMin;
		Vector3 BoundsMax;
		Vector3i Resolution;
		Vector3 CellSize;
		float RestDensity;
		float ParticleSpacing;
		float TargetParticlesPerCell;
	};

	struct FluidFlipLocalObstacle
	{
		int Type;
		float Radius;
		float Pad0;
		float Pad1;
		Vector3 Position;
		float Pad2;
		Quaternion Rotation;
		Vector3 HalfExtent;
		float Pad3;
		Vector3 LinearVelocity;
		float Pad4;
		Vector3 AngularVelocity;
		float Pad5;
	};

	struct FluidFlipImpulse
	{
		Vector3 Position;
		float Radius;
		Vector3 VelocityDelta;
		float Pad0;
	};

	struct FluidFlipStepParams
	{
		float DeltaTime;
		int Substeps;
		Vector3 LocalGravity;
		Vector3 AngularVelocity;
		Vector3 PivotLocal;
		float DynamicViscosity;
		float FlipRatio;
		float DensityCorrectionStiffness;
		float BoundaryRestitution;
		float BoundaryFriction;
		float WallAdhesion;
		float FoamDecay;
		int PressureIterations;
		bool OpenTopBoundary;
	};

	class FluidFlipGPUBackend
	{
	public:
		virtual ~FluidFlipGPUBackend() {}

		virtual bool Initialize(const FluidFlipGridParams& Params, std::string& Error) = 0;
		virtual bool UploadParticles(const std::vector<FluidParticle>& Particles, std::string& Error) = 0;
		virtual bool Step(const FluidFlipStepParams& Params,
			const std::vector<FluidFlipLocalObstacle>& Obstacles,
			const std::vector<FluidFlipImpulse>& Impulses,
			std::vector<FluidRenderParticle>& OutRenderParticles,
			std::vector<float>& OutCouplingDensity,
			std::vector<Vector3>& OutCouplingVelocity,
			Vector3i& OutCouplingResolution,
			float& OutMaxDivergence,
			std::string& Error) = 0;
		virtual bool DownloadParticles(std::vector<FluidParticle>& OutParticles, std::string& Error) = 0;
	};

	bool IsFluidFlipCUDAAvailable();
	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipCUDA();

	bool IsFluidFlipDX11Available();
	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipDX11();

	bool IsFluidFlipMetalAvailable();
	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipMetal();
}
