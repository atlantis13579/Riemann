#pragma once

#include <stdint.h>

namespace Riemann
{
	// Totals for one public world tick, including all substeps and contact passes.
	struct RigidComputeFrameStats
	{
		bool DeviceBroadPhase = false, DeviceDynamics = false;
		uint64_t BroadPhasePairs = 0, DevicePairTests = 0, HostPairTests = 0, CachedPairs = 0;
		uint64_t DeviceWitnesses = 0, VelocityUpdates = 0, PoseUpdates = 0;
	};

	enum class SolverBackend : uint8_t
	{
		CPU,
		SIMD,
		ComputeShader,
		CUDA,
		Metal,
	};
}
