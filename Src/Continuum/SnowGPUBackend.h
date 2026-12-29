#pragma once

#include "SnowSimulation.h"

namespace Riemann
{
	struct SnowSubstepParams
	{
		SnowCapsule Capsule;
		float Dt = 0.0f;
	};

	class SnowGPUBackend
	{
	public:
		virtual ~SnowGPUBackend()
		{
		}
		virtual bool StepBatch(const SnowSettings& Settings, const std::vector<SnowSubstepParams>& Substeps,
			std::vector<SnowParticle>& Particles, bool& UploadDirty, std::string& Error) = 0;
	};
	bool IsSnowCUDAAvailable();
	std::unique_ptr<SnowGPUBackend> CreateSnowCUDA();
	std::unique_ptr<SnowGPUBackend> CreateSnowDX11();
	std::unique_ptr<SnowGPUBackend> CreateSnowMetal();
	bool IsSnowGPUBackendAvailable(SnowBackend Backend);
}
