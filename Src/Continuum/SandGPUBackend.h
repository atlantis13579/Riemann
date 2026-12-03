#pragma once

#include "SandSimulation.h"

namespace Riemann
{
	class SandGPUBackend
	{
	public:
		virtual ~SandGPUBackend() = default;
		virtual bool Relax(std::vector<float>& Heights, const std::vector<float>& Limits,
			std::vector<float>& Moisture, int Resolution, float Slope, float Rate, float Seepage,
			int Iterations, std::string& Error) = 0;
	};
	std::unique_ptr<SandGPUBackend> CreateSandCUDA();
	std::unique_ptr<SandGPUBackend> CreateSandDX11();
	std::unique_ptr<SandGPUBackend> CreateSandMetal();
	bool IsSandGPUBackendAvailable(SnowBackend Backend);
}
