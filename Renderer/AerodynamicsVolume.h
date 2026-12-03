#pragma once

#include "DensityVolume.h"
#include "../Src/Fluid/AerodynamicsSimulation.h"

namespace Riemann
{
	inline bool BuildAerodynamicsDensityVolume(const AerodynamicsSimulation& Simulation, DensityVolumeDesc* Volume,
		float RelativeThreshold = 0.08f, float Extinction = 5.5f, const Vector3& Color = Vector3(0.85f, 0.89f, 0.96f))
	{
	    if (!Volume || !Simulation.IsInitialized())
		return false;
	    *Volume = DensityVolumeDesc();
	    const Riemann::AerodynamicsSimulationSettings &Settings = Simulation.GetSettings();
	    Volume->BoundsMin = Settings.BoundsMin;
	    Volume->BoundsMax = Settings.BoundsMax;
	    Volume->Resolution = Settings.Resolution;
	    Volume->AmbientDensity = Settings.AmbientDensity;
	    Volume->RelativeThreshold = RelativeThreshold;
	    if (Simulation.HasTracerField())
	    {
		Volume->Density = Simulation.GetTracerDensity();
		Volume->Tracer = true;
		if (Settings.Combustion.Rate > 0.0f)
		{
			const std::vector<float>& Heat = Simulation.GetTemperature();
			const std::vector<float>& Rate = Simulation.GetBurnRate();
			if (Heat.size() != Volume->Density.size() || Rate.size() != Heat.size())
			{
				return false;
			}
			Volume->Incandescence.resize(Heat.size());
			for (size_t I = 0; I < Heat.size(); ++I)
			{
				const float Hot = std::max(0.0f, Heat[I] - Settings.Combustion.Ignition);
				Volume->Incandescence[I] = Hot * (0.20f + 0.80f * Rate[I] / (1.0f + Rate[I]));
			}
		}
		Volume->Extinction = Extinction;
		Volume->StepScale = 0.65f;
		Volume->CompressedColor = Vector4(Color.x, Color.y, Color.z, 1);
	    }
	    else if (!Simulation.BuildDensityField(&Volume->Density))
		return false;
	    return Volume->IsValid();
	}
}
