#pragma once

#include <cstdint>
#include <vector>

#include "../Src/Maths/Transform.h"
#include "../Src/Maths/Vector3.h"

namespace Riemann
{
	struct FluidParticleRenderPoint
	{
		float X;
		float Y;
		float Z;
		uint32_t PackedAttr;
	};

	struct FluidRenderDesc
	{
		std::vector<FluidParticleRenderPoint> Particles;
		Transform ContainerTransform;
		Vector3 BoundsMin = Vector3(-5.0f, 0.0f, -3.0f);
		Vector3 BoundsMax = Vector3(5.0f, 6.0f, 3.0f);
		float ParticleRadius = 0.115f;
		float ParticleSpacing = 0.08f;
		float Time = 0.0f;
		Vector3 AbsorptionColor = Vector3(0.42f, 0.21f, 0.10f);
		float AbsorptionScale = 1.0f;
		float RefractionStrength = 0.036f;
		float FoamIntensity = 0.0f;
		float CausticsIntensity = 0.0f;
		bool Enabled = false;
	};
}
