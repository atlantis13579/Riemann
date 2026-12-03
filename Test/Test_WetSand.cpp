#include "Test.h"
#include "../Src/Continuum/SandSimulation.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>

using namespace Riemann;

void TestWetSandBackends()
{
	SandSimulation showcase;
	showcase.Reset();
	const std::vector<float> showcaseInitial = showcase.GetHeights();
	for (int step = 0; step < 60; ++step)
	{
		showcase.Step(1.0f / 60.0f);
	}
	const int showcaseTrail = 27 * showcase.GetResolution() + 41;
	std::printf("Default sand sweep: capsule x=%g, wet rut %g -> %g\n",
		showcase.GetCapsule().Center.x, showcaseInitial[showcaseTrail], showcase.GetHeights()[showcaseTrail]);
	EXPECT(showcase.GetCapsule().Center.x > 1.7f);
	EXPECT(showcaseInitial[showcaseTrail] - showcase.GetHeights()[showcaseTrail] > 0.2f);
	SandSimulation slope;
	slope.Reset();
	slope.GetCapsule().Enabled = false;
	const std::vector<float> slopeInitial = slope.GetHeights();
	for (int step = 0; step < 60; ++step)
	{
		slope.Step(1.0f / 60.0f);
	}
	float slopeChange = 0;
	for (size_t i = 0; i < slopeInitial.size(); ++i)
	{
		slopeChange = std::max(slopeChange, std::abs(slopeInitial[i] - slope.GetHeights()[i]));
	}
	std::printf("Wet slope collapse change=%g\n", slopeChange);
	EXPECT(slopeChange > 0.02f);
	SandSimulation mud;
	mud.Reset();
	mud.GetCapsule().Center = MPM::Vector(1.0f, 2.05f, -0.6f);
	mud.SetCapsuleTarget(1.0f, -0.6f);
	const int wetTrail = 27 * mud.GetResolution() + 40;
	const float wetTrailInitial = mud.GetHeights()[wetTrail];
	for (int step = 0; step < 24; ++step)
	{
		mud.SetCapsuleTarget(1.0f + 0.05f * step, -0.6f);
		mud.Step(1.0f / 60.0f);
	}
	std::printf("Mud trail height: %g -> %g\n", wetTrailInitial, mud.GetHeights()[wetTrail]);
	EXPECT(wetTrailInitial - mud.GetHeights()[wetTrail] > 0.3f);
	SandSimulation reference;
	reference.Reset();
	const double initialWater = std::accumulate(reference.GetMoisture().begin(), reference.GetMoisture().end(), 0.0);
	const double initialSand = reference.GetVolume();
	const std::vector<float> initialHeights = reference.GetHeights();
	const std::vector<float> initialMoisture = reference.GetMoisture();
	for (int step = 0; step < 24; ++step)
	{
		reference.SetCapsuleTarget(-2.0f + 0.06f * step, -0.3f);
		reference.Step(1.0f / 60.0f);
	}
	const double finalWater = std::accumulate(reference.GetMoisture().begin(), reference.GetMoisture().end(), 0.0);
	float maximumSandChange = 0, maximumWaterChange = 0;
	for (size_t i = 0; i < initialHeights.size(); ++i)
	{
		maximumSandChange = std::max(maximumSandChange, std::abs(initialHeights[i] - reference.GetHeights()[i]));
		maximumWaterChange = std::max(maximumWaterChange, std::abs(initialMoisture[i] - reference.GetMoisture()[i]));
	}
	std::printf("Wet sand changes: height=%g moisture=%g\n", maximumSandChange, maximumWaterChange);
	EXPECT(maximumSandChange > 0.2f);
	EXPECT(maximumWaterChange > 0.1f);
	const int trail = 29 * reference.GetResolution() + 22;
	std::printf("Capsule trail height: %g -> %g\n", initialHeights[trail], reference.GetHeights()[trail]);
	EXPECT(initialHeights[trail] - reference.GetHeights()[trail] > 0.1f);
	EXPECT(std::abs(finalWater - initialWater) < 0.01);
	EXPECT(std::abs(reference.GetVolume() - initialSand) < 0.01);
	for (float moisture : reference.GetMoisture())
	{
		EXPECT(std::isfinite(moisture) && moisture >= -1.0e-5f && moisture <= 1.00001f);
	}
	for (SnowBackend backend : {SnowBackend::CUDA, SnowBackend::ComputeShader, SnowBackend::Metal})
	{
		if (!SandSimulation::IsBackendAvailable(backend))
		{
			continue;
		}
		SandSimulation actual;
		actual.Reset();
		EXPECT(actual.SetBackend(backend));
		for (int step = 0; step < 24; ++step)
		{
			actual.SetCapsuleTarget(-2.0f + 0.06f * step, -0.3f);
			actual.Step(1.0f / 60.0f);
		}
		EXPECT(actual.GetBackend() == backend);
		float heightError = 0, waterError = 0;
		for (size_t i = 0; i < actual.GetHeights().size(); ++i)
		{
			heightError = std::max(heightError, std::abs(actual.GetHeights()[i] - reference.GetHeights()[i]));
			waterError = std::max(waterError, std::abs(actual.GetMoisture()[i] - reference.GetMoisture()[i]));
		}
		std::printf("Wet sand backend=%d height error=%g moisture error=%g\n",
			static_cast<int>(backend), heightError, waterError);
		EXPECT(heightError < 0.002f);
		EXPECT(waterError < 0.0002f);
	}
	SandSimulation detailedReference;
	detailedReference.Reset(SnowQuality::High);
	detailedReference.GetSettings().Viscosity = 3.0f;
	detailedReference.GetSettings().Seepage = 0.125f;
	const double detailedWater = std::accumulate(detailedReference.GetMoisture().begin(),
		detailedReference.GetMoisture().end(), 0.0);
	for (int step = 0; step < 12; ++step)
	{
		detailedReference.SetCapsuleTarget(-2.2f + 0.05f * step, 0.4f);
		detailedReference.Step(1.0f / 60.0f);
	}
	const double detailedWaterAfter = std::accumulate(detailedReference.GetMoisture().begin(),
		detailedReference.GetMoisture().end(), 0.0);
	EXPECT(std::abs(detailedWaterAfter - detailedWater) < 0.03);
	for (SnowBackend backend : {SnowBackend::CUDA, SnowBackend::ComputeShader, SnowBackend::Metal})
	{
		if (!SandSimulation::IsBackendAvailable(backend))
		{
			continue;
		}
		SandSimulation detailedActual;
		detailedActual.Reset(SnowQuality::High);
		detailedActual.GetSettings().Viscosity = 3.0f;
		detailedActual.GetSettings().Seepage = 0.125f;
		EXPECT(detailedActual.SetBackend(backend));
		for (int step = 0; step < 12; ++step)
		{
			detailedActual.SetCapsuleTarget(-2.2f + 0.05f * step, 0.4f);
			detailedActual.Step(1.0f / 60.0f);
		}
		EXPECT(detailedActual.GetBackend() == backend);
		float heightError = 0, waterError = 0;
		for (size_t i = 0; i < detailedActual.GetHeights().size(); ++i)
		{
			heightError = std::max(heightError,
				std::abs(detailedActual.GetHeights()[i] - detailedReference.GetHeights()[i]));
			waterError = std::max(waterError,
				std::abs(detailedActual.GetMoisture()[i] - detailedReference.GetMoisture()[i]));
		}
		std::printf("Detailed wet sand backend=%d height error=%g moisture error=%g\n",
			static_cast<int>(backend), heightError, waterError);
		EXPECT(heightError < 0.003f);
		EXPECT(waterError < 0.0003f);
	}
}
