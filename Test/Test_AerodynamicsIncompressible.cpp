#include "Test.h"
#include "../Src/Fluid/AerodynamicsSimulation.h"
#include "../Src/Fluid/AerodynamicsIncompressibleSolver.h"
#include <algorithm>
#include <cmath>
#include "../Src/Fluid/FluidBackend.h"

namespace
{
	void CheckGasReaction()
	{
		Riemann::GasCombustion Reaction;
		Reaction.Rate = 3.5f;
		float Fuel = 1.5f, Heat = Reaction.Ignition, Soot = 0.0f;
		const float Dt = 0.13f;
		EXPECT(Reaction.React(Dt, Fuel, Heat, Soot) == 0.0f);
		EXPECT(Fuel == 1.5f && Heat == Reaction.Ignition && Soot == 0.0f);
		Heat = 2.0f;
		float HalfFuel = Fuel, HalfHeat = Heat, HalfSoot = Soot;
		const float BurnRate = Reaction.React(Dt, Fuel, Heat, Soot);
		Reaction.React(Dt * 0.5f, HalfFuel, HalfHeat, HalfSoot);
		Reaction.React(Dt * 0.5f, HalfFuel, HalfHeat, HalfSoot);
		EXPECT_NEAR(Fuel, 1.5f * std::exp(-Reaction.Rate * Dt), 1.0e-6f);
		EXPECT_NEAR(Heat - 2.0f, Reaction.HeatYield * BurnRate * Dt, 1.0e-6f);
		EXPECT_NEAR(Soot, Reaction.SootYield * BurnRate * Dt, 1.0e-6f);
		EXPECT_NEAR(Fuel, HalfFuel, 1.0e-6f);
		EXPECT_NEAR(Heat, HalfHeat, 1.0e-6f);
		EXPECT_NEAR(Soot, HalfSoot, 1.0e-6f);
	}

	void CheckExpansionProjection(Riemann::FluidBackend Backend)
	{
		using namespace Riemann;
		const int N = 12;
		const float Dt = 0.01f;
		AerodynamicsSimulationSettings Settings(AerodynamicsAlgorithm::Incompressible);
		Settings.Backend = Backend;
		Settings.AllowBackendFallback = false;
		Settings.BoundsMin = Vector3::Zero();
		Settings.BoundsMax = Vector3(1.2f);
		Settings.Resolution = Vector3i(N, N, N);
		Settings.Buoyancy = 0.0f;
		Settings.TracerWeight = 0.0f;
		Settings.Vorticity = 0.0f;
		Settings.MaxTimeStep = Dt;
		Settings.PressureIterations = 160;
		Settings.Combustion.Rate = 6.0f;
		Settings.Combustion.Expansion = 1.5f;
		AerodynamicsEmitter Source;
		Source.Position = Vector3(0.65f);
		Source.Radius = 0.25f;
		Source.Velocity = Vector3::Zero();
		Source.Density = 0.0f;
		Source.Fuel = 4.0f;
		Source.Temperature = 2.0f;
		Settings.Emitters.push_back(Source);
		AerodynamicsIncompressibleSolver Solver;
		const bool Ready = Solver.Initialize(Settings);
		EXPECT(Ready);
		if (!Ready)
		{
			return;
		}
		Solver.Step(Dt);
		const std::vector<float>& Rates = Solver.GetBurnRate();
		const std::vector<Vector3>& Faces = Solver.GetVelocity();
		EXPECT(Rates.size() == N * N * N && Solver.GetFuel().size() == Rates.size());
		if (Rates.size() != N * N * N || Solver.GetFuel().size() != Rates.size())
		{
			return;
		}
		const int Center = (6 * N + 6) * N + 6;
		const float ExpectedRate = Source.Fuel * -std::expm1(-Settings.Combustion.Rate * Dt);
		EXPECT_NEAR(Rates[Center], ExpectedRate, 1.0e-5f);
		EXPECT(Solver.GetFuel()[Center] > 0.0f && Solver.GetTracerDensity()[Center] > 0.0f);
		const Vector3 Cell = Solver.GetCellSize();
		float MaxResidual = 0.0f;
		for (int Z = 1; Z < N - 1; ++Z)
		{
			for (int Y = 1; Y < N - 1; ++Y)
			{
				for (int X = 1; X < N - 1; ++X)
				{
					const int I = (Z * N + Y) * N + X;
					const float Divergence = (Faces[I].x - Faces[I - 1].x) / Cell.x
						+ (Faces[I].y - Faces[I - N].y) / Cell.y
						+ (Faces[I].z - Faces[I - N * N].z) / Cell.z;
					const float Residual = std::fabs(Divergence - Settings.Combustion.Expansion * Rates[I]);
					EXPECT(std::isfinite(Residual));
					MaxResidual = std::max(MaxResidual, Residual);
				}
			}
		}
		printf("Gas expansion (%s): expected central burn %.6g, measured %.6g, max divergence residual %.6g\n",
			Backend == FluidBackend::CPU ? "CPU" : "DirectCompute", ExpectedRate, Rates[Center], MaxResidual);
		EXPECT(MaxResidual < 1.0e-3f);
	}
}

void TestAerodynamicsIncompressible()
{
	CheckGasReaction();
	CheckExpansionProjection(Riemann::FluidBackend::CPU);
}
