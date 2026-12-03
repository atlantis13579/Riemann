#pragma once

#include "MPMMath.h"
#include "../Maths/Box3.h"
#include <vector>

namespace Riemann
{
	class StaticMesh;
	struct FluidSurfaceMesh;

	struct PhaseChangeMaterial
	{
		// Temperature and specific enthalpy use the same nondimensional heat capacity.
		float MeltingPoint = 0.43f;
		float LatentHeat = 0.55f;
		float LiquidFraction(float enthalpy) const
		{
			return MPM::Clamp((enthalpy - MeltingPoint) / LatentHeat, 0, 1);
		}
		float Temperature(float enthalpy) const
		{
			return enthalpy - LatentHeat * LiquidFraction(enthalpy);
		}
	};

	class PhysicsStateRecorder;
	class PhaseChangeMPM
	{
	public:
		void CaptureState(PhysicsStateRecorder& state);
		bool Initialize(const StaticMesh& mesh, float dropHeight, float ground);
		void Step(float dt);
		bool IsSettled() const { return m_Phase == Phase::Settled; }
		bool BuildSurface(FluidSurfaceMesh& mesh) const;

	private:
		enum class Phase { Falling, Heating, Cooling, Settled };
		struct Particle
		{
			MPM::Vector Position, Velocity;
			MPM::Matrix Deformation = MPM::Matrix::Identity(), Affine;
			float Enthalpy = 0.18f;
		};
		struct Node
		{
			MPM::Vector Velocity;
			float Mass = 0, Enthalpy = 0, Heat = 0;
		};
		float AdvanceFall(float dt);
		void Substep(float dt);
		std::vector<Particle> m_Particles;
		std::vector<Node> m_Grid;
		std::vector<int> m_ActiveNodes;
		Phase m_Phase = Phase::Falling;
		float m_LiquidFraction = 0;
		float m_RestTime = 0;
		Vector3 m_Origin;
		Vector3i m_Size;
		float m_Ground = 0;
		PhaseChangeMaterial m_Material;
	};
}
