#pragma once

#include "MPMMath.h"
#include "../Maths/Box3.h"
#include <vector>
#include <memory>
#include <string>

namespace Riemann
{
	class StaticMesh;
	struct FluidSurfaceMesh;

	struct PhaseChangeMaterial
	{
		// Temperature and specific enthalpy use the same nondimensional heat capacity.
		float MeltingPoint = 0.43f;
		float LatentHeat = 0.55f;
		RIEMANN_MPM_HD float LiquidFraction(float enthalpy) const
		{
			return MPM::Clamp((enthalpy - MeltingPoint) / LatentHeat, 0, 1);
		}
		RIEMANN_MPM_HD float Temperature(float enthalpy) const
		{
			return enthalpy - LatentHeat * LiquidFraction(enthalpy);
		}
	};

	enum class PhaseChangeBackend { CPU, CUDA, ComputeShader, Metal };
	enum class PhaseChangePhase { Falling, Heating, Cooling, Settled };
	struct PhaseChangeParticle
	{
		MPM::Vector Position, Velocity;
		MPM::Matrix Deformation = MPM::Matrix::Identity(), Affine;
		float Enthalpy = 0.18f;
	};

	class PhysicsStateRecorder;
	class PhaseChangeGPUBackend;
	class PhaseChangeMPM
	{
	public:
		bool SetBackend(PhaseChangeBackend backend);
		static bool IsBackendAvailable(PhaseChangeBackend backend);
		PhaseChangeBackend GetBackend() const { return m_Backend; }
		const std::string& GetBackendError() const { return m_BackendError; }
		const std::vector<PhaseChangeParticle>& GetParticles() const { return m_Particles; }
		PhaseChangePhase GetPhase() const { return m_Phase; }
		float GetLiquidFraction() const { return m_LiquidFraction; }
		void CaptureState(PhysicsStateRecorder& state);
		bool Initialize(const StaticMesh& mesh, float dropHeight, float ground, float cellSize = 0.08f);
		void Step(float dt);
		bool IsSettled() const { return m_Phase == Phase::Settled; }
		bool BuildSurface(FluidSurfaceMesh& mesh) const;

	private:
		using Phase = PhaseChangePhase;
		using Particle = PhaseChangeParticle;
		struct Node
		{
			MPM::Vector Velocity;
			float Mass = 0, Enthalpy = 0, Heat = 0;
		};
		float AdvanceFall(float dt);
		void Substep(float dt);
		void UpdatePhase(float dt, float totalLiquid, float maxSpeedSquared);
		std::vector<Particle> m_Particles;
		std::vector<Node> m_Grid;
		std::vector<int> m_ActiveNodes;
		Phase m_Phase = Phase::Falling;
		float m_LiquidFraction = 0;
		float m_RestTime = 0;
		Vector3 m_Origin;
		Vector3i m_Size;
		float m_Ground = 0;
		float m_CellSize = 0.08f;
		PhaseChangeMaterial m_Material;
		PhaseChangeBackend m_Backend = PhaseChangeBackend::CPU;
		std::shared_ptr<PhaseChangeGPUBackend> m_GPU;
		std::string m_BackendError;
	};
}
