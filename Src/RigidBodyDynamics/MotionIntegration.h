#pragma once

#include <stdint.h>
#include <memory>
#include <vector>

namespace Riemann
{
	class RigidBodyDynamic;
	class JobSystem;

	namespace DX11Compute { class DX11Device; }

	class RigidMotionCompute
	{
	public:
		virtual ~RigidMotionCompute() = default;
		virtual void IntegrateVelocities(const std::vector<RigidBodyDynamic*>& bodies, float dt) = 0;
		virtual void IntegratePoses(const std::vector<RigidBodyDynamic*>& bodies, float dt) = 0;
		static std::unique_ptr<RigidMotionCompute> Create(DX11Compute::DX11Device* sharedDevice);
	};

	class MotionIntegration
	{
	public:
		static void Integrate(std::vector<RigidBodyDynamic*> Bodies, float Dt, uint8_t Method);
		static void IntegrateVelocities(const std::vector<RigidBodyDynamic*>& Bodies, float Dt, JobSystem* Jobs = nullptr);
		static void IntegratePoses(const std::vector<RigidBodyDynamic*>& Bodies, float Dt, uint8_t Method, JobSystem* Jobs = nullptr);
	};
}
