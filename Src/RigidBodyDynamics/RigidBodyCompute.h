#pragma once

#include "MotionIntegration.h"
#include "RigidConstraintBatch.h"
#include "../Solver/SolverBackend.h"
#include "../Maths/Quaternion.h"

namespace Riemann
{
	// A round shape is the Minkowski sum of a line segment and a sphere.
	enum class RigidPrimitive : uint32_t { Round, Box, Plane };

	struct RigidPrimitiveShape
	{
		Vector3 Center = Vector3::Zero();
		float Radius = 0;
		// World half-segment, local box half-extents, or world unit plane normal.
		Vector3 Size = Vector3::Zero();
		RigidPrimitive Type = RigidPrimitive::Round;
		Quaternion Rotation = Quaternion::One();
	};

	struct RigidPrimitivePair
	{
		uint32_t A, B;
		float MaximumSeparation;
	};

	struct RigidContactWitness
	{
		Vector3 PointA;
		float Separation;
	};

	struct RigidContactPatch
	{
		Vector3 Normal;
		// An unresolved feature is refined by the general convex narrow phase.
		static constexpr uint32_t Unresolved = UINT32_MAX;
		uint32_t Count;
		// Intersecting two support quads can produce eight vertices before manifold reduction.
		RigidContactWitness Points[8];
	};

	class RigidBodyCompute : public RigidMotionCompute
	{
	public:
		static std::unique_ptr<RigidBodyCompute> Create(SolverBackend backend, DX11Compute::DX11Device* sharedDevice = nullptr);
		static std::unique_ptr<RigidBodyCompute> Create(DX11Compute::DX11Device* sharedDevice);
		void BeginFrame() { m_Statistics = RigidComputeFrameStats(); }
		const RigidComputeFrameStats& GetFrameStats() const { return m_Statistics; }
		void RecordContactWork(size_t hostTests, size_t cachedPairs, size_t witnesses)
		{
			m_Statistics.HostPairTests += hostTests;
			m_Statistics.CachedPairs += cachedPairs;
			m_Statistics.DeviceWitnesses += witnesses;
		}
		virtual void GenerateContacts(const std::vector<RigidPrimitiveShape>& shapes,
			const std::vector<RigidPrimitivePair>& pairs, std::vector<RigidContactPatch>& results) = 0;
		virtual void SolveConstraintBatches(const std::vector<RigidConstraintBatch>& batches,
			std::vector<RigidConstraintResult>& results) = 0;
	protected:
		RigidComputeFrameStats m_Statistics;
	};
}
