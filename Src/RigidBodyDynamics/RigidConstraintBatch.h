#pragma once

#include "../Maths/Vector3.h"
#include <cstdint>

namespace Riemann
{
	// Each batch solves one body pair locally. A caller must color shared-body pairs
	// or combine their results before using this operator for an island solve.
	struct RigidConstraintVelocityBody
	{
		Vector3 LinearVelocity = Vector3::Zero();
		float InverseMass = 0;
		Vector3 AngularVelocity = Vector3::Zero();
		float InverseInertia[9] = {}; // Row-major world-space matrix.
	};

	// J * velocity + Bias = 0. AccumulatedImpulse is warm-started before iterations.
	// A friction row uses +/- FrictionCoefficient * referenced normal impulse.
	struct RigidConstraintRow
	{
		Vector3 LinearA = Vector3::Zero();
		Vector3 AngularA = Vector3::Zero();
		Vector3 LinearB = Vector3::Zero();
		Vector3 AngularB = Vector3::Zero();
		float Bias = 0;
		float MinimumImpulse = 0;
		float MaximumImpulse = 0;
		float AccumulatedImpulse = 0;
		float FrictionCoefficient = 0;
		int32_t FrictionReference = -1;
	};

	struct RigidConstraintBatch
	{
		static constexpr uint32_t MaxRows = 8;
		RigidConstraintVelocityBody A, B;
		RigidConstraintRow Rows[MaxRows];
		uint32_t RowCount = 0;
		uint32_t Iterations = 1;
	};

	struct RigidConstraintResult
	{
		Vector3 LinearA, AngularA, LinearB, AngularB;
		float Impulses[RigidConstraintBatch::MaxRows];
	};
}
