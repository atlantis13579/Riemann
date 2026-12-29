#include "../Core/JobSystem.h"

#include <assert.h>
#include <algorithm>
#include <cmath>
#include "MotionIntegration.h"
#include "RigidBody.h"
#include "PhysicsWorld.h"
#include "../Collision/GeometryObject.h"
#include "../Solver/NumericalODESolver.h"

// Physically Based Modeling by David Baraff
// https://www.cs.cmu.edu/~baraff/sigcourse/
// https://fgiesen.wordpress.com/2012/08/24/quaternion-differentiation/
// https://www.ashwinnarayan.com/post/how-to-integrate-quaternions/
// ----------------

namespace Riemann
{
	static Quaternion IntegrateRotation(const Quaternion& Rotation, const Vector3& AngularVelocity, float dt, bool Exact)
	{
		const float angularSpeed = AngularVelocity.Length();
		if (angularSpeed <= 1.0e-8f || dt <= 0.0f)
		{
			return Rotation;
		}
		if (!Exact)
		{
			const Quaternion derivative = 0.5f * Quaternion(0.0f, AngularVelocity) * Rotation;
			return (Rotation + derivative * dt).Unit();
		}
		Quaternion deltaRotation;
		deltaRotation.FromRotationAxis(AngularVelocity / angularSpeed, angularSpeed * dt);
		return (deltaRotation * Rotation).Unit();
	}

	static float ComputeDampingScale(float Damping, float Dt)
	{
		const float clamped = std::max(0.0f, std::min(1.0f, Damping));
		if (Dt <= 0.0f || clamped >= 1.0f)
		{
			return 1.0f;
		}
		if (clamped <= 0.0f)
		{
			return 0.0f;
		}
		return std::pow(clamped, Dt);
	}

	static Vector3 ApplyImplicitGyroscopicStep(const Quaternion& Rotation, const Matrix3& InvInertiaLocal, const Vector3& WorldAngularVelocity, float Dt)
	{
		const float scale = std::max(fabsf(InvInertiaLocal[0][0]), std::max(fabsf(InvInertiaLocal[1][1]), fabsf(InvInertiaLocal[2][2])));
		if (Dt <= 0.0f || WorldAngularVelocity.SquareLength() <= 1.0e-12f || scale <= 1.0e-20f)
		{
			return WorldAngularVelocity;
		}

		const Matrix3 scaledInvI = InvInertiaLocal * (1.0f / scale);
		const bool isDiagonal = fabsf(scaledInvI[0][1]) <= 1.0e-6f
			&& fabsf(scaledInvI[0][2]) <= 1.0e-6f
			&& fabsf(scaledInvI[1][0]) <= 1.0e-6f
			&& fabsf(scaledInvI[1][2]) <= 1.0e-6f
			&& fabsf(scaledInvI[2][0]) <= 1.0e-6f
			&& fabsf(scaledInvI[2][1]) <= 1.0e-6f;
		if (isDiagonal
			&& fabsf(scaledInvI[0][0] - scaledInvI[1][1]) <= 1.0e-6f
			&& fabsf(scaledInvI[1][1] - scaledInvI[2][2]) <= 1.0e-6f)
		{
			return WorldAngularVelocity;
		}

		const Vector3 r0 = scaledInvI.Row(0);
		const Vector3 r1 = scaledInvI.Row(1);
		const Vector3 r2 = scaledInvI.Row(2);
		const float detInv = r0.Dot(r1.Cross(r2));
		if (!std::isfinite(detInv) || fabsf(detInv) <= 1.0e-6f)
		{
			return WorldAngularVelocity;
		}

		const float invDet = 1.0f / detInv;
		const Vector3 c0 = r1.Cross(r2) * invDet;
		const Vector3 c1 = r2.Cross(r0) * invDet;
		const Vector3 c2 = r0.Cross(r1) * invDet;

		const Vector3 localW = Rotation.Conjugate() * WorldAngularVelocity;
		const Vector3 L0 = c0 * localW.x + c1 * localW.y + c2 * localW.z;
		if (localW.Cross(L0).SquareLength() * (Dt * Dt) <= 1.0e-20f)
		{
			return WorldAngularVelocity;
		}

		// Solve the Cayley Lie-Poisson gyroscopic equation in body space:
		// I * w - L0 + 0.5 * dt * (w x (I * w + L0)) = 0
		// This exactly preserves world-space angular momentum under Cayley quaternion
		// pose integration while strictly bounding rotational kinetic energy (E_next <= E_0).
		const float halfDt = 0.5f * Dt;
		Vector3 w = localW;
		for (int iter = 0; iter < 4; ++iter)
		{
			const Vector3 L = c0 * w.x + c1 * w.y + c2 * w.z;
			const Vector3 Lsum = L + L0;
			const Vector3 residual = (L - L0) + w.Cross(Lsum) * halfDt;
			const float resSq = residual.SquareLength();
			if (resSq <= 1.0e-20f)
			{
				break;
			}

			const Vector3 j0 = c0 + (w.Cross(c0) - Vector3(0.0f, Lsum.z, -Lsum.y)) * halfDt;
			const Vector3 j1 = c1 + (w.Cross(c1) - Vector3(-Lsum.z, 0.0f, Lsum.x)) * halfDt;
			const Vector3 j2 = c2 + (w.Cross(c2) - Vector3(Lsum.y, -Lsum.x, 0.0f)) * halfDt;
			const float detJ = j0.Dot(j1.Cross(j2));
			if (!std::isfinite(detJ) || fabsf(detJ) <= 1.0e-6f)
			{
				break;
			}

			const Vector3 rhs = -residual;
			const float invDetJ = 1.0f / detJ;
			const Vector3 deltaW(
				rhs.Dot(j1.Cross(j2)) * invDetJ,
				j0.Dot(rhs.Cross(j2)) * invDetJ,
				j0.Dot(j1.Cross(rhs)) * invDetJ);
			if (!std::isfinite(deltaW.x) || !std::isfinite(deltaW.y) || !std::isfinite(deltaW.z))
			{
				break;
			}

			const Vector3 candidateW = w + deltaW;
			const Vector3 candidateL = c0 * candidateW.x + c1 * candidateW.y + c2 * candidateW.z;
			const Vector3 candidateRes = (candidateL - L0) + candidateW.Cross(candidateL + L0) * halfDt;
			if (candidateRes.SquareLength() > resSq && iter > 0)
			{
				break;
			}
			w = candidateW;
		}

		return Rotation * w;
	}

	static void IntegrateBodyVelocities(RigidBodyDynamic* Body, float Dt)
	{
		assert(Body);
		if (Body->ReducedRagdoll)
		{
			return;
		}
		if (!Body->Sleeping && !Body->Freezing)
		{
			const Matrix3 R = Body->Q.ToRotationMatrix3();
			const Matrix3 invInertiaWorld = R * Body->InvInertia * R.Transpose();
			const float linearDamping = ComputeDampingScale(Body->LinearDamping, Dt);
			const float angularDamping = ComputeDampingScale(Body->AngularDamping, Dt);
			Body->V = (Body->V + Body->InvMass * Body->ExtForce * Dt) * linearDamping;
			const Vector3 dampedW = (Body->W + invInertiaWorld * Body->ExtTorque * Dt) * angularDamping;
			Body->W = ApplyImplicitGyroscopicStep(Body->Q, Body->InvInertia, dampedW, Dt);
		}

		// Consume only the forces gathered before the velocity phase. Forces applied
		// by callbacks later in the step remain queued for the next frame.
		Body->ExtForce.SetZero();
		Body->ExtTorque.SetZero();
	}

	static void IntegrateBodyPoses(RigidBodyDynamic* Body, float Dt)
	{
		assert(Body);
		if (Body->ReducedRagdoll)
		    return;
		if (Body->Sleeping || Body->Freezing)
		{
			return;
		}

		if (Body->CCDPoseResolved)
		{
			Body->X = Body->CCDTargetPosition; Body->Q = Body->CCDTargetRotation;
			Body->CCDPoseResolved = false; Body->UpdateGeometries();
			return;
		}
		const Vector3 motionVelocity = Body->HadCCDContact ? Body->CCDPreSolveVelocity : Body->V;
		const Vector3 motionAngularVelocity = Body->HadCCDContact ? Body->CCDPreSolveAngularVelocity : Body->W;
		Body->X = Body->X + motionVelocity * (Dt * Body->CCDMotionFraction);
		Body->Q = IntegrateRotation(Body->Q, motionAngularVelocity, Dt * Body->CCDMotionFraction,
			Body->mMotionType == MorionType::Continuous);

		Body->UpdateGeometries();
	}

	// static
	void MotionIntegration::Integrate(std::vector<RigidBodyDynamic*> Bodies, float Dt, uint8_t Method)
	{
		IntegrateVelocities(Bodies, Dt);
		IntegratePoses(Bodies, Dt, Method);
	}

	// static
	void MotionIntegration::IntegrateVelocities(const std::vector<RigidBodyDynamic*>& Bodies, float Dt, JobSystem* Jobs)
	{
		if (Jobs)
			Jobs->ParallelFor(Bodies.size(), 64, [&](size_t I) { IntegrateBodyVelocities(Bodies[I], Dt); });
		else
			for (RigidBodyDynamic* Body : Bodies)
				IntegrateBodyVelocities(Body, Dt);
	}

	// static
	void MotionIntegration::IntegratePoses(const std::vector<RigidBodyDynamic*>& Bodies, float Dt, uint8_t Method, JobSystem* Jobs)
	{
		const IntegrateMethod IntegrationMethod = (IntegrateMethod)(Method & 0x01);
		switch (IntegrationMethod)
		{
		case IntegrateMethod::ExplicitEuler:
		case IntegrateMethod::SymplecticEuler:
			// Forces are integrated before constraint solving for both modes. The pose
			// phase must consume the resulting constraint-corrected velocity so CCD and
			// discrete contacts describe the same motion.
			if (Jobs)
				Jobs->ParallelFor(Bodies.size(), 64, [&](size_t I) { IntegrateBodyPoses(Bodies[I], Dt); });
			else
				for (RigidBodyDynamic* Body : Bodies)
					IntegrateBodyPoses(Body, Dt);
			break;
		default:
			assert(false);
			break;
		}
	}
}
