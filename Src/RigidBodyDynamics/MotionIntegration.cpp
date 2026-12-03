#include "../Core/JobSystem.h"

#include <assert.h>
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

	static void IntegrateBodyVelocities(RigidBodyDynamic* Body, float Dt)
	{
		assert(Body);
		if (Body->ReducedRagdoll)
		    return;
		if (!Body->Sleeping && !Body->Freezing)
		{
			Matrix3 R = Body->Q.ToRotationMatrix3();
			Matrix3 invInertiaWorld = R * Body->InvInertia * R.Transpose();
			float LinearDamping = 1.0f - (1.0f - Body->LinearDamping) * Dt;
			float AngularDamping = 1.0f - (1.0f - Body->AngularDamping) * Dt;
			Body->V = (Body->V + Body->InvMass * Body->ExtForce * Dt) * LinearDamping;
			Body->W = (Body->W + invInertiaWorld * Body->ExtTorque * Dt) * AngularDamping;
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
