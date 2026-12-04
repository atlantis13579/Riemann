#include "Test.h"
#include "../Src/RigidBodyDynamics/PhysicsWorld.h"
#include "../Src/Collision/GeometryObject.h"
#include <limits>
#include <stdexcept>

namespace
{
	using namespace Riemann;
	const float Dt = 1.0f / 60.0f;
	RigidBody* Body(PhysicsWorld& World, const Vector3& Position, bool Dynamic, bool Collision = false)
	{
		RigidBodyParam P; P.rigidType = Dynamic ? RigidType::Dynamic : RigidType::Static;
		P.linearDamping = P.angularDamping = 1.0f; P.sleepThreshold = 0;
		Geometry* Shape = GeometryFactory::CreateSphere(Position, 0.5f); Shape->SetSimulationEnabled(Collision);
		RigidBody* Result = World.CreateRigidBody(Shape, P);
		if (Dynamic)
		{
		    Result->InvMass = 1;
		    Result->InvInertia = Matrix3(1, 1, 1);
		}
		return Result;
	}
	ScalarJointDrive Spring(float Target, float Limit = 1000.0f)
	{
		ScalarJointDrive Drive;
		Drive.Settings.PositionEnabled = true; Drive.Settings.Stiffness = 60; Drive.Settings.Damping = 16;
		Drive.Settings.MaxForce = Limit; Drive.TargetPosition = Target;
		return Drive;
	}
	void TestScalarDrives()
	{
		for (float InverseMass : { 1.0f, 0.1f })
		for (bool Acceleration : { false, true })
		{
			PhysicsWorld World{ PhysicsWorldParam() };
			Riemann::RigidBody* A = Body(World, Vector3::Zero(), false);
			Riemann::RigidBody* B = Body(World, Vector3::Zero(), true); B->InvMass = InverseMass;
			SliderConstraint Joint(A, B, Vector3::Zero(), Vector3::UnitX(), -10, 10);
			Riemann::ScalarJointDrive Drive = Spring(1); Drive.Settings.Acceleration = Acceleration;
			Joint.SetDrive(Drive); Joint.BeginStep(Dt, false);
			Joint.SolveVelocity(Dt);
			const float ResponseMass = Acceleration ? 1.0f : InverseMass;
			const float Expected = Dt * Drive.Settings.Stiffness * ResponseMass
				/ (1.0f + Dt * (Drive.Settings.Damping + Dt * Drive.Settings.Stiffness) * ResponseMass);
			EXPECT_NEAR(B->V.x, Expected, 1e-5f);
			for (int I = 0; I < 32; ++I)
			    Joint.SolveVelocity(Dt);
			EXPECT_NEAR(B->V.x, Expected, 1e-5f);
			// A motor has one force budget per step, regardless of solver sweeps.
			Drive.Settings.MaxForce = 6; Joint.SetDrive(Drive); Joint.BeginStep(Dt, false); B->V = Vector3::Zero();
			for (int I = 0; I < 32; ++I)
			    Joint.SolveVelocity(Dt);
			EXPECT_NEAR(Joint.GetDriveImpulse(), Drive.Settings.MaxForce * Dt, 1e-6f);
			EXPECT_NEAR(B->V.x, Drive.Settings.MaxForce * Dt * InverseMass, 1e-6f);
			Drive.Settings.PositionEnabled = false; Drive.Settings.VelocityEnabled = true;
			Drive.Settings.MaxForce = 1000; Drive.TargetVelocity = 2;
			Joint.SetDrive(Drive); Joint.BeginStep(Dt, false); B->V = Vector3::Zero(); Joint.SolveVelocity(Dt);
			EXPECT_NEAR(B->V.x, 2 * Dt * Drive.Settings.Damping * ResponseMass / (1 + Dt * Drive.Settings.Damping * ResponseMass), 1e-5f);
			Joint.BeginStep(Dt, false, false); B->V = Vector3::Zero(); Joint.SolveVelocity(Dt);
			EXPECT(B->V == Vector3::Zero());
			// Invalid tuning is rejected before replacing a working drive.
			const Riemann::ScalarJointDrive Good = Joint.GetDrive(); Drive.Settings.Damping = -1;
			bool Rejected = false;
			try
			{
			    Joint.SetDrive(Drive);
			}
			catch (const std::invalid_argument &)
			{
			    Rejected = true;
			}
			EXPECT(Rejected && Joint.GetDrive().Settings.Damping == Good.Settings.Damping);
			B->CastDynamic()->Sleep(); Joint.SetDrive(Good); EXPECT(!B->CastDynamic()->Sleeping);
		}
	}
	Vector3 AngularMomentum(RigidBody* B)
	{
		return B->X.Cross(B->V / B->InvMass) + B->GetInverseInertia_WorldSpace().Inverse() * B->W;
	}
	void TestMomentumAndLimits()
	{
		PhysicsWorld World{ PhysicsWorldParam() };
		Riemann::RigidBody* A = Body(World, Vector3::Zero(), true);
		Riemann::RigidBody* B = Body(World, Vector3(2, 0, 0), true);
		A->InvInertia = Matrix3(1, 2, 3); B->InvInertia = Matrix3(3, 1, 2);
		SliderConstraint Joint(A, B, Vector3(0, 1, 0), Vector3::UnitX(), -5, 5);
		Joint.SetDrive(Spring(1)); Joint.BeginStep(Dt, false);
		for (int I = 0; I < 32; ++I)
		    Joint.SolveVelocity(Dt);
		EXPECT((A->V + B->V).Length() < 1e-5f);
		EXPECT((AngularMomentum(A) + AngularMomentum(B)).Length() < 1e-4f);
		// An outward motor cannot override a hard travel limit.
		B->X.x += 5; A->V = B->V = A->W = B->W = Vector3::Zero();
		Joint.SetDrive(Spring(8)); Joint.BeginStep(Dt, false);
		for (int I = 0; I < 32; ++I)
		    Joint.SolveVelocity(Dt);
		const Vector3 Relative = B->V - A->V - A->W.Cross(B->X - A->X);
		EXPECT(Relative.x < 1e-4f);
	}
	void TestSlerp()
	{
		Vector3 Reference;
		for (int Variant = 0; Variant < 3; ++Variant)
		{
			PhysicsWorld World{ PhysicsWorldParam() };
			Riemann::RigidBody* A = Body(World, Vector3::Zero(), false);
			Riemann::RigidBody* B = Body(World, Vector3::Zero(), true);
			Quaternion Common = Quaternion::One();
			if (Variant == 1)
			    Common.FromRotationAxis(Vector3(2, -1, 3).Unit(), 0.7f);
			A->Q = B->Q = Common; B->InvInertia = Matrix3(1, 2, 3);
			SixDOFConstraintSettings Limits; Limits.AngularMin = Vector3(-PI); Limits.AngularMax = Vector3(PI);
			SixDOFConstraint Joint(A, B, Vector3::Zero(), Limits);
			SixDOFDriveSettings Drives; Drives.AngularMode = AngularDriveMode::Slerp; Drives.Slerp = Spring(0, 6).Settings;
			Drives.OrientationTarget.FromRotationAxis(Vector3(1, 2, 3).Unit(), 0.7f);
			if (Variant == 2)
			    Drives.OrientationTarget = -Drives.OrientationTarget;
			Joint.SetDrives(Drives); Joint.BeginStep(Dt, false);
			for (int I = 0; I < 32; ++I)
			    Joint.SolveVelocity(Dt);
			if (Variant == 0)
			    Reference = B->W;
			else
			    EXPECT((B->W - Common * Reference).Length() < 1e-4f);
			EXPECT_NEAR(AngularMomentum(B).Length(), Drives.Slerp.MaxForce * Dt, 1e-5f);
			Drives.OrientationTarget = Quaternion(0, 0, 0, 0);
			EXPECT(!Drives.IsValid());
		}
	}
}

void TestJointDrives()
{
	TestScalarDrives();
	TestMomentumAndLimits();
	TestSlerp();
}
