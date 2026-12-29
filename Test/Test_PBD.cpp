#include "Test.h"
#include "../Src/Collision/GeometryObject.h"
#include "../Src/Deformation/Rope.h"
#include "../Src/RigidBodyDynamics/PhysicsMaterial.h"
#include "../Src/RigidBodyDynamics/PhysicsWorld.h"
#include "../Src/RigidBodyDynamics/NarrowPhase.h"
#include <fstream>
#include <iterator>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>
#include "../Src/Solver/PBDBackend.h"
#include "../Src/Solver/XPBDSolver.h"
#include "../Src/Solver/NumericalODESolver.h"
#include "../Src/Solver/NewtonRaphsonIteration.h"
#include <cmath>
#include <limits>

using namespace Riemann;

namespace Test_XPBD_Cases
{
using namespace Riemann;

namespace
{
	RigidBody* XPBDBody(PhysicsWorld& world, const Vector3& position, RigidType type, bool collision = false)
	{
		Geometry* geometry = GeometryFactory::CreateSphere(position, 0.5f);
		geometry->SetSimulationEnabled(collision);
		RigidBodyParam settings;
		settings.rigidType = type;
		settings.linearDamping = settings.angularDamping = 1.0f;
		settings.maxContactImpulse = 100000.0f;
		RigidBody* body = world.CreateRigidBody(geometry, settings);
		body->SetDefaultPhysicsMaterial(DefaultPhysicsMaterial::Ice);
		body->SetRestitution(0.0f);
		if (type == RigidType::Dynamic)
		{
			body->InvMass = 1.0f;
			body->InvInertia = Matrix3::Identity();
		}
		return body;
	}

	float ZAngle(const Quaternion& rotation)
	{
		const Vector3 axis = rotation * Vector3::UnitX();
		return std::atan2(axis.y, axis.x);
	}

	struct XPBDContactFixture
	{
		PhysicsWorld World{ PhysicsWorldParam() };
		RigidBody* Ground;
		RigidBodyDynamic* Body;
		std::vector<Geometry*> Geometries;
		ContactManifold Manifold;

		XPBDContactFixture(float depth)
		{
			RigidBodyParam fixed;
			Ground = World.CreateRigidBody(GeometryFactory::CreatePlane(Vector3::Zero(), Vector3::UnitY()), fixed);
			Ground->SetDefaultPhysicsMaterial(DefaultPhysicsMaterial::Ice);
			Ground->SetRestitution(0.0f);
			Body = XPBDBody(World, Vector3(0, 0.5f - depth, 0), RigidType::Dynamic, true)->CastDynamic();
			Body->InvInertia = Matrix3::Zero();
			Geometries = { Ground->Geometries()[0], Body->Geometries()[0] };
			Manifold.indexA = 0;
			Manifold.indexB = 1;
			Manifold.NumContactPointCount = 1;
			Contact& point = Manifold.ContactPoints[0];
			point.PositionWorldA = Vector3::Zero();
			point.PositionWorldB = Vector3(0, -depth, 0);
			point.Normal = Vector3::UnitY();
			point.PenetrationDepth = depth;
		}

		void Begin(XPBDSolver& solver, float dt)
		{
			solver.BeginStep({ Body }, dt);
			solver.PredictPoses(dt);
			solver.AddContacts(Geometries, { &Manifold });
		}
	};

	void TestXPBDContactCompliance()
	{
		for (float dt : { 0.1f, 0.05f })
		for (float compliance : { 0.0f, 0.01f })
		{
			XPBDContactFixture fixture(0.1f);
			XPBDSolverSettings settings;
			settings.PenetrationSlop = 0.0f;
			settings.ContactCompliance = compliance;
			XPBDSolver solver(settings);
			fixture.Begin(solver, dt);
			EXPECT(solver.GetContactCount() == 1);
			const float correction = 0.1f / (1.0f + compliance / (dt * dt));
			solver.SolvePositions(dt);
			EXPECT_NEAR(fixture.Body->X.y, 0.4f + correction, 1e-6f);
			EXPECT_NEAR(solver.GetContactPositionLambda(0), correction, 1e-6f);
			for (int iteration = 1; iteration < 30; ++iteration)
			    solver.SolvePositions(dt);
			// Iteration count changes convergence, not the material stiffness.
			EXPECT_NEAR(fixture.Body->X.y, 0.4f + correction, 1e-6f);
			EXPECT_NEAR(solver.GetContactPositionLambda(0), correction, 1e-6f);
			solver.ReconstructVelocities(dt);
			for (int iteration = 0; iteration < 8; ++iteration)
			    solver.SolveVelocities(dt);
			solver.EndStep(dt);
			EXPECT(fixture.Body->V.Length() < 1e-5f);
			EXPECT(fixture.Body->W.Length() < 1e-5f);
			solver.ResetState();
			EXPECT(solver.GetContactCount() == 0);
			EXPECT(solver.GetContactManifolds().empty());
		}

		XPBDContactFixture fixture(0.1f);
		XPBDSolverSettings settings;
		settings.PenetrationSlop = 0.0f;
		settings.ContactCompliance = 0.01f;
		XPBDSolver solver(settings);
		fixture.Begin(solver, 0.1f);
		solver.SolvePositions(0.1f);
		EXPECT(solver.GetContactPositionLambda(0) > 0.0f);
		fixture.Body->X.y += 0.5f;
		solver.SolvePositions(0.1f);
		EXPECT_NEAR(solver.GetContactPositionLambda(0), 0.0f, 1e-6f);
		EXPECT(fixture.Body->X.y > 0.5f);
		const Vector3 separated = fixture.Body->X;
		for (int iteration = 0; iteration < 10; ++iteration)
		    solver.SolvePositions(0.1f);
		EXPECT_SAME(fixture.Body->X, separated);
		solver.BeginStep({ fixture.Body }, 0.1f);
		EXPECT(solver.GetContactCount() == 0);
		EXPECT_NEAR(solver.GetContactPositionLambda(0), 0.0f, 1e-6f);
	}

	void TestXPBDPointCompliance()
	{
		for (float dt : { 0.1f, 0.05f })
		{
			PhysicsWorld world{ PhysicsWorldParam() };
			RigidBody* a = XPBDBody(world, Vector3::Zero(), RigidType::Static);
			RigidBody* b = XPBDBody(world, Vector3::Zero(), RigidType::Dynamic);
			PointConstraint point(a, b, Vector3::Zero());
			point.SetCompliance(0.01f, 0.0f);
			b->X.x = 0.2f;
			point.BeginStep(dt, true);
			point.SolvePosition(dt);
			const float alpha = 0.01f / (dt * dt);
			const float residual = 0.2f * alpha / (1.0f + alpha);
			EXPECT_NEAR(b->X.x, residual, 1e-6f);
			for (int iteration = 1; iteration < 30; ++iteration)
			    point.SolvePosition(dt);
			EXPECT_NEAR(b->X.x, residual, 1e-6f);
			b->V = Vector3(1, 2, 3);
			point.SolveVelocity(dt);
			EXPECT_SAME(b->V, Vector3(1, 2, 3));
			point.BeginStep(dt, true);
			point.SolvePosition(dt);
			EXPECT_NEAR(b->X.x, residual * alpha / (1.0f + alpha), 1e-6f);
		}

		PhysicsWorld world{ PhysicsWorldParam() };
		RigidBody* a = XPBDBody(world, Vector3::Zero(), RigidType::Static);
		RigidBody* b = XPBDBody(world, Vector3::Zero(), RigidType::Dynamic);
		PointConstraint point(a, b, Vector3::Zero());
		point.SetCompliance(0.01f, 0.0f);
		point.BeginStep(0.1f, true);
		b->X.x = 0.2f;
		point.SolvePosition(0.1f);
		b->X.x = 0.0f;
		point.SolvePosition(0.1f);
		// Zero geometric error still has to release the existing elastic multiplier.
		EXPECT_NEAR(b->X.x, 0.05f, 1e-6f);
		point.BeginStep(0.1f, false);
		b->X.x = 0.2f;
		point.SolvePosition(0.1f);
		EXPECT_NEAR(b->X.x, 0.0f, 1e-6f);
		point.SetCompliance(0.0f, 0.0f);
		point.BeginStep(0.1f, true);
		b->X.x = 0.2f;
		point.SolvePosition(0.1f);
		EXPECT_NEAR(b->X.x, 0.0f, 1e-6f);
	}

	void TestXPBDDistanceLimits()
	{
		PhysicsWorld world{ PhysicsWorldParam() };
		RigidBody* a = XPBDBody(world, Vector3::Zero(), RigidType::Static);
		RigidBody* b = XPBDBody(world, Vector3(2, 0, 0), RigidType::Dynamic);
		DistanceConstraint joint(a, b, a->X, b->X, 1.0f, 2.0f);
		joint.SetCompliance(0.01f, 0.0f);
		joint.BeginStep(0.1f, true);
		b->X.x = 2.4f;
		for (int iteration = 0; iteration < 20; ++iteration)
		    joint.SolvePosition(0.1f);
		EXPECT_NEAR(joint.GetCurrentDistance(), 2.2f, 1e-5f);
		b->X.x = 1.5f;
		joint.SolvePosition(0.1f);
		EXPECT(joint.GetCurrentDistance() > 1.0f && joint.GetCurrentDistance() < 2.0f);
		b->X.x = 0.6f;
		for (int iteration = 0; iteration < 20; ++iteration)
		    joint.SolvePosition(0.1f);
		EXPECT_NEAR(joint.GetCurrentDistance(), 0.8f, 1e-5f);
		joint.BeginStep(0.1f, true);
		joint.SolvePosition(0.1f);
		EXPECT_NEAR(joint.GetCurrentDistance(), 0.9f, 1e-5f);
	}

	void TestXPBDAngularAndMixedJoints()
	{
		const float dt = 0.1f;
		for (int type = 0; type < 5; ++type)
		{
			PhysicsWorld world{ PhysicsWorldParam() };
			RigidBody* a = XPBDBody(world, Vector3::Zero(), RigidType::Static);
			RigidBody* b = XPBDBody(world, Vector3::Zero(), RigidType::Dynamic);
			std::unique_ptr<PositionConstraint> joint;
			if (type == 0)
			    joint.reset(new FixedConstraint(a, b));
			if (type == 1)
			    joint.reset(new HingeConstraint(a, b, Vector3::Zero(), Vector3::UnitZ(), 0.0f, 0.0f));
			if (type == 2)
			    joint.reset(new SliderConstraint(a, b, Vector3::Zero(), Vector3::UnitX(), -1.0f, 1.0f));
			if (type == 3)
			    joint.reset(new SixDOFConstraint(a, b, Vector3::Zero(), SixDOFConstraintSettings()));
			if (type == 4)
			    joint.reset(new ConeConstraint(a, b, Vector3::Zero(), Vector3::UnitY(), Vector3::UnitY(), 0.0f));
			joint->SetCompliance(0.0f, 0.01f);
			joint->BeginStep(dt, true);
			b->X.y = 0.2f;
			b->Q.FromRotationAxis(Vector3::UnitZ(), 0.2f);
			for (int iteration = 0; iteration < 30; ++iteration)
			    joint->SolvePosition(dt);
			EXPECT_NEAR(b->X.y, 0.0f, 1e-5f);
			EXPECT_NEAR(ZAngle(b->Q), 0.1f, 2e-4f);
			joint->SetCompliance(0.0f, 0.0f);
			joint->BeginStep(dt, true);
			for (int iteration = 0; iteration < 30; ++iteration)
			    joint->SolvePosition(dt);
			EXPECT(std::abs(ZAngle(b->Q)) < 2e-4f);
		}

		for (int type = 0; type < 2; ++type)
		{
			PhysicsWorld world{ PhysicsWorldParam() };
			RigidBody* a = XPBDBody(world, Vector3::Zero(), RigidType::Static);
			RigidBody* b = XPBDBody(world, Vector3::Zero(), RigidType::Dynamic);
			std::unique_ptr<PositionConstraint> joint(type == 0
				? static_cast<PositionConstraint*>(new SliderConstraint(a, b, Vector3::Zero(), Vector3::UnitX(), -1.0f, 1.0f))
				: static_cast<PositionConstraint*>(new SixDOFConstraint(a, b, Vector3::Zero(), SixDOFConstraintSettings())));
			joint->SetCompliance(0.01f, 0.0f);
			joint->BeginStep(dt, true);
			b->X.y = 0.2f;
			b->Q.FromRotationAxis(Vector3::UnitZ(), 0.2f);
			for (int iteration = 0; iteration < 30; ++iteration)
			    joint->SolvePosition(dt);
			EXPECT_NEAR(b->X.y, 0.1f, 1e-5f);
			EXPECT(std::abs(ZAngle(b->Q)) < 2e-4f);
			b->V = Vector3::UnitY();
			b->W = Vector3::UnitZ();
			joint->SolveVelocity(dt);
			EXPECT_NEAR(b->V.y, 1.0f, 1e-5f);
			EXPECT(b->W.Length() < 1e-5f);
		}
	}

	PhysicsWorldParam XPBDWorldSettings(float contactCompliance, int iterations = 20)
	{
		PhysicsWorldParam settings;
		settings.resolutionSolver = ResolutionPhaseSolver::XPBD;
		settings.gravityAcc = Vector3(0, -10, 0);
		settings.xpbdSettings.ContactCompliance = contactCompliance;
		settings.xpbdSettings.PositionIterations = iterations;
		settings.xpbdSettings.VelocityIterations = 8;
		settings.xpbdSettings.PenetrationSlop = 0.001f;
		return settings;
	}

	void TestPBDPostSolveDepthAndSleeping()
	{
		{
			XPBDContactFixture fixture(0.1f);
			XPBDSolverSettings settings;
			settings.PenetrationSlop = 0.0f;
			settings.ContactCompliance = 0.0f;
			XPBDSolver solver(settings);
			fixture.Begin(solver, 0.1f);
			for (int iteration = 0; iteration < 10; ++iteration)
			{
				solver.SolvePositions(0.1f);
			}
			solver.ReconstructVelocities(0.1f);
			solver.SolveVelocities(0.1f);
			solver.EndStep(0.1f);
			EXPECT(!solver.GetContactManifolds().empty());
			EXPECT_NEAR(solver.GetContactManifolds()[0]->ContactPoints[0].PenetrationDepth, 0.0f, 1.0e-5f);
		}

		{
			PhysicsWorld world{ PhysicsWorldParam() };
			RigidBodyDynamic* body = XPBDBody(world, Vector3(0.0f, 2.0f, 0.0f), RigidType::Dynamic, false)->CastDynamic();
			body->SleepThreshold = 0.01f;
			body->V = Vector3::Zero();
			body->W = Vector3::Zero();
			PBDSolverSettings settings;
			settings.SleepTimeThreshold = 0.25f;
			PBDSolver solver(settings);
			const float dt = 1.0f / 60.0f;
			solver.BeginStep({ body }, dt);
			solver.PredictPoses(dt);
			solver.ReconstructVelocities(dt);
			solver.EndStep(dt);
			EXPECT(!solver.CanSleep(body));

			for (int step = 0; step < 20; ++step)
			{
				solver.BeginStep({ body }, dt);
				solver.PredictPoses(dt);
				solver.ReconstructVelocities(dt);
				solver.EndStep(dt);
			}
			EXPECT(solver.CanSleep(body));

			body->SleepThreshold = 0.0f;
			EXPECT(!solver.CanSleep(body));
		}
	}

	void TestRungeKutta4AndNewtonGuards()
	{
		NumericalODESolver::RungeKutta4 rk4(
			[](const float*, int nDof, float t, float* dv)
			{
				for (int i = 0; i < nDof; ++i)
				{
					dv[i] = t * t * t;
				}
			},
			0.0f);
		float state = 0.0f;
		rk4.Integrate(1.0f, 1, &state);
		EXPECT_NEAR(state, 0.25f, 1.0e-6f);

		const float guardedRoot = NewtonRaphson::FindRoot(
			[](float x) { return x * x + 1.0f; },
			[](float x) { return 2.0f * x; },
			0.0f,
			16);
		EXPECT(std::isfinite(guardedRoot));
		EXPECT_NEAR(guardedRoot, 0.0f, 1.0e-6f);
	}

}

void TestXPBDRigidSolver()
{
	TestXPBDContactCompliance();
	TestXPBDPointCompliance();
	TestXPBDDistanceLimits();
	TestXPBDAngularAndMixedJoints();
	TestPBDPostSolveDepthAndSleeping();
	TestRungeKutta4AndNewtonGuards();
}
}

void TestXPBDRigidSolver() { Test_XPBD_Cases::TestXPBDRigidSolver(); }
