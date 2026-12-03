#include "Test.h"
#include "../Src/RigidBodyDynamics/PhysicsWorld.h"
#include "../Src/RigidBodyDynamics/RigidBodyCompute.h"
#include "../Src/RigidBodyDynamics/MotionIntegration.h"
#include "../Src/Collision/GeometryObject.h"
#include "../Src/Collision/GeometryQuery.h"
#include "../Src/CollisionPrimitive/Capsule3.h"
#include "../Src/CollisionPrimitive/TriangleMesh.h"
#include "../Src/CollisionPrimitive/HeightField3.h"
#include "../Src/CollisionPrimitive/DistanceFieldShape.h"
#include <memory>
#include <stdexcept>

namespace
{
	using namespace Riemann;
	RigidBodyDynamic* Ball(PhysicsWorld& World, Vector3 Position, Vector3 Velocity, bool Continuous = true, float Bounce = 1)
	{
		RigidBodyParam P; P.rigidType = RigidType::Dynamic; P.motionType = Continuous ? MorionType::Continuous : MorionType::Discrete;
		P.linearVelocity = Velocity; P.linearDamping = P.angularDamping = 1; P.sleepThreshold = 0;
		Riemann::RigidBodyDynamic* B = World.CreateRigidBody(GeometryFactory::CreateSphere(Position, 0.5f), P)->CastDynamic();
		B->InvMass = 1; B->InvInertia = Matrix3(10, 10, 10); B->SetRestitution(Bounce); B->SetFriction(0, 0); return B;
	}
	RigidBody* Wall(PhysicsWorld& World, Vector3 Position, Vector3 Normal)
	{
		RigidBodyParam P; P.rigidType = RigidType::Static;
		Riemann::RigidBody* B = World.CreateRigidBody(GeometryFactory::CreatePlane(Position, Normal), P); B->SetRestitution(0); B->SetFriction(0, 0); return B;
	}
	PhysicsWorldParam Parameters(ResolutionPhaseSolver Solver = ResolutionPhaseSolver::SequentialImpulse, SolverBackend Backend = SolverBackend::CPU)
	{
		PhysicsWorldParam P; P.ccdContinuation.Enabled = true; P.resolutionSolver = Solver; P.solverBackend = Backend;
		P.allowBackendFallback = false; P.pbdSettings.Backend = Backend; P.xpbdSettings.Backend = Backend;
		return P;
	}
	void TestMultipleImpacts()
	{
		for (Riemann::ResolutionPhaseSolver Solver : { ResolutionPhaseSolver::SequentialImpulse, ResolutionPhaseSolver::LCPGlobal, ResolutionPhaseSolver::PBD, ResolutionPhaseSolver::XPBD })
		for (Riemann::SolverBackend Backend : { SolverBackend::CPU, SolverBackend::SIMD, SolverBackend::ComputeShader, SolverBackend::CUDA })
		{
		    if (!PhysicsWorld::IsSolverBackendAvailable(Solver, Backend))
			continue;
		    PhysicsWorld World(Parameters(Solver, Backend));
		    Wall(World, Vector3::Zero(), Vector3::UnitX());
		    Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
		    Riemann::RigidBodyDynamic *B = Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 0));
		    World.Simulate(0.2f);
		    printf("CCD bounce solver=%d backend=%d x=%f vx=%f impacts=%d\n", (int)Solver, (int)Backend, B->X.x, B->V.x, World.GetLastCCDHitCount());
		    EXPECT_NEAR(B->X.x, 7, 0.01f);
		    EXPECT_NEAR(B->V.x, 100, 0.01f);
		    EXPECT(World.GetLastCCDHitCount() == 2);
		    EXPECT(World.GetLastCCDContinuationStats().ClampedBodyCount == 0);
		    EXPECT(!B->CCDPoseResolved);
		    EXPECT(B->CCDMotionFraction < 0.25f);
		    World.Simulate(0.02f);
		    EXPECT_NEAR(B->X.x, 9, 0.01f);
		    Riemann::CCDContinuationSettings Legacy = World.GetCCDContinuationSettings();
		    Legacy.Enabled = false;
		    World.SetCCDContinuationSettings(Legacy);
		    B->X = Vector3(5, 0, 0);
		    B->V = Vector3(100, 0, 0);
		    B->UpdateGeometries();
		    World.Simulate(0.2f);
		    EXPECT_NEAR(B->X.x, 9.5f, 0.01f);
		    EXPECT_NEAR(B->V.x, 0, 0.01f);
		    EXPECT(World.GetLastCCDHitCount() == 1 && World.GetLastCCDContinuationStats().ImpactCount == 0);

		}
		PhysicsWorld World(Parameters());
		Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
		Riemann::RigidBodyDynamic* B = Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 20), true, 0); World.Simulate(0.1f);
		EXPECT_NEAR(B->X.x, 9.5f, 0.01f); EXPECT_NEAR(B->X.z, 2, 0.01f);
		EXPECT_NEAR(B->V.z, 20, 0.001f); EXPECT(World.GetLastCCDContinuationStats().ClampedBodyCount == 0);
		// Zero-time contact must block approach without consuming the tangential interval.
		B->X = Vector3(9.5f, 0, 0); B->V = Vector3(100, 0, 20); B->UpdateGeometries(); World.Simulate(0.1f);
		EXPECT_NEAR(B->X.x, 9.5f, 0.01f); EXPECT_NEAR(B->X.z, 2, 0.01f);
	}
	void TestDynamicChain()
	{
		for (bool Reverse : { false, true })
		{
			PhysicsWorld World(Parameters()); RigidBodyDynamic* B[3];
			for (int I = 0; I < 3; ++I)
			{
				const int Index = Reverse ? 2 - I : I;
				B[Index] = Ball(World, Vector3(float(Index * 3), 0, 0), Vector3(Index == 0 ? 100.0f : 0, 0, 0), Index == 0);
			}
			B[2]->Sleeping = true;
			World.Simulate(0.1f);
			printf("CCD chain reverse=%d positions=(%f,%f,%f) velocities=(%f,%f,%f) hits=%d\n", Reverse,
				B[0]->X.x, B[1]->X.x, B[2]->X.x, B[0]->V.x, B[1]->V.x, B[2]->V.x, World.GetLastCCDHitCount());
			EXPECT_NEAR(B[0]->X.x, 2, 0.02f); EXPECT_NEAR(B[1]->X.x, 5, 0.02f); EXPECT_NEAR(B[2]->X.x, 12, 0.02f);
			EXPECT_NEAR(B[0]->V.x + B[1]->V.x + B[2]->V.x, 100, 0.01f);
			EXPECT_NEAR(B[0]->V.SquareLength() + B[1]->V.SquareLength() + B[2]->V.SquareLength(), 10000, 2);
			EXPECT(!B[2]->Sleeping && B[1]->HadCCDContact && B[2]->HadCCDContact);
			EXPECT(B[1]->mMotionType == MorionType::Discrete && B[2]->mMotionType == MorionType::Discrete);
		}
		// A stationary continuous target must still sweep a moving discrete source.
		PhysicsWorld World(Parameters());
		Riemann::RigidBodyDynamic* Target = Ball(World, Vector3::Zero(), Vector3::Zero());
		Riemann::RigidBodyDynamic* Source = Ball(World, Vector3(-3, 0, 0), Vector3(100, 0, 0), false);
		World.Simulate(0.1f); EXPECT_NEAR(Target->X.x, 8, 0.02f); EXPECT_NEAR(Source->X.x, -1, 0.02f);
	}
	void TestCornerAndBudget()
	{
		PhysicsWorld World(Parameters());
		Wall(World, Vector3(10, 0, 0), -Vector3::UnitX()); Wall(World, Vector3(0, 0, 10), -Vector3::UnitZ());
		Riemann::RigidBodyDynamic* B = Ball(World, Vector3(5, 0, 5), Vector3(100, 0, 100)); World.Simulate(0.1f);
		EXPECT_NEAR(B->X.x, 4, 0.01f); EXPECT_NEAR(B->X.z, 4, 0.01f); EXPECT(World.GetLastCCDHitCount() == 2);
		Riemann::PhysicsWorldParam P = Parameters(); P.ccdContinuation.MaxPasses = 1; PhysicsWorld Limited(P);
		Wall(Limited, Vector3::Zero(), Vector3::UnitX()); Wall(Limited, Vector3(10, 0, 0), -Vector3::UnitX());
		Riemann::RigidBodyDynamic* Fast = Ball(Limited, Vector3(5, 0, 0), Vector3(100, 0, 0));
		Riemann::RigidBodyDynamic* Free = Ball(Limited, Vector3(-20, 10, 0), Vector3(0, 5, 0), false);
		Limited.Simulate(0.2f); EXPECT_NEAR(Fast->X.x, 9.5f, 0.01f); EXPECT_NEAR(Free->X.y, 11, 0.001f);
		EXPECT(Limited.GetLastCCDContinuationStats().ClampedBodyCount == 1);
		EXPECT_NEAR(Limited.GetLastCCDContinuationStats().MaximumDroppedTime, 0.155f, 0.001f);
		EXPECT_NEAR(Fast->V.x, -100, 0.001f);
		Limited.Simulate(0.01f); EXPECT_NEAR(Fast->X.x, 8.5f, 0.01f);
		EXPECT(Limited.GetLastCCDContinuationStats().ClampedBodyCount == 0);
	}
	void TestSegmentTriggers()
	{
		Riemann::PhysicsWorldParam P = Parameters(); std::vector<PhysicsTriggerInfo> Events;
		P.onTrigger = [&](const PhysicsTriggerInfo &Event)
		{
		    if (Event.IsCCD)
			Events.push_back(Event);
		};
		PhysicsWorld World(P); Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
		RigidBodyParam Static; Static.rigidType = RigidType::Static;
		Geometry* Behind = GeometryFactory::CreateOBB(Vector3(15, 0, 0), Vector3(0.1f, 5, 5));
		Geometry* Return = GeometryFactory::CreateOBB(Vector3::Zero(), Vector3(0.1f, 5, 5));
		for (Riemann::Geometry* Shape : { Behind, Return })
		{
			Shape->SetTriggerEnabled(true); Shape->SetTriggerCCDEnabled(true); World.CreateRigidBody(Shape, Static);
		}
		Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 0)); World.Simulate(0.2f);
		EXPECT(Events.size() == 1);
		if (Events.size() == 1)
		{
			EXPECT(Events[0].GeomA == Return || Events[0].GeomB == Return);
			EXPECT(Events[0].Fraction > 0.6f && Events[0].Fraction < 0.7f);
		}
	}
	void TestGeometryRoutes()
	{
		for (int Kind = 0; Kind < 3; ++Kind)
		{
			PhysicsWorld World(Parameters()); Geometry* Ground = nullptr;
			if (Kind == 0)
			    Ground = GeometryFactory::CreateOBB(Vector3(0, -0.1f, 0), Vector3(4, 0.1f, 4));
			if (Kind == 1)
			{
				Ground = GeometryFactory::CreateTriangleMesh(); Riemann::TriangleMesh* Mesh = Ground->GetShapeObj<TriangleMesh>();
				Mesh->AddAABB(Vector3(-4, -0.2f, -4), Vector3(4, 0, 4)); Mesh->Compact(); Mesh->BuildBVH(); Ground->UpdateVolumeProperties();
			}
			if (Kind == 2)
			{
				Ground = GeometryFactory::CreateHeightField(Box3(Vector3(-4, -1, -4), Vector3(4, 1, 4)), 2, 2);
				Riemann::HeightField3* Field = Ground->GetShapeObj<HeightField3>(); Field->HeightScale = 0.001f; Field->AllocMemory();
				for (int X = 0; X < 2; ++X)
				    for (int Z = 0; Z < 2; ++Z)
					EXPECT(Field->SetHeight(X, Z, 0));
				Ground->UpdateVolumeProperties();
			}
			World.CreateRigidBody(Ground, RigidBodyParam())->SetRestitution(0);
			Riemann::RigidBodyDynamic* B = Ball(World, Vector3(0, 5, 0), Vector3(0, -100, 0)); World.Simulate(0.1f);
			printf("CCD ground kind=%d y=%f vy=%f hits=%d\n", Kind, B->X.y, B->V.y, World.GetLastCCDHitCount());
			EXPECT_NEAR(B->X.y, 6, 0.02f); EXPECT_NEAR(B->V.y, 100, 0.05f);
			EXPECT(World.GetLastCCDContinuationStats().ClampedBodyCount == 0);
		}
		for (bool Moving : { false, true })
		{
			PhysicsWorld World(Parameters()); Wall(World, Vector3::Zero(), -Vector3::UnitX());
			RigidBodyParam P; P.rigidType = RigidType::Dynamic; P.motionType = MorionType::Continuous;
			P.angularVelocity = Vector3(0, 0, 120); P.linearVelocity = Moving ? Vector3(20, 0, 0) : Vector3::Zero();
			P.sleepThreshold = 0; P.linearDamping = P.angularDamping = 1;
			Riemann::Geometry* Shape = GeometryFactory::CreateCapsule(Vector3(-0.8f, -1, 0), Vector3(-0.8f, 1, 0), 0.1f);
			Riemann::RigidBodyDynamic* B = World.CreateRigidBody(Shape, P)->CastDynamic(); B->SetRestitution(0);
			World.Simulate(1.0f / 60);
			const Riemann::Capsule3* Capsule = Shape->GetShapeObj<Capsule3>(); const Maths::Transform Pose = B->GetGeometryTransform(Shape);
			const float MaximumX = std::max(Pose.LocalToWorld(Capsule->X0).x, Pose.LocalToWorld(Capsule->X1).x) + Capsule->Radius;
			printf("CCD angular moving=%d maximumX=%f hits=%d clamped=%d\n", Moving, MaximumX,
				World.GetLastCCDHitCount(), World.GetLastCCDContinuationStats().ClampedBodyCount);
			EXPECT(B->HadCCDContact && MaximumX < 0.01f); EXPECT(std::isfinite(B->W.Length()));
		}
		// Separating at t=0 does not exclude an angular re-impact later in the frame.
		{
			PhysicsWorld World(Parameters()); Riemann::RigidBody* Plane = Wall(World, Vector3::Zero(), -Vector3::UnitX());
			RigidBodyParam P; P.rigidType = RigidType::Dynamic; P.motionType = MorionType::Continuous;
			P.angularVelocity = Vector3(0, 0, 80); P.linearVelocity = Vector3(0, 5, 0);
			P.linearDamping = P.angularDamping = 1; P.sleepThreshold = 0;
			const Vector3 Center(-1, 0, 0), Axis(0.9f, std::sqrt(1 - 0.9f * 0.9f), 0);
			Riemann::Geometry* Shape = GeometryFactory::CreateCapsule(Center - Axis, Center + Axis, 0.1f);
			Riemann::RigidBodyDynamic* B = World.CreateRigidBody(Shape, P)->CastDynamic(); B->SetRestitution(0);
			std::vector<RigidBodyDynamic*> Dynamic = { B }; const Vector3 Before = B->X;
			const Riemann::CCDContinuationStats Stats = ContinuousCollisionDetection::ResolveRemainingTime(Dynamic, { Plane, B }, 0.07f, CCDContinuationSettings(), {});
			EXPECT(B->X == Before && B->CCDPoseResolved && Stats.ImpactCount > 0);
			MotionIntegration::IntegratePoses(Dynamic, 0.07f, 0);
			const Riemann::Capsule3* Capsule = Shape->GetShapeObj<Capsule3>(); const Maths::Transform Pose = B->GetGeometryTransform(Shape);
			const float MaximumX = std::max(Pose.LocalToWorld(Capsule->X0).x, Pose.LocalToWorld(Capsule->X1).x) + Capsule->Radius;
			EXPECT(MaximumX < 0.01f);
		}
		// The front shape of a compound sets the first event; the body then rebounds.
		PhysicsWorld World(Parameters()); Wall(World, Vector3::Zero(), -Vector3::UnitX());
		RigidBodyParam P; P.rigidType = RigidType::Dynamic; P.motionType = MorionType::Continuous;
		P.linearVelocity = Vector3(100, 0, 0); P.linearDamping = P.angularDamping = 1; P.sleepThreshold = 0;
		Riemann::Geometry* Front = GeometryFactory::CreateSphere(Vector3(-4, 0, 0), 0.5f);
		Riemann::Geometry* Back = GeometryFactory::CreateSphere(Vector3(-6, 0, 0), 0.5f);
		Riemann::RigidBodyDynamic* Compound = World.CreateRigidBody({ Front, Back }, P, Transform(Vector3(-5, 0, 0)))->CastDynamic();
		Compound->SetRestitution(1); World.Simulate(0.1f);
		EXPECT_NEAR(Compound->GetGeometryTransform(Front).pos.x, -7, 0.02f); EXPECT_NEAR(Compound->V.x, -100, 0.02f);
	}
	DistanceFieldShape FieldSphere()
	{
		SignedDistanceField3 Grid; const int Cells = 24; const float Radius = 0.75f;
		EXPECT(Grid.Reset(Box3(Vector3(-Radius), Vector3(Radius)), Cells, Cells, Cells, 2 * Radius / Cells));
		for (int Z = 0; Z <= Cells; ++Z)
		    for (int Y = 0; Y <= Cells; ++Y)
			for (int X = 0; X <= Cells; ++X)
			    Grid.At(X, Y, Z) = Grid.GridPointToWorld(X, Y, Z).Length() - 0.5f;
		RuntimeDistanceField Field; EXPECT(Field.Build(Grid)); DistanceFieldShape Shape; EXPECT(Shape.Build(Field)); return Shape;
	}
	void TestFieldAndFiltering()
	{
		const Riemann::DistanceFieldShape Sphere = FieldSphere();
		for (bool Limited : { false, true })
		{
			PhysicsWorld World(Parameters());
			if (Limited)
			{
				RuntimeDistanceFieldSettings Settings; Settings.MaximumSearchNodes = 1;
				RuntimeDistanceField Field; EXPECT(Field.Build(*Sphere.GetField().GetField(), Settings));
				DistanceFieldShape Shape; EXPECT(Shape.Build(Field));
				World.CreateRigidBody(GeometryFactory::CreateDistanceField(Shape, Vector3(3, 0, 0)), RigidBodyParam());
			}
			else
			{
			    Wall(World, Vector3::Zero(), Vector3::UnitX());
			    Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
			}
			RigidBodyParam P; P.rigidType = RigidType::Dynamic; P.motionType = MorionType::Continuous;
			P.linearVelocity = Vector3(100, 0, 0); P.linearDamping = P.angularDamping = 1; P.sleepThreshold = 0;
			Riemann::RigidBodyDynamic* B = World.CreateRigidBody(GeometryFactory::CreateDistanceField(Sphere, Limited ? Vector3::Zero() : Vector3(5, 0, 0)), P)->CastDynamic();
			B->SetRestitution(1); World.Simulate(0.2f);
			printf("CCD field limited=%d x=%f vx=%f hits=%d clamped=%d\n", Limited, B->X.x, B->V.x,
				World.GetLastCCDHitCount(), World.GetLastCCDContinuationStats().ClampedBodyCount);
			if (Limited)
			{
			    EXPECT(B->X.x <= 2);
			    EXPECT(World.GetLastCCDContinuationStats().ClampedBodyCount == 1);
			}
			else
			{
			    EXPECT_NEAR(B->X.x, 7, 0.03f);
			    EXPECT_NEAR(B->V.x, 100, 0.05f);
			}
		}
		// A separating gradient at an initial field contact does not certify a
		// rotating/nonconvex remainder. Keep the pose, and retain velocity to retry.
		{
			PhysicsWorld World(Parameters());
			Riemann::RigidBody* Target = World.CreateRigidBody(GeometryFactory::CreateSphere(Vector3(1, 0, 0), 0.5f), RigidBodyParam());
			RigidBodyParam P; P.rigidType = RigidType::Dynamic; P.motionType = MorionType::Continuous;
			P.linearVelocity = Vector3(-10, 0, 0); P.angularVelocity = Vector3(0, 0, 100);
			Riemann::RigidBodyDynamic* B = World.CreateRigidBody(GeometryFactory::CreateDistanceField(Sphere), P)->CastDynamic();
			std::vector<RigidBodyDynamic*> Dynamic = { B };
			const Riemann::CCDContinuationStats Stats = ContinuousCollisionDetection::ResolveRemainingTime(Dynamic, { B, Target }, 0.1f, CCDContinuationSettings(), {});
			EXPECT(Stats.ClampedBodyCount == 1 && Stats.MaximumDroppedTime > 0.099f);
			MotionIntegration::IntegratePoses(Dynamic, 0.1f, 0); EXPECT(B->X.Length() < 0.001f);
			EXPECT_NEAR(B->V.x, -10, 0.001f); EXPECT_NEAR(B->W.z, 100, 0.001f);
		}
		for (bool Filtered : { false, true })
		{
			PhysicsWorld World(Parameters());
			Riemann::RigidBody* Plane = Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
			Riemann::RigidBodyDynamic* B = Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 0));
			if (Filtered)
			    World.SetCollisionFilter(std::shared_ptr<CollisionFilter>(CollisionFilter::CreateCallback([](const CollisionData &, const CollisionData &)
														      {
															  return false;
														      })));
			else
			    B->IgnoreCollisionWith(Plane);
			World.Simulate(0.2f); EXPECT_NEAR(B->X.x, 25, 0.001f); EXPECT(World.GetLastCCDHitCount() == 0);
		}
	}
	void TestJointCoordination()
	{
		for (Riemann::ResolutionPhaseSolver Solver : { ResolutionPhaseSolver::SequentialImpulse, ResolutionPhaseSolver::LCPGlobal, ResolutionPhaseSolver::PBD, ResolutionPhaseSolver::XPBD })
		for (bool Unified : { false, true })
		{
			Riemann::PhysicsWorldParam P = Parameters(Solver); P.unifiedConstraints = Unified; PhysicsWorld World(P);
			Wall(World, Vector3::Zero(), Vector3::UnitX()); Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
			Riemann::RigidBodyDynamic* B = Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 0));
			Riemann::Geometry* SupportShape = GeometryFactory::CreateSphere(B->X, 0.1f); SupportShape->SetSimulationEnabled(false);
			Riemann::RigidBody* Support = World.CreateRigidBody(SupportShape, RigidBodyParam());
			Riemann::SliderConstraint* Slider = World.CreateSliderConstraint(Support, B, B->X, Vector3::UnitX(), -100, 100);
			ScalarJointDrive Drive; Drive.Settings.VelocityEnabled = true; Drive.Settings.Damping = 100;
			Drive.Settings.MaxForce = 2; Drive.TargetVelocity = 200; Slider->SetDrive(Drive);
			World.Simulate(0.2f);
			EXPECT(World.GetLastCCDHitCount() == 2); EXPECT(std::abs(Slider->GetDriveImpulse()) <= 0.40001f);
			EXPECT(std::abs(Slider->GetReaction().Force.x) <= 2.001f);
			EXPECT(B->X.x > 6.9f && B->X.x < 7.2f);
		}
		// Joint-connected discrete bodies receive tested motion after an impact.
		PhysicsWorld World(Parameters()); Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
		Riemann::RigidBodyDynamic* A = Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 0), true, 0);
		Riemann::RigidBodyDynamic* B = Ball(World, Vector3(4, 2, 0), Vector3(100, 0, 0), false, 0);
		Riemann::FixedConstraint* Joint = World.CreateFixedConstraint(A, B); A->IgnoreCollisionWith(B); World.Simulate(0.1f);
		printf("CCD fixed positions=%f,%f reaction=%f hits=%d\n", A->X.x, B->X.x, Joint->GetReaction().Force.Length(), World.GetLastCCDHitCount());
		EXPECT(A->X.x <= 9.51f && B->X.x <= 9.51f);
		EXPECT(std::isfinite(Joint->GetReaction().Force.Length()));
		// A per-body work limit propagates through joints without stopping a free body.
		Riemann::PhysicsWorldParam P = Parameters(); P.ccdContinuation.MaxPasses = 1; PhysicsWorld Limited(P);
		Wall(Limited, Vector3(10, 0, 0), -Vector3::UnitX());
		Riemann::RigidBodyDynamic* First = Ball(Limited, Vector3(5, 0, 0), Vector3(100, 0, 0), true, 0);
		Riemann::RigidBodyDynamic* Linked = Ball(Limited, Vector3(4, 2, 0), Vector3(100, 0, 0), false, 0);
		First->IgnoreCollisionWith(Linked); Limited.CreateFixedConstraint(First, Linked);
		Riemann::RigidBodyDynamic* Free = Ball(Limited, Vector3(5, 20, 10), Vector3(0, 1, 0), false);
		Limited.Simulate(0.1f);
		EXPECT(Limited.GetLastCCDContinuationStats().ClampedBodyCount == 2);
		EXPECT_NEAR(First->X.x, 9.5f, 0.01f); EXPECT_NEAR(Linked->X.x, 8.5f, 0.01f);
		EXPECT_NEAR(Free->X.y, 20.1f, 0.001f);

	}
	void TestExceptionalQueryCleanup()
	{
		for (bool AfterImpact : { false, true })
		{
			PhysicsWorld World(Parameters());
			Riemann::RigidBody* Left = Wall(World, Vector3::Zero(), Vector3::UnitX());
			Riemann::RigidBody* Right = Wall(World, Vector3(10, 0, 0), -Vector3::UnitX());
			Riemann::RigidBodyDynamic* Fast = Ball(World, Vector3(5, 0, 0), Vector3(100, 0, 0));
			Riemann::RigidBodyDynamic* Discrete = Ball(World, Vector3(5, 10, 0), Vector3(0, 3, 0), false);
			Discrete->W = Vector3(0, 0, 2);
			Riemann::RigidBodyDynamic* Frozen = Ball(World, Vector3(5, 20, 0), Vector3(0, 4, 0), false);
			Frozen->W = Vector3(0, 0, 3); Frozen->Freezing = true;
			Riemann::Geometry* Sensor = GeometryFactory::CreateSphere(Vector3(7, 0, 0), 0.25f);
			Sensor->SetTriggerEnabled(true); Sensor->SetTriggerCCDEnabled(true);
			RigidBodyParam Static; Static.rigidType = RigidType::Static;
			Riemann::RigidBody* Trigger = World.CreateRigidBody(Sensor, Static);
			const Vector3 FastStart = Fast->X, DiscreteStart = Discrete->X;
			const Quaternion Rotation = Discrete->Q;
			std::vector<RigidBodyDynamic*> Moving{ Fast, Discrete, Frozen };
			std::vector<RigidBody*> Bodies{ Left, Right, Fast, Discrete, Frozen, Trigger };
			std::vector<ContinuousCollisionHit> Triggers;
			bool PartialTriggerSeen = false;
			std::unique_ptr<CollisionFilter> Filter(CollisionFilter::CreateCallback(
				[&](const CollisionData&, const CollisionData&)
				{
					if (!AfterImpact || Fast->X.x > FastStart.x)
					{
						PartialTriggerSeen = !Triggers.empty();
						throw std::runtime_error("Interrupted CCD query");
					}
					return true;
				}));
			bool Interrupted = false;
			try { ContinuousCollisionDetection::ResolveRemainingTime(Moving, Bodies, 0.2f,
				World.GetCCDContinuationSettings(), {}, &Triggers, Filter.get()); }
			catch (const std::runtime_error &)
			{
			    Interrupted = true;
			}
			EXPECT(Interrupted && PartialTriggerSeen == AfterImpact);
			EXPECT(Fast->mMotionType == MorionType::Continuous && Discrete->mMotionType == MorionType::Discrete);
			EXPECT(Fast->X == FastStart && Discrete->X == DiscreteStart);
			EXPECT(Discrete->Q.x == Rotation.x && Discrete->Q.y == Rotation.y && Discrete->Q.z == Rotation.z && Discrete->Q.w == Rotation.w);
			EXPECT(!Fast->CCDPoseResolved && !Discrete->CCDPoseResolved && Triggers.empty());
			EXPECT(!Fast->HadCCDContact && Fast->CCDMotionFraction == 1);
			EXPECT(Frozen->mMotionType == MorionType::Discrete && Frozen->Freezing);
			EXPECT(Frozen->V == Vector3(0, 4, 0) && Frozen->W == Vector3(0, 0, 3));
			EXPECT_NEAR(Fast->GetGeometryTransform(Fast->mGeometries[0]).pos.x, FastStart.x, 1e-6f);
			EXPECT_NEAR(Discrete->GetGeometryTransform(Discrete->mGeometries[0]).pos.y, DiscreteStart.y, 1e-6f);
			// Failed world steps retain physical impulses; only temporary CCD state unwinds.
			EXPECT_NEAR(Fast->V.x, AfterImpact ? -100.0f : 100.0f, 0.01f);
			Fast->V = Vector3(100, 0, 0);
			World.Simulate(0.2f);
			EXPECT_NEAR(Fast->X.x, 7, 0.01f);
			EXPECT(Discrete->mMotionType == MorionType::Discrete);
		}
	}

	void TestMotionIntegrationOperator(SolverBackend backend)
	{
		if (!PhysicsWorld::IsSolverBackendAvailable(ResolutionPhaseSolver::PBD, backend))
		{
			return;
		}
		std::unique_ptr<RigidMotionCompute> compute = RigidBodyCompute::Create(backend);
		std::vector<std::unique_ptr<RigidBodyDynamic>> storage;
		std::vector<RigidBodyDynamic*> cpu, gpu;
		Quaternion rotation;
		rotation.FromRotationAxis(Vector3(1.0f, 0.5f, -0.25f), 0.9f);
		for (std::vector<RigidBodyDynamic*>* batch : {&cpu, &gpu})
		{
			for (int i = 0; i < 6; ++i)
			{
				RigidBodyParam params;
				params.motionType = i == 1 ? MorionType::Continuous : MorionType::Discrete;
				params.linearVelocity = Vector3(-0.7f, 1.1f, 2.0f);
				params.angularVelocity = Vector3(2.1f, -0.3f, 0.8f);
				params.linearDamping = 0.83f;
				params.angularDamping = 0.62f;
				storage.emplace_back(RigidBodyDynamic::CreateRigidBody(params, Transform(Vector3(2, 3, 4), rotation)));
				RigidBodyDynamic* body = storage.back().get();
				body->InvMass = 0.4f;
				body->InvInertia = Matrix3(1, 2, 3);
				body->ExtForce = Vector3(2, -1, 3);
				body->ExtTorque = Vector3(3, 4, -2);
				body->Freezing = i == 2;
				body->Sleeping = i == 3;
				body->CCDPoseResolved = i == 4;
				body->CCDTargetPosition = Vector3(-1, 2, 0);
				body->CCDTargetRotation = Quaternion::One();
				body->HadCCDContact = i == 5;
				body->CCDMotionFraction = i == 5 ? 0.25f : 1.0f;
				body->CCDPreSolveVelocity = Vector3(1, 3, -2);
				body->CCDPreSolveAngularVelocity = Vector3(2, 0, -3);
				batch->push_back(body);
			}
		}
		const float dt = 0.15f;
		MotionIntegration::IntegrateVelocities(cpu, dt);
		compute->IntegrateVelocities(gpu, dt);
		MotionIntegration::IntegratePoses(cpu, dt, 0);
		compute->IntegratePoses(gpu, dt);
		for (size_t i = 0; i < cpu.size(); ++i)
		{
			EXPECT_NEAR((cpu[i]->V - gpu[i]->V).Length(), 0, 2.0e-6f);
			EXPECT_NEAR((cpu[i]->W - gpu[i]->W).Length(), 0, 2.0e-6f);
			EXPECT_NEAR((cpu[i]->X - gpu[i]->X).Length(), 0, 2.0e-6f);
			EXPECT_NEAR((cpu[i]->Q - gpu[i]->Q).Length(), 0, 2.0e-6f);
			EXPECT(gpu[i]->ExtForce == Vector3::Zero() && gpu[i]->ExtTorque == Vector3::Zero());
			EXPECT(!gpu[i]->CCDPoseResolved);
		}
	}

}
void TestCCDContinuation()
{
	using Riemann::SolverBackend;
	printf("Running TestCCDContinuation\n");
	for (SolverBackend backend : {SolverBackend::CUDA, SolverBackend::ComputeShader, SolverBackend::Metal})
	{
		TestMotionIntegrationOperator(backend);
	}
	TestMultipleImpacts(); TestDynamicChain(); TestCornerAndBudget(); TestSegmentTriggers(); TestGeometryRoutes(); TestFieldAndFiltering(); TestJointCoordination();  TestExceptionalQueryCleanup();
}
