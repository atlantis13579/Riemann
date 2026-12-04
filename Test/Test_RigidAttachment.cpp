#include "Test.h"
#include "../Src/Deformation/BarycentricAttachment.h"
#include "../Src/Deformation/DeformableBody.h"
#include <cfloat>
#include <limits>
#include <stdexcept>

namespace
{
	using namespace Riemann;
	using DVector = RigidPointResponse::DVector;
	DVector Double(const Vector3& P) { return DVector(P.x, P.y, P.z); }
	template<class F> void Reject(F Function)
	{
	    bool Threw = false;
	    try
	    {
		Function();
	    }
	    catch (const std::exception &)
	    {
		Threw = true;
	    }
	    EXPECT(Threw);
	}
	void Near(const DVector& A, const DVector& B, double Tolerance)
	{
		if (std::abs(A.x - B.x) > Tolerance || std::abs(A.y - B.y) > Tolerance || std::abs(A.z - B.z) > Tolerance)
			printf("Vector mismatch: actual=(%.12g, %.12g, %.12g), expected=(%.12g, %.12g, %.12g), tolerance=%g\n", A.x, A.y, A.z, B.x, B.y, B.z, Tolerance);
		EXPECT_NEAR(A.x, B.x, Tolerance); EXPECT_NEAR(A.y, B.y, Tolerance); EXPECT_NEAR(A.z, B.z, Tolerance);
	}
	void PointResponse()
	{
		Vector3 Center(0); Quaternion Rotation = Quaternion::One();
		RigidConstraintBody Body{ &Center, &Rotation, 0.25, Matrix3(2, 3, 5) };
		RigidPointResponse Response(Body, Vector3(1, 2, 3)); const Riemann::RigidPointResponse::Evaluation State = Response.Evaluate();
		const double Expected[3][3] = { { 47.25, -10, -9 }, { -10, 23.25, -12 }, { -9, -12, 11.25 } };
		for (int I = 0; I < 3; ++I)
		    for (int J = 0; J < 3; ++J)
			EXPECT_NEAR(State.InversePointMass[I][J], Expected[I][J], 1e-12);
		const DVector Impulse(0.3, -0.2, 0.4); const double Epsilon = 0.0001;
		Response.Commit(Response.Prepare(State, Impulse * Epsilon)); const Maths::TVector3<double> Positive = Response.Evaluate().Point;
		Center = Vector3(0); Rotation = Quaternion::One();
		Response.Commit(Response.Prepare(State, Impulse * -Epsilon)); const Maths::TVector3<double> Negative = Response.Evaluate().Point;
		Near((Positive - Negative) / (2 * Epsilon), State.InversePointMass * Impulse, 0.003);
		Near(Response.SolveMass(State.InversePointMass, State.InversePointMass * Impulse), Impulse, 1e-10);
		for (double Scale : { 1e-200, 1e200 })
		{
			Riemann::ConstraintMassMatrix Scaled = State.InversePointMass;
			for (int I = 0; I < 3; ++I)
			    for (int J = 0; J < 3; ++J)
				Scaled[I][J] *= Scale;
			Near(Response.SolveMass(Scaled, Scaled * Impulse), Impulse, 1e-10);
		}
		Riemann::ConstraintMassMatrix Asymmetric = State.InversePointMass; Asymmetric[0][1] += 1;
		Reject([&] { Response.SolveMass(Asymmetric, Impulse); });
		Center = Vector3(4, -3, 2); Rotation.FromRotationAxis(Vector3(1, 2, -1), 0.7f);
		const Riemann::RigidPointResponse::Evaluation Transformed = Response.Evaluate(); const Maths::Matrix3 R = Rotation.ToRotationMatrix3();
		for (int I = 0; I < 3; ++I)
		    for (int J = 0; J < 3; ++J)
		    {
			double Value = 0;
			for (int K = 0; K < 3; ++K)
			    for (int L = 0; L < 3; ++L)
				Value += R[I][K] * Expected[K][L] * R[J][L];
			EXPECT_NEAR(Transformed.InversePointMass[I][J], Value, 1e-5);
		}
		Near(Transformed.Point, Double(Center + Rotation * Vector3(1, 2, 3)), 1e-6);
	}
	void CenteredAndCompliant()
	{
		const double Weight = 1;
		for (double RigidMass : {1e-6, 0.5, 1e6})
		    for (double Compliance : {0.0, 0.001})
		    {
			Vector3 Point(1, 2, 3), Center(0); Quaternion Rotation = Quaternion::One();
			SurfaceContactParticle Particle{ &Point, 1 };
			RigidConstraintBody Body{ &Center, &Rotation, RigidMass, Matrix3::Zero() };
			BarycentricAttachmentConstraint Row(&Particle, &Weight, 1, Body, Vector3(0), Compliance);
			const float Dt = 0.1f; const double Alpha = Compliance / ((double)Dt * Dt);
			const DVector Expected = DVector(-1, -2, -3) / (1 + RigidMass + Alpha);
			Row.Solve(Dt); Near(Row.GetMultiplier(), Expected, 1e-12);
			Near(Double(Point) + Double(Center) / RigidMass, DVector(1, 2, 3), 5e-7);
			Near(Row.GetError() + Row.GetMultiplier() * Alpha, DVector(0), 5e-7);
			const Vector3 Once = Point;
			for (int I = 0; I < 20; ++I)
			    Row.Solve(Dt);
			Near(Double(Point), Double(Once), 5e-7); Near(Row.GetRigidTorque(Dt), DVector(0), 1e-12);
			EXPECT(Rotation == Quaternion::One()); Reject([&] { Row.GetEffectiveInverseMass(); });
		}
	}
	void EccentricAndReaction()
	{
		Vector3 Center(0), Point(1.3f, 2.2f, 3.1f); Quaternion Rotation = Quaternion::One();
		RigidConstraintBody Body{ &Center, &Rotation, 0.5, Matrix3(2, 3, 5) };
		const Vector3 LocalArm(1, 2, 3); const double Weight = 1; SurfaceContactParticle Particle{ &Point, 1 };
		BarycentricAttachmentConstraint Row(&Particle, &Weight, 1, Body, LocalArm);
		const Maths::TVector3<double> Before = Double(Point); const Maths::TVector3<double> InitialError = Row.GetError(); const Riemann::ConstraintMassMatrix InitialMass = Row.GetEffectiveInverseMassMatrix();
		const float Dt = 0.1f; Row.Solve(Dt);
		Near(InitialMass * Row.GetMultiplier(), -InitialError, 1e-10);
		DVector Angular = Double(LocalArm).Cross(-Row.GetMultiplier());
		for (int I = 0; I < 30; ++I)
		{
			const Maths::TVector3<double> Arm = RigidPointResponse(Body, LocalArm).Evaluate().Arm; const Maths::TVector3<double> Old = Row.GetMultiplier(); Row.Solve(Dt);
			Angular += Arm.Cross(-(Row.GetMultiplier() - Old));
		}
		Near(Row.GetError(), DVector(0), 2e-6);
		Near(Double(Point) + Double(Center) / Body.InverseMass, Before, 2e-6);
		Near(Row.GetRigidAngularMultiplier(), Angular, 1e-12);
		Near(Row.GetRigidTorque(Dt), Angular / ((double)Dt * Dt), 1e-10);
		const Maths::TVector3<double> FinalArm = RigidPointResponse(Body, LocalArm).Evaluate().Arm;
		EXPECT((Angular - FinalArm.Cross(-Row.GetMultiplier())).SquareLength() > 1e-9);
		EXPECT(std::abs(Rotation.SquareLength() - 1) < 1e-6f);
	}
	void LockedAndLimited()
	{
		Vector3 Center(0); Quaternion Rotation = Quaternion::One();
		RigidConstraintBody Body{ &Center, &Rotation, 0, Matrix3(1, 1, 1) };
		RigidPointResponse Response(Body, Vector3::UnitX()); const Riemann::RigidPointResponse::Evaluation State = Response.Evaluate();
		Near(Response.SolveMass(State.InversePointMass, DVector(4, 5, 6)), DVector(0, 5, 6), 1e-12);
		Vector3 Point(2, 0, 0); SurfaceContactParticle Particle{ &Point, 0 }; const double Weight = 1;
		BarycentricAttachmentConstraint Unreachable(&Particle, &Weight, 1, Body, Vector3::UnitX());
		EXPECT(!Unreachable.Solve(0.1f)); Near(Unreachable.GetError(), DVector(1, 0, 0), 1e-12);
		BarycentricAttachmentConstraint Spring(&Particle, &Weight, 1, Body, Vector3::UnitX(), 0.001);
		Spring.Solve(0.1f); Near(Spring.GetForce(0.1f), DVector(-1000, 0, 0), 1e-8);
		EXPECT(Center == Vector3(0)); EXPECT(Rotation == Quaternion::One());
		Point = Vector3(1, 100, 0); Particle.InverseMass = 1; Body.InverseMass = 0.01;
		RigidResponseSettings Settings; Settings.MaximumRotation = 0.02;
		BarycentricAttachmentConstraint Limited(&Particle, &Weight, 1, Body, Vector3::UnitX(), 0, Settings);
		const Maths::TVector3<double> Before = Double(Point); Limited.Solve(0.1f);
		const double Angle = 2 * std::atan2(std::hypot(Rotation.x, std::hypot(Rotation.y, Rotation.z)), Rotation.w);
		EXPECT_NEAR(Angle, Settings.MaximumRotation, 1e-7);
		Near(Double(Point) + Double(Center) / Body.InverseMass, Before, 1e-5);
		Near(Limited.GetMultiplier(), DVector(0, -Settings.MaximumRotation, 0), 1e-10);
	}
	void ValidationAndAtomicity()
	{
		Vector3 Center(0), Point(1); Quaternion Rotation = Quaternion::One();
		RigidConstraintBody Body{ &Center, &Rotation, 1, Matrix3(1, 1, 1) };
		SurfaceContactParticle Particle{ &Point, 1 }; const double Weight = 1;
		for (int Mode = 0; Mode < 7; ++Mode)
		{
			Riemann::RigidConstraintBody Bad = Body; Riemann::RigidResponseSettings Settings = RigidResponseSettings();
			if (Mode == 0)
			    Bad.InverseMass = -1;
			if (Mode == 1)
			    Bad.LocalInverseInertia[2][2] = -1;
			if (Mode == 2)
			    Bad.LocalInverseInertia[0][1] = 1;
			if (Mode == 3)
			    Bad.Center = nullptr;
			if (Mode == 4)
			    Settings.RelativeTolerance = 0;
			if (Mode == 5)
			    Settings.MaximumRotation = 0;
			if (Mode == 6)
			    Settings.MaximumDiagonalIterations = 0;
			Reject([&] { BarycentricAttachmentConstraint Row(&Particle, &Weight, 1, Bad, Vector3(0), 0, Settings); });
		}
		SurfaceContactParticle Alias{ &Center, 1 };
		Reject([&] { BarycentricAttachmentConstraint Row(&Alias, &Weight, 1, Body, Vector3(0)); });
		Rotation = Quaternion(0, 0, 0, 0); Reject([&] { RigidPointResponse Response(Body, Vector3(0)); }); Rotation = Quaternion::One();
		BarycentricAttachmentConstraint Invalidated(&Particle, &Weight, 1, Body, Vector3(0));
		Center.x = std::numeric_limits<float>::quiet_NaN(); Reject([&] { Invalidated.Solve(0.1f); }); EXPECT(Point == Vector3(1));
		Center = Point = Vector3(FLT_MAX, 0, 0); Body.LocalInverseInertia = Matrix3::Zero();
		BarycentricAttachmentConstraint Overflow(&Particle, &Weight, 1, Body, Vector3(-FLT_MAX, 0, 0));
		Reject([&] { Overflow.Solve(0.1f); }); EXPECT(Point.x == FLT_MAX); EXPECT(Center.x == FLT_MAX);
		EXPECT(Overflow.GetMultiplier().SquareLength() == 0); EXPECT(Overflow.GetRigidAngularMultiplier().SquareLength() == 0);
		EXPECT(Rotation == Quaternion::One());
	}
}

void TestRigidAttachment()
{
	PointResponse();
	CenteredAndCompliant();
	EccentricAndReaction();
	LockedAndLimited();
	ValidationAndAtomicity();
}
