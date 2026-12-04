#include "Test.h"
#include "../Src/Deformation/StrandSystem.h"
#include <algorithm>
#include <limits>

using namespace Riemann;
namespace
{
	using V = StrandVector;
	using M = StrandMatrix;
	void Near(const V& A, const V& B, double Tolerance)
	{
	    if ((A - B).Length() > Tolerance)
		std::printf("Strand vector residual %.12g (limit %.12g): actual (%g,%g,%g), expected (%g,%g,%g)\n", (A - B).Length(), Tolerance, A.x, A.y, A.z, B.x, B.y, B.z);
	    EXPECT_NEAR((A - B).Length(), 0, Tolerance);
	}
	V Double(const Vector3& A) { return V(A.x,A.y,A.z); }
	Quaternion Turn(const V& A) { return StrandElasticity::Increment(A); }
	void MaterialAndLinearAlgebra()
	{
		StrandMaterial S; S.RadiusX=0.2; S.RadiusY=0.1; S.YoungModulus=200; S.Density=3;
		const double Area=std::acos(-1.0)*0.02, Length=2, Shear=200/(2*(1+S.PoissonRatio));
		Near(S.StretchShearStiffness(Length),V(Shear*Area*Length,Shear*Area*Length,200*Area*Length),1e-12);
		Near(S.BendTwistStiffness(Length),V(200*Area*0.01/4/Length,200*Area*0.04/4/Length,Shear*Area*0.04*0.01/0.05/Length),1e-12);
		Near(S.DirectorInertia(Length),V(3*Area*Length*0.01/4,3*Area*Length*0.04/4,3*Area*Length*0.05/4),1e-12);
		M A=M::Diagonal(V(1e-20,1,1e20)); V X(0); EXPECT(A.Solve(V(2e-20,3,4e20),X,1e-14)); Near(X,V(2,3,4),1e-12);
		M Singular; EXPECT(!Singular.Solve(V(1),X,1e-14)); A=M::Identity(); A[1][0]=A[0][1]=2; EXPECT(!A.Solve(V(1),X,1e-14));
		S.PoissonRatio=0.5; EXPECT(!S.IsValid()); S.PoissonRatio=0.3; S.RadiusX=std::numeric_limits<double>::min(); EXPECT(!S.IsValid());
	}
	void DerivativesAndCovariance()
	{
		// Public coordinates/quaternions are floats. Central differences use a
		// resolvable perturbation; analytic strain/energy evaluation uses doubles.
		const double Epsilon=0.001, DerivativeTolerance=0.002, EnergyTolerance=0.003;
		StrandMaterial Material; Material.RadiusX=0.12; Material.RadiusY=0.08;
		const Vector3 A(0.2f,-0.3f,0.1f), B(0.4f,0.1f,1.3f); const double Length=1.2;
		const Maths::Quaternion Q=Turn(V(0.3,-0.2,0.15));
		const Riemann::StrandResponse R=StrandElasticity::StretchShear(A,B,Q,Length,Material);
		for (int Variable = 0; Variable < 3; ++Variable)
		    for (int Axis = 0; Axis < 3; ++Axis)
		    {
			Vector3 D=Vector3::Zero(); D[Axis]=(float)Epsilon; V Angle(0); Angle[Axis]=Epsilon;
			const Riemann::StrandResponse Plus=StrandElasticity::StretchShear(A+(Variable==0 ? D : Vector3::Zero()),B+(Variable==1 ? D : Vector3::Zero()),Variable==2 ? Turn(Angle)*Q : Q,Length,Material);
			const Riemann::StrandResponse Minus=StrandElasticity::StretchShear(A-(Variable==0 ? D : Vector3::Zero()),B-(Variable==1 ? D : Vector3::Zero()),Variable==2 ? Turn(-Angle)*Q : Q,Length,Material);
			const M J=Variable==0 ? R.PositionA : Variable==1 ? R.PositionB : R.RotationA; V Unit(0); Unit[Axis]=1;
			Near((Plus.Value-Minus.Value)/(2*Epsilon),J*Unit,DerivativeTolerance);
			const double Analytic=(J.Transpose()*V(R.Stiffness.x*R.Value.x,R.Stiffness.y*R.Value.y,R.Stiffness.z*R.Value.z))[Axis];
			EXPECT_NEAR((Plus.Energy-Minus.Energy)/(2*Epsilon),Analytic,std::max(1.0,std::abs(Analytic))*EnergyTolerance);
		}
		const Maths::Quaternion Global=Turn(V(-0.7,0.5,0.3)); const Transform Pose(Vector3(2,-4,3),Global);
		const Riemann::StrandResponse Changed=StrandElasticity::StretchShear(Pose.LocalToWorld(A),Pose.LocalToWorld(B),Global*Q,Length,Material);
		Near(Changed.Value,R.Value,1e-6); EXPECT_NEAR(Changed.Energy,R.Energy,0.002);
		const Maths::Quaternion Rest=Turn(V(0.2,0.3,-0.1));
		for (const V& Strain : {V(0),V(0.4,-0.2,0.6),V(0,0,std::acos(-1.0)-0.02)})
		{
			const Maths::Quaternion QB=Q*Rest*Turn(Strain); const Riemann::StrandResponse Bend=StrandElasticity::BendTwist(Q,QB,Rest,Length,Material);
			Near(Bend.Value,Strain,1e-6);
			for (int Body = 0; Body < 2; ++Body)
			    for (int Axis = 0; Axis < 3; ++Axis)
			    {
				V D(0); D[Axis]=Epsilon; const Maths::Quaternion DP=Turn(D), DM=Turn(-D);
				const Riemann::StrandResponse Plus=StrandElasticity::BendTwist(Body==0 ? DP*Q : Q,Body==1 ? DP*QB : QB,Rest,Length,Material);
				const Riemann::StrandResponse Minus=StrandElasticity::BendTwist(Body==0 ? DM*Q : Q,Body==1 ? DM*QB : QB,Rest,Length,Material);
				const Riemann::StrandMatrix J=Body==0 ? Bend.RotationA : Bend.RotationB; V Unit(0); Unit[Axis]=1;
				Near((Plus.Value-Minus.Value)/(2*Epsilon),J*Unit,DerivativeTolerance);
				const double Analytic=(J.Transpose()*V(Bend.Stiffness.x*Bend.Value.x,Bend.Stiffness.y*Bend.Value.y,Bend.Stiffness.z*Bend.Value.z))[Axis];
				EXPECT_NEAR((Plus.Energy-Minus.Energy)/(2*Epsilon),Analytic,std::max(1.0,std::abs(Analytic))*EnergyTolerance);
			}
			const Riemann::StrandResponse Equivalent=StrandElasticity::BendTwist(Global*Q,Global*QB,Rest,Length,Material);
			Near(Equivalent.Value,Bend.Value,1e-6);
			const Maths::Quaternion Opposite=Quaternion(-QB.x,-QB.y,-QB.z,-QB.w);
			Near(StrandElasticity::BendTwist(Q,Opposite,Rest,Length,Material).Value,Bend.Value,1e-12);
		}
		// The stretch torque cancels the endpoint orbital torque, including shear.
		const Maths::TVector3<double> Stress=V(R.Stiffness.x*R.Value.x,R.Stiffness.y*R.Value.y,R.Stiffness.z*R.Value.z);
		Near(Double(A).Cross(R.PositionA.Transpose()*Stress)+Double(B).Cross(R.PositionB.Transpose()*Stress)+R.RotationA.Transpose()*Stress,V(0),1e-10);
	}
}

void TestStrands()
{
	MaterialAndLinearAlgebra();
	DerivativesAndCovariance();
}
