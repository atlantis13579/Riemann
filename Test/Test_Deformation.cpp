#include "Test.h"
#include <limits>
#include "../Src/Collision/GeometryObject.h"
#include "../Src/CollisionPrimitive/TriangleMesh.h"
#include "../Src/Deformation/DeformableBody.h"
#include "../Src/RigidBodyDynamics/PhysicsWorld.h"
#include <cfloat>
#include <memory>
#include <stdexcept>
#include <algorithm>
#include "../Src/Deformation/RigidSurfaceContact.h"
#include "../Src/RigidBodyDynamics/ForceField.h"
#include "../Src/Collision/GeometryQuery.h"
#include "../Src/CollisionPrimitive/ConvexMesh.h"

using namespace Riemann;

namespace Test_TetrahedralMaterial_Cases
{
namespace
{
	using namespace Riemann;
	using DVector = DeformationGradient::DVector;
	DVector Double(const Vector3& P) { return DVector(P.x, P.y, P.z); }
	double Length(const DVector& P) { return std::hypot(std::hypot(P.x, P.y), P.z); }
	template <class F>
	void Reject(F Function)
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
	DeformationGradient Identity()
	{
	    DeformationGradient F;
	    for (int I = 0; I < 3; ++I)
		F[I][I] = 1;
	    return F;
	}
	void UnitTet(DeformableBody& Body)
	{
	    for (const Vector3 &P : {Vector3::Zero(), Vector3::UnitX(), Vector3::UnitY(), Vector3::UnitZ()})
		Body.AddParticle(P);
	    EXPECT(Body.AddTetrahedron(0, 1, 2, 3) == 0);
	}
	void StressAndCalibration()
	{
		for (Riemann::TetrahedralMaterialModel Model : { TetrahedralMaterialModel::StableNeoHookean, TetrahedralMaterialModel::SaintVenantKirchhoff })
		{
			TetrahedralMaterial M; M.Model = Model; Riemann::DeformationGradient F = Identity(); Riemann::TetrahedralMaterialResponse R = TetrahedralElasticity::Evaluate(F, M);
			EXPECT_NEAR(R.EnergyDensity, 0, 1e-10);
			for (int I = 0; I < 3; ++I)
			    for (int J = 0; J < 3; ++J)
				EXPECT_NEAR(R.FirstPiola[I][J], 0, 1e-10);
			F[0][0] = 1.12; F[1][1] = 0.93; F[2][2] = 1.04; F[0][1] = 0.1; F[2][0] = -0.07;
			R = TetrahedralElasticity::Evaluate(F, M); constexpr double H = 1e-6;
			for (int I = 0; I < 3; ++I)
			    for (int J = 0; J < 3; ++J)
			    {
				Riemann::DeformationGradient Plus = F, Minus = F; Plus[I][J] += H; Minus[I][J] -= H;
				const double Derivative = (TetrahedralElasticity::Evaluate(Plus, M).EnergyDensity - TetrahedralElasticity::Evaluate(Minus, M).EnergyDensity) / (2 * H);
				EXPECT_NEAR(Derivative, R.FirstPiola[I][J], 2e-5 * std::max(1.0, std::abs(Derivative)));
			}
			for (double Nu : { 0.0, 0.25, 0.49 })
			{
				M.PoissonRatio = Nu; Riemann::DeformationGradient Plus = Identity(), Minus = Identity(); Plus[0][0] += H; Minus[0][0] -= H;
				const Riemann::TetrahedralMaterialResponse P = TetrahedralElasticity::Evaluate(Plus, M), N = TetrahedralElasticity::Evaluate(Minus, M);
				EXPECT_NEAR((P.FirstPiola[0][0] - N.FirstPiola[0][0]) / (2 * H), M.LameLambda() + 2 * M.ShearModulus(), 1e-5 * M.YoungModulus);
				EXPECT_NEAR((P.FirstPiola[1][1] - N.FirstPiola[1][1]) / (2 * H), M.LameLambda(), 1e-5 * M.YoungModulus);
			}
			M.PoissonRatio = 0.3; const double C = std::cos(0.7), S = std::sin(0.7); Riemann::DeformationGradient Rotated = F;
			for (int J = 0; J < 3; ++J)
			{
			    Rotated[0][J] = C * F[0][J] - S * F[1][J];
			    Rotated[1][J] = S * F[0][J] + C * F[1][J];
			}
			const Riemann::TetrahedralMaterialResponse Q = TetrahedralElasticity::Evaluate(Rotated, M); EXPECT_NEAR(Q.EnergyDensity, R.EnergyDensity, 1e-8);
			for (int J = 0; J < 3; ++J)
			{
				EXPECT_NEAR(Q.FirstPiola[0][J], C * R.FirstPiola[0][J] - S * R.FirstPiola[1][J], 1e-8);
				EXPECT_NEAR(Q.FirstPiola[1][J], S * R.FirstPiola[0][J] + C * R.FirstPiola[1][J], 1e-8);
			}
		}
	}
	void RestShapesAndKernel()
	{
		for (Riemann::TetrahedralMaterialModel Model : { TetrahedralMaterialModel::StableNeoHookean, TetrahedralMaterialModel::SaintVenantKirchhoff })
		    for (float Scale : {0.001f, 1.0f, 1000.0f})
			for (bool Reverse : {false, true})
			{
			    Vector3 Rest[] = {Vector3(0), Vector3(Scale, 0, 0), Vector3(0, Scale, 0), Vector3(0, 0, Scale)};
			    if (Reverse)
				std::swap(Rest[1], Rest[2]);
			    const Riemann::TetrahedralRestShape Shape = TetrahedralRestShape::Create(Rest);
			    const Riemann::DeformationGradient F = Shape.Evaluate(Rest);
			    for (int I = 0; I < 3; ++I)
				for (int J = 0; J < 3; ++J)
				    EXPECT_NEAR(F[I][J], I == J ? 1 : 0, 1e-12);
			    Vector3 P[4];
			    Vector3 *Positions[4];
			    float Masses[] = {1, 0.5f, 0.25f, 2};
			    double TotalMass = 0;
			    for (float &W : Masses)
			    {
				W = (float)(W / ((double)Scale * Scale * Scale));
				TotalMass += 1 / (double)W;
			    }
			    for (int I = 0; I < 4; ++I)
			    {
				P[I] = Rest[I];
				Positions[I] = &P[I];
			    }
			    TetrahedralMaterial M;
			    M.Model = Model;
			    TetrahedralMaterialState State;
			    for (int I = 0; I < 16; ++I)
				TetrahedralElasticity::Solve(Positions, Masses, Shape, M, State, 0.01f * Scale);
			    for (int I = 0; I < 4; ++I)
				EXPECT_NEAR((P[I] - Rest[I]).Length() / Scale, 0, 1e-6);
			    P[1] += Vector3(0.05f, 0.01f, 0) * Scale;
			    State = TetrahedralMaterialState();
			    Vector3 Predicted[4];
			    for (int I = 0; I < 4; ++I)
				Predicted[I] = P[I];
			    for (int Iteration = 0; Iteration < 64; ++Iteration)
			    {
				DVector Center(0);
				for (int I = 0; I < 4; ++I)
				    Center += Double(P[I]) / Masses[I];
				TetrahedralElasticity::Solve(Positions, Masses, Shape, M, State, 0.01f * Scale);
				DVector Next(0), Force(0), Torque(0); const Riemann::TetrahedralMaterialResponse R = TetrahedralElasticity::Evaluate(Shape.Evaluate(P), M);
				for (int I = 0; I < 4; ++I)
				{
					Next += Double(P[I]) / Masses[I]; const Maths::TVector3<double> NodalForce = (R.FirstPiola * Shape.Gradients[I]) * Shape.Volume;
					Force += NodalForce; Torque += Double(P[I]).Cross(NodalForce);
				}
				EXPECT(Length(Next - Center) / (Scale * TotalMass) < 2e-6);
				EXPECT(Length(Force) / (M.YoungModulus * Shape.Volume / Scale) < 1e-10);
				EXPECT(Length(Torque) / (M.YoungModulus * Shape.Volume) < 1e-10);
				EXPECT(Shape.Evaluate(P).Determinant() >= 0.05);
			}
			// Newton iterates are not independent physical impulses. Verify the final
			// inertia/elastic force balance and angular change about the predicted pose.
			DVector Angular(0); const Riemann::TetrahedralMaterialResponse Response = TetrahedralElasticity::Evaluate(Shape.Evaluate(P), M);
			for (int I = 0; I < 4; ++I)
			{
				const Maths::TVector3<double> Correction = Double(P[I]) - Double(Predicted[I]); Angular += Double(Predicted[I]).Cross(Correction) / Masses[I];
				const Maths::TVector3<double> Balance = Correction / (Masses[I] * (double)(0.01f * Scale) * (0.01f * Scale)) + (Response.FirstPiola * Shape.Gradients[I]) * Shape.Volume;
				EXPECT(Length(Balance) / (M.YoungModulus * Shape.Volume / Scale) < 2e-5);
			}
			EXPECT(Length(Angular) / (Scale * Scale * TotalMass) < 2e-6);
		}
	}
	DeformableBodySettings Settings()
	{
		DeformableBodySettings S; S.Gravity = Vector3::Zero(); S.GroundEnabled = false; S.Damping = 0; S.Substeps = 1; S.SolverIterations = 32; S.EdgeCompliance = 0; return S;
	}
	void MaterialAssignment()
	{
		DeformableBody B(Settings()); UnitTet(B); TetrahedralMaterial M; M.Density = 6;
		const int A = B.AddMaterial(M); B.SetTetrahedronMaterial(0, A);
		for (const Riemann::DeformableEdge &E : B.GetEdges())
		    EXPECT(!E.Enabled);
		B.AddParticle(Vector3(0, 0, -1)); EXPECT(B.AddTetrahedron(0, 1, 2, 4) == 1);
		for (const Riemann::DeformableEdge &E : B.GetEdges())
		    if (E.ParticleA != 3 && E.ParticleB != 3)
			EXPECT(E.Enabled);
		M.Density = 12; const int C = B.AddMaterial(M); B.SetTetrahedronMaterial(1, C);
		for (const Riemann::DeformableEdge &E : B.GetEdges())
		    EXPECT(!E.Enabled);
		B.AddEdge(0, 1); EXPECT(B.GetEdges()[0].Explicit && B.GetEdges()[0].Enabled);
		B.PinParticle(3, B.GetParticle(3).Position); B.ApplyMaterialDensities();
		EXPECT_NEAR(B.GetParticle(0).InverseMass, 4.0 / 3, 1e-6); EXPECT_NEAR(B.GetParticle(3).InverseMass, 4, 1e-6);
		EXPECT_NEAR(B.GetParticle(4).InverseMass, 2, 1e-6); EXPECT(B.GetParticle(3).Pinned);
		EXPECT_NEAR(B.GetMaterialEnergy(), 0, 1e-10); B.SetTetrahedronMaterial(0, -1);
		for (int I : B.GetTetrahedra()[0].Edges)
		    EXPECT(B.GetEdges()[I].Enabled);
		Reject([&] { B.SetTetrahedronMaterial(99, A); }); Reject([&] { B.SetTetrahedronMaterial(0, 99); });
		M.PoissonRatio = 0.5; Reject([&] { B.SetMaterial(A, M); }); EXPECT(B.GetMaterials()[A].PoissonRatio == 0.3);
		Reject([&] { B.GetTetrahedronMaterialResponse(0); });
	}
	void ValidationAndRecovery()
	{
		Vector3 R[] = { Vector3(0), Vector3::UnitX(), Vector3::UnitY(), Vector3::UnitZ() }; const Riemann::TetrahedralRestShape Shape = TetrahedralRestShape::Create(R);
		Vector3 P[4]; Vector3* Positions[4]; float Masses[] = { 1, 1, 1, 1 };
		for (int I = 0; I < 4; ++I)
		{
		    P[I] = R[I];
		    Positions[I] = &P[I];
		}
		TetrahedralMaterial M; TetrahedralMaterialState State;
		P[3].z = -0.1f;
		for (int I = 0; I < 64; ++I)
		    TetrahedralElasticity::Solve(Positions, Masses, Shape, M, State, 0.01f);
		EXPECT(Shape.Evaluate(P).Determinant() >= 0.05 - 1e-5);
		P[1].x = std::numeric_limits<float>::quiet_NaN(); const Vector3 Before = P[0];
		Reject([&] { TetrahedralElasticity::Solve(Positions, Masses, Shape, M, State, 0.01f); }); EXPECT(P[0] == Before);
		R[3] = R[2]; Reject([&] { TetrahedralRestShape::Create(R); });
		M.PoissonRatio = -0.1; EXPECT(!M.IsValid());
	}
}
void TestTetrahedralMaterial()
{
	StressAndCalibration(); RestShapesAndKernel(); MaterialAssignment(); ValidationAndRecovery();
}
}

void TestTetrahedralMaterial() { Test_TetrahedralMaterial_Cases::TestTetrahedralMaterial(); }

namespace Test_TetrahedralAsset_Cases
{
using namespace Riemann;
namespace
{
	template<class F> void Reject(F Function)
	{
	    bool Rejected = false;
	    try
	    {
		Function();
	    }
	    catch (const std::exception &)
	    {
		Rejected = true;
	    }
	    EXPECT(Rejected);
	}
	TetrahedralAssetInput Unit(float Scale = 1)
	{
		TetrahedralAssetInput Input;
		Input.Positions = { Vector3(0), Vector3(Scale, 0, 0), Vector3(0, Scale, 0), Vector3(0, 0, Scale) };
		Input.Elements.push_back({ { 0, 1, 2, 3 }, 0 }); Input.Materials[0].Density = 6;
		return Input;
	}
	Vector3 Reconstruct(const TetrahedralAsset& Asset, const TetrahedralRenderBinding& B)
	{
		DeformationGradient::DVector P(0); const Riemann::TetrahedralAssetElement& E = Asset.GetElements()[B.Element];
		for (int I = 0; I < 4; ++I)
		{
		    const Vector3 &X = Asset.GetPositions()[E.Vertices[I]];
		    P += DeformationGradient::DVector(X.x, X.y, X.z) * B.Weights[I];
		}
		return Vector3((float)P.x, (float)P.y, (float)P.z);
	}
	void PreparationAndTopology()
	{
		Riemann::TetrahedralAssetInput Input = Unit(); Input.Positions.push_back(-Vector3::UnitZ());
		Input.Materials.push_back(Input.Materials[0]); Input.Materials[1].Density = 12;
		Input.Elements.push_back({ { 0, 1, 2, 4 }, 1 }); Input.PinnedVertices = { 0 };
		const Riemann::TetrahedralAsset Asset = TetrahedralAsset::Prepare(Input);
		EXPECT(Asset.GetElements().size() == 2 && Asset.GetEdges().size() == 9 && Asset.GetBoundary().size() == 6);
		EXPECT(Asset.GetStats().ReorientedElements == 1 && Asset.GetStats().ConnectedComponents == 1);
		EXPECT_NEAR(Asset.GetStats().TotalVolume, 1.0 / 3, 1e-12); EXPECT_NEAR(Asset.GetStats().TotalMass, 3, 1e-12);
		for (int I = 0; I < 3; ++I)
		    EXPECT_NEAR(1 / Asset.GetInverseMasses()[I], 0.75, 1e-7);
		EXPECT_NEAR(1 / Asset.GetInverseMasses()[3], 0.25, 1e-7); EXPECT_NEAR(1 / Asset.GetInverseMasses()[4], 0.5, 1e-7);
		EXPECT(Asset.GetPins()[0]); double BoundaryVolume = 0;
		for (const Index3 &F : Asset.GetBoundary())
		    BoundaryVolume += Asset.GetPositions()[F.a].Dot(Asset.GetPositions()[F.b].Cross(Asset.GetPositions()[F.c])) / 6.0;
		EXPECT_NEAR(BoundaryVolume, Asset.GetStats().TotalVolume, 1e-12);
		for (size_t I = 0; I < Asset.GetPositions().size(); ++I)
		    EXPECT_NEAR((Reconstruct(Asset, Asset.GetRenderBindings()[I]) - Asset.GetPositions()[I]).Length(), 0, 1e-7);
		const std::vector<Riemann::TetrahedralRenderBinding> Face = Asset.BindPoints({ Vector3(0.2f, 0.3f, 0) }); EXPECT(Face[0].Element == 0);
		// Six tetrahedra around a cube diagonal exercise interior face cancellation
		// and connected boundary vertex links beyond a two-element fixture.
		TetrahedralAssetInput Cube;
		Cube.Positions = { Vector3(0,0,0), Vector3(1,0,0), Vector3(1,1,0), Vector3(0,1,0), Vector3(0,0,1), Vector3(1,0,1), Vector3(1,1,1), Vector3(0,1,1) };
		for (const std::array<int, 4> &T : {std::array<int, 4>{0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}, {0, 5, 1, 6}})
		    Cube.Elements.push_back({T, 0});
		const Riemann::TetrahedralAsset Box = TetrahedralAsset::Prepare(Cube); EXPECT(Box.GetBoundary().size() == 12); EXPECT_NEAR(Box.GetStats().TotalVolume, 1, 1e-12);
		Riemann::TetrahedralAssetInput Separate = Unit();
		for (const Vector3 &P : Unit().Positions)
		    Separate.Positions.push_back(P + Vector3(3, 0, 0));
		Separate.Elements.push_back({ {4,5,6,7}, 0 }); EXPECT(TetrahedralAsset::Prepare(Separate).GetStats().ConnectedComponents == 2);
	}
	void InvalidAssets()
	{
		Riemann::TetrahedralAssetInput Bad = Unit(); Bad.Elements[0].Vertices[3] = 8; Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.Elements.push_back(Bad.Elements[0]); Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.Elements[0].Material = 1; Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.Positions.push_back(Vector3(2)); Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.Positions[3].z = 1e-7f; Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.Positions[0].x = std::numeric_limits<float>::infinity(); Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.PinnedVertices = { -1 }; Reject([&] { TetrahedralAsset::Prepare(Bad); });
		// Geometric overlap without any shared connectivity must also fail.
		Bad = Unit();
		for (const Vector3 &P : Unit().Positions)
		    Bad.Positions.push_back(P + Vector3(0.1f));
		Bad.Elements.push_back({ {4,5,6,7}, 0 }); Reject([&] { TetrahedralAsset::Prepare(Bad); });
		// Two otherwise closed volumes joined at one vertex form a pinched boundary.
		Bad = Unit(); Bad.Positions.insert(Bad.Positions.end(), { -Vector3::UnitX(), -Vector3::UnitY(), -Vector3::UnitZ() });
		Bad.Elements.push_back({ {0,4,5,6}, 0 }); Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.Positions.push_back(Vector3(0,0,2)); Bad.Elements.push_back({ {0,1,2,4}, 0 }); Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.RenderPositions = { Vector3(0) }; Reject([&] { TetrahedralAsset::Prepare(Bad); });
		Bad = Unit(); Bad.RenderPositions = Bad.Positions; Bad.RenderTriangles = { Index3(0,1,1) }; Reject([&] { TetrahedralAsset::Prepare(Bad); });
		TetrahedralAsset Empty; Reject([&] { Empty.GetPositions(); }); Reject([&] { Empty.BindPoints({ Vector3(0) }); });
		Riemann::TetrahedralAssetSettings Settings = TetrahedralAssetSettings(); Settings.MinimumQuality = 2; EXPECT(!Settings.IsValid());
	}
	void BindingAndAffineRendering()
	{
		for (float Scale : { 0.001f, 1.0f, 1000.0f })
		{
			Riemann::TetrahedralAssetInput Input = Unit(Scale); Input.RenderPositions = { Vector3(0.2f,0.2f,0.2f)*Scale, Vector3(0.5f,0.1f,0.1f)*Scale, Vector3(0.1f,0.5f,0.1f)*Scale,
				Vector3(0.2f,0.2f,-0.05f)*Scale }; Input.RenderTriangles = { Index3(0,1,2), Index3(0,3,1) };
			Reject([&] { TetrahedralAsset::Prepare(Input); });
			TetrahedralAssetSettings Settings; Settings.AllowExtrapolation = true;
			const Riemann::TetrahedralAsset Asset = TetrahedralAsset::Prepare(Input, Settings); EXPECT(Asset.GetStats().ExtrapolatedVertices == 1);
			for (size_t I = 0; I < Input.RenderPositions.size(); ++I)
			    EXPECT_NEAR((Reconstruct(Asset, Asset.GetRenderBindings()[I]) - Input.RenderPositions[I]).Length() / Scale, 0, 2e-7);
			EXPECT(*std::min_element(Asset.GetRenderBindings()[3].Weights.begin(), Asset.GetRenderBindings()[3].Weights.end()) < 0);
			Reject([&] { Asset.BindPoints({ Vector3(0,0,-2)*Scale }); });
			std::vector<Vector3> Samples;
			for (int I = 0; I <= 10; ++I)
			    for (int J = 0; J + I <= 10; ++J)
				Samples.push_back(Vector3(I/10.0f, J/10.0f, 0)*Scale);
			const std::vector<Riemann::TetrahedralRenderBinding> Bindings = Asset.BindPoints(Samples);
			for (size_t I = 0; I < Samples.size(); ++I)
			    EXPECT_NEAR((Reconstruct(Asset, Bindings[I]) - Samples[I]).Length() / Scale, 0, 2e-7);
			DeformableBody Body; Body.InitializeAsset(Asset); Riemann::Geometry* Geometry = Body.GetRenderGeometry(); Riemann::TriangleMesh* Mesh = Geometry->GetShapeObj<TriangleMesh>();
			struct AffineCallable
			{
				float& Scale;

				Vector3 operator()(const Vector3& P) const
				{ return Vector3(1.2f*P.x+0.3f*P.y, -0.2f*P.x+0.9f*P.y+0.1f*P.z, 1.1f*P.z) + Vector3(2,-1,3)*Scale; }
			};
			AffineCallable Affine{Scale};
			for (int I = 0; I < Body.GetParticleCount(); ++I)
			    EXPECT(Body.SetParticlePosition(I, Affine(Input.Positions[I])));
			for (size_t I = 0; I < Input.RenderPositions.size(); ++I)
			    EXPECT_NEAR((Mesh->Vertices[I] - Affine(Input.RenderPositions[I])).Length() / Scale, 0, 1e-6);
			EXPECT(Body.GetSurfaceTriangles().size() == 4 && Mesh->NumTriangles == 2);
			for (const Vector3 &N : Mesh->mNormals)
			    EXPECT_NEAR(N.Length(), 1, 1e-6);
			EXPECT(!Geometry->IsQueryEnabled() && !Geometry->IsSimulationEnabled());
			Body.SetParticleVelocity(1, Vector3(0.1f)); const Vector3 Velocity = Body.GetParticle(1).Velocity;
			const Riemann::BarycentricPoint Point = BarycentricPoint::Tetrahedron({0,1,2,3}, {0.25,0.25,0.25,0.25}); Body.AttachToWorld(Point, Body.GetPointPosition(Point));
			Body.UseEmbeddedRenderMesh(false); EXPECT(Body.GetRenderGeometry() == Geometry && Mesh->NumTriangles == 4);
			EXPECT(Body.GetAttachmentCount() == 1 && Body.GetParticle(1).Velocity == Velocity);
			Body.UseEmbeddedRenderMesh(true); EXPECT(Mesh->NumTriangles == 2 && Body.GetRenderGeometry() == Geometry);
			Body.Reset();
			for (size_t I = 0; I < Input.RenderPositions.size(); ++I)
			    EXPECT_NEAR((Mesh->Vertices[I] - Input.RenderPositions[I]).Length() / Scale, 0, 2e-7);
		}
		// Distance alone cannot admit large barycentric weights in thin elements.
		Riemann::TetrahedralAssetInput Input = Unit(); Input.Positions[3].z = 0.01f; Riemann::TetrahedralAssetSettings Settings = TetrahedralAssetSettings(); Settings.AllowExtrapolation = true; Settings.MaximumExtrapolationWeight = 1;
		const Riemann::TetrahedralAsset Thin = TetrahedralAsset::Prepare(Input, Settings); Reject([&] { Thin.BindPoints({ Vector3(0.2f,0.2f,-0.02f) }); });
	}
}
void TestTetrahedralAsset()
{
	PreparationAndTopology();
	InvalidAssets();
	BindingAndAffineRendering();
}
}

void TestTetrahedralAsset() { Test_TetrahedralAsset_Cases::TestTetrahedralAsset(); }

namespace Test_ProjectiveDynamics_Cases
{
using namespace Riemann;
namespace
{
	using DVector = DeformationGradient::DVector;
	DVector Double(const Vector3& P) { return DVector(P.x,P.y,P.z); }
	template<class F> void Reject(F Function)
	{
	    bool Rejected = false;
	    try
	    {
		Function();
	    }
	    catch (const std::exception &)
	    {
		Rejected = true;
	    }
	    EXPECT(Rejected);
	}
	TetrahedralAsset Asset(float Scale = 1)
	{
		TetrahedralAssetInput Input; Input.Positions = { Vector3(0), Vector3(Scale,0,0), Vector3(0,Scale,0), Vector3(0,0,Scale) };
		Input.Elements.push_back({ {0,1,2,3}, 0 }); Input.Materials[0].Density = 6; Input.Materials[0].Model = TetrahedralMaterialModel::Corotated;
		return TetrahedralAsset::Prepare(Input);
	}
	void RotationsAndMaterial()
	{
		for (double X : {0.0,1e-10,1.0,100.0,-0.2})
		{
			DeformationGradient F; F[0][0] = X; F[1][1] = 1; F[2][2] = 0.8; F[0][1] = 0.3;
			const Riemann::DeformationGradient R = TetrahedralElasticity::ClosestRotation(F); EXPECT_NEAR(R.Determinant(),1,1e-12);
			for (int I = 0; I < 3; ++I)
			    for (int J = 0; J < 3; ++J)
			    {
				double Dot = 0;
				for (int K = 0; K < 3; ++K)
				    Dot += R[K][I] * R[K][J];
				EXPECT_NEAR(Dot, I == J ? 1 : 0, 1e-12);
			    }
		}
		TetrahedralMaterial Material; Material.Model = TetrahedralMaterialModel::Corotated;
		DeformationGradient F; F[0][0] = 1.1; F[1][1] = 0.93; F[2][2] = 1.03; F[0][1] = 0.2;
		const Riemann::TetrahedralMaterialResponse Response = TetrahedralElasticity::Evaluate(F,Material); constexpr double H = 1e-6;
		for (int I = 0; I < 3; ++I)
		    for (int J = 0; J < 3; ++J)
		    {
			Riemann::DeformationGradient Plus=F, Minus=F; Plus[I][J]+=H; Minus[I][J]-=H;
			const double Derivative = (TetrahedralElasticity::Evaluate(Plus,Material).EnergyDensity-TetrahedralElasticity::Evaluate(Minus,Material).EnergyDensity)/(2*H);
			EXPECT_NEAR(Derivative,Response.FirstPiola[I][J],1e-5*std::max(1.0,std::abs(Derivative)));
		}
		for (double Nu : {0.0,0.25,0.49})
		{
			Material.PoissonRatio=Nu; DeformationGradient Plus,Minus;
			for (int I = 0; I < 3; ++I)
			    Plus[I][I] = Minus[I][I] = 1;
			Plus[0][0]+=H; Minus[0][0]-=H;
			const Riemann::TetrahedralMaterialResponse P=TetrahedralElasticity::Evaluate(Plus,Material), M=TetrahedralElasticity::Evaluate(Minus,Material);
			EXPECT_NEAR((P.FirstPiola[0][0]-M.FirstPiola[0][0])/(2*H),Material.LameLambda()+2*Material.ShearModulus(),1e-5*Material.YoungModulus);
			EXPECT_NEAR((P.FirstPiola[1][1]-M.FirstPiola[1][1])/(2*H),Material.LameLambda(),1e-5*Material.YoungModulus);
		}
	}
	void GlobalEquationAndScale()
	{
		for (float Scale : {0.001f,1.0f,1000.0f})
		{
			const Riemann::TetrahedralAsset Prepared=Asset(Scale); std::vector<Maths::TVector3<float>> Positions=Prepared.GetPositions(); Positions[1].x *= 1.1f; const std::vector<Maths::TVector3<float>> Predicted=Positions;
			ProjectiveDynamicsElement Element; Element.Particles={0,1,2,3}; Element.Rest=Prepared.GetRestShapes()[0]; Element.ShearModulus=500;
			std::vector<ProjectiveDynamicsParticle> Particles;
			for (int I = 0; I < 4; ++I)
			    Particles.push_back({&Positions[I], Prepared.GetInverseMasses()[I]});
			const double Dt=0.01*Scale, Weight=2*Element.ShearModulus*Element.Rest.Volume;
			const Riemann::DeformationGradient Rotation=TetrahedralElasticity::ClosestRotation(Element.Rest.Evaluate(Positions.data()));
			ProjectiveDynamicsProjection Solver; Solver.Begin(Particles,{Element},Dt); EXPECT(Solver.Project()); EXPECT(Solver.GetStats().Converged);
			EXPECT_NEAR(Solver.GetStats().AcceptedStep,1,1e-12);
			Riemann::DeformationGradient Difference=Element.Rest.Evaluate(Positions.data());
			for (int I = 0; I < 3; ++I)
			    for (int J = 0; J < 3; ++J)
				Difference[I][J] -= Rotation[I][J];
			DVector Momentum(0); double Residual=0,Reference=0;
			for (int I=0;I<4;++I)
			{
				const Maths::TVector3<double> Change=Double(Positions[I])-Double(Predicted[I]); const double Mass=1.0/Particles[I].InverseMass;
				const Maths::TVector3<double> Force=(Difference*Element.Rest.Gradients[I])*Weight;
				Residual+=(Change*(Mass/(Dt*Dt))+Force).SquareLength(); Reference+=Force.SquareLength(); Momentum+=Change*Mass;
			}
			EXPECT(std::sqrt(Residual/std::max(Reference,1e-100))<1e-4);
			EXPECT(std::hypot(std::hypot(Momentum.x,Momentum.y),Momentum.z)/(Scale*Prepared.GetStats().TotalMass)<1e-7);
			Solver.End(); Reject([&]{Solver.Project();});
			Particles[0].InverseMass=0; const Vector3 Pinned=Positions[0]; Solver.Begin(Particles,{Element},Dt);
			for (int I = 0; I < 8; ++I)
			    Solver.Project();
			EXPECT(Positions[0] == Pinned);
			Particles[1].Position=Particles[0].Position; Reject([&]{Solver.Begin(Particles,{Element},Dt);});
		}
	}
	void FailedPreparation()
	{
		DeformableBodySettings Settings; Settings.ProjectiveMaterials=true; Settings.Gravity=Vector3::Zero();
		DeformableBody A(Settings),B(Settings); A.InitializeAsset(Asset()); B.InitializeAsset(Asset(1000));
		const Riemann::TetrahedralMaterial Normal=B.GetMaterials()[0]; Riemann::TetrahedralMaterial Huge=Normal; Huge.YoungModulus=1e307; EXPECT(Huge.IsValid()); B.SetMaterial(0,Huge);
		A.AttachToBody(BarycentricPoint::Vertex(0),&B,BarycentricPoint::Vertex(0));
		Reject([&]{DeformableBody::SimulateGroup({&A,&B},0.01f);});
		bool Recovered=true;
		try { A.SetProjectiveMaterialSolver(false); B.SetMaterial(0,Normal); DeformableBody::SimulateGroup({&A,&B},0.01f); }
		catch (const std::exception &)
		{
		    Recovered = false;
		}
		EXPECT(Recovered);
	}
}
void TestProjectiveDynamics()
{
	RotationsAndMaterial(); GlobalEquationAndScale(); FailedPreparation();
}
}

void TestProjectiveDynamics() { Test_ProjectiveDynamics_Cases::TestProjectiveDynamics(); }
