#include "Test.h"
#include <functional>
#include "../Src/Deformation/Cloth.h"
#include "../Src/Collision/GeometryObject.h"
#include "../Src/CollisionPrimitive/TriangleMesh.h"
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <cmath>

namespace
{
	using namespace Riemann;
	ClothSettings Settings()
	{
		ClothSettings S; S.Model = ClothModel::TriangleStrain; S.Gravity = Vector3::Zero(); S.Damping = 1; S.SolverIterations = 20; return S;
	}
	ClothMesh Triangle()
	{
		ClothMesh M; M.Positions = { Vector3(0, 0, 0), Vector3(2, 0, 0), Vector3(0, 1, 0) };
		M.Triangles = { Index3(0, 1, 2) }; M.InverseMasses = { 1, 1, 1 }; return M;
	}
	ClothMesh Hinge()
	{
		Riemann::ClothMesh M = Triangle(); M.Positions.push_back(Vector3(0.7f, -1, 0)); M.Triangles.emplace_back(1, 0, 3); M.InverseMasses.push_back(1); return M;
	}
	void DerivativesAndObjectivity()
	{
		const Riemann::ClothMesh M = Hinge(); ClothTopology Topology(M); const Riemann::ClothTriangle& T = Topology.GetTriangles()[0];
		Vector3 P[3] = { Vector3(0.2f, 0.1f, -0.1f), Vector3(2.2f, 0.15f, 0.3f), Vector3(0.4f, 1.4f, 0.1f) };
		constexpr float DifferenceStep = 0.001f;
		for (int Channel = 0; Channel < 3; ++Channel)
		{
			float Value; Vector3 G[3]; EXPECT(ClothTopology::EvaluateStrain(T, P, Channel, Value, G));
			EXPECT_NEAR((G[0] + G[1] + G[2]).Length(), 0, 1e-6f);
			EXPECT_NEAR((P[0].Cross(G[0]) + P[1].Cross(G[1]) + P[2].Cross(G[2])).Length(), 0, 1e-6f);
			for (int I = 0; I < 3; ++I)
			    for (int Axis = 0; Axis < 3; ++Axis)
			    {
				Vector3 Q[3] = { P[0], P[1], P[2] }, Unused[3]; float Plus, Minus;
				Q[I][Axis] += DifferenceStep; EXPECT(ClothTopology::EvaluateStrain(T, Q, Channel, Plus, Unused));
				Q[I][Axis] -= 2 * DifferenceStep; EXPECT(ClothTopology::EvaluateStrain(T, Q, Channel, Minus, Unused));
				EXPECT_NEAR(G[I][Axis], (Plus - Minus) / (2 * DifferenceStep), 2e-4f);
			}
			Quaternion Rotation; Rotation.FromRotationAxis(Vector3(1, 2, 3), 1.2f); Vector3 Q[3], QG[3]; float Rotated;
			for (int I = 0; I < 3; ++I)
			    Q[I] = Rotation * P[I] + Vector3(3, -2, 1);
			EXPECT(ClothTopology::EvaluateStrain(T, Q, Channel, Rotated, QG)); EXPECT_NEAR(Value, Rotated, 1e-6f);
			for (int I = 0; I < 3; ++I)
			    EXPECT_NEAR((QG[I] - Rotation * G[I]).Length(), 0, 1e-6f);
		}
		const Riemann::ClothBend &B = Topology.GetBends()[0];
		Vector3 Q[4];
		for (int I = 0; I < 4; ++I)
		    Q[I] = M.Positions[B.Particles[I]];
		Q[2] += Vector3(0.2f, -0.1f, 0.3f); Q[3] += Vector3(0.1f, 0.1f, -0.7f);
		float Angle; Vector3 G[4]; EXPECT(ClothTopology::EvaluateBend(B, Q, Angle, G));
		Vector3 Torque = Vector3::Zero(), Sum = Vector3::Zero();
		for (int I = 0; I < 4; ++I)
		{
		    Sum += G[I];
		    Torque += Q[I].Cross(G[I]);
		}
		EXPECT_NEAR(Sum.Length(), 0, 1e-6f); EXPECT_NEAR(Torque.Length(), 0, 1e-6f);
		for (int I = 0; I < 4; ++I)
		    for (int Axis = 0; Axis < 3; ++Axis)
		    {
			Vector3 R[4] = { Q[0], Q[1], Q[2], Q[3] }, Unused[4]; float Plus, Minus;
			R[I][Axis] += DifferenceStep; EXPECT(ClothTopology::EvaluateBend(B, R, Plus, Unused));
			R[I][Axis] -= 2 * DifferenceStep; EXPECT(ClothTopology::EvaluateBend(B, R, Minus, Unused));
			EXPECT_NEAR(G[I][Axis], (Plus - Minus) / (2 * DifferenceStep), 2e-4f);
		}
		Q[2] = Q[0]; EXPECT(!ClothTopology::EvaluateBend(B, Q, Angle, G));
	}
	void TopologyValidationAndRendering()
	{
	    const std::function<void(const std::function<void()>&)> Reject = [](const std::function<void()>& Build)
	    {
		bool Rejected = false;
		try
		{
		    Build();
		}
		catch (const std::invalid_argument &)
		{
		    Rejected = true;
		}
		EXPECT(Rejected);
	    };
	    Riemann::ClothMesh M = Triangle();
	    M.InverseMasses.clear();
	    ClothSystem Cloth(Settings(), M);
	    Riemann::ClothMesh Mixed = Hinge();
	    Mixed.Positions[2].y = 0.0001f;
	    Mixed.Positions[3].y = -1000;
	    ClothTopology MixedTopology(Mixed);
	    EXPECT(MixedTopology.GetBends().size() == 1);
	    float Mass = 0;
	    for (int I = 0; I < 3; ++I)
		Mass += 1 / Cloth.GetParticle(I).InverseMass;
	    EXPECT_NEAR(Mass, 1, 1e-6f);
	    Riemann::ClothMesh Invalid = M;
	    Invalid.Triangles.push_back(Invalid.Triangles[0]);
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Invalid = M;
	    Invalid.Triangles[0].a = -1;
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Invalid = M;
	    Invalid.Positions[2] = Invalid.Positions[0];
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Invalid = Hinge();
	    Invalid.Triangles[1] = Index3(0, 1, 3);
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Invalid = M;
	    Invalid.MaterialCoordinates.assign(3, Vector2(0));
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Invalid = M;
	    Invalid.Positions.push_back(Vector3(1, 1, 1));
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Invalid = M;
	    Invalid.InverseMasses = {1, -1, 1};
	    Reject([&]
		   {
		       ClothTopology T(Invalid);
		   });
	    Riemann::ClothSettings S = Settings();
	    S.SurfaceDensity = 0;
	    Reject([&]
		   {
		       ClothSystem C(S, M);
		   });
	    Reject([&]
		   {
		       Cloth.SetAnimationWeights({1, 2, 1});
		   });
	    Reject([&]
		   {
		       Cloth.SetAnimationPose({});
		   });
	    Riemann::ClothMaterial Material = Cloth.GetSettings().Material;
	    Material.BendingCompliance = -1;
	    Reject([&]
		   {
		       Cloth.SetMaterial(Material);
		   });
	    Cloth.Simulate(std::numeric_limits<float>::quiet_NaN());
	    EXPECT(Cloth.GetParticle(0).Position == M.Positions[0]);
	    EXPECT(!Cloth.PinParticle(-1, Vector3::Zero()));
	    EXPECT(!Cloth.PinParticle(0, Vector3(std::numeric_limits<float>::infinity())));
	    // Rendering must retain 32-bit indices past 65535; no imported mesh is used.
	    S = Settings();
	    S.Rows = S.Columns = 257;
	    ClothSystem Large(S, Vector3::Zero(), Vector3::UnitX(), Vector3::UnitY());
	    const Riemann::TriangleMesh *Render = Large.GetRenderGeometry()->GetShapeObj<TriangleMesh>();
	    EXPECT(!Render->Is16bitIndices());
	    EXPECT(Render->GetIndices32()[3 * Render->NumTriangles - 1] == (uint32_t)Large.GetParticleCount() - 1);
	    EXPECT(!Large.GetRenderGeometry()->IsQueryEnabled() && !Large.GetRenderGeometry()->IsSimulationEnabled());
	}
}
void TestClothModel()
{
	DerivativesAndObjectivity();
	TopologyValidationAndRendering();
}
