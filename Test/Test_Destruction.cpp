#include "../Src/RigidBodyDynamics/Island.h"
#include "Test.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <vector>
#include "../Src/Destruction/Fracture.h"
#include "../Src/Destruction/GraphPartition.h"
#include "../Src/Destruction/DestructionSet.h"
#include "../Src/Geometry/MeshCut.h"
#include "../Src/Geometry/MeshValidator.h"
#include "../Src/Destruction/StrainSolver.h"
#include "../Src/Destruction/VoronoiTessellation.h"
#include "../Src/Collision/GeometryObject.h"
#include "../Src/Geometry/DynamicMesh.h"
#include "../Src/RigidBodyDynamics/CollidingContact.h"
#include "../Src/RigidBodyDynamics/PhysicsWorld.h"
#include "../Src/CollisionPrimitive/ConvexMesh.h"
#include "../Src/Geometry/ConvexHull3.h"
#include <limits>
#include <map>
#include <stdexcept>
#include <set>
#include "../Src/Collision/GeometryQuery.h"
#include "../Src/Deformation/DeformableBody.h"

using namespace Riemann;

static int CountValidTriangles(const DynamicMesh& mesh)
{
	int count = 0;
	for (int tid = 0; tid < mesh.GetTriangleCount(); ++tid)
	{
		if (mesh.IsTriangleFast(tid))
		{
			++count;
		}
	}
	return count;
}

static Box3 MakeChunkBounds(float x0, float x1)
{
	return Box3(Vector3(x0, 0.0f, 0.0f), Vector3(x1, 1.0f, 1.0f));
}

static DynamicMesh MakeChunkMesh(const Box3& bounds)
{
	Vector3 vertices[8];
	Box3::GetVertices(bounds.Min, bounds.Max, vertices);

	DynamicMesh mesh;
	for (int vertexIndex = 0; vertexIndex < 8; ++vertexIndex)
	{
		mesh.AppendVertex(vertices[vertexIndex]);
	}

	mesh.AppendTriangle(0, 2, 1);
	mesh.AppendTriangle(1, 2, 3);
	mesh.AppendTriangle(4, 5, 6);
	mesh.AppendTriangle(5, 7, 6);
	mesh.AppendTriangle(0, 1, 4);
	mesh.AppendTriangle(1, 5, 4);
	mesh.AppendTriangle(2, 6, 3);
	mesh.AppendTriangle(3, 6, 7);
	mesh.AppendTriangle(0, 4, 2);
	mesh.AppendTriangle(2, 4, 6);
	mesh.AppendTriangle(1, 3, 5);
	mesh.AppendTriangle(3, 7, 5);
	mesh.BuildBounds();
	return mesh;
}

static DestructionFractureSettings MakeHierarchicalFractureSettings()
{
	DestructionFractureSettings settings;
	settings.RandomSeed = 7321;
	settings.MaxChunkCount = 64;
	settings.CutRetryCount = 8;
	settings.MinChunkVolume = 0.001f;
	settings.BondStrength = 1.0f;
	settings.DamageAttenuation = 0.55f;
	settings.NeighborDamageFraction = 0.10f;

	DestructionFractureLevel firstLevel;
	firstLevel.MinPieceCount = 5;
	firstLevel.MaxPieceCount = 5;
	firstLevel.PreserveLargestPieces = 2;
	firstLevel.ChildFractureProbability = 1.0f;
	firstLevel.BreakThreshold = 5.0f;
	firstLevel.StrengthVariation = 0.10f;
	firstLevel.UseClusteredVoronoi = true;
	settings.Levels.push_back(firstLevel);

	DestructionFractureLevel secondLevel;
	secondLevel.MinPieceCount = 3;
	secondLevel.MaxPieceCount = 3;
	secondLevel.ChildFractureProbability = 1.0f;
	secondLevel.BreakThreshold = 40.0f;
	secondLevel.StrengthVariation = 0.15f;
	secondLevel.UseClusteredVoronoi = false;
	settings.Levels.push_back(secondLevel);

	DestructionFractureLevel thirdLevel;
	thirdLevel.MinPieceCount = 2;
	thirdLevel.MaxPieceCount = 2;
	thirdLevel.ChildFractureProbability = 1.0f;
	thirdLevel.BreakThreshold = 250.0f;
	thirdLevel.StrengthVariation = 0.20f;
	thirdLevel.UseClusteredVoronoi = false;
	settings.Levels.push_back(thirdLevel);
	return settings;
}

void TestMetis()
{
	int nVertices = 8;
	std::vector<int> nodes;
	for (int i = 0; i < nVertices; ++i)
	{
		nodes.push_back(i);
	}
	std::vector<std::vector<int>> part;
	std::vector<int> xadj = { 0,2,4,7,10,13,16,18,20 };
	std::vector<int> adjncy = { 1,2,0,3,0,3,4,1,2,5,2,5,6,3,4,7,4,7,5,6 };
	PartitionCsrGraph(nodes, xadj, adjncy, nullptr, 2, part);

	EXPECT(part.size() == 2);
	EXPECT(part[0].size() == 4);
	EXPECT(part[1].size() == 4);
	return ;
}

void TestVoronoiMesh()
{
	printf("Running TestVoronoiMesh\n");

	std::vector<Vector3> points;
	Voronoi3::GenerateRandomPoints(Box3::Unit(), 100, points);

	VoronoiMesh mesh(points, Box3::Unit(), 1e-3f);
	EXPECT(mesh.GetMeshCount() == 100);
	EXPECT(mesh.GetTotalTriangleCount() > 0);
	for (int index = 0; index < mesh.GetMeshCount(); ++index)
	{
		const DynamicMesh* cellMesh = mesh.GetMesh(index);
		EXPECT(cellMesh != nullptr);
		EXPECT(cellMesh == nullptr || CountValidTriangles(*cellMesh) > 0);
	}

	std::vector<Vector3> twoPoints;
	twoPoints.push_back(Vector3(-0.25f, 0.0f, 0.0f));
	twoPoints.push_back(Vector3( 0.25f, 0.0f, 0.0f));

	VoronoiMesh singlePlane(twoPoints, Box3::Unit(), 1e-3f);
	EXPECT(singlePlane.GetMeshCount() == 2);
	EXPECT(singlePlane.GetTotalTriangleCount() > 0);

	return;
}

void TestConnectionGraphDestruction()
{
	printf("Running TestConnectionGraphDestruction\n");

	ConnectionGraph graph;
	graph.AddBond(0, 1, DestructionBondType::Connect, 0.5f, 10);
	graph.AddBond(1, 2, DestructionBondType::Support, 2.0f, 11);
	graph.AddBond(2, 3, DestructionBondType::Connect, 0.25f, 12);

	EXPECT(graph.Size() == 4);
	EXPECT(graph.HasBond(0, 1));
	EXPECT(graph.HasBond(1, 0));
	EXPECT(graph.GetBondType(1, 2) == DestructionBondType::Support);
	EXPECT(graph.GetBondType(2, 1) == DestructionBondType::BeSupported);

	BitSet connectedOnly = graph.FindSupported(0, DestructionBondMaskConnect);
	EXPECT(connectedOnly.get(0));
	EXPECT(connectedOnly.get(1));
	EXPECT(!connectedOnly.get(2));

	std::vector<std::pair<int, int>> shockBreaks;
	graph.ShockPropagation(0, 10.0f, 0.5f, shockBreaks);
	EXPECT(!shockBreaks.empty());

	graph.BreakBond(1, 2);
	EXPECT(!graph.HasBond(1, 2));
	EXPECT(!graph.HasBond(2, 1));
	EXPECT(!graph.GetBrokenBonds().empty());

	graph.BreakBondsByType(0, DestructionBondMaskConnect);
	EXPECT(!graph.HasBond(0, 1));
}

void TestConnectionGraphPartition()
{
	printf("Running TestConnectionGraphPartition\n");

	ConnectionGraph graph;
	graph.AddBond(0, 1, DestructionBondType::Connect, 1.0f, 0);
	graph.AddBond(1, 2, DestructionBondType::Connect, 1.0f, 1);
	graph.AddBond(2, 3, DestructionBondType::Connect, 1.0f, 2);
	graph.AddBond(3, 4, DestructionBondType::Connect, 1.0f, 3);
	graph.AddBond(4, 5, DestructionBondType::Connect, 1.0f, 4);

	std::vector<int> nodes;
	for (int i = 0; i < 6; ++i)
	{
		nodes.push_back(i);
	}

	DestructionBreakStatus status = graph.BreakGraph(nodes, 2);
	EXPECT(status == DestructionBreakStatus::Success);
	EXPECT(!graph.GetBrokenBonds().empty());
}

void TestDestructionEvents()
{
	printf("Running TestDestructionEvents\n");

	DestructionSet destructSet;
	destructSet.AddChunk(MakeChunkBounds(0.0f, 1.0f), 1.0f, false);
	destructSet.AddChunk(MakeChunkBounds(1.0f, 2.0f), 1.0f, false);
	destructSet.AddBond(0, 1, DestructionBondType::Connect, 1.0f, 0);
	destructSet.RebuildClustersFromGraph();

	destructSet.AddDestructionInfo(DestructionEventType::SelfCollapse, { 1 });
	uint32_t flags = destructSet.ProcessDestructionInfo();
	EXPECT((flags & (1u << (int)DestructionEventType::SelfCollapse)) != 0);
	EXPECT(destructSet.GetChunks()[1].IsSmashed);
	EXPECT(destructSet.GetChunks()[1].IsFree);

	DestructionSet::Stats stats = destructSet.GetStats();
	EXPECT(stats.SmashedCount == 1);
}

void TestDestructionMomentum()
{
	printf("Running TestDestructionMomentum\n");

	DestructionSet destructSet;
	for (int i = 0; i < 6; ++i)
	{
		destructSet.AddChunk(MakeChunkBounds((float)i, (float)i + 1.0f), 1.0f, false);
		if (i > 0)
		{
			destructSet.AddBond(i - 1, i, DestructionBondType::Connect, 1.0f, i - 1);
		}
	}
	destructSet.GetDestructionConstants().MinClusterVolume = 0.0f;
	destructSet.GetDestructionConstants().Levels[0].BreakThreshold = 1.0f;
	destructSet.GetDestructionConstants().Levels[0].PartitionSize = 2;
	destructSet.RebuildClustersFromGraph();

	bool changed = destructSet.ApplyMomentum(2, Vector3(5.0f, 0.0f, 0.0f), Vector3(2.5f, 0.5f, 0.5f), Vector3::UnitX());
	EXPECT(changed);
	EXPECT(!destructSet.GetGraph().GetBrokenBonds().empty());
}

static void TestRecursiveFractureGeometry()
{
	printf("Running TestRecursiveFractureGeometry\n");

	for (float scale : { 1.0f, 0.1f })
	{
		for (float grout : { 0.0f, 0.012f * scale })
		{
			DestructionFractureSettings settings = MakeHierarchicalFractureSettings();
			settings.MinChunkVolume *= scale * scale * scale;
			settings.Grout = grout;
			DynamicMesh source = MakeChunkMesh(Box3(
				Vector3(-5.0f, -4.0f, -3.0f) * scale,
				Vector3(5.0f, 4.0f, 3.0f) * scale));
			if (grout > 0.0f)
			{
				Quaternion rotation;
				rotation.FromRotationAxis(Vector3(0.35f, 1.0f, 0.2f).Unit(), 0.4f);
				for (int vertexID = 0; vertexID < source.GetVertexCount(); ++vertexID)
				{
				    if (source.IsVertexFast(vertexID))
					source.SetVertex(vertexID, rotation * source.GetVertex(vertexID));
				}
				source.BuildBounds();
			}

			DestructionSet destructSet;
			const bool built = destructSet.BuildHierarchicalFracture(source, settings, 1.0f);
			EXPECT(built);
			if (!built)
			{
				continue;
			}
			EXPECT(destructSet.GetChunks().size() == 20);
			double mass = 0.0;
			for (const DestructionChunk& chunk : destructSet.GetChunks())
			{
				mass += chunk.Mass;
			}
			EXPECT_NEAR(mass, 1.0, 1e-5);
		}
	}
}

static void TestPlanarCutDegeneracies()
{
	printf("Running TestPlanarCutDegeneracies\n");

	for (float scale : { 1.0f, 0.01f })
	{
		const Vector3 center = Vector3(0.25f, -0.5f, 0.75f) * scale;
		const DynamicMesh box = MakeChunkMesh(Box3(center - Vector3(scale), center + Vector3(scale)));
		DynamicMesh source;
		for (int vertexID = 0; vertexID < box.GetVertexCount(); ++vertexID)
		{
			source.AppendVertex(box.GetVertex(vertexID));
		}
		for (int triangleID = 0; triangleID < box.GetTriangleCount(); ++triangleID)
		{
			EXPECT(source.InsertTriangle(64 + triangleID * 2, box.GetTriangle(triangleID)) == EMeshResult::Ok);
		}
		source.BuildBounds();

		std::vector<std::vector<int>> islands;
		source.BuildIslands(islands);
		EXPECT(islands.size() == 1 && islands[0].size() == 12);
		source.FixTriangleOrientation(true);

		PlanarCutOptions options;
		options.ClipConvexCells = true;
		options.AssumeConvexSource = true;
		options.SnapTolerance = scale * 1e-6f;
		MeshValidationOptions validation;
		validation.AreaEpsilon *= scale * scale;
		const double sourceVolume = MeshValidator::Validate(source, validation).AbsoluteVolume;

		for (const Vector3& normal : { Vector3(1.0f, 0.0f, 0.0f), Vector3(1.0f, 1.0f, 0.0f), Vector3(1.0f, 1.0f, 1.0f) })
		{
			// Exercise tangencies and cuts through existing vertices as well as an ordinary interior cut.
			for (int vertexID = -1; vertexID < 8; ++vertexID)
			{
				std::vector<DynamicMesh> pieces;
				const Vector3 origin = vertexID < 0 ? center : source.GetVertex(vertexID);
				EXPECT(MeshCut::Cut(source, origin, normal, pieces, options));
				double volume = 0.0;
				for (const DynamicMesh& piece : pieces)
				{
					const MeshValidationReport report = MeshValidator::Validate(piece, validation);
					EXPECT(report.IsSolidCandidate());
					volume += report.AbsoluteVolume;
				}
				EXPECT_NEAR(volume, sourceVolume, sourceVolume * 1e-4);
			}
		}

		options.Grout = 0.012f * scale;
		std::vector<FracturePiece> pieces;
		EXPECT(Fracture::VoronoiFracture3D(source, pieces, 5, 7321, options));
		EXPECT(pieces.size() == 5);
		double groutedVolume = 0.0;
		for (const FracturePiece& piece : pieces)
		{
			const MeshValidationReport report = MeshValidator::Validate(piece.Mesh, validation);
			EXPECT(report.IsSolidCandidate());
			groutedVolume += report.AbsoluteVolume;
		}
		EXPECT(groutedVolume < sourceVolume);
		EXPECT(groutedVolume > sourceVolume * 0.90);

		pieces.clear();
		EXPECT(Fracture::ParallelCutX(source, pieces, 3, options));
		EXPECT(pieces.size() == 3);
		for (const FracturePiece& piece : pieces)
		{
			EXPECT(MeshValidator::Validate(piece.Mesh, validation).IsSolidCandidate());
		}
	}
}

void TestDestruction()
{
	TestMetis();
	TestVoronoiMesh();
	TestConnectionGraphDestruction();
	TestConnectionGraphPartition();
	TestDestructionEvents();
	TestDestructionMomentum();
	TestRecursiveFractureGeometry();
	TestPlanarCutDegeneracies();
}
