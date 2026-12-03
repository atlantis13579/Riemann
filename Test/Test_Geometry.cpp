
#include "Test.h"

#include <algorithm>
#include <cstdlib>
#include <vector>

#include "../Src/CollisionPrimitive/AxisAlignedBox3.h"
#include "../Src/CollisionPrimitive/Capsule3.h"
#include "../Src/CollisionPrimitive/ConvexMesh.h"
#include "../Src/CollisionPrimitive/OrientedBox3.h"
#include "../Src/CollisionPrimitive/Sphere3.h"
#include "../Src/CollisionPrimitive/StaticMesh.h"
#include "../Src/Destruction/Fracture.h"
#include "../Src/Geometry/ConvexDecomposition.h"
#include "../Src/Geometry/Spline.h"
#include "../Src/Geometry/DynamicMesh.h"
#include "../Src/Geometry/GeometryBoolean.h"
#include "../Src/Geometry/MeshCut.h"
#include "../Src/Geometry/MeshValidator.h"
#include "../Src/Geometry/Polygon3.h"
#include "../Src/Geometry/VoxelField.h"
#include "../Src/Geometry/Delaunay.h"
#include "../Src/Geometry/ConvexHull2.h"
#include "../Src/Geometry/ConvexHull3.h"
#include "../Src/Geometry/Voronoi2.h"
#include "../Src/Geometry/Voronoi3.h"
#include "../Src/Geometry/DenseTensorField3.h"
#include "../Src/Geometry/SpatialHashSparse.h"
#include "../Src/Geometry/SparseOctree.h"
#include "../Src/Modules/Tools/UE5StaticMeshParser.h"

using namespace Riemann;

void TestUE5StaticMeshParser()
{
	const Vector3 convertedVector = UE5ToRiemannVector(Vector3(1.0f, 2.0f, 3.0f));
	EXPECT(convertedVector == Vector3(1.0f, 3.0f, 2.0f));
	Quaternion ueRotation;
	ueRotation.FromRotationAxis(Vector3(1.0f, 2.0f, 3.0f), 0.73f);
	const Vector3 ueDirection(0.4f, -1.2f, 2.1f);
	const Vector3 convertedRotationResult = UE5ToRiemannQuaternion(ueRotation)
		* UE5ToRiemannVector(ueDirection);
	EXPECT((convertedRotationResult - UE5ToRiemannVector(ueRotation * ueDirection)).Length()
		< 1.0e-5f);

	UE5TriangleMeshData convertedTriangle;
	convertedTriangle.Vertices = { Vector3::Zero(), Vector3::UnitX(), Vector3::UnitY() };
	convertedTriangle.Indices = { 0, 1, 2 };
	ConvertUE5TriangleMeshToRiemann(&convertedTriangle);
	EXPECT(convertedTriangle.Vertices[2] == Vector3::UnitZ());
	EXPECT(convertedTriangle.Indices[0] == 0 && convertedTriangle.Indices[1] == 2
		&& convertedTriangle.Indices[2] == 1);
	const Vector3 convertedNormal = (convertedTriangle.Vertices[convertedTriangle.Indices[1]]
		- convertedTriangle.Vertices[convertedTriangle.Indices[0]]).Cross(
			convertedTriangle.Vertices[convertedTriangle.Indices[2]]
			- convertedTriangle.Vertices[convertedTriangle.Indices[0]]).SafeUnit();
	EXPECT(convertedNormal.Dot(Vector3::UnitY()) > 0.999f);

	const char* Filename = std::getenv("RIEMANN_UE5_STATIC_MESH_TEST");
	if (Filename == nullptr || Filename[0] == '\0')
	{
		printf("Skipping TestUE5StaticMeshParser (RIEMANN_UE5_STATIC_MESH_TEST is not set)\n");
		return;
	}

	printf("Running TestUE5StaticMeshParser\n");
	const UE5StaticMeshData Mesh = LoadUE5StaticMesh(Filename);
	if (!Mesh.Success)
	{
		printf("UE5 StaticMesh parser error: %s\n", Mesh.Error.c_str());
	}
	EXPECT(Mesh.Success);
	if (!Mesh.Success)
	{
		return;
	}
	EXPECT(!Mesh.LODs.empty());
	for (const UE5TriangleMeshData& LOD : Mesh.LODs)
	{
		EXPECT(!LOD.Vertices.empty());
		EXPECT(!LOD.Indices.empty());
		EXPECT((LOD.Indices.size() % 3) == 0);
	}
	for (const UE5SimpleCollisionData& Shape : Mesh.SimpleCollision)
	{
		switch (Shape.Type)
		{
		case UE5SimpleCollisionType::Sphere:
			EXPECT(Shape.Radius > 0.0f);
			break;
		case UE5SimpleCollisionType::Box:
			EXPECT(Shape.HalfExtent.x > 0.0f && Shape.HalfExtent.y > 0.0f && Shape.HalfExtent.z > 0.0f);
			break;
		case UE5SimpleCollisionType::Capsule:
			EXPECT(Shape.Radius > 0.0f && Shape.HalfHeight >= 0.0f);
			break;
		case UE5SimpleCollisionType::Convex:
			EXPECT(!Shape.Convex.Vertices.empty());
			EXPECT(!Shape.Convex.Indices.empty());
			break;
		}
	}
	EXPECT(Mesh.ComplexCollision.Vertices.size() == Mesh.LODs.front().Vertices.size());
	EXPECT(Mesh.ComplexCollision.Indices.size() == Mesh.LODs.front().Indices.size());
	printf("Parsed %zu LODs, %zu simple collision shapes, LOD0=%zu vertices/%zu triangles\n",
		Mesh.LODs.size(), Mesh.SimpleCollision.size(), Mesh.LODs.front().Vertices.size(), Mesh.LODs.front().Indices.size() / 3);
}

void TestParseObj()
{
	printf("Running TestParseObj\n");

	int num;
	int v[32], vt[32], vn[32];
	StaticMesh mesh;

	num = mesh.ParseFace(" 1 2 3", v, vt, vn, 32);
	EXPECT(num == 3);
	EXPECT(v[0] == 0 && v[1] == 1 && v[2] == 2);

	num = mesh.ParseFace(" 1 23 3 4333", v, vt, vn, 32);
	EXPECT(num == 4);
	EXPECT(v[0] == 0 && v[1] == 22 && v[2] == 2 && v[3] == 4332);

	num = mesh.ParseFace(" 1 23 3 4333 22", v, vt, vn, 32);
	EXPECT(num == 5);
	EXPECT(v[0] == 0 && v[1] == 22 && v[2] == 2 && v[3] == 4332 && v[4] == 21);

	num = mesh.ParseFace(" 1/1/1 22/21/2 33/3/34", v, vt, vn, 32);
	EXPECT(num == 3);
	EXPECT(v[0] == 0 && v[1] == 21 && v[2] == 32);
	EXPECT(vt[0] == 0 && vt[1] == 20 && vt[2] == 2);
	EXPECT(vn[0] == 0 && vn[1] == 1 && vn[2] == 33);

	num = mesh.ParseFace(" 1/1/1 22/21/2 33/3/34 4/4/5", v, vt, vn, 32);
	EXPECT(num == 4);
	EXPECT(v[0] == 0 && v[1] == 21 && v[2] == 32 && v[3] == 3);
	EXPECT(vt[0] == 0 && vt[1] == 20 && vt[2] == 2 && vt[3] == 3);
	EXPECT(vn[0] == 0 && vn[1] == 1 && vn[2] == 33 && vn[3] == 4);

	num = mesh.ParseFace(" 1/1 22/21 33/3 4/4", v, vt, vn, 32);
	EXPECT(num == 4);
	EXPECT(v[0] == 0 && v[1] == 21 && v[2] == 32 && v[3] == 3);
	EXPECT(vt[0] == 0 && vt[1] == 20 && vt[2] == 2 && vt[3] == 3);

	return;
}

void TestMeshSimplify1()
{
	printf("Running TestMeshSimplify1\n");

	SimplificationConfig cfg;
	cfg.rate = 0.1f;

	StaticMesh mesh;
	EXPECT(mesh.LoadObj(TestDataPath("bunny.obj").c_str()));
	const int sourceTriangleCount = mesh.GetTriangleCount();
	EXPECT(mesh.Simplify(cfg));
	EXPECT(mesh.GetTriangleCount() > 0 && (int)mesh.GetTriangleCount() <= sourceTriangleCount / 10 + 1);
	mesh.ExportObj(TestOutputPath("bunny2.obj").c_str());

	StaticMesh qemMesh;
	EXPECT(qemMesh.LoadObj(TestDataPath("bunny.obj").c_str()));
	std::vector<Vector3> qemVertices;
	std::vector<int> qemIndices;
	EXPECT(SimplifyMeshGarlandQEM(
		qemMesh.GetVertexBuffer(),
		qemMesh.GetIndexBuffer(),
		qemMesh.GetVertexCount(),
		qemMesh.GetTriangleCount(),
		qemMesh.Is16bitIndices(),
		cfg,
		qemVertices,
		qemIndices));
	EXPECT(!qemVertices.empty() && !qemIndices.empty());
	EXPECT((int)(qemIndices.size() / 3) <= sourceTriangleCount / 10 + 1);
	const MeshValidationReport sourceReport = MeshValidator::Validate(qemMesh);
	MeshValidationOptions qemValidationOptions;
	qemValidationOptions.CheckSelfIntersections = true;
	const MeshValidationReport qemReport = MeshValidator::Validate(
		qemVertices.data(), (uint32_t)qemVertices.size(),
		reinterpret_cast<const uint32_t*>(qemIndices.data()), (uint32_t)(qemIndices.size() / 3), qemValidationOptions);
	EXPECT(qemReport.ConnectedComponentCount == sourceReport.ConnectedComponentCount);
	EXPECT(qemReport.BoundaryEdgeCount == sourceReport.BoundaryEdgeCount);
	EXPECT(qemReport.NonManifoldEdgeCount == 0);
	EXPECT(qemReport.NonManifoldVertexCount == 0);
	EXPECT(qemReport.DegenerateTriangleCount == 0);
	EXPECT(qemReport.DuplicateTriangleCount == 0);
	EXPECT(qemReport.SameDirectionEdgeCount == 0);
	EXPECT(qemReport.SelfIntersectionCount == 0);
	EXPECT_FALSE(qemReport.SelfIntersectionTestLimitReached);
	EXPECT(qemReport.AbsoluteVolume > sourceReport.AbsoluteVolume * 0.5);
	EXPECT(qemReport.AbsoluteVolume < sourceReport.AbsoluteVolume * 1.5);

	// An open grid exercises boundary-edge collapses and exact face budgeting.
	const Vector3 openVertices[] = {
		Vector3(0.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f), Vector3(2.0f, 0.0f, 0.0f),
		Vector3(0.0f, 1.0f, 0.0f), Vector3(1.0f, 1.0f, 0.0f), Vector3(2.0f, 1.0f, 0.0f),
		Vector3(0.0f, 2.0f, 0.0f), Vector3(1.0f, 2.0f, 0.0f), Vector3(2.0f, 2.0f, 0.0f)
	};
	const uint32_t openIndices[] = {
		0, 1, 4, 0, 4, 3,
		1, 2, 5, 1, 5, 4,
		3, 4, 7, 3, 7, 6,
		4, 5, 8, 4, 8, 7
	};
	SimplificationConfig openCfg;
	openCfg.rate = 1.0f;
	openCfg.faces = 2;
	std::vector<Vector3> openResultVertices;
	std::vector<int> openResultIndices;
	EXPECT(SimplifyMeshGarlandQEM(openVertices, openIndices, 9, 8, false, openCfg, openResultVertices, openResultIndices));
	EXPECT(openResultIndices.size() == 6);
	for (int index : openResultIndices)
	{
		EXPECT(index >= 0 && index < (int)openResultVertices.size());
	}
	const MeshValidationReport openReport = MeshValidator::Validate(
		openResultVertices.data(), (uint32_t)openResultVertices.size(),
		reinterpret_cast<const uint32_t*>(openResultIndices.data()), (uint32_t)(openResultIndices.size() / 3));
	EXPECT(openReport.NonManifoldEdgeCount == 0);
	EXPECT(openReport.NonManifoldVertexCount == 0);
	EXPECT(openReport.DegenerateTriangleCount == 0);
	EXPECT(openReport.DuplicateTriangleCount == 0);
	EXPECT(openReport.SameDirectionEdgeCount == 0);
}

void TestClip()
{
	printf("Running TestClip\n");

	Vector3 poly1[] = { Vector3(0, 0, 0), Vector3(4, 0, 0), Vector3(4, 4, 0), Vector3(0, 4, 0) };
	Vector3 poly2[] = { Vector3(-1, -1, 0), Vector3(-1, 1, 0), Vector3(1, 1, 0), Vector3(1, -1, 0) };
	Vector3 poly3[] = { Vector3(2, 5, -1), Vector3(2, 5, 1), Vector3(5, 2, 1), Vector3(5, 2, -1) };

	int c1 = 0, c2 = 0;
	Vector3 clip1[8], clip2[8];

	ClipPolygonByPlane3D(poly1, 4, Vector3(1, 1, 0), Vector3::UnitY(), clip1, &c1);
	EXPECT(c1 == 4);
	ClipPolygonByPlane3D(poly1, 4, Vector3(3, 3, 0), Vector3(3, 3, 0), clip1, &c1);
	EXPECT(c1 == 3);
	ClipPolygonByPlane3D(poly1, 4, Vector3(3, 3, 0), Vector3(-3, -3, 0), clip1, &c1);
	EXPECT(c1 == 5);
	ClipPolygonByProjectPolygon3D(poly1, 4, poly3, 4, Vector3(3, 3, 0), clip1, &c1);
	EXPECT(c1 == 6);
	ClipPolygonByProjectPolygon3D(poly1, 4, poly3, 4, Vector3(3, 3, 0), clip1, &c1);
	EXPECT(c1 == 6);
	ClipPolygonByAABB3D(poly1, 4, Vector3(2, 2, -1), Vector3(5, 5, 1), clip1, &c1);
	EXPECT(c1 == 4);

	bool succ = ClipPolygonAgainPolygon3D(poly1, 4, poly2, 4, Vector3::UnitZ(), 0.02f, clip1, &c1, clip2, &c2);
	EXPECT(succ);
	return;
}

void TestCatmullRom()
{
	printf("Running TestCatmullRom\n");

	std::vector<Vector3> paths;
	paths.emplace_back(0.0f, 0.0f, 0.0f);
	paths.emplace_back(0.0f, 1.0f, 0.0f);
	paths.emplace_back(2.0f, 1.0f, 0.0f);

	std::vector<SplineNode> smoothed = CatmullRom::Smoothing(paths, 0.2f);

	EXPECT(smoothed.size() == 16);
	EXPECT(smoothed[0].point == paths[0]);
	EXPECT(smoothed[5].point == paths[1]);
	EXPECT(smoothed[15].point == paths[2]);
	return;
}

void TestVoronoi2d()
{
	printf("Running TestVoronoi2d\n");

	std::vector<Vector2> points;
	points.emplace_back(0.0f, 0.0f);
	points.emplace_back(0.0f, -1.0f);
	points.emplace_back(1.0f, -1.0f);
	points.emplace_back(1.0f, -2.0f);
	points.emplace_back(2.0f, -2.0f);
	points.emplace_back(2.0f, -1.0f);
	points.emplace_back(3.0f, -1.0f);
	points.emplace_back(3.0f, 0.0f);
	points.emplace_back(2.0f, 0.0f);
	points.emplace_back(1.0f, 0.0f);

	std::vector<DelaunayEdge> edges;
	edges.emplace_back(0, 1);
	edges.emplace_back(1, 2);
	edges.emplace_back(2, 3);
	edges.emplace_back(3, 4);
	edges.emplace_back(4, 5);
	edges.emplace_back(5, 6);
	edges.emplace_back(6, 7);
	edges.emplace_back(7, 8);
	edges.emplace_back(8, 9);
	edges.emplace_back(9, 0);

	Delaunay d1;
	EXPECT(d1.Triangulate(points));
	EXPECT(d1.Triangles.size() == 10);

	ConstrainedDelaunay d2;
	EXPECT(d2.Triangulate(points, edges));
	EXPECT(d2.Triangles.size() == 8);

	return;
}

void TestVoronoi3d()
{
	printf("Running TestVoronoi3d\n");

	std::vector<Vector3> points;
	Voronoi3::GenerateRandomPoints(Box3::Unit(), 100, points);
	Voronoi3 v(points, Box3::Unit(), 1e-3f);

	std::vector<Voronoi3::Cell> cells;
	v.ComputeAllCells(cells, true);

	Voronoi3::GenerateRandomPoints(Box3::Unit(), 2, points);

	v.Set(points, Box3::Unit(), 1e-3f);
	v.Build();
	return;
}

void TestDynamicMesh()
{
	printf("Running TestDynamicMesh\n");

	AxisAlignedBox3 box1(Vector3(0.0f), Vector3(2.0f));
	AxisAlignedBox3 box2(Vector3(1.0f), Vector3(3.0f));
	std::vector<Vector3> Vertices;
	std::vector<uint16_t> Indices;
	std::vector<Vector3> Normals;

	DynamicMesh mesh1;
	box1.GetMesh2(Vertices, Indices, Normals);
	std::swap(Indices[1], Indices[2]);
	std::swap(Indices[4], Indices[5]);
	mesh1.SetData(Vertices, Indices, Normals);
	EXPECT(2 == mesh1.FixTriangleOrientation(true));
	mesh1.CalculateWeightAverageNormals();

	DynamicMesh square;
	square.AppendVertex(Vector3(0.0f, 0.0f, 0.0f));
	square.AppendVertex(Vector3(1.0f, 0.0f, 0.0f));
	square.AppendVertex(Vector3(1.0f, 1.0f, 0.0f));
	square.AppendVertex(Vector3(0.0f, 1.0f, 0.0f));
	square.AppendTriangle(0, 1, 2);
	square.AppendTriangle(0, 2, 3);

	EdgeCollapseInfo collapseInfo;
	EXPECT(square.CollapseEdge(1, 0, 0.0f, collapseInfo) == EMeshResult::Ok);
	EXPECT(!square.IsTriangle(0));
	EXPECT(square.IsTriangle(1));
	Index3 collapsedTri = square.GetTriangle(1);
	EXPECT(collapsedTri.Contains(1) && collapsedTri.Contains(2) && collapsedTri.Contains(3));

	DynamicMesh isolatedVertexMesh;
	isolatedVertexMesh.AppendVertex(Vector3(0.0f, 0.0f, 0.0f));
	FDynamicMeshEditor isolatedEditor(&isolatedVertexMesh);
	EXPECT(isolatedEditor.RemoveIsolatedVertices());
	EXPECT(!isolatedVertexMesh.IsVertex(0));

	class CountingAttribute : public DynamicMeshAttributeBase
	{
	public:
		void OnNewVertex(int, bool) override { ++NewVertexCount; }
		void OnNewTriangle(int, bool) override { ++NewTriangleCount; }

		int NewVertexCount = 0;
		int NewTriangleCount = 0;
	};

	DynamicMesh eventMesh;
	eventMesh.EnableAttributes();
	CountingAttribute* Counter = new CountingAttribute();
	eventMesh.Attributes()->AttachAttribute("counter", Counter);
	EXPECT(eventMesh.Attributes()->GetAttachedAttribute("missing") == nullptr);
	EXPECT(eventMesh.Attributes()->NumAttachedAttributes() == 1);
	eventMesh.AppendVertex(Vector3(0.0f, 0.0f, 0.0f));
	EXPECT(Counter->NewVertexCount == 1);
	EXPECT(Counter->NewTriangleCount == 0);

	DynamicMesh weightMesh;
	weightMesh.AppendVertex(Vector3(0.0f, 0.0f, 0.0f));
	weightMesh.AppendVertex(Vector3(1.0f, 0.0f, 0.0f));
	weightMesh.EnableAttributes();
	weightMesh.Attributes()->SetNumWeightLayers(1);
	float Weight = -1.0f;
	weightMesh.Attributes()->GetWeightLayer(0)->GetValue(1, &Weight);
	EXPECT(Weight == 0.0f);

	DynamicMesh uvMesh;
	uvMesh.AppendVertex(Vector3(0.0f, 0.0f, 0.0f));
	uvMesh.AppendVertex(Vector3(1.0f, 0.0f, 0.0f));
	uvMesh.AppendVertex(Vector3(0.0f, 1.0f, 0.0f));
	int TriID = uvMesh.AppendTriangle(0, 1, 2);
	uvMesh.EnableAttributes();
	DynamicMeshUVOverlay* UVs = uvMesh.Attributes()->PrimaryUV();
	int UV0 = UVs->AppendElement(Vector2(0.0f, 0.0f));
	int UV1 = UVs->AppendElement(Vector2(1.0f, 0.0f));
	int UV2 = UVs->AppendElement(Vector2(0.0f, 1.0f));
	EXPECT(UVs->SetTriangle(TriID, Index3(UV0, UV1, UV2)) == EMeshResult::Ok);
	EXPECT(UVs->CountVertexElements(0) == 1);
	EXPECT(UVs->CountVertexElements(0, true) == 1);
	Vector2 VertexUV = UVs->GetElementAtVertex(TriID, 1);
	EXPECT(VertexUV.x == 1.0f && VertexUV.y == 0.0f);
}

void TestGeometrySet()
{
	printf("Running TestGeometrySet\n");

	DynamicMesh set1;
	set1.LoadObj(TestDataPath("bunny.obj").c_str());
	Box3 box = set1.GetBounds();
	float x = box.GetCenter().x;
	float y = box.GetCenter().y;

	DynamicMesh set2;
	set2.AppendVertex(Vector3(box.Min.x, y, box.Min.z));
	set2.AppendVertex(Vector3(box.Min.x, y, box.Max.z));
	set2.AppendVertex(Vector3(box.Max.x, y, box.Max.z));
	set2.AppendVertex(Vector3(box.Max.x, y, box.Min.z));
	set2.AppendTriangle(Index3(0, 1, 2));
	set2.AppendTriangle(Index3(2, 3, 0));
	set2.BuildBounds();

	DynamicMesh set3;
	set3.AppendVertex(Vector3(x, box.Min.y, box.Min.z + 0.01f));
	set3.AppendVertex(Vector3(x, box.Min.y, box.Max.z + 0.01f));
	set3.AppendVertex(Vector3(x, box.Max.y, box.Max.z + 0.01f));
	set3.AppendTriangle(Index3(0, 1, 2));
	set3.BuildBounds();

	DynamicMeshAABBTree aabb1(&set1);
	DynamicMeshAABBTree aabb2(&set2);
	DynamicMeshAABBTree aabb3(&set3);

	IntersectionsQueryResult Result;
		
	Result = aabb1.FindAllIntersections(aabb2);
	Result = aabb2.FindAllIntersections(aabb3);

	return;
}


static Matrix3 TestRotationX(float angle)
{
	const float c = (float)std::cos(angle);
	const float s = (float)std::sin(angle);
	return Matrix3(1.0f, 0.0f, 0.0f,
		0.0f, c, -s,
		0.0f, s, c);
}

static Matrix3 TestRotationZ(float angle)
{
	const float c = (float)std::cos(angle);
	const float s = (float)std::sin(angle);
	return Matrix3(c, -s, 0.0f,
		s, c, 0.0f,
		0.0f, 0.0f, 1.0f);
}

static DynamicMesh MakeAABBMesh(const Vector3& bmin, const Vector3& bmax)
{
	std::vector<Vector3> Vertices;
	std::vector<uint16_t> Indices;
	std::vector<Vector3> Normals;

	AxisAlignedBox3 box(bmin, bmax);
	box.GetMesh2(Vertices, Indices, Normals);

	DynamicMesh mesh;
	mesh.SetData(Vertices, Indices, Normals);
	return mesh;
}

static DynamicMesh MakeOBBMesh(const Vector3& center, const Vector3& extent, const Matrix3& rotation)
{
	std::vector<Vector3> Vertices;
	std::vector<uint16_t> Indices;
	std::vector<Vector3> Normals;

	OrientedBox3 obb(center, extent, rotation);
	AxisAlignedBox3 box(-obb.Extent, obb.Extent);
	box.GetMesh2(Vertices, Indices, Normals);
	for (size_t i = 0; i < Vertices.size(); ++i)
	{
		Vertices[i] = obb.Center + obb.Rotation * Vertices[i];
		Normals[i] = obb.Rotation * Normals[i];
	}

	DynamicMesh mesh;
	mesh.SetData(Vertices, Indices, Normals);
	return mesh;
}

static DynamicMesh MakeSphereMesh(const Vector3& center, float radius)
{
	std::vector<Vector3> Vertices;
	std::vector<uint16_t> Indices;
	std::vector<Vector3> Normals;

	Sphere3 sphere(center, radius);
	sphere.GetMesh(Vertices, Indices, Normals);

	DynamicMesh mesh;
	mesh.SetData(Vertices, Indices, Normals);
	return mesh;
}

static DynamicMesh MakeCapsuleMesh(const Vector3& x0, const Vector3& x1, float radius)
{
	std::vector<Vector3> Vertices;
	std::vector<uint16_t> Indices;
	std::vector<Vector3> Normals;

	Capsule3 capsule(x0, x1, radius);
	capsule.GetMesh(Vertices, Indices, Normals);

	DynamicMesh mesh;
	mesh.SetData(Vertices, Indices, Normals);
	return mesh;
}

static float GetBoundsMaxSize(const Box3& bounds)
{
	Vector3 size = bounds.Max - bounds.Min;
	return std::max(size.x, std::max(size.y, size.z));
}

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

static bool HasRenderablePieces(const std::vector<FracturePiece>& pieces)
{
	for (const FracturePiece& piece : pieces)
	{
		if (CountValidTriangles(piece.Mesh) > 0)
		{
			return true;
		}
	}
	return false;
}

static int CountValidConnectivityEdges(const std::vector<FracturePiece>& pieces, bool& valid)
{
	valid = true;
	int edgeCount = 0;
	for (size_t pieceIndex = 0; pieceIndex < pieces.size(); ++pieceIndex)
	{
		const std::vector<int>& neighbors = pieces[pieceIndex].NeighborPieceIndices;
		for (int neighborPieceIndex : neighbors)
		{
			if (neighborPieceIndex < 0 || neighborPieceIndex >= (int)pieces.size() || neighborPieceIndex == (int)pieceIndex)
			{
				valid = false;
				continue;
			}

			const std::vector<int>& neighborList = pieces[(size_t)neighborPieceIndex].NeighborPieceIndices;
			if (std::find(neighborList.begin(), neighborList.end(), (int)pieceIndex) == neighborList.end())
			{
				valid = false;
			}

			if ((int)pieceIndex < neighborPieceIndex)
			{
				++edgeCount;
			}
		}
	}
	return edgeCount;
}

static bool HasValidPieceConnectivity(const std::vector<FracturePiece>& pieces)
{
	bool valid = true;
	const int edgeCount = CountValidConnectivityEdges(pieces, valid);
	return valid && (pieces.size() < 2 || edgeCount > 0);
}

static bool PiecesMoveInPlane(const std::vector<FracturePiece>& pieces, const Vector3& normal)
{
	const Vector3 planeNormal = normal.SafeUnit();
	for (const FracturePiece& piece : pieces)
	{
		if (piece.Direction.SquareLength() > 1e-8f && std::fabs(piece.Direction.Dot(planeNormal)) > 1e-4f)
		{
			return false;
		}
	}
	return true;
}

static bool PiecesUseXYAxisSeparation(const std::vector<FracturePiece>& pieces, const Box3& bounds)
{
	const Vector3 center = bounds.GetCenter();
	const float halfX = std::max((bounds.Max.x - bounds.Min.x) * 0.5f, 1e-3f);
	const float halfY = std::max((bounds.Max.y - bounds.Min.y) * 0.5f, 1e-3f);
	bool foundNonUnitOffset = false;

	for (const FracturePiece& piece : pieces)
	{
		if (CountValidTriangles(piece.Mesh) == 0)
		{
			continue;
		}

		const float expectedX = std::max(-1.0f, std::min((piece.Center.x - center.x) / halfX, 1.0f));
		const float expectedY = std::max(-1.0f, std::min((piece.Center.y - center.y) / halfY, 1.0f));
		if (std::fabs(piece.Direction.x - expectedX) > 1e-3f ||
			std::fabs(piece.Direction.y - expectedY) > 1e-3f ||
			std::fabs(piece.Direction.z) > 1e-4f)
		{
			return false;
		}

		const float length = piece.Direction.Length();
		if (length > 1e-4f && std::fabs(length - 1.0f) > 1e-3f)
		{
			foundNonUnitOffset = true;
		}
	}

	return foundNonUnitOffset;
}

static bool HasValidConvexMeshes(const std::vector<ConvexMesh>& convexMeshes)
{
	for (const ConvexMesh& convexMesh : convexMeshes)
	{
		if (convexMesh.GetNumVertices() >= 4 && convexMesh.GetNumFaces() >= 4)
		{
			return true;
		}
	}
	return false;
}

static bool IsPointOnMeshVertex(const DynamicMesh& mesh, const Vector3& point, float tolerance)
{
	const float toleranceSqr = tolerance * tolerance;
	for (int i = 0; i < mesh.GetVertexCount(); ++i)
	{
		if (mesh.IsVertexFast(i) && (mesh.GetVertex(i) - point).SquareLength() <= toleranceSqr)
		{
			return true;
		}
	}
	return false;
}

static bool IntersectionsAvoidInputVertices(DynamicMesh& mesh1, DynamicMesh& mesh2, float tolerance = 1e-5f)
{
	DynamicMeshAABBTree aabb1(&mesh1);
	DynamicMeshAABBTree aabb2(&mesh2);
	IntersectionsQueryResult result = aabb1.FindAllIntersections(aabb2);
	bool hasIntersection = !result.Points.empty() || !result.Segments.empty() || !result.Polygons.empty();
	bool hitInputVertex = false;

	struct TestPointCallable
	{
		DynamicMesh& mesh1;
		float& tolerance;
		DynamicMesh& mesh2;
		bool& hitInputVertex;

		void operator()(const Vector3& point) const
		{
			if (IsPointOnMeshVertex(mesh1, point, tolerance) || IsPointOnMeshVertex(mesh2, point, tolerance))
			{
				hitInputVertex = true;
			}
		}
	};
	TestPointCallable testPoint{mesh1, tolerance, mesh2, hitInputVertex};

	for (const Riemann::IntersectionsQueryResult::PointIntersection& intersection : result.Points)
	{
		testPoint(intersection.Point);
	}
	for (const Riemann::IntersectionsQueryResult::SegmentIntersection& intersection : result.Segments)
	{
		testPoint(intersection.Point[0]);
		testPoint(intersection.Point[1]);
	}
	for (const Riemann::IntersectionsQueryResult::PolygonIntersection& intersection : result.Polygons)
	{
		for (int i = 0; i < intersection.Quantity; ++i)
		{
			testPoint(intersection.Point[i]);
		}
	}

	return hasIntersection && !hitInputVertex;
}

static void AppendBooleanMeshToOutput(
	DynamicMesh& mergedResult,
	const DynamicMesh& sourceMesh,
	int caseIndex,
	int rowIndex,
	float outputScale = 1.0f,
	const Vector3& outputPivot = Vector3::Zero(),
	const Vector3& outputCenter = Vector3::Zero(),
	bool reverseOrientationForOutput = false)
{
	DynamicMesh outputMesh(sourceMesh);
	if (reverseOrientationForOutput)
	{
		outputMesh.ReverseOrientation(false);
	}

	FDynamicMeshEditor editor(&mergedResult);
	FMeshIndexMappings mappings;
	constexpr float CaseSpacing = 2.5f;
	constexpr float RowSpacing = 5.0f;
	const Vector3 offset((float)caseIndex * CaseSpacing, (float)rowIndex * RowSpacing, 0.0f);
	editor.AppendMesh(&outputMesh, mappings,
		[offset, outputScale, outputPivot, outputCenter](int, const Vector3& position)
		{
			return outputCenter + (position - outputPivot) * outputScale + offset;
	});
}

static void TestGeometryBooleanAABB(DynamicMesh& mergedResult)
{
	DynamicMesh box = MakeAABBMesh(Vector3(0.0f), Vector3(2.0f));
	DynamicMesh aabb = MakeAABBMesh(Vector3(1.0f), Vector3(3.0f));
	EXPECT(IntersectionsAvoidInputVertices(box, aabb));
	AppendBooleanMeshToOutput(mergedResult, box, 0, 0, 1.0f, Vector3::Zero(), Vector3::Zero(), true);
	AppendBooleanMeshToOutput(mergedResult, aabb, 0, 1, 1.0f, Vector3::Zero(), Vector3::Zero(), true);

	GeometryBoolean boxAabbBoolean(&box, &aabb, GeometryBoolean::BooleanOp::Intersect);
	boxAabbBoolean.WeldSharedEdges = false;
	bool boxAabbComputed = boxAabbBoolean.Compute();
	EXPECT(boxAabbComputed);
	EXPECT(boxAabbBoolean.Result != nullptr);
	if (boxAabbComputed && boxAabbBoolean.Result != nullptr)
	{
		boxAabbBoolean.Result->FixTriangleOrientation(false);
		boxAabbBoolean.Result->ReverseOrientation(false);
		AppendBooleanMeshToOutput(mergedResult, *boxAabbBoolean.Result, 0, 2);
	}
	delete boxAabbBoolean.Result;
	boxAabbBoolean.Result = nullptr;
}

static void TestGeometryBooleanOBB(DynamicMesh& mergedResult)
{
	DynamicMesh box = MakeAABBMesh(Vector3(0.0f), Vector3(2.0f));
	DynamicMesh obb = MakeOBBMesh(Vector3(1.45f, 1.2f, 1.15f), Vector3(0.95f, 0.75f, 0.85f), TestRotationZ(0.43f) * TestRotationX(0.29f));
	EXPECT(IntersectionsAvoidInputVertices(box, obb));
	AppendBooleanMeshToOutput(mergedResult, box, 1, 0, 1.0f, Vector3::Zero(), Vector3::Zero(), true);
	AppendBooleanMeshToOutput(mergedResult, obb, 1, 1, 1.0f, Vector3::Zero(), Vector3::Zero(), true);

	GeometryBoolean boxObbBoolean(&box, &obb, GeometryBoolean::BooleanOp::Intersect);
	boxObbBoolean.WeldSharedEdges = false;
	bool boxObbComputed = boxObbBoolean.Compute();
	EXPECT(boxObbComputed);
	EXPECT(boxObbBoolean.Result != nullptr);
	if (boxObbComputed && boxObbBoolean.Result != nullptr)
	{
		boxObbBoolean.Result->FixTriangleOrientation(false);
		boxObbBoolean.Result->ReverseOrientation(false);
		AppendBooleanMeshToOutput(mergedResult, *boxObbBoolean.Result, 1, 2);
	}
	delete boxObbBoolean.Result;
	boxObbBoolean.Result = nullptr;
}

static void TestGeometryBooleanSphere(DynamicMesh& mergedResult)
{
	DynamicMesh box = MakeAABBMesh(Vector3(0.0f), Vector3(2.0f));
	DynamicMesh sphere = MakeSphereMesh(Vector3(1.23f, 1.07f, 1.31f), 1.18f);
	EXPECT(IntersectionsAvoidInputVertices(box, sphere));
	AppendBooleanMeshToOutput(mergedResult, box, 2, 0, 1.0f, Vector3::Zero(), Vector3::Zero(), true);
	AppendBooleanMeshToOutput(mergedResult, sphere, 2, 1);

	GeometryBoolean boxSphereBoolean(&box, &sphere, GeometryBoolean::BooleanOp::Intersect);
	boxSphereBoolean.WeldSharedEdges = false;
	bool boxSphereComputed = boxSphereBoolean.Compute();
	EXPECT(boxSphereComputed);
	EXPECT(boxSphereBoolean.Result != nullptr);
	if (boxSphereComputed && boxSphereBoolean.Result != nullptr)
	{
		boxSphereBoolean.Result->FixTriangleOrientation(false);
		AppendBooleanMeshToOutput(mergedResult, *boxSphereBoolean.Result, 2, 2);
	}
	delete boxSphereBoolean.Result;
	boxSphereBoolean.Result = nullptr;
}

static void TestGeometryBooleanCapsule(DynamicMesh& mergedResult)
{
	DynamicMesh box = MakeAABBMesh(Vector3(0.0f), Vector3(2.0f));
	DynamicMesh capsule = MakeCapsuleMesh(Vector3(0.31f, -0.19f, 0.42f), Vector3(2.63f, 2.38f, 1.67f), 0.42f);
	EXPECT(IntersectionsAvoidInputVertices(box, capsule));
	AppendBooleanMeshToOutput(mergedResult, box, 3, 0, 1.0f, Vector3::Zero(), Vector3::Zero(), true);
	AppendBooleanMeshToOutput(mergedResult, capsule, 3, 1);

	GeometryBoolean boxCapsuleBoolean(&box, &capsule, GeometryBoolean::BooleanOp::Intersect);
	boxCapsuleBoolean.WeldSharedEdges = false;
	bool boxCapsuleComputed = boxCapsuleBoolean.Compute();
	EXPECT(boxCapsuleComputed);
	EXPECT(boxCapsuleBoolean.Result != nullptr);
	if (boxCapsuleComputed && boxCapsuleBoolean.Result != nullptr)
	{
		boxCapsuleBoolean.Result->FixTriangleOrientation(false);
		AppendBooleanMeshToOutput(mergedResult, *boxCapsuleBoolean.Result, 3, 2);
	}
	delete boxCapsuleBoolean.Result;
	boxCapsuleBoolean.Result = nullptr;
}

static void TestGeometryBooleanBunny(DynamicMesh& mergedResult)
{
	DynamicMesh bunny;
	bool loaded = bunny.LoadObj(TestDataPath("bunny.obj").c_str());
	EXPECT(loaded);
	if (!loaded)
	{
		return;
	}

	Box3 clipBox = bunny.GetBounds();
	clipBox.Max.y = clipBox.GetCenter().y;
	DynamicMesh bunnyClip = MakeAABBMesh(clipBox.Min, clipBox.Max);
	float bunnyOutputScale = 2.0f / GetBoundsMaxSize(bunny.GetBounds());
	const Vector3 bunnyOutputPivot = bunny.GetBounds().GetCenter();
	const Vector3 bunnyOutputCenter(1.0f, 1.0f, 1.0f);
	EXPECT(IntersectionsAvoidInputVertices(bunnyClip, bunny));
	AppendBooleanMeshToOutput(mergedResult, bunnyClip, 4, 0,
		bunnyOutputScale, bunnyOutputPivot, bunnyOutputCenter, true);
	AppendBooleanMeshToOutput(mergedResult, bunny, 4, 1,
		bunnyOutputScale, bunnyOutputPivot, bunnyOutputCenter);
	GeometryBoolean bunnyAabbBoolean(&bunnyClip, &bunny, GeometryBoolean::BooleanOp::Intersect);
	bunnyAabbBoolean.WeldSharedEdges = false;
	bool bunnyAabbComputed = bunnyAabbBoolean.Compute();
	EXPECT(bunnyAabbComputed);
	EXPECT(bunnyAabbBoolean.Result != nullptr);
	if (bunnyAabbComputed && bunnyAabbBoolean.Result != nullptr)
	{
		bunnyAabbBoolean.Result->FixTriangleOrientation(false);
		AppendBooleanMeshToOutput(mergedResult, *bunnyAabbBoolean.Result, 4, 2,
			bunnyOutputScale, bunnyOutputPivot, bunnyOutputCenter);
	}
	delete bunnyAabbBoolean.Result;
	bunnyAabbBoolean.Result = nullptr;
}

static void TestGeometryBooleanSparseTriangles()
{
	printf("Running TestGeometryBooleanSparseTriangles\n");
	const DynamicMesh box = MakeAABBMesh(Vector3(0.0f), Vector3(2.0f));
	DynamicMesh sparseBox;
	for (int vid = 0; vid < box.GetVertexCount(); ++vid)
	{
		sparseBox.AppendVertex(box.GetVertex(vid));
	}
	// Leave unused IDs before and between faces, as after mesh edits.
	for (int tid = 0; tid < box.GetTriangleCount(); ++tid)
	{
		EXPECT(sparseBox.InsertTriangle(64 + 2 * tid, box.GetTriangle(tid)) == EMeshResult::Ok);
	}
	sparseBox.BuildBounds();
	const DynamicMesh clip = MakeOBBMesh(Vector3(1.45f, 1.2f, 1.15f),
		Vector3(0.95f, 0.75f, 0.85f), TestRotationZ(0.43f) * TestRotationX(0.29f));
	for (int side = 0; side < 2; ++side)
	{
		GeometryBoolean reference(side == 0 ? &box : &clip, side == 0 ? &clip : &box,
			GeometryBoolean::BooleanOp::Intersect);
		GeometryBoolean sparse(side == 0 ? &sparseBox : &clip, side == 0 ? &clip : &sparseBox,
			GeometryBoolean::BooleanOp::Intersect);
		reference.WeldSharedEdges = sparse.WeldSharedEdges = false;
		EXPECT(reference.Compute());
		EXPECT(sparse.Compute());
		EXPECT(reference.Result != nullptr && sparse.Result != nullptr);
		if (reference.Result && sparse.Result)
		{
			const MeshValidationReport expected = MeshValidator::Validate(*reference.Result);
			const MeshValidationReport actual = MeshValidator::Validate(*sparse.Result);
			EXPECT(actual.HasValidData());
			EXPECT(actual.ValidTriangleCount == expected.ValidTriangleCount);
			EXPECT(actual.ValidTriangleCount > 0);
			EXPECT_NEAR(actual.SurfaceArea, expected.SurfaceArea, 1e-5);
			EXPECT_NEAR(actual.AbsoluteVolume, expected.AbsoluteVolume, 1e-5);
		}
		delete reference.Result;
		delete sparse.Result;
	}
}

void TestGeometryBoolean()
{
	printf("Running TestGeometryBoolean\n");

	DynamicMesh mergedResult;

	TestGeometryBooleanAABB(mergedResult);
	TestGeometryBooleanOBB(mergedResult);
	TestGeometryBooleanSphere(mergedResult);
	TestGeometryBooleanCapsule(mergedResult);
	TestGeometryBooleanBunny(mergedResult);
	TestGeometryBooleanSparseTriangles();

	mergedResult.BuildBounds();
	EXPECT(mergedResult.ExportObj(TestOutputPath("boolean_intersect.obj").c_str()));

	return;
}

void TestMeshCutAlgorithms()
{
	printf("Running TestMeshCutAlgorithms\n");

	DynamicMesh wall;
	const bool loaded = wall.LoadObj(TestDataPath("wall_box.obj").c_str());
	EXPECT(loaded);
	if (!loaded)
	{
		return;
	}

	const int pieceCount = 6;
	const int piecesX = 4;
	const int piecesY = 3;
	const int piecesZ = 2;
	const int seed = 11;
	PlanarCutOptions cutOptions;
	cutOptions.BoundsPaddingScale = 0.10f;
	cutOptions.RandomSeed = seed;
	cutOptions.ClipConvexCells = true;

	std::vector<FracturePiece> pieces;
	EXPECT(Fracture::ParallelCutX(wall, pieces, pieceCount, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));
	double volume = 0.0;
	for (const FracturePiece& piece : pieces)
	{
		const Riemann::MeshValidationReport report = MeshValidator::Validate(piece.Mesh);
		EXPECT(report.BoundaryEdgeCount == 0 && report.NonManifoldEdgeCount == 0);
		volume += report.AbsoluteVolume;
	}
	EXPECT_NEAR(volume, MeshValidator::Validate(wall).AbsoluteVolume, 1.0e-4);
	cutOptions.CapCutFaces = false;
	EXPECT(Fracture::ParallelCutX(wall, pieces, pieceCount, cutOptions));
	EXPECT((int)pieces.size() == pieceCount);
	for (const FracturePiece& piece : pieces)
		EXPECT(MeshValidator::Validate(piece.Mesh).BoundaryEdgeCount > 0);
	cutOptions.CapCutFaces = true;

	pieces.clear();
	EXPECT(Fracture::ParallelCutY(wall, pieces, pieceCount, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));

	pieces.clear();
	EXPECT(Fracture::ParallelCutZ(wall, pieces, pieceCount, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));

	pieces.clear();
	EXPECT(Fracture::VoronoiFracture2D(wall, Vector3::UnitZ(), pieces, pieceCount, seed, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));
	EXPECT(PiecesMoveInPlane(pieces, Vector3::UnitZ()));
	EXPECT(PiecesUseXYAxisSeparation(pieces, wall.GetBounds()));

	pieces.clear();
	EXPECT(Fracture::VoronoiFracture3D(wall, pieces, pieceCount, seed, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));

	pieces.clear();
	EXPECT(Fracture::ClusterVoronoiFracture(wall, pieces, pieceCount, seed, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));

	const Box3 wallBounds = wall.GetBounds();
	const Vector3 wallCenter = wallBounds.GetCenter();
	const Vector3 wallExtent = wallBounds.GetExtent();
	std::vector<Vector3> explicitSites;
	explicitSites.push_back(wallCenter + Vector3( wallExtent.x * 0.35f, 0.0f, 0.0f));
	explicitSites.push_back(wallCenter + Vector3(-wallExtent.x * 0.35f, 0.0f, 0.0f));
	explicitSites.push_back(wallCenter + Vector3(0.0f,  wallExtent.y * 0.35f, 0.0f));
	explicitSites.push_back(wallCenter + Vector3(0.0f, -wallExtent.y * 0.35f, 0.0f));
	explicitSites.push_back(wallCenter + Vector3(0.0f, 0.0f,  wallExtent.z * 0.35f));
	explicitSites.push_back(wallCenter + Vector3(0.0f, 0.0f, -wallExtent.z * 0.35f));
	pieces.clear();
	EXPECT(Fracture::VoronoiFracture(wall, explicitSites, pieces, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));

	pieces.clear();
	EXPECT(Fracture::Voxel2D(wall, Vector3::UnitZ(), pieces, piecesX, piecesY, pieceCount, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));
	EXPECT(PiecesMoveInPlane(pieces, Vector3::UnitZ()));
	EXPECT(PiecesUseXYAxisSeparation(pieces, wall.GetBounds()));

	const Vector3 angledNormal(0.23f, 0.37f, 0.90f);
	pieces.clear();
	EXPECT(Fracture::Voxel2D(wall, angledNormal, pieces, piecesX, piecesY, pieceCount, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));
	EXPECT(PiecesMoveInPlane(pieces, angledNormal));

	const Index2 voxel2DCounts[] =
	{
		Index2(1, 1),
		Index2(2, 2),
		Index2(4, 3),
		Index2(7, 5),
		Index2(10, 6),
	};
	for (const Index2& counts : voxel2DCounts)
	{
		pieces.clear();
		EXPECT(Fracture::Voxel2D(wall, Vector3::Zero(), pieces, counts.a, counts.b, pieceCount, cutOptions));
		EXPECT(HasRenderablePieces(pieces));
		EXPECT(HasValidPieceConnectivity(pieces));
		EXPECT(PiecesMoveInPlane(pieces, Vector3::UnitZ()));
	}

	pieces.clear();
	EXPECT(Fracture::Voxel3D(wall, pieces, piecesX, piecesY, piecesZ, pieceCount, cutOptions));
	EXPECT(HasRenderablePieces(pieces));
	EXPECT(HasValidPieceConnectivity(pieces));

	DynamicMesh bunny;
	EXPECT(bunny.LoadObj(TestDataPath("bunny.obj").c_str()));
	EXPECT(Fracture::VoronoiFracture3D(bunny, pieces, 16, 7, cutOptions));
	volume = 0.0;
	MeshValidationOptions validation;
	validation.AreaEpsilon = 0;
	for (const Riemann::FracturePiece& piece : pieces)
	{
		const Riemann::MeshValidationReport report = MeshValidator::Validate(piece.Mesh, validation);
		EXPECT(report.BoundaryEdgeCount == 0 && report.NonManifoldEdgeCount == 0);
		volume += report.AbsoluteVolume;
	}
	const double bunnyVolume = MeshValidator::Validate(bunny, validation).AbsoluteVolume;
	EXPECT_NEAR(volume, bunnyVolume, bunnyVolume * 0.002);
}

void TestConvexDecompositionAlgorithms()
{
	printf("Running TestConvexDecompositionAlgorithms\n");

	StaticMesh box;
	box.Flags = 0;
	box.AddAABB(Vector3(-1.0f, -1.0f, -1.0f), Vector3(1.0f, 1.0f, 1.0f));
	box.CalculateBoundingBox();

	std::vector<ConvexMesh> convexMeshes;
	ConvexDecomposition::VHACDParameters vhacdParameters;
	vhacdParameters.MaxPieceCount = 4;
	EXPECT(ConvexDecomposition::DecomposeVHACD(box, vhacdParameters, convexMeshes));
	EXPECT(HasValidConvexMeshes(convexMeshes));
}

void TestHashGrid()
{
	printf("Running TestHashGrid\n");

	SpatialHashSparse2<int> s(1.0f, 1024);
	s.Insert(Vector2(0.0f, 0.0f), 1);
	s.Insert(Vector2(0.0f, 1.0f), 2);
	s.Insert(Vector2(1.0f, 1.0f), 3);
	s.Insert(Vector2(1.0f, 0.0f), 4);
	
	int v;
	EXPECT(s.FindNearest(Vector2(1.01f, 1.01f), 0.1f, v));
	EXPECT(v == 3);

	int sum_i = 0;
	s.RangeIteration(Vector2(0.00f, 0.00f), 1.1f, [&](const Vector2 &p, const int& i) { sum_i += i; });
	EXPECT(sum_i == 7);

	return;
}

void TestOctree()
{
	printf("Running TestOctree\n");

	SparseOctree tree(Vector3(0.0f), Vector3(4.0f));

	EXPECT(tree.InsertObject(1, Box3(Vector3(0.0f, 0.0f, 0.0f), 0.1f)));
	EXPECT(tree.InsertObject(2, Box3(Vector3(0.0f, 1.0f, 0.0f), 0.1f)));
	EXPECT(tree.InsertObject(3, Box3(Vector3(1.0f, 0.0f, 0.0f), 0.1f)));
	EXPECT(tree.InsertObject(4, Box3(Vector3(1.0f, 1.0f, 0.0f), 0.1f)));

	std::vector<int> Result;
	tree.RangeQuery(Box3(Vector3(1.0f, 1.0f, 0.0f), 0.1f), Result);
	EXPECT(std::find(Result.begin(), Result.end(), 4) != Result.end());

	tree.Clear();
	EXPECT(tree.InsertObject(1, Box3(Vector3(0.0f, 0.0f, 0.0f), Vector3(2.0f, 2.0f, 0.0f))));
	EXPECT(tree.InsertObject(2, Box3(Vector3(1.0f, 1.0f, 0.0f), Vector3(3.0f, 3.0f, 0.0f))));
	EXPECT(tree.InsertObject(3, Box3(Vector3(2.0f, 2.0f, 0.0f), Vector3(4.0f, 4.0f, 0.0f))));

	Result.clear();
	tree.RangeQuery(Box3(Vector3(0.0f, 0.0f, 0.0f), 0.1f), Result);

	return;
}

template<typename Scalar>
static void TestHullPrecision(Scalar origin)
{
	using Point2 = Maths::TVector2<Scalar>;
	using Point3 = Maths::TVector3<Scalar>;
	const std::vector<Point2> points = {Point2(origin, origin), Point2(origin + 2, origin),
		Point2(origin + 2, origin + 2), Point2(origin, origin + 2), Point2(origin + 1, origin + 1)};
	std::vector<Point2> hull;
	ConvexHull_GrahamScan(points, &hull);
	EXPECT(hull.size() == 4);
	ConvexHull_GiftWrapping(points, &hull);
	EXPECT(hull.size() == 4);
	int a, b;
	RotatingCaliper(hull, &a, &b);
	EXPECT((hull[a] - hull[b]).SquareLength() == 8);

	TDelaunay<Scalar> delaunay;
	EXPECT(delaunay.Triangulate(points));
	EXPECT(delaunay.GetNumTriangles() == 4);
	EXPECT(!delaunay.Triangulate({points[0], points[0], points[0]}));
	EXPECT(delaunay.GetNumTriangles() == 0);
	std::vector<DelaunayEdge> edges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
	TConstrainedDelaunay<Scalar> constrained;
	EXPECT(constrained.Triangulate(points, edges));
	EXPECT(constrained.GetNumTriangles() == 4);
	EXPECT(constrained.Points[4].x == origin + 1);

	const std::vector<Point3> tetra = {Point3(origin, origin, origin), Point3(origin + 1, origin, origin),
		Point3(origin, origin + 1, origin), Point3(origin, origin, origin + 1)};
	TConvexHull3<Scalar> volume;
	EXPECT(BuildConvexHull3(tetra, volume));
	EXPECT(volume.verts.size() == 4 && volume.faces.size() == 4);
}

void TestGeometry()
{
	TestHullPrecision(0.0f);
	TestHullPrecision(1.0e12);
	TestHashGrid();
	TestOctree();
	TestParseObj();
	TestMeshSimplify1();
	TestClip();
	TestCatmullRom();
	TestVoronoi2d();
	TestVoronoi3d();
	TestDynamicMesh();
	TestGeometrySet();
	TestGeometryBoolean();
	TestMeshCutAlgorithms();
	TestConvexDecompositionAlgorithms();
}
