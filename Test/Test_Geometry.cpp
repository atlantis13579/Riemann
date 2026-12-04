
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
	TestUE5StaticMeshParser();
	TestParseObj();
	TestClip();
	TestCatmullRom();
	TestVoronoi2d();
	TestVoronoi3d();
	TestDynamicMesh();
	TestHashGrid();
	TestOctree();
	TestHullPrecision(0.0f);
	TestHullPrecision(1.0e12);
}
