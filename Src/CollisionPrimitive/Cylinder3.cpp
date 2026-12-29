#include "Cylinder3.h"
#include "AxisAlignedBox3.h"
#include "Capsule3.h"
#include "Sphere3.h"
#include "Segment3.h"
#include "ConvexMesh.h"
#include "HeightField3.h"
#include "Triangle3.h"
#include "TriangleMesh.h"
#include "GJK.h"

namespace Riemann
{

bool Cylinder3::IntersectRay(const Vector3& Origin, const Vector3& Direction, float* t) const
{
	if (t == nullptr)
	{
		return false;
	}

	Vector3 axis = X1 - X0;
	const float axisLen = axis.Length();
	const Vector3 center = (X0 + X1) * 0.5f;
	if (axisLen <= 1.0e-6f)
	{
		return Sphere3(center, Radius).IntersectRay(Origin, Direction, t);
	}
	const Vector3 axisUnit = axis / axisLen;
	Vector3 tangent;
	Vector3 bitangent;
	if (fabsf(axisUnit.x) <= 1.0e-6f && fabsf(axisUnit.z) <= 1.0e-6f)
	{
		const float signY = axisUnit.y >= 0.0f ? 1.0f : -1.0f;
		tangent = Vector3(signY, 0.0f, 0.0f);
		bitangent = Vector3(0.0f, 0.0f, 1.0f);
	}
	else
	{
		axisUnit.GetPerpVectors(tangent, bitangent);
	}

	const Vector3 relOrigin = Origin - center;
	const Vector3 localOrigin(relOrigin.Dot(tangent), relOrigin.Dot(axisUnit), relOrigin.Dot(bitangent));
	const Vector3 localDir(Direction.Dot(tangent), Direction.Dot(axisUnit), Direction.Dot(bitangent));
	const float halfHeight = axisLen * 0.5f;

	if (fabsf(localOrigin.y) <= halfHeight && (localOrigin.x * localOrigin.x + localOrigin.z * localOrigin.z) <= Radius * Radius)
	{
		*t = 0.0f;
		return true;
	}

	float bestT = FLT_MAX;
	bool hit = false;

	float infT = 0.0f;
	if (IntersectRayInfinityLength(localOrigin, localDir, Radius, &infT))
	{
		if (infT >= 0.0f && fabsf(localOrigin.y + infT * localDir.y) <= halfHeight)
		{
			bestT = infT;
			hit = true;
		}
	}

	if (fabsf(localDir.y) > 1.0e-6f)
	{
		const float capSigns[2] = { -1.0f, 1.0f };
		for (int i = 0; i < 2; ++i)
		{
			const float capY = capSigns[i] * halfHeight;
			const float capT = (capY - localOrigin.y) / localDir.y;
			if (capT >= 0.0f && capT < bestT)
			{
				const Vector3 pos = localOrigin + localDir * capT;
				if (pos.x * pos.x + pos.z * pos.z <= Radius * Radius)
				{
					bestT = capT;
					hit = true;
				}
			}
		}
	}

	if (hit)
	{
		*t = bestT;
		return true;
	}
	return false;
}

bool Cylinder3::IntersectRayInfinityLength(const Vector3& Origin, const Vector3& Direction, float Radius, float* t)
{
	Vector3 OriginXZ = Vector3(Origin.x, 0.0f, Origin.z);
	float sqr = OriginXZ.SquareLength();
	if (sqr > Radius * Radius)
	{
		Vector3 DirectionXZ = Vector3(Direction.x, 0.0f, Direction.z);
		float a = DirectionXZ.SquareLength();
		float b = 2.0f * OriginXZ.Dot(DirectionXZ);
		float c = sqr - Radius * Radius;

		float roots[2];
		if (Maths::SolveQuadratic(a, b, c, roots) == 0)
		{
			return false;
		}
		float h = std::min(roots[0], roots[1]);
		if (h >= 0.0f)
		{
			*t = h;
			return true;
		}
		return false;
	}
	*t = 0.0f;
	return true;
}

bool Cylinder3::IntersectSegment(const Vector3& P0, const Vector3& P1) const
{
	const Vector3 d = X1 - X0;
	const Vector3 m = P0 - X0;
	const Vector3 n = P1 - P0;
	const float md = m.Dot(d);
	const float nd = n.Dot(d);
	const float dd = d.Dot(d);
	if (dd <= 1.0e-12f)
	{
		return Segment3::SqrDistancePointToSegment(X0, P0, P1) <= Radius * Radius;
	}
	if (md < 0.0f && md + nd < 0.0f)
	{
		return false;
	}
	if (md > dd && md + nd > dd)
	{
		return false;
	}
	const float nn = n.Dot(n);
	const float mn = n.Dot(m);
	const float a = dd * nn - nd * nd;
	const float k = m.Dot(m) - Radius * Radius;
	const float c = dd * k - md * md;
	if (fabsf(a) < 1.0e-6f * dd * std::max(1.0f, nn))
	{
		if (c > 0.0f)
		{
			return false;
		}
		return true;
	}
	const float b = dd * mn - nd * md;
	const float discr = b * b - a * c;
	if (discr < 0.0f)
	{
		return false;
	}
	float t = (-b - sqrtf(discr)) / a;
	if (t < 0.0f)
	{
		// P0 starts inside the infinite cylinder (c <= 0): check endcap entry or interior start.
		if (md < 0.0f)
		{
			if (nd <= 0.0f)
			{
				return false;
			}
			const float tCap = -md / nd;
			return tCap <= 1.0f && (k + 2.0f * tCap * (mn + tCap * nn) <= 0.0f);
		}
		if (md > dd)
		{
			if (nd >= 0.0f)
			{
				return false;
			}
			const float tCap = (dd - md) / nd;
			return tCap <= 1.0f && (k + dd - 2.0f * md + tCap * (2.0f * (mn - nd) + tCap * nn) <= 0.0f);
		}
		return c <= 0.0f;
	}
	if (t > 1.0f)
	{
		return false;
	}
	if (md + t * nd < 0.0f)
	{
		if (nd <= 0.0f)
		{
			return false;
		}
		t = -md / nd;
		return t <= 1.0f && (k + 2.0f * t * (mn + t * nn) <= 0.0f);
	}
	else if (md + t * nd > dd)
	{
		if (nd >= 0.0f)
		{
			return false;
		}
		t = (dd - md) / nd;
		return t <= 1.0f && (k + dd - 2.0f * md + t * (2.0f * (mn - nd) + t * nn) <= 0.0f);
	}
	return true;
}

bool Cylinder3::SweepAABB(const Vector3& Direction, const Vector3& bmin, const Vector3& bmax, Vector3* p, Vector3* n, float* t) const
{
	AxisAlignedBox3 box(bmin, bmax);
	GJKIntersection gjkIntersect;
	if (gjkIntersect.Solve(this, &box) == GJK_status::Intersect)
	{
		if (p)
		{
			*p = GetCenter();
		}
		if (n)
		{
			*n = -Direction;
			n->SafeNormalize();
		}
		if (t)
		{
			*t = 0.0f;
		}
		return true;
	}

	GJKShapecast gjk;
	return gjk.Solve(Direction, this, &box, p, n, t);
}

bool Cylinder3::SweepSphere(const Vector3& Direction, const Vector3& rCenter, float rRadius, Vector3* p, Vector3* n, float* t) const
{
	Sphere3 sp(rCenter, rRadius);
	GJKIntersection gjkIntersect;
	if (gjkIntersect.Solve(this, &sp) == GJK_status::Intersect)
	{
		if (p)
		{
			*p = GetCenter();
		}
		if (n)
		{
			*n = -Direction;
			n->SafeNormalize();
		}
		if (t)
		{
			*t = 0.0f;
		}
		return true;
	}

	GJKShapecast gjk;
	return gjk.Solve(Direction, this, &sp, p, n, t);
}

bool Cylinder3::SweepPlane(const Vector3& Direction, const Vector3& Normal, float D, Vector3* p, Vector3* n, float* t) const
{
	Plane3 plane(Normal, D);

	if (plane.IntersectCylinder(X0, X1, Radius))
	{
		if (p != nullptr)
		{
			*p = GetCenter();
		}
		if (n != nullptr)
		{
			*n = -Direction.SafeUnit();
		}
		if (t != nullptr)
		{
			*t = 0.0f;
		}
		return true;
	}

	const float dp = Direction.Dot(Normal);
	if (fabsf(dp) < 1.0e-6f)
	{
		return false;
	}

	const Vector3 supportDir = dp < 0.0f ? -Normal : Normal;
	const Vector3 relativeOrigin = GetSupport(supportDir);
	float hitT = 0.0f;
	if (plane.IntersectRay(relativeOrigin, Direction, &hitT))
	{
		if (t != nullptr)
		{
			*t = hitT;
		}
		if (p != nullptr)
		{
			*p = relativeOrigin + Direction * hitT;
		}
		if (n != nullptr)
		{
			*n = dp < 0.0f ? Normal : -Normal;
		}
		return true;
	}
	return false;
}

bool Cylinder3::SweepCylinder(const Vector3& Direction, const Vector3& X0, const Vector3& X1, float rRadius, Vector3* p, Vector3* n, float* t) const
{
    Cylinder3 cylinder(X0, X1, rRadius);
	GJKIntersection gjkIntersect;
	if (gjkIntersect.Solve(this, &cylinder) == GJK_status::Intersect)
	{
		if (p)
		{
			*p = GetCenter();
		}
		if (n)
		{
			*n = -Direction;
			n->SafeNormalize();
		}
		if (t)
		{
			*t = 0.0f;
		}
		return true;
	}

    GJKShapecast gjk;
    return gjk.Solve(Direction, this, &cylinder, p, n, t);
}

bool Cylinder3::SweepCapsule(const Vector3& Direction, const Vector3& X0, const Vector3& X1, float rRadius, Vector3* p, Vector3* n, float* t) const
{
	Capsule3 capsule(X0, X1, rRadius);
	GJKIntersection gjkIntersect;
	if (gjkIntersect.Solve(this, &capsule) == GJK_status::Intersect)
	{
		if (p)
		{
			*p = GetCenter();
		}
		if (n)
		{
			*n = -Direction;
			n->SafeNormalize();
		}
		if (t)
		{
			*t = 0.0f;
		}
		return true;
	}

	GJKShapecast gjk;
	return gjk.Solve(Direction, this, &capsule, p, n, t);
}

bool Cylinder3::SweepConvex(const Vector3& Direction, const ConvexMesh* convex, Vector3* p, Vector3* n, float* t) const
{
	if (convex)
	{
		GJKIntersection gjkIntersect;
		if (gjkIntersect.Solve(this, convex) == GJK_status::Intersect)
		{
			if (p)
			{
				*p = GetCenter();
			}
			if (n)
			{
				*n = -Direction;
				n->SafeNormalize();
			}
			if (t)
			{
				*t = 0.0f;
			}
			return true;
		}
	}

	GJKShapecast gjk;
	return gjk.Solve(Direction, this, convex, p, n, t);
}

struct CylinderSweepTriangleShape
{
	Vector3 A, B, C;

	Vector3 GetCenter() const
	{
		return (A + B + C) * (1.0f / 3.0f);
	}

	Vector3 GetSupport(const Vector3& Direction) const
	{
		const float da = A.Dot(Direction);
		const float db = B.Dot(Direction);
		const float dc = C.Dot(Direction);
		if (da >= db && da >= dc)
		{
			return A;
		}
		return db >= dc ? B : C;
	}
};

static bool CylinderSweepMovingAABBAABBInterval(const Vector3& movingMin, const Vector3& movingMax, const Vector3& direction, const Vector3& staticMin, const Vector3& staticMax, float maxDist, float& enter, float& exit)
{
	Box3 movingBox(movingMin, movingMax);
	if (movingBox.Intersect(staticMin, staticMax))
	{
		enter = 0.0f;
		exit = maxDist;
		return true;
	}

	const Vector3 center = (movingMin + movingMax) * 0.5f;
	const Vector3 extents = (movingMax - movingMin) * 0.5f;
	const Vector3 expandedMin = staticMin - extents;
	const Vector3 expandedMax = staticMax + extents;

	enter = 0.0f;
	exit = maxDist;
	for (int i = 0; i < 3; ++i)
	{
		if (fabsf(direction[i]) < 1.0e-8f)
		{
			if (center[i] < expandedMin[i] || center[i] > expandedMax[i])
			{
				return false;
			}
			continue;
		}

		const float invDir = 1.0f / direction[i];
		float t0 = (expandedMin[i] - center[i]) * invDir;
		float t1 = (expandedMax[i] - center[i]) * invDir;
		if (t0 > t1)
		{
			std::swap(t0, t1);
		}

		enter = std::max(enter, t0);
		exit = std::min(exit, t1);
		if (enter > exit)
		{
			return false;
		}
	}

	if (exit < 0.0f || enter > maxDist)
	{
		return false;
	}

	enter = std::max(enter, 0.0f);
	return true;
}

static bool CylinderSweepMovingAABBAABB(const Vector3& movingMin, const Vector3& movingMax, const Vector3& direction, const Vector3& staticMin, const Vector3& staticMax, float maxDist, float& toi)
{
	float enter, exit;
	if (!CylinderSweepMovingAABBAABBInterval(movingMin, movingMax, direction, staticMin, staticMax, maxDist, enter, exit))
	{
		return false;
	}
	toi = std::max(enter, 0.0f);
	return true;
}

static void ComputeCylinderTriangleSweepResult(const Cylinder3& cylinder, const Vector3& direction, float hitTime, const Vector3& A, const Vector3& B, const Vector3& C, Vector3* p, Vector3* n, float* t)
{
	if (t)
	{
		*t = hitTime;
	}

	const Vector3 movedCenter = cylinder.GetCenter() + direction * hitTime;
	const Vector3 localHit = Triangle3::ClosestPointOnTriangleToPoint(movedCenter, A, B, C);
	if (p)
	{
		*p = localHit;
	}
	if (n)
	{
		*n = movedCenter - localHit;
		if (n->SafeNormalize() <= 1.0e-4f)
		{
			*n = Triangle3::CalculateNormal(A, B, C, false);
			if (n->SafeNormalize() <= 1.0e-6f)
			{
				*n = -direction;
				n->SafeNormalize();
			}
		}
		if (n->Dot(direction) > 0.0f)
		{
			*n = -*n;
		}
	}
}

static bool TestCylinderTriangleForBestSweep(const Cylinder3& cylinder, const Vector3& direction, const Vector3& unitDir, const Vector3& A, const Vector3& B, const Vector3& C, float& bestDistance, float& bestAlignment, Vector3 bestTri[3], bool& hit)
{
	Vector3 unusedP, unusedN;
	float currentDistance;
	if (!cylinder.SweepTriangle(direction, A, B, C, &unusedP, &unusedN, &currentDistance))
	{
		return false;
	}
	if (currentDistance > bestDistance)
	{
		return false;
	}

	Vector3 triNormal = (B - A).Cross(C - A);
	if (triNormal.SafeNormalize() <= 1.0e-6f)
	{
		triNormal = -unitDir;
	}

	const float alignment = Triangle3::ComputeAlignmentValue(triNormal, unitDir);
	if (!hit || Triangle3::IsBetterTriangle(currentDistance, alignment, bestDistance, bestAlignment))
	{
		bestDistance = currentDistance;
		bestAlignment = alignment;
		bestTri[0] = A;
		bestTri[1] = B;
		bestTri[2] = C;
		hit = true;
		return true;
	}
	return false;
}

struct CylinderMeshSweepContext
{
	const Cylinder3* Shape;
	const Vector3* Direction;
	Vector3 UnitDirection;
	float BestAlignment;
	Vector3 BestTriangle[3];
	bool Hit;
	uint32_t FaceIndex;
};

static void TestCylinderMeshSweepTriangle(void* Context, uint32_t TriangleIndex, const Vector3& A, const Vector3& B, const Vector3& C, float& BestDistance)
{
	CylinderMeshSweepContext* Sweep = static_cast<CylinderMeshSweepContext*>(Context);
	if (TestCylinderTriangleForBestSweep(*Sweep->Shape, *Sweep->Direction, Sweep->UnitDirection,
		A, B, C, BestDistance, Sweep->BestAlignment, Sweep->BestTriangle, Sweep->Hit))
		Sweep->FaceIndex = TriangleIndex;
}

bool Cylinder3::SweepTriangle(const Vector3& Direction, const Vector3 &A, const Vector3 &B, const Vector3 &C, Vector3* p, Vector3* n, float* t) const
{
	if (Direction.SquareLength() <= 1.0e-12f)
	{
		return false;
	}

	CylinderSweepTriangleShape tri = { A, B, C };
	GJKIntersection gjkIntersect;
	if (gjkIntersect.Solve(this, &tri) == GJK_status::Intersect)
	{
		ComputeCylinderTriangleSweepResult(*this, Direction, 0.0f, A, B, C, p, n, t);
		return true;
	}

	GJKShapecast gjk;
	Vector3 gjkP, gjkN;
	float hitTime;
	if (!gjk.Solve(Direction, this, &tri, &gjkP, &gjkN, &hitTime))
	{
		return false;
	}

	ComputeCylinderTriangleSweepResult(*this, Direction, hitTime, A, B, C, p, n, t);
	return true;
}

bool Cylinder3::SweepHeightField(const Vector3& Direction, const HeightField3* hf, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex) const
{
	if (hf == nullptr || hf->Cells == nullptr || hf->nX < 2 || hf->nZ < 2 || Direction.SquareLength() <= 1.0e-12f)
	{
		return false;
	}

	const Box3 movingBounds = CalculateBoundingVolume();
	float hfEnter, hfExit;
	if (!CylinderSweepMovingAABBAABBInterval(movingBounds.Min, movingBounds.Max, Direction, hf->BV.Min, hf->BV.Max, FLT_MAX, hfEnter, hfExit))
	{
		return false;
	}

	Box3 overlap;
	if (hfExit == FLT_MAX)
	{
		overlap = hf->BV;
	}
	else
	{
		Box3 sweptBox(movingBounds.Min + Direction * hfEnter, movingBounds.Max + Direction * hfEnter);
		sweptBox.Encapsulate(movingBounds.Min + Direction * hfExit);
		sweptBox.Encapsulate(movingBounds.Max + Direction * hfExit);
		if (!sweptBox.GetIntersection(hf->BV, overlap))
		{
			return false;
		}
	}

	const int i0 = std::max(0, std::min((int)hf->nX - 2, (int)((overlap.Min.x - hf->BV.Min.x) * hf->InvDX)));
	const int j0 = std::max(0, std::min((int)hf->nZ - 2, (int)((overlap.Min.z - hf->BV.Min.z) * hf->InvDZ)));
	const int i1 = std::max(0, std::min((int)hf->nX - 2, (int)((overlap.Max.x - hf->BV.Min.x) * hf->InvDX)));
	const int j1 = std::max(0, std::min((int)hf->nZ - 2, (int)((overlap.Max.z - hf->BV.Min.z) * hf->InvDZ)));

	bool hit = false;
	float bestDistance = FLT_MAX;
	float bestAlignment = 2.0f;
	Vector3 bestTri[3];
	const Vector3 unitDir = Direction.SafeUnit();

	for (int i = i0; i <= i1; ++i)
	{
		for (int j = j0; j <= j1; ++j)
		{
			Box3 cellBox;
			if (!hf->GetCellBV(i, j, cellBox))
			{
				continue;
			}

			float cellToi;
			if (!CylinderSweepMovingAABBAABB(movingBounds.Min, movingBounds.Max, Direction, cellBox.Min, cellBox.Max, bestDistance, cellToi))
			{
				continue;
			}

			Vector3 tris[6];
			const int numTriVerts = hf->GetCellTriangle(i, j, tris);
			for (int k = 0; k < numTriVerts; k += 3)
			{
				if (TestCylinderTriangleForBestSweep(*this, Direction, unitDir, tris[k], tris[k + 1], tris[k + 2], bestDistance, bestAlignment, bestTri, hit) && FaceIndex)
					*FaceIndex = hf->GetTriangleFaceIndex(i, j, k / 3);
			}
		}
	}

	if (!hit)
	{
		return false;
	}

	ComputeCylinderTriangleSweepResult(*this, Direction, bestDistance, bestTri[0], bestTri[1], bestTri[2], p, n, t);
	return true;
}

bool Cylinder3::SweepTriangleMesh(const Vector3& Direction, const TriangleMesh* trimesh, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex) const
{
	if (trimesh == nullptr || trimesh->NumTriangles == 0 || Direction.SquareLength() <= 1.0e-12f)
	{
		return false;
	}

	const Box3 movingBounds = CalculateBoundingVolume();
	float meshToi;
	if (!CylinderSweepMovingAABBAABB(movingBounds.Min, movingBounds.Max, Direction, trimesh->BoundingVolume.Min, trimesh->BoundingVolume.Max, FLT_MAX, meshToi))
	{
		return false;
	}

	float bestDistance = FLT_MAX;
	CylinderMeshSweepContext Context = { this, &Direction, Direction.SafeUnit(), 2.0f, {}, false };
	trimesh->SweepBVH(movingBounds, Direction, bestDistance, TestCylinderMeshSweepTriangle, &Context);

	if (!Context.Hit)
	{
		return false;
	}
	if (FaceIndex)
		*FaceIndex = Context.FaceIndex;

	ComputeCylinderTriangleSweepResult(*this, Direction, bestDistance,
		Context.BestTriangle[0], Context.BestTriangle[1], Context.BestTriangle[2], p, n, t);
	return true;
}

int Cylinder3::GetSupportFace(const Vector3& Direction, Vector3* FacePoints) const
{
	const std::array<Maths::TVector3<float>, 8>& CylinderFaces = GetCylinderFaces();

	Vector3 axis = X1 - X0;
	const float axisLen = axis.Length();
	const Vector3 center = (X0 + X1) * 0.5f;
	if (axisLen <= 1.0e-6f)
	{
		FacePoints[0] = GetSupport(-Direction);
		return 1;
	}

	const Vector3 axisUnit = axis / axisLen;
	Vector3 tangent;
	Vector3 bitangent;
	if (fabsf(axisUnit.x) <= 1.0e-6f && fabsf(axisUnit.z) <= 1.0e-6f)
	{
		const float signY = axisUnit.y >= 0.0f ? 1.0f : -1.0f;
		tangent = Vector3(signY, 0.0f, 0.0f);
		bitangent = Vector3(0.0f, 0.0f, 1.0f);
	}
	else
	{
		axisUnit.GetPerpVectors(tangent, bitangent);
	}

	const Vector3 localDir(Direction.Dot(tangent), Direction.Dot(axisUnit), Direction.Dot(bitangent));
	const float HalfHeight = axisLen * 0.5f;
	const float o = sqrtf(localDir.x * localDir.x + localDir.z * localDir.z);

	if (o * HalfHeight > Radius * fabsf(localDir.y) && o > 1.0e-6f)
	{
		const Vector3 local0(-localDir.x * Radius / o, HalfHeight, -localDir.z * Radius / o);
		const Vector3 local1(-localDir.x * Radius / o, -HalfHeight, -localDir.z * Radius / o);
		FacePoints[0] = center + tangent * local0.x + axisUnit * local0.y + bitangent * local0.z;
		FacePoints[1] = center + tangent * local1.x + axisUnit * local1.y + bitangent * local1.z;
		return 2;
	}

	const float sy = localDir.y > 0.0f ? 1.0f : -1.0f;
	const Vector3 s(Radius, HalfHeight * sy, Radius);
	for (size_t i = 0; i < CylinderFaces.size(); ++i)
	{
		const Vector3 localPt(CylinderFaces[i].x * s.x, CylinderFaces[i].y * s.y, CylinderFaces[i].z * s.z);
		FacePoints[i] = center + tangent * localPt.x + axisUnit * localPt.y + bitangent * localPt.z;
	}
	return (int)CylinderFaces.size();
}

void Cylinder3::GetMesh(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices, std::vector<Vector3>& Normals)
{
    const std::array<Maths::TVector3<float>, 8>& CylinderFaces = GetCylinderFaces();

	int nPts = (int)CylinderFaces.size();
	Vector3 s = Vector3(Radius, Height * 0.5f, Radius);
	const int sideTop = 0;
	const int sideBottom = sideTop + nPts;
	const int topCap = sideBottom + nPts;
	const int bottomCap = topCap + nPts;
	const int topCenter = bottomCap + nPts;
	const int bottomCenter = topCenter + 1;
	Vertices.resize(nPts * 4 + 2);
	Normals.resize(nPts * 4 + 2);

	Vertices[topCenter] = Vector3(0.0f, Height * 0.5f, 0.0f);
	Vertices[bottomCenter] = Vector3(0.0f, -Height * 0.5f, 0.0f);
	Normals[topCenter] = Vector3::UnitY();
	Normals[bottomCenter] = -Vector3::UnitY();
	for (int i = 0; i < nPts; ++i)
	{
		Vector3 p = Vector3(CylinderFaces[i].x * s.x, CylinderFaces[i].y * s.y, CylinderFaces[i].z * s.z);
		Vector3 top = p;
		Vector3 bottom = Vector3(p.x, -p.y, p.z);
		Vector3 sideNormal = Vector3(p.x, 0.0f, p.z);
		if (sideNormal.SafeNormalize() == 0.0f)
		{
			sideNormal = Vector3::UnitX();
		}

		Vertices[sideTop + i] = top;
		Vertices[sideBottom + i] = bottom;
		Normals[sideTop + i] = sideNormal;
		Normals[sideBottom + i] = sideNormal;

		Vertices[topCap + i] = top;
		Vertices[bottomCap + i] = bottom;
		Normals[topCap + i] = Vector3::UnitY();
		Normals[bottomCap + i] = -Vector3::UnitY();
	}

	Indices.resize(3 * 4 * nPts);
	struct U16Callable
	{

		uint16_t operator()(int value) const
		{ return static_cast<uint16_t>(value); }
	};
	const U16Callable u16{};
	for (int i = 0; i < nPts; ++i)
	{
		int j = (i + 1) % nPts;
		Indices[12 * i + 0] = u16(sideTop + j);
		Indices[12 * i + 1] = u16(sideTop + i);
		Indices[12 * i + 2] = u16(sideBottom + i);

		Indices[12 * i + 3] = u16(sideBottom + j);
		Indices[12 * i + 4] = u16(sideTop + j);
		Indices[12 * i + 5] = u16(sideBottom + i);

		Indices[12 * i + 6] = u16(topCap + i);
		Indices[12 * i + 7] = u16(topCap + j);
		Indices[12 * i + 8] = u16(topCenter);

		Indices[12 * i + 9] = u16(bottomCap + j);
		Indices[12 * i + 10] = u16(bottomCap + i);
		Indices[12 * i + 11] = u16(bottomCenter);
	}
}

void Cylinder3::GetWireframe(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices)
{
    const std::array<Maths::TVector3<float>, 8>& CylinderFaces = GetCylinderFaces();

	int nPts = (int)CylinderFaces.size();
	Vector3 s = Vector3(Radius, Height * 0.5f, Radius);
	Vertices.resize(nPts * 2 + 2);
	Vertices[2 * nPts] = Vector3(0.0f, Height * 0.5f, 0.0f);
	Vertices[2 * nPts + 1] = Vector3(0.0f, -Height * 0.5f, 0.0f);
	for (int i = 0; i < nPts; ++i)
	{
		Vector3 p = Vector3(CylinderFaces[i].x * s.x, CylinderFaces[i].y * s.y, CylinderFaces[i].z * s.z);
		Vertices[i] = p;
		Vertices[i + nPts] = Vector3(p.x, -p.y, p.z);
	}

	Indices.resize(2 * 3 * nPts);
	for (int i = 0; i < nPts; ++i)
	{
		int j = (i + 1) % nPts;
		Indices[6 * i + 0] = j;
		Indices[6 * i + 1] = i;

		Indices[6 * i + 2] = j + nPts;
		Indices[6 * i + 3] = i + nPts;

		Indices[6 * i + 4] = i;
		Indices[6 * i + 5] = i + nPts;
	}
}

}
