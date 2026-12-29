
#include "TriangleMesh.h"
#include "AxisAlignedBox3.h"
#include "OrientedBox3.h"
#include "Sphere3.h"
#include "Segment3.h"
#include "Capsule3.h"
#include "Triangle3.h"
#include "../Maths/SIMD.h"

#include <algorithm>
#include <array>
#include <vector>

namespace Riemann
{
	MeshBVH4* TriangleMesh::CreateEmptyBVH()
	{
		if (m_BVH == nullptr)
		{
			m_BVH = new MeshBVH4;
		}
		else
		{
			m_BVH->Release();
		}
		return m_BVH;
	}

	void TriangleMesh::BuildBVH()
	{
		if (NumTriangles == 0)
		{
			return;
		}

		std::vector<Box3> allBounds;
		allBounds.reserve(NumTriangles);

		Box3 meshBounds = Box3::Empty();

		for (uint32_t i = 0; i < NumTriangles; ++i)
		{
			allBounds.emplace_back(GetVertex(i, 0), GetVertex(i, 1), GetVertex(i, 2));
			meshBounds.Encapsulate(allBounds.back());
		}

		CreateEmptyBVH();

		std::vector<uint32_t> Permute;
		MeshBVH4::BuildFromBounds(*m_BVH, allBounds, Permute, meshBounds);

		Reorder(Permute);

#if _DEBUG
		m_BVH->Validate((StaticMesh*)this);
#endif
	}

	void TriangleMesh::QueryTriangles(const Box3& Bounds, std::vector<uint32_t>& Triangles) const
	{
		Triangles.clear();
		struct AddTriangleCallable
		{
			const TriangleMesh* capturedOwner;
			const Box3& Bounds;
			std::vector<uint32_t>& Triangles;

			void operator()(uint32_t Index) const
			{
				const Box3 TriangleBounds(capturedOwner->GetVertex(Index, 0), capturedOwner->GetVertex(Index, 1), capturedOwner->GetVertex(Index, 2));
				if (Bounds.Intersect(TriangleBounds))
				    Triangles.push_back(Index);
			}
		};
		AddTriangleCallable AddTriangle{this, Bounds, Triangles};
		if (!m_BVH || !m_BVH->BatchPtr || !m_BVH->NumRoots)
		{
		    for (uint32_t Index = 0; Index < NumTriangles; ++Index)
			AddTriangle(Index);
		    return;
		}
		std::vector<uint32_t> Stack;
		for (uint32_t Root = 0; Root < m_BVH->NumRoots; ++Root)
		    Stack.push_back(Root * sizeof(BVHNodeBatch));
		const uint8_t* Memory = reinterpret_cast<const uint8_t*>(m_BVH->BatchPtr);
		while (!Stack.empty())
		{
			const uint32_t Data = Stack.back(); Stack.pop_back();
			if (Data & 1u)
			{
				const LeafNode Leaf(Data);
				for (uint32_t Offset = 0; Offset < Leaf.GetNumTriangles(); ++Offset)
				    AddTriangle(Leaf.GetTriangleIndex() + Offset);
				continue;
			}
			const BVHNodeBatch* Node = reinterpret_cast<const BVHNodeBatch*>(Memory + Data);
			for (uint32_t Child = 0; Child < SIMD_WIDTH; ++Child)
			{
			    if (Node->IsEmpty(Child))
				continue;
			    const Box3 ChildBounds(Vector3(Node->minx[Child], Node->miny[Child], Node->minz[Child]),
						   Vector3(Node->maxx[Child], Node->maxy[Child], Node->maxz[Child]));
			    if (Bounds.Intersect(ChildBounds))
				Stack.push_back(Node->Data[Child]);
			}
		}
		std::sort(Triangles.begin(), Triangles.end());
		Triangles.erase(std::unique(Triangles.begin(), Triangles.end()), Triangles.end());
	}

	class IntersectTest
	{
	public:
		~IntersectTest() {}

	};

	template <class Shape>
	static bool IntersectTri(const StaticMesh* mesh, uint32_t HitNode, const Shape& shape)
	{
		LeafNode currLeaf(HitNode);
		uint32_t NumLeafTriangles = currLeaf.GetNumTriangles();
		uint32_t BaseTriIndex = currLeaf.GetTriangleIndex();

		for (uint32_t i = 0; i < NumLeafTriangles; i++)
		{
			uint32_t i0, i1, i2;
			const uint32_t index = BaseTriIndex + i;
			mesh->GetVertIndices(index, i0, i1, i2);

			const Vector3& v0 = mesh->Vertices[i0];
			const Vector3& v1 = mesh->Vertices[i1];
			const Vector3& v2 = mesh->Vertices[i2];

			bool intersect = shape.IntersectTriangle(v0, v1, v2);
			if (intersect)
			{
				return true;
			}
		}

		return false;
	}

	template <class Shape>
	static bool IntersectBVH(const StaticMesh* mesh, const MeshBVH4* bvh, const Shape& shape)
	{
		if (mesh == nullptr || mesh->Vertices == nullptr || mesh->NumTriangles == 0)
		{
			return false;
		}
		if (bvh == nullptr || bvh->BatchPtr == nullptr || bvh->NumRoots == 0)
		{
			for (uint32_t triIdx = 0; triIdx < mesh->NumTriangles; ++triIdx)
			{
				uint32_t i0 = 0;
				uint32_t i1 = 0;
				uint32_t i2 = 0;
				mesh->GetVertIndices(triIdx, i0, i1, i2);
				if (shape.IntersectTriangle(mesh->Vertices[i0], mesh->Vertices[i1], mesh->Vertices[i2]))
				{
					return true;
				}
			}
			return false;
		}

		Box3 bv = shape.CalculateBoundingVolume();
		const Vector3& Bmin = bv.Min;
		const Vector3& Bmax = bv.Max;

		const uint32_t maxStack = 512;
		uint32_t stack1[maxStack];
		uint32_t* stack = stack1 + 1;
		std::vector<uint32_t> overflowStack;

		assert((uintptr_t(bvh->BatchPtr) & 127) == 0);

		F128 nqMin = F128_Load_Vector3d(Bmin);
		F128 nqMax = F128_Load_Vector3d(Bmax);

		F128 nqMinx4 = F128_SplatElement<0>(nqMin);
		F128 nqMiny4 = F128_SplatElement<1>(nqMin);
		F128 nqMinz4 = F128_SplatElement<2>(nqMin);
		F128 nqMaxx4 = F128_SplatElement<0>(nqMax);
		F128 nqMaxy4 = F128_SplatElement<1>(nqMax);
		F128 nqMaxz4 = F128_SplatElement<2>(nqMax);

		uint8_t* batch_ptr = (uint8_t*)(bvh->BatchPtr);
		uint32_t* stackPtr = stack;

		assert(SIMD_WIDTH == 4 || SIMD_WIDTH == 8);
		assert(Maths::IsPowerOfTwo(bvh->BatchSize));

		for (int j = int(bvh->NumRoots - 1); j >= 0; j--)
		{
			if ((uint32_t)(stackPtr - stack) < maxStack - 2)
			{
				*stackPtr++ = (uint32_t)j * sizeof(BVHNodeBatch);
			}
			else
			{
				overflowStack.push_back((uint32_t)j * sizeof(BVHNodeBatch));
			}
		}

		while (stackPtr > stack || !overflowStack.empty())
		{
			uint32_t top = 0;
			if (!overflowStack.empty())
			{
				top = overflowStack.back();
				overflowStack.pop_back();
			}
			else
			{
				--stackPtr;
				top = stackPtr[0];
			}
			BVHNodeBatch* tn = reinterpret_cast<BVHNodeBatch*>(batch_ptr + top);
			const uint32_t* Data = (reinterpret_cast<BVHNodeBatch*>(tn))->Data;

			F128 minx4 = F128_LoadA(tn->minx);
			F128 miny4 = F128_LoadA(tn->miny);
			F128 minz4 = F128_LoadA(tn->minz);
			F128 maxx4 = F128_LoadA(tn->maxx);
			F128 maxy4 = F128_LoadA(tn->maxy);
			F128 maxz4 = F128_LoadA(tn->maxz);

			// AABB/AABB overlap test
			B128 res0 = F128_Greater(nqMinx4, maxx4);
			B128 res1 = F128_Greater(nqMiny4, maxy4);
			B128 res2 = F128_Greater(nqMinz4, maxz4);
			B128 res3 = F128_Greater(minx4, nqMaxx4);
			B128 res4 = F128_Greater(miny4, nqMaxy4);
			B128 res5 = F128_Greater(minz4, nqMaxz4);
			B128 resx = B128_Or(B128_Or(B128_Or(res0, res1), B128_Or(res2, res3)), B128_Or(res4, res5));
			alignas(16) uint32_t resa[SIMD_WIDTH];

			U128 res4x = U128_Load_B128(resx);
			U128_StoreA(res4x, resa);

			for (uint32_t i = 0; i < SIMD_WIDTH; i++)
			{
				uint32_t ptr = Data[i] & ~1u;
				if (resa[i])
				{
					continue;
				}
				if (tn->Data[i] & 1u)
				{
					const bool intersect = IntersectTri(mesh, ptr, shape);
					if (intersect)
					{
						return true;
					}
				}
				else
				{
					if ((uint32_t)(stackPtr - stack) < maxStack - 2)
					{
						*(stackPtr++) = ptr;
					}
					else
					{
						overflowStack.push_back(ptr);
					}
				}
			}
		}

		return false;
	}

	bool TriangleMesh::IntersectAABB(const Vector3& Bmin, const Vector3& Bmax) const
	{
		AxisAlignedBox3 shape(Bmin, Bmax);
		return IntersectBVH(this, m_BVH, shape);
	}

	bool TriangleMesh::IntersectOBB(const Vector3& Center, const Vector3& Extent, const Matrix3& rot) const
	{
		OrientedBox3 shape(Center, Extent, rot);
		return IntersectBVH(this, m_BVH, shape);
	}

	bool TriangleMesh::IntersectSphere(const Vector3& Center, float Radius) const
	{
		Sphere3 shape(Center, Radius);
		return IntersectBVH(this, m_BVH, shape);
	}

	bool TriangleMesh::IntersectCapsule(const Vector3& X0, const Vector3& X1, float Radius) const
	{
		Capsule3 shape(X0, X1, Radius);
		return IntersectBVH(this, m_BVH, shape);
	}

	static bool SweepBoundsAgainstBounds(const Box3& MovingBounds, const Vector3& Direction,
		const Vector3& StaticMin, const Vector3& StaticMax, float MaxDistance, float* OutEnter = nullptr)
	{
		if (MovingBounds.Intersect(StaticMin, StaticMax))
		{
			if (OutEnter != nullptr)
			{
				*OutEnter = 0.0f;
			}
			return true;
		}

		const Vector3 Center = MovingBounds.GetCenter();
		const Vector3 Extent = MovingBounds.GetExtent();
		const Vector3 ExpandedMin = StaticMin - Extent;
		const Vector3 ExpandedMax = StaticMax + Extent;
		float Enter = 0.0f;
		float Exit = MaxDistance;
		for (int Axis = 0; Axis < 3; ++Axis)
		{
			if (fabsf(Direction[Axis]) < 1.0e-8f)
			{
				if (Center[Axis] < ExpandedMin[Axis] || Center[Axis] > ExpandedMax[Axis])
				{
					return false;
				}
				continue;
			}

			const float InverseDirection = 1.0f / Direction[Axis];
			float T0 = (ExpandedMin[Axis] - Center[Axis]) * InverseDirection;
			float T1 = (ExpandedMax[Axis] - Center[Axis]) * InverseDirection;
			if (T0 > T1)
			{
				std::swap(T0, T1);
			}
			Enter = std::max(Enter, T0);
			Exit = std::min(Exit, T1);
			if (Enter > Exit)
			{
				return false;
			}
		}
		if (Exit < 0.0f || Enter > MaxDistance)
		{
			return false;
		}
		if (OutEnter != nullptr)
		{
			*OutEnter = Enter;
		}
		return true;
	}

	void TriangleMesh::SweepBVH(const Box3& MovingBounds, const Vector3& Direction, float& BestDistance,
		SweepTriangleCallback Callback, void* Context) const
	{
		if (Callback == nullptr || NumTriangles == 0)
		{
			return;
		}
		if (m_BVH == nullptr || m_BVH->BatchPtr == nullptr || m_BVH->NumRoots == 0)
		{
			for (uint32_t TriangleIndex = 0; TriangleIndex < NumTriangles; ++TriangleIndex)
			{
				Callback(Context, TriangleIndex, GetVertex(TriangleIndex, 0), GetVertex(TriangleIndex, 1), GetVertex(TriangleIndex, 2), BestDistance);
			}
			return;
		}

		struct SweepStackItem
		{
			uint32_t NodeData;
			float Enter;
		};

		const uint32_t MaxStack = 512;
		SweepStackItem Stack[MaxStack];
		uint32_t StackSize = 0;
		std::vector<SweepStackItem> Overflow;
		for (int Root = int(m_BVH->NumRoots) - 1; Root >= 0; --Root)
		{
			SweepStackItem item;
			item.NodeData = uint32_t(Root) * sizeof(BVHNodeBatch);
			item.Enter = 0.0f;
			if (StackSize < MaxStack)
			{
				Stack[StackSize++] = item;
			}
			else
			{
				Overflow.push_back(item);
			}
		}

		const uint8_t* BatchMemory = reinterpret_cast<const uint8_t*>(m_BVH->BatchPtr);
		while (StackSize > 0 || !Overflow.empty())
		{
			SweepStackItem current;
			if (!Overflow.empty())
			{
				current = Overflow.back();
				Overflow.pop_back();
			}
			else
			{
				current = Stack[--StackSize];
			}
			if (current.Enter > BestDistance)
			{
				continue;
			}

			const uint32_t NodeData = current.NodeData;
			if (NodeData & 1u)
			{
				const LeafNode Leaf(NodeData & ~1u);
				for (uint32_t TriangleOffset = 0; TriangleOffset < Leaf.GetNumTriangles(); ++TriangleOffset)
				{
					const uint32_t TriangleIndex = Leaf.GetTriangleIndex() + TriangleOffset;
					Callback(Context, TriangleIndex, GetVertex(TriangleIndex, 0), GetVertex(TriangleIndex, 1), GetVertex(TriangleIndex, 2), BestDistance);
				}
				continue;
			}

			const BVHNodeBatch* Node = reinterpret_cast<const BVHNodeBatch*>(BatchMemory + NodeData);
			SweepStackItem hits[SIMD_WIDTH];
			uint32_t hitCount = 0;
			for (uint32_t Child = 0; Child < SIMD_WIDTH; ++Child)
			{
				if (Node->IsEmpty(Child))
				{
					continue;
				}
				float childEnter = 0.0f;
				if (!SweepBoundsAgainstBounds(MovingBounds, Direction,
					Vector3(Node->minx[Child], Node->miny[Child], Node->minz[Child]),
					Vector3(Node->maxx[Child], Node->maxy[Child], Node->maxz[Child]), BestDistance, &childEnter))
				{
					continue;
				}
				hits[hitCount].NodeData = Node->Data[Child];
				hits[hitCount].Enter = childEnter;
				++hitCount;
			}

			// Push farther children first so the closest child is popped and tightens BestDistance first.
			for (uint32_t a = 0; a + 1 < hitCount; ++a)
			{
				for (uint32_t b = a + 1; b < hitCount; ++b)
				{
					if (hits[a].Enter < hits[b].Enter)
					{
						std::swap(hits[a], hits[b]);
					}
				}
			}
			for (uint32_t h = 0; h < hitCount; ++h)
			{
				if (StackSize < MaxStack)
				{
					Stack[StackSize++] = hits[h];
				}
				else
				{
					Overflow.push_back(hits[h]);
				}
			}
		}
	}

	bool TriangleMesh::RayIntersectTri(uint32_t HitNode, const Vector3& Origin, const Vector3& Direction, const TriMeshHitOption& Option, TriMeshHitResult* Result) const
	{
		LeafNode currLeaf(HitNode);
		uint32_t NumLeafTriangles = currLeaf.GetNumTriangles();
		uint32_t BaseTriIndex = currLeaf.GetTriangleIndex();
		bool hit = false;

		for (uint32_t i = 0; i < NumLeafTriangles; i++)
		{
			Result->AddTestCount(1);

			uint32_t i0, i1, i2;
			const uint32_t triangleIndex = BaseTriIndex + i;
			GetVertIndices(triangleIndex, i0, i1, i2);

			const Vector3& v0 = Vertices[i0];
			const Vector3& v1 = Vertices[i1];
			const Vector3& v2 = Vertices[i2];

			const Vector3 faceNormal = (v1 - v0).Cross(v2 - v0);
			if (!Option.hitBothSides && faceNormal.Dot(Direction) > 0.0f)
			{
				continue;
			}

			float t = 0.0f;
			const bool intersect = Triangle3::RayIntersectTriangle(Origin, Direction, v0, v1, v2, &t);
			if (!intersect || t > Option.maxDist)
			{
				continue;
			}

			hit = true;

			if (!Option.hitNearest)
			{
				Result->hitTime = t;
				Result->hitIndex = triangleIndex;
				Result->hitNormal = faceNormal.SafeUnit();
				return true;
			}

			if (t < Result->hitTime)
			{
				Result->hitTime = t;
				Result->hitIndex = triangleIndex;
				Result->hitNormal = faceNormal.SafeUnit();
			}
		}

		return hit;
	}

static void computeSphereTriangleSweepResult(const Vector3& center, const Vector3& dir, float t, const Vector3& A, const Vector3& B, const Vector3& C, TriMeshSweepResult *Result)
    {
        const Vector3 newSphereCenter = center + dir * t;
        const Vector3 localHit = Triangle3::ClosestPointOnTriangleToPoint(newSphereCenter, A, B, C);
        
        Vector3 localNormal = newSphereCenter - localHit;
        const float m = localNormal.Normalize();
        if (m < 1e-3f)
        {
            localNormal = Triangle3::CalculateNormal(A, B, C, false);
        }

        Result->hitTime = t;
        Result->hitPosition = localHit;
        Result->hitNormal = localNormal;
    }

    static bool cullTriangle1(const Vector3& center, const Vector3& dir, float t, float radius, const Vector3 &A, const Vector3 &B, const Vector3 &C)
    {
        const Vector3 triCenter = (A + B + C) / 3.0f;
        float d = sqrtf(Segment3::SqrDistancePointToSegment(triCenter, center, center + dir * t)) - radius - 0.0001f;
        
        if (d < 0.0f)
        {
            return true;    // The triangle center lies inside the swept sphere
        }

        d = d * d;
        if (d <= (triCenter - A).SquareLength())
            return true;
        if (d <= (triCenter - B).SquareLength())
            return true;
        if (d <= (triCenter - C).SquareLength())
            return true;
        return false;
    }

    static bool cullTriangle2(const Vector3& Direction, float radius, float t, float dpc0, const Vector3 &A, const Vector3 &B, const Vector3 &C)
    {
        const float dp0 = A.Dot(Direction);
        const float dp1 = B.Dot(Direction);
        const float dp2 = C.Dot(Direction);
        const float dp = std::min(std::min(dp0, dp1), dp2);

        const float kEps = 1e-3f;
        radius += 0.001f + kEps;

        if (dp > dpc0 + t + radius)
        {
            return false;
        }

        const float dpc1 = dpc0 - radius;
        if (dp0 < dpc1 && dp1 < dpc1 && dp2 < dpc1)
        {
            return false;
        }

        return true;
    }

    bool TriangleMesh::SphereSweepTri(uint32_t HitNode, const Vector3& Origin, const Vector3& Direction, float Radius, const TriMeshSweepOption& Option, TriMeshSweepResult* Result)
    {
        const bool isDoubleSided = true;
        const bool testBothSides = Option.hitBothSides;
        const float max_distance = Option.maxDist;
        const bool anyHit = !Option.hitNearest;
        const bool doBackfaceCulling = !isDoubleSided && !testBothSides;
        
        const Vector3 center = Origin;
        float bestDistance = max_distance;
        const float dpc0 = center.Dot(Direction);

        float bestAlignmentValue = 2.0f;
        Vector3 bestTriNormal = Vector3::Zero();
        int index = -1;
        Vector3 bestTri[3];

        LeafNode currLeaf(HitNode);
        int NumLeafTriangles = (int)currLeaf.GetNumTriangles();
        uint32_t BaseTriIndex = currLeaf.GetTriangleIndex();

        Sphere3 sp(Origin, Radius);
        
        for (int i = 0; i < NumLeafTriangles; i++)
        {
            Result->AddTestCount(1);

            uint32_t i0, i1, i2;
            const uint32_t triangleIndex = BaseTriIndex + i;
            GetVertIndices(triangleIndex, i0, i1, i2);

            const Vector3& v0 = Vertices[i0];
            const Vector3& v1 = Vertices[i1];
            const Vector3& v2 = Vertices[i2];

            if (!cullTriangle1(center, Direction, bestDistance, Radius, v0, v1, v2))
                continue;
            if (!cullTriangle2(Direction, Radius, bestDistance, dpc0, v0, v1, v2))
                continue;

            Vector3 triNormal = Triangle3::CalculateNormal(v0, v1, v2, false);

            // Backface culling
            if (doBackfaceCulling && (triNormal.Dot(Direction) > 0.0f))
                continue;

            const float magnitude = triNormal.Length();
            if (magnitude == 0.0f)
                continue;
            triNormal /= magnitude;

            float currentDistance;
			Vector3 hit_position;
            Vector3 hit_normal;
            if (!sp.SweepTriangle(Direction, v0, v1, v2, &hit_position, &hit_normal, &currentDistance))
                continue;

            if (currentDistance > max_distance)
                continue;
            
            const float hitDot = Triangle3::ComputeAlignmentValue(triNormal, Direction);
            if (!Triangle3::IsBetterTriangle(currentDistance, hitDot, bestDistance, bestAlignmentValue))
                continue;

            if (currentDistance == 0.0f)
            {
                Result->hitPosition = Origin;
                Result->hitNormal = -Direction;
                Result->hitTime = 0.0f;
                return true;
            }
            
            index = i;
            bestDistance = currentDistance;
            bestAlignmentValue = hitDot;
            bestTriNormal = triNormal;
            bestTri[0] = v0;
            bestTri[1] = v1;
            bestTri[2] = v2;
            if (anyHit)
                break;
        }

        if (index < 0)
        {
            return false;
        }
        
        computeSphereTriangleSweepResult(center, Direction, bestDistance, bestTri[0], bestTri[1], bestTri[2], Result);
        return true;
    }

	bool TriangleMesh::IntersectRay(const Vector3& Origin, const Vector3& Direction, const TriMeshHitOption& Option, TriMeshHitResult* Result) const
	{
		if (Result == nullptr || Vertices == nullptr || NumTriangles == 0)
		{
			return false;
		}
		Result->hitTime = FLT_MAX;

		if (m_BVH == nullptr || m_BVH->BatchPtr == nullptr || m_BVH->NumRoots == 0)
		{
			for (uint32_t triangleIndex = 0; triangleIndex < NumTriangles; ++triangleIndex)
			{
				Result->AddTestCount(1);
				uint32_t i0 = 0;
				uint32_t i1 = 0;
				uint32_t i2 = 0;
				GetVertIndices(triangleIndex, i0, i1, i2);
				const Vector3& v0 = Vertices[i0];
				const Vector3& v1 = Vertices[i1];
				const Vector3& v2 = Vertices[i2];
				const Vector3 faceNormal = (v1 - v0).Cross(v2 - v0);
				if (!Option.hitBothSides && faceNormal.Dot(Direction) > 0.0f)
				{
					continue;
				}
				float t = 0.0f;
				if (!Triangle3::RayIntersectTriangle(Origin, Direction, v0, v1, v2, &t) || t > Option.maxDist)
				{
					continue;
				}
				if (!Option.hitNearest)
				{
					Result->hitTime = t;
					Result->hitIndex = triangleIndex;
					Result->hitNormal = faceNormal.SafeUnit();
					return true;
				}
				if (t < Result->hitTime)
				{
					Result->hitTime = t;
					Result->hitIndex = triangleIndex;
					Result->hitNormal = faceNormal.SafeUnit();
				}
			}
			return Result->hitTime != FLT_MAX;
		}

		const U128 signMask = U128_LoadXYZW((1u << 31), (1u << 31), (1u << 31), (1u << 31));
		const F128 epsFloat4 = F128_Load(1e-9f);
		const F128 negSlabEps4 = F128_Load(-1e-5f);
		const F128 boxPad4 = F128_Load(1e-5f);
		const F128 twos = F128_Load(2.0f);
		const uint32_t maxStack = 512;
		uint32_t stack1[maxStack];
		uint32_t* stack = stack1 + 1;
		std::vector<uint32_t> overflowStack;

		assert((uintptr_t(m_BVH->BatchPtr) & 127) == 0);

		float maxT = Option.maxDist;

		uint8_t* batch_ptr = (uint8_t*)(m_BVH->BatchPtr);
		F128 maxT4 = F128_Load(maxT);
		F128 rayP = F128_Load_Vector3d(Origin);
		F128 rayD = F128_Load_Vector3d(Direction);
		U128 raySign = U128_AND(U128_ReinterpretFrom_F128(rayD), signMask);
		F128 rayDAbs = F128_Abs(rayD);
		F128 rayInvD = F128_ReinterpretFrom_U128(U128_OR(raySign, U128_ReinterpretFrom_F128(F128_Max(rayDAbs, epsFloat4))));
		rayD = rayInvD;

		rayInvD = F128_RecipFast(rayInvD);
		rayInvD = F128_Mul(rayInvD, F128_NegMSub(rayD, rayInvD, twos));

		F128 rayPinvD = F128_NegMSub(rayInvD, rayP, F128_Zero());
		F128 rayInvDsplatX = F128_SplatElement<0>(rayInvD);
		F128 rayInvDsplatY = F128_SplatElement<1>(rayInvD);
		F128 rayInvDsplatZ = F128_SplatElement<2>(rayInvD);
		F128 rayPinvDsplatX = F128_SplatElement<0>(rayPinvD);
		F128 rayPinvDsplatY = F128_SplatElement<1>(rayPinvD);
		F128 rayPinvDsplatZ = F128_SplatElement<2>(rayPinvD);

		assert(SIMD_WIDTH == 4 || SIMD_WIDTH == 8);
		assert(m_BVH->NumRoots > 0);

		uint32_t stackPtr = 0;
		for (int j = (int)m_BVH->NumRoots - 1; j >= 0; j--)
		{
			if (stackPtr < maxStack - 6)
			{
				stack[stackPtr++] = (uint32_t)j * sizeof(BVHNodeBatch);
			}
			else
			{
				overflowStack.push_back((uint32_t)j * sizeof(BVHNodeBatch));
			}
		}

		alignas(16) uint32_t resa[4];

		while (stackPtr > 0 || !overflowStack.empty())
		{
			uint32_t top = 0;
			if (!overflowStack.empty())
			{
				top = overflowStack.back();
				overflowStack.pop_back();
			}
			else
			{
				top = stack[--stackPtr];
			}
			if (top & 1u)
			{
				top--;
				const bool intersect = RayIntersectTri(top, Origin, Direction, Option, Result);
				if (intersect)
				{
					if (!Option.hitNearest)
					{
						return true;
					}

					if (Result->hitTime < maxT)
					{
						maxT = Result->hitTime;
						maxT4 = F128_Load(maxT);
					}
				}

				continue;
			}

			Result->AddTestCount(2);

			BVHNodeBatch* tn = reinterpret_cast<BVHNodeBatch*>(batch_ptr + top);

			F128 rawMinx4a = F128_LoadA(tn->minx), rawMiny4a = F128_LoadA(tn->miny), rawMinz4a = F128_LoadA(tn->minz);
			F128 rawMaxx4a = F128_LoadA(tn->maxx), rawMaxy4a = F128_LoadA(tn->maxy), rawMaxz4a = F128_LoadA(tn->maxz);

			U128 ignore4a = U128_Load_B128(F128_Greater(rawMinx4a, rawMaxx4a));

			// Pad node slabs slightly so axis-parallel rays starting on a node face are never discarded.
			F128 minx4a = F128_Sub(rawMinx4a, boxPad4), miny4a = F128_Sub(rawMiny4a, boxPad4), minz4a = F128_Sub(rawMinz4a, boxPad4);
			F128 maxx4a = F128_Add(rawMaxx4a, boxPad4), maxy4a = F128_Add(rawMaxy4a, boxPad4), maxz4a = F128_Add(rawMaxz4a, boxPad4);

			F128 tminxa0 = F128_MAdd(minx4a, rayInvDsplatX, rayPinvDsplatX);
			F128 tminya0 = F128_MAdd(miny4a, rayInvDsplatY, rayPinvDsplatY);
			F128 tminza0 = F128_MAdd(minz4a, rayInvDsplatZ, rayPinvDsplatZ);
			F128 tmaxxa0 = F128_MAdd(maxx4a, rayInvDsplatX, rayPinvDsplatX);
			F128 tmaxya0 = F128_MAdd(maxy4a, rayInvDsplatY, rayPinvDsplatY);
			F128 tmaxza0 = F128_MAdd(maxz4a, rayInvDsplatZ, rayPinvDsplatZ);

			F128 tminxa = F128_Min(tminxa0, tmaxxa0);
			F128 tmaxxa = F128_Max(tminxa0, tmaxxa0);
			F128 tminya = F128_Min(tminya0, tmaxya0);
			F128 tmaxya = F128_Max(tminya0, tmaxya0);
			F128 tminza = F128_Min(tminza0, tmaxza0);
			F128 tmaxza = F128_Max(tminza0, tmaxza0);

			F128 maxOfNeasa = F128_Max(F128_Max(tminxa, tminya), tminza);
			F128 minOfFarsa = F128_Min(F128_Min(tmaxxa, tmaxya), tmaxza);
			ignore4a = U128_OR(ignore4a, U128_Load_B128(F128_Greater(negSlabEps4, minOfFarsa)));
			ignore4a = U128_OR(ignore4a, U128_Load_B128(F128_Greater(maxOfNeasa, maxT4)));

			U128 resa4 = U128_Load_B128(F128_Greater(maxOfNeasa, minOfFarsa));
			resa4 = U128_OR(resa4, ignore4a);

			U128_StoreAA(resa4, reinterpret_cast<U128*>(resa));

			uint32_t* ptrs = (reinterpret_cast<BVHNodeBatch*>(tn))->Data;
			for (uint32_t child = 0; child < 4; ++child)
			{
				if (resa[child] == 0)
				{
					if (stackPtr < maxStack - 6)
					{
						stack[stackPtr++] = ptrs[child];
					}
					else
					{
						overflowStack.push_back(ptrs[child]);
					}
				}
			}
		}

		return Result->hitTime != FLT_MAX;
	}

	bool	TriangleMesh::IntersectRay(const Vector3& Origin, const Vector3& Direction, float* t) const
	{
		TriMeshHitOption Option;
		Option.hitBothSides = true;
		Option.hitNearest = true;
		Option.maxDist = FLT_MAX;

		TriMeshHitResult Result = { 0 };
		if (IntersectRay(Origin, Direction, Option, &Result))
		{
			*t = Result.hitTime;
			return true;
		}
		return false;
	}

	Vector3 TriangleMesh::GetSupport(const Vector3& Direction) const
	{
		assert(false);
		return Vector3::Zero();
	}

	int TriangleMesh::GetSupportFace(const Vector3& Direction, Vector3* FacePoints) const
	{
		assert(false);
		return 0;
	}
}
