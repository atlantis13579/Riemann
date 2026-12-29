
#include "AABBTree.h"

#include <algorithm>
#include <assert.h>
#include <cmath>
#include <limits>

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#define RIEMANN_AABBTREE_USE_SSE 1
#include <emmintrin.h>
#ifdef __SSE4_1__
#include <smmintrin.h>
#endif
#else
#define RIEMANN_AABBTREE_USE_SSE 0
#endif

#include "AABBTreeOffline.h"
#include "AABBTreeInference.h"
#include "GeometryObject.h"
#include "GeometryQuery.h"

namespace Riemann
{
	AABBTree::AABBTree()
	{
		m_GeometryIndicesBase = nullptr;
		m_NumGeometries = 0;
		m_Dirty = false;
		m_AABBTreeInference = nullptr;
	}

	AABBTree::~AABBTree()
	{
		Release();
	}

	void AABBTree::Release()
	{
		m_NumGeometries = 0;
		m_Dirty = false;
		if (m_GeometryIndicesBase)
		{
			delete[]m_GeometryIndicesBase;
			m_GeometryIndicesBase = nullptr;
		}
		if (m_AABBTreeInference)
		{
			delete[]reinterpret_cast<char*>(m_AABBTreeInference);
			m_AABBTreeInference = nullptr;
		}
	}

	void AABBTree::StaticBuild(AABBTreeBuildData& params)
	{
		Release();
		if (params.pAABBArray == nullptr || params.numGeometries <= 0)
		{
			return;
		}

		InitAABBTreeBuild(params);

		params.pAABBTree->Build(params);

		params.Release();

		assert(params.pAABBTree);
		m_AABBTreeInference = params.pAABBTree->BuildCacheFriendlyTree();

		delete  params.pAABBTree;
		params.pAABBTree = nullptr;
		m_Dirty = false;
	}

	void AABBTree::SetDirty(bool dirty)
	{
		m_Dirty = dirty;
	}

	bool AABBTree::IsDirty() const
	{
		return m_Dirty;
	}

#define	GET_INDEX(_p)	(*_p->GetGeometryIndices(m_GeometryIndicesBase))
#define LEFT_NODE(_p)	(_p->GetLeftNode(m_AABBTreeInference))
#define RIGHT_NODE(_p)	(_p->GetRightNode(m_AABBTreeInference))

	namespace
	{
		template <typename T, uint32_t Capacity = 256u>
		struct HybridTreeStack
		{
			T Fixed[Capacity];
			std::vector<T> Overflow;
			uint32_t Count = 0u;

			bool Empty() const
			{
				return Count == 0u;
			}

			int Depth() const
			{
				return static_cast<int>(Count);
			}

			void Push(const T& Item)
			{
				if (Count < Capacity)
				{
					Fixed[Count] = Item;
				}
				else
				{
					Overflow.push_back(Item);
				}
				++Count;
			}

			T Pop()
			{
				--Count;
				if (Count < Capacity)
				{
					return Fixed[Count];
				}
				const T item = Overflow.back();
				Overflow.pop_back();
				return item;
			}
		};
	}

	void AABBTree::Statistic(TreeStatistics& stat)
	{
		memset(&stat, 0, sizeof(stat));
		if (m_Dirty || m_AABBTreeInference == nullptr)
		{
			return;
		}

		HybridTreeStack<uint32_t, 256u> stack;
		stack.Push(0u);

		int curr_depth = 1;
		HybridTreeStack<uint32_t, 256u> depth;
		depth.Push(static_cast<uint32_t>(curr_depth));

		while (!stack.Empty())
		{
			CacheFriendlyAABBTree* p = m_AABBTreeInference + stack.Pop();
			curr_depth = static_cast<int>(depth.Pop());
			while (p)
			{
				stat.NumNodes += 1;

				if (p->IsLeaf())
				{
					stat.NumLeafs += 1;
					stat.MaxGeometriesAtLeaf = std::max(stat.MaxGeometriesAtLeaf, p->GetNumGeometries());
					stat.MaxStack = std::max(stat.MaxStack, stack.Depth());
					stat.MaxDepth = std::max(stat.MaxDepth, curr_depth);
					break;
				}

				CacheFriendlyAABBTree* Left = LEFT_NODE(p);
				CacheFriendlyAABBTree* Right = RIGHT_NODE(p);
				if (Left && Right)
				{
					p = Left;
					stack.Push(static_cast<uint32_t>(Right - m_AABBTreeInference));

					curr_depth += 1;
					depth.Push(static_cast<uint32_t>(curr_depth));
					continue;
				}

				assert(false);		// Should never goes here
			}
		}
	}

	int AABBTree::IntersectPoint(const Vector3& Point) const
	{
		if (m_Dirty)
		{
			return -1;
		}

		CacheFriendlyAABBTree* p = m_AABBTreeInference;
		if (p == nullptr || !p->aabb.IsInside(Point))
		{
			return -1;
		}

		while (p)
		{
			if (p->IsLeaf())
			{
				return GET_INDEX(p);
			}

			CacheFriendlyAABBTree* Left = LEFT_NODE(p);
			CacheFriendlyAABBTree* Right = RIGHT_NODE(p);
			if (Left && Left->aabb.IsInside(Point))
			{
				p = Left;
				continue;
			}
			if (Right && Right->aabb.IsInside(Point))
			{
				p = Right;
				continue;
			}

			return -1;
		}

		return -1;
	}

	static int RayIntersectGeometries(const Ray3& Ray, int* Geoms, int NumGeoms, Geometry** GeometryCollection, const Box3& BV, const RayCastOption* Option, RayCastResult* Result, AABBRayCastCallback Callback, void* Context)
	{
		assert(NumGeoms > 0);

		if (GeometryCollection == nullptr)
		{
			float t;
			if (Ray.IntersectAABB(BV.Min, BV.Max, &t) && t < Option->MaxDist)
			{
				Result->hit = true;
				if (t < Result->hitTimeMin)
				{
					Result->hitGeom = nullptr;
					Result->hitTimeMin = t;
				}
				return *Geoms;
			}

			return -1;
		}

		int min_idx = -1;
		float min_t = FLT_MAX;
		for (int i = 0; i < NumGeoms; ++i)
		{
			const int index = Geoms[i];
			Geometry* Geom = GeometryCollection[index];
			assert(Geom);

			if (Geom == Option->Cache.prevhitGeom)
			{
				continue;
			}

			RayCastResult localResult;
			if (Option->Type != RayCastOption::RAYCAST_PENETRATE)
			{
				localResult.hitTimeMin = std::min(Option->MaxDist, Result->hitTimeMin);
			}
			else
			{
				localResult.hitTimeMin = Option->MaxDist;
			}

			const bool hit = Callback
				? Callback(Ray, Geom, Option, &localResult, Context)
				: Geom->RayCast(Ray.Origin, Ray.Dir, Option, &localResult);
			Result->AddTestCount(localResult.hitTestCount);
			if (hit)
			{
				const float hitTime = (localResult.hitTime < FLT_MAX) ? localResult.hitTime : localResult.hitTimeMin;
				if (hitTime > Option->MaxDist)
				{
					continue;
				}

				Result->hit = true;
				Geometry* resolvedGeom = (localResult.hitGeom != nullptr) ? localResult.hitGeom : Geom;

				if (Option->Type == RayCastOption::RAYCAST_ANY)
				{
					min_idx = index;
					min_t = hitTime;
					Result->hitTime = hitTime;
					Result->hitTimeMin = hitTime;
					Result->hitPoint = localResult.hitPoint;
					Result->hitNormal = localResult.hitNormal;
					Result->hitFaceIndex = localResult.hitFaceIndex;
					Result->hitHandle = localResult.hitHandle;
					Result->hitGeom = resolvedGeom;
					break;
				}
				else if (Option->Type == RayCastOption::RAYCAST_PENETRATE)
				{
					if (!localResult.hitGeometries.empty())
					{
						Result->hitGeometries.insert(Result->hitGeometries.end(), localResult.hitGeometries.begin(), localResult.hitGeometries.end());
					}
					else
					{
						Result->hitGeometries.push_back(Geom);
					}
					if (!localResult.hits.empty())
					{
						Result->hits.insert(Result->hits.end(), localResult.hits.begin(), localResult.hits.end());
					}
				}

				if (hitTime < min_t)
				{
					min_idx = index;
					min_t = hitTime;
				}
				if (hitTime < Result->hitTimeMin)
				{
					Result->hitTime = hitTime;
					Result->hitTimeMin = hitTime;
					Result->hitPoint = localResult.hitPoint;
					Result->hitNormal = localResult.hitNormal;
					Result->hitFaceIndex = localResult.hitFaceIndex;
					Result->hitHandle = localResult.hitHandle;
					Result->hitGeom = resolvedGeom;
				}
			}
		}

		return min_idx;
	}

	static int RayIntersectPayloads(const Ray3& Ray, int* Indices, int NumIndices, const AABBTreePayloadId* PayloadIds, const Box3& BV, const RayCastOption* Option, RayCastResult* Result, AABBRayCastPayloadCallback Callback, void* Context)
	{
		assert(NumIndices > 0);

		if (PayloadIds == nullptr || Callback == nullptr)
		{
			float t;
			if (Ray.IntersectAABB(BV.Min, BV.Max, &t) && t < Option->MaxDist)
			{
				Result->hit = true;
				if (t < Result->hitTimeMin)
				{
					Result->hitGeom = nullptr;
					Result->hitTimeMin = t;
				}
				return *Indices;
			}

			return -1;
		}

		int min_idx = -1;
		float min_t = FLT_MAX;
		for (int i = 0; i < NumIndices; ++i)
		{
			const int index = Indices[i];
			const AABBTreePayloadId payloadId = PayloadIds[index];
			if (Callback(Ray, payloadId, Option, Result, Context))
			{
				if (Option->Type == RayCastOption::RAYCAST_ANY)
				{
					min_idx = index;
					break;
				}

				if (Result->hitTime < min_t)
				{
					min_idx = index;
					min_t = Result->hitTime;
				}
			}
		}

		return min_idx;
	}

	bool RayIntersectCacheObj(const Ray3& Ray, const RayCastOption* Option, RayCastResult* Result, AABBRayCastCallback Callback, void* Context)
	{
		const RayCastCache& Cache = Option->Cache;
		if (Cache.prevhitGeom)
		{
			RayCastResult localResult;
			localResult.hitTimeMin = Option->MaxDist;
			const bool hit = Callback
				? Callback(Ray, Cache.prevhitGeom, Option, &localResult, Context)
				: Cache.prevhitGeom->RayCast(Ray.Origin, Ray.Dir, Option, &localResult);
			Result->AddTestCount(localResult.hitTestCount);
			if (hit)
			{
				const float hitTime = (localResult.hitTime < FLT_MAX) ? localResult.hitTime : localResult.hitTimeMin;
				if (hitTime <= Option->MaxDist)
				{
					Result->hit = true;
					if (hitTime < Result->hitTimeMin)
					{
						Result->hitTime = hitTime;
						Result->hitTimeMin = hitTime;
						Result->hitPoint = localResult.hitPoint;
						Result->hitNormal = localResult.hitNormal;
						Result->hitFaceIndex = localResult.hitFaceIndex;
						Result->hitHandle = localResult.hitHandle;
						Result->hitGeom = (localResult.hitGeom != nullptr) ? localResult.hitGeom : Cache.prevhitGeom;
					}
					return true;
				}
			}
		}
		return false;
	}

	bool RestoreCacheStack(const RayCastOption* Option, StaticStack<uint32_t, TREE_MAX_DEPTH>* Stack)
	{
		const RayCastCache& Cache = Option->Cache;
		if (!Cache.prevStack.empty())
		{
			Stack->restore(Option->Cache.prevStack);
			return true;
		}
		return false;
	}

	bool  AABBTree::RayCast(const Ray3& Ray, Geometry** ObjectCollection, const RayCastOption* Option, RayCastResult* Result) const
	{
		return RayCast(Ray, ObjectCollection, Option, Result, nullptr, nullptr);
	}

	namespace
	{
		// Conservative multiplier (1 + 2 * gamma(3)) to prevent false misses from float rounding in slab tests.
		constexpr float kSlabTmaxScale = 1.00000024f;
		constexpr uint32_t kRayStackCapacity = 256u;

		struct RaySlabData
		{
			Vector3 Origin;
			float InvDir[3];
			uint32_t Sign[3];
#if RIEMANN_AABBTREE_USE_SSE
			__m128 OriginV;
			__m128 InvDirV;
			__m128 SignMaskV;
#endif
		};

		struct RayStackItem
		{
			uint32_t NodeIndex;
			float Entry;
		};

		inline RaySlabData MakeRaySlabData(const Ray3& Ray)
		{
			RaySlabData data{};
			data.Origin = Ray.Origin;
			data.InvDir[0] = 1.0f / Ray.Dir.x;
			data.InvDir[1] = 1.0f / Ray.Dir.y;
			data.InvDir[2] = 1.0f / Ray.Dir.z;
			data.Sign[0] = std::signbit(data.InvDir[0]) ? 1u : 0u;
			data.Sign[1] = std::signbit(data.InvDir[1]) ? 1u : 0u;
			data.Sign[2] = std::signbit(data.InvDir[2]) ? 1u : 0u;
#if RIEMANN_AABBTREE_USE_SSE
			data.OriginV = _mm_setr_ps(Ray.Origin.x, Ray.Origin.y, Ray.Origin.z, 0.0f);
			data.InvDirV = _mm_setr_ps(data.InvDir[0], data.InvDir[1], data.InvDir[2], 0.0f);
			data.SignMaskV = _mm_castsi128_ps(_mm_setr_epi32(
				data.Sign[0] ? -1 : 0,
				data.Sign[1] ? -1 : 0,
				data.Sign[2] ? -1 : 0,
				0));
#endif
			return data;
		}

#if RIEMANN_AABBTREE_USE_SSE
		inline bool HitBoxSSE(const CacheFriendlyAABBTree& Node, const RaySlabData& Ray, const __m128 LimitV, float& Entry)
		{
			// Mask off lane 3 of bmax (Node.Data) so integer bits never cause subnormal float stalls.
			const __m128 xyzMask = _mm_castsi128_ps(_mm_setr_epi32(-1, -1, -1, 0));
			const __m128 bmin = _mm_loadu_ps(&Node.aabb.Min.x);
			const __m128 bmax = _mm_and_ps(_mm_loadu_ps(&Node.aabb.Max.x), xyzMask);
#ifdef __SSE4_1__
			const __m128 nearB = _mm_blendv_ps(bmin, bmax, Ray.SignMaskV);
			const __m128 farB = _mm_blendv_ps(bmax, bmin, Ray.SignMaskV);
#else
			const __m128 nearB = _mm_or_ps(_mm_and_ps(Ray.SignMaskV, bmax), _mm_andnot_ps(Ray.SignMaskV, bmin));
			const __m128 farB = _mm_or_ps(_mm_and_ps(Ray.SignMaskV, bmin), _mm_andnot_ps(Ray.SignMaskV, bmax));
#endif
			const __m128 tNear = _mm_mul_ps(_mm_sub_ps(nearB, Ray.OriginV), Ray.InvDirV);
			const __m128 tFar = _mm_mul_ps(_mm_sub_ps(farB, Ray.OriginV), Ray.InvDirV);
			// Finite second operand ensures 0 * inf (NaN) falls back to 0.0f / limit conservatively.
			const __m128 t0 = _mm_max_ps(tNear, _mm_setzero_ps());
			const __m128 t1 = _mm_min_ps(tFar, LimitV);

			const __m128 t0Y = _mm_shuffle_ps(t0, t0, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 t0Z = _mm_shuffle_ps(t0, t0, _MM_SHUFFLE(2, 2, 2, 2));
			const __m128 tminV = _mm_max_ss(_mm_max_ss(t0, t0Y), t0Z);

			const __m128 t1Y = _mm_shuffle_ps(t1, t1, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 t1Z = _mm_shuffle_ps(t1, t1, _MM_SHUFFLE(2, 2, 2, 2));
			const __m128 tmaxV = _mm_min_ss(_mm_min_ss(t1, t1Y), t1Z);

			const float tmin = _mm_cvtss_f32(tminV);
			const float tmax = _mm_cvtss_f32(tmaxV);
			if (tmin <= tmax * kSlabTmaxScale)
			{
				Entry = tmin;
				return true;
			}
			return false;
		}

		inline bool HitBoxAnySSE(const CacheFriendlyAABBTree& Node, const RaySlabData& Ray, const __m128 LimitV)
		{
			const __m128 xyzMask = _mm_castsi128_ps(_mm_setr_epi32(-1, -1, -1, 0));
			const __m128 bmin = _mm_loadu_ps(&Node.aabb.Min.x);
			const __m128 bmax = _mm_and_ps(_mm_loadu_ps(&Node.aabb.Max.x), xyzMask);
#ifdef __SSE4_1__
			const __m128 nearB = _mm_blendv_ps(bmin, bmax, Ray.SignMaskV);
			const __m128 farB = _mm_blendv_ps(bmax, bmin, Ray.SignMaskV);
#else
			const __m128 nearB = _mm_or_ps(_mm_and_ps(Ray.SignMaskV, bmax), _mm_andnot_ps(Ray.SignMaskV, bmin));
			const __m128 farB = _mm_or_ps(_mm_and_ps(Ray.SignMaskV, bmin), _mm_andnot_ps(Ray.SignMaskV, bmax));
#endif
			const __m128 tNear = _mm_mul_ps(_mm_sub_ps(nearB, Ray.OriginV), Ray.InvDirV);
			const __m128 tFar = _mm_mul_ps(_mm_sub_ps(farB, Ray.OriginV), Ray.InvDirV);
			const __m128 t0 = _mm_max_ps(tNear, _mm_setzero_ps());
			const __m128 t1 = _mm_min_ps(tFar, LimitV);

			const __m128 t0Y = _mm_shuffle_ps(t0, t0, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 t0Z = _mm_shuffle_ps(t0, t0, _MM_SHUFFLE(2, 2, 2, 2));
			const __m128 tminV = _mm_max_ss(_mm_max_ss(t0, t0Y), t0Z);

			const __m128 t1Y = _mm_shuffle_ps(t1, t1, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 t1Z = _mm_shuffle_ps(t1, t1, _MM_SHUFFLE(2, 2, 2, 2));
			const __m128 tmaxV = _mm_min_ss(_mm_min_ss(t1, t1Y), t1Z);

			return _mm_cvtss_f32(tminV) <= _mm_cvtss_f32(tmaxV) * kSlabTmaxScale;
		}
#endif

		inline bool HitBox(const CacheFriendlyAABBTree& Node, const RaySlabData& Ray, float Limit, float& Entry)
		{
#if RIEMANN_AABBTREE_USE_SSE
			return HitBoxSSE(Node, Ray, _mm_set1_ps(Limit), Entry);
#else
			const float* bounds[2] = { &Node.aabb.Min.x, &Node.aabb.Max.x };
			const float orig[3] = { Ray.Origin.x, Ray.Origin.y, Ray.Origin.z };
			float tmin = 0.0f;
			float tmax = Limit;
			for (unsigned int i = 0; i != 3; ++i)
			{
				const float t0 = (bounds[Ray.Sign[i]][i] - orig[i]) * Ray.InvDir[i];
				const float t1 = (bounds[1u - Ray.Sign[i]][i] - orig[i]) * Ray.InvDir[i];
				if (t0 > tmin)
				{
					tmin = t0;
				}
				if (t1 < tmax)
				{
					tmax = t1;
				}
			}
			if (tmin <= tmax * kSlabTmaxScale)
			{
				Entry = tmin;
				return true;
			}
			return false;
#endif
		}

		inline bool HitBoxAny(const CacheFriendlyAABBTree& Node, const RaySlabData& Ray, float Limit)
		{
#if RIEMANN_AABBTREE_USE_SSE
			return HitBoxAnySSE(Node, Ray, _mm_set1_ps(Limit));
#else
			float unusedEntry = 0.0f;
			return HitBox(Node, Ray, Limit, unusedEntry);
#endif
		}

		inline RayCastOption MakeTightenedOption(const RayCastOption* Option, float MaxDist)
		{
			RayCastOption tightened;
			tightened.Type = Option->Type;
			tightened.HitBothSides = Option->HitBothSides;
			tightened.MaxDist = MaxDist;
			tightened.MaxObjects = Option->MaxObjects;
			tightened.FilterData = Option->FilterData;
			tightened.Filter = Option->Filter;
			tightened.SourceBody = Option->SourceBody;
			tightened.Cache.prevhitGeom = Option->Cache.prevhitGeom;
			return tightened;
		}
	}

	bool  AABBTree::RayCast(const Ray3& Ray, Geometry** ObjectCollection, const RayCastOption* Option, RayCastResult* Result, AABBRayCastCallback Callback, void* Context) const
	{
		Result->hit = false;
		Result->hitTestCount = 0;
		Result->hitTimeMin = FLT_MAX;
		Result->hitGeom = nullptr;
		if (m_Dirty || m_AABBTreeInference == nullptr)
		{
			return false;
		}

		if (Option->Cache.prevhitGeom != nullptr && RayIntersectCacheObj(Ray, Option, Result, Callback, Context))
		{
			if (Option->Type == RayCastOption::RAYCAST_ANY)
			{
				Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
				return true;
			}
			else if (Option->Type == RayCastOption::RAYCAST_PENETRATE)
			{
				Result->hitGeometries.push_back(Result->hitGeom);
			}
		}

		const RaySlabData slabRay = MakeRaySlabData(Ray);
		const CacheFriendlyAABBTree* const nodes = m_AABBTreeInference;
		const bool isPenetrate = (Option->Type == RayCastOption::RAYCAST_PENETRATE);
		const bool isAny = (Option->Type == RayCastOption::RAYCAST_ANY);

		if (isAny && Option->Cache.prevStack.empty())
		{
			const float limit = Option->MaxDist;
#if RIEMANN_AABBTREE_USE_SSE
			const __m128 limitV = _mm_set1_ps(limit);
			if (!HitBoxAnySSE(nodes[0], slabRay, limitV))
			{
				return false;
			}
#else
			if (!HitBoxAny(nodes[0], slabRay, limit))
			{
				return false;
			}
#endif
			HybridTreeStack<uint32_t, kRayStackCapacity> stack;
			stack.Push(0u);

			while (!stack.Empty())
			{
				uint32_t nodeIndex = stack.Pop();
				for (;;)
				{
					const CacheFriendlyAABBTree& node = nodes[nodeIndex];
					if (node.IsLeaf())
					{
						int* PrimitiveIndices = node.GetGeometryIndices(m_GeometryIndicesBase);
						const int nPrimitives = node.GetNumGeometries();
						const Box3& Box = node.GetBoundingVolume();
						const int HitId = RayIntersectGeometries(Ray, PrimitiveIndices, nPrimitives, ObjectCollection, Box, Option, Result, Callback, Context);
						if (HitId >= 0)
						{
							Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
							return true;
						}
						break;
					}

					const uint32_t left = static_cast<uint32_t>(node.GetLeftNode());
					const uint32_t right = left + 1u;
					Result->AddTestCount(2);

#if RIEMANN_AABBTREE_USE_SSE
					const bool hit1 = HitBoxAnySSE(nodes[left], slabRay, limitV);
					const bool hit2 = HitBoxAnySSE(nodes[right], slabRay, limitV);
#else
					const bool hit1 = HitBoxAny(nodes[left], slabRay, limit);
					const bool hit2 = HitBoxAny(nodes[right], slabRay, limit);
#endif
					if (hit1)
					{
						if (hit2)
						{
							stack.Push(right);
						}
						nodeIndex = left;
					}
					else if (hit2)
					{
						nodeIndex = right;
					}
					else
					{
						break;
					}
				}
			}

			return false;
		}

		float rootEntry = 0.0f;
		const float initialLimit = isPenetrate ? Option->MaxDist : std::min(Option->MaxDist, Result->hitTimeMin);
		if (!HitBox(nodes[0], slabRay, initialLimit, rootEntry))
		{
			if (Result->hit || Result->hitGeometries.size() > 0)
			{
				Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
				return true;
			}
			return false;
		}

		HybridTreeStack<RayStackItem, kRayStackCapacity> stack;
		if (!Option->Cache.prevStack.empty())
		{
			StaticStack<uint32_t, TREE_MAX_DEPTH> cachedStack;
			RestoreCacheStack(Option, &cachedStack);
			uint32_t tmp[TREE_MAX_DEPTH];
			uint32_t tmpCount = 0u;
			while (!cachedStack.empty() && tmpCount < TREE_MAX_DEPTH)
			{
				tmp[tmpCount++] = cachedStack.pop();
			}
			for (uint32_t k = tmpCount; k > 0u; --k)
			{
				stack.Push(RayStackItem{tmp[k - 1u], 0.0f});
			}
		}
		else
		{
			stack.Push(RayStackItem{0u, rootEntry});
		}

		while (!stack.Empty())
		{
			const RayStackItem current = stack.Pop();
			float currentLimit = isPenetrate ? Option->MaxDist : std::min(Option->MaxDist, Result->hitTimeMin);
			if (!isPenetrate && current.Entry > currentLimit * kSlabTmaxScale)
			{
				continue;
			}

			uint32_t nodeIndex = current.NodeIndex;
			for (;;)
			{
				const CacheFriendlyAABBTree& node = nodes[nodeIndex];
				if (node.IsLeaf())
				{
					int* PrimitiveIndices = node.GetGeometryIndices(m_GeometryIndicesBase);
					const int nPrimitives = node.GetNumGeometries();
					const Box3& Box = node.GetBoundingVolume();
					int HitId = -1;
					if (!isPenetrate && Result->hitTimeMin < Option->MaxDist)
					{
						const RayCastOption tightened = MakeTightenedOption(Option, Result->hitTimeMin);
						HitId = RayIntersectGeometries(Ray, PrimitiveIndices, nPrimitives, ObjectCollection, Box, &tightened, Result, Callback, Context);
					}
					else
					{
						HitId = RayIntersectGeometries(Ray, PrimitiveIndices, nPrimitives, ObjectCollection, Box, Option, Result, Callback, Context);
					}
					if (HitId >= 0 && isAny)
					{
						Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
						return true;
					}
					break;
				}

				const uint32_t left = static_cast<uint32_t>(node.GetLeftNode());
				const uint32_t right = left + 1u;
				Result->AddTestCount(2);

				currentLimit = isPenetrate ? Option->MaxDist : std::min(Option->MaxDist, Result->hitTimeMin);
				float t1 = 0.0f;
				float t2 = 0.0f;
#if RIEMANN_AABBTREE_USE_SSE
				const __m128 limitV = _mm_set1_ps(currentLimit);
				const bool hit1 = HitBoxSSE(nodes[left], slabRay, limitV, t1);
				const bool hit2 = HitBoxSSE(nodes[right], slabRay, limitV, t2);
#else
				const bool hit1 = HitBox(nodes[left], slabRay, currentLimit, t1);
				const bool hit2 = HitBox(nodes[right], slabRay, currentLimit, t2);
#endif
				if (hit1 && hit2)
				{
					if (t1 < t2)
					{
						stack.Push(RayStackItem{right, t2});
						nodeIndex = left;
					}
					else
					{
						stack.Push(RayStackItem{left, t1});
						nodeIndex = right;
					}
				}
				else if (hit1)
				{
					nodeIndex = left;
				}
				else if (hit2)
				{
					nodeIndex = right;
				}
				else
				{
					break;
				}
			}
		}

		if (Result->hit || Result->hitGeometries.size() > 0)
		{
			Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
			return true;
		}
		return false;
	}

	bool  AABBTree::RayCast(const Ray3& Ray, const AABBTreePayloadId* PayloadIds, const RayCastOption* Option, RayCastResult* Result, AABBRayCastPayloadCallback Callback, void* Context) const
	{
		Result->hit = false;
		Result->hitTestCount = 0;
		Result->hitTimeMin = FLT_MAX;
		Result->hitGeom = nullptr;
		if (m_Dirty || m_AABBTreeInference == nullptr)
		{
			return false;
		}

		const RaySlabData slabRay = MakeRaySlabData(Ray);
		const CacheFriendlyAABBTree* const nodes = m_AABBTreeInference;
		const bool isPenetrate = (Option->Type == RayCastOption::RAYCAST_PENETRATE);
		const bool isAny = (Option->Type == RayCastOption::RAYCAST_ANY);

		if (isAny)
		{
			const float limit = Option->MaxDist;
#if RIEMANN_AABBTREE_USE_SSE
			const __m128 limitV = _mm_set1_ps(limit);
			if (!HitBoxAnySSE(nodes[0], slabRay, limitV))
			{
				return false;
			}
#else
			if (!HitBoxAny(nodes[0], slabRay, limit))
			{
				return false;
			}
#endif
			HybridTreeStack<uint32_t, kRayStackCapacity> stack;
			stack.Push(0u);

			while (!stack.Empty())
			{
				uint32_t nodeIndex = stack.Pop();
				for (;;)
				{
					const CacheFriendlyAABBTree& node = nodes[nodeIndex];
					if (node.IsLeaf())
					{
						int* PrimitiveIndices = node.GetGeometryIndices(m_GeometryIndicesBase);
						const int nPrimitives = node.GetNumGeometries();
						const Box3& Box = node.GetBoundingVolume();
						const int HitId = RayIntersectPayloads(Ray, PrimitiveIndices, nPrimitives, PayloadIds, Box, Option, Result, Callback, Context);
						if (HitId >= 0)
						{
							Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
							return true;
						}
						break;
					}

					const uint32_t left = static_cast<uint32_t>(node.GetLeftNode());
					const uint32_t right = left + 1u;
					Result->AddTestCount(2);

#if RIEMANN_AABBTREE_USE_SSE
					const bool hit1 = HitBoxAnySSE(nodes[left], slabRay, limitV);
					const bool hit2 = HitBoxAnySSE(nodes[right], slabRay, limitV);
#else
					const bool hit1 = HitBoxAny(nodes[left], slabRay, limit);
					const bool hit2 = HitBoxAny(nodes[right], slabRay, limit);
#endif
					if (hit1)
					{
						if (hit2)
						{
							stack.Push(right);
						}
						nodeIndex = left;
					}
					else if (hit2)
					{
						nodeIndex = right;
					}
					else
					{
						break;
					}
				}
			}

			return false;
		}

		float rootEntry = 0.0f;
		if (!HitBox(nodes[0], slabRay, Option->MaxDist, rootEntry))
		{
			return false;
		}

		HybridTreeStack<RayStackItem, kRayStackCapacity> stack;
		stack.Push(RayStackItem{0u, rootEntry});

		while (!stack.Empty())
		{
			const RayStackItem current = stack.Pop();
			float currentLimit = isPenetrate ? Option->MaxDist : std::min(Option->MaxDist, Result->hitTimeMin);
			if (!isPenetrate && current.Entry > currentLimit * kSlabTmaxScale)
			{
				continue;
			}

			uint32_t nodeIndex = current.NodeIndex;
			for (;;)
			{
				const CacheFriendlyAABBTree& node = nodes[nodeIndex];
				if (node.IsLeaf())
				{
					int* PrimitiveIndices = node.GetGeometryIndices(m_GeometryIndicesBase);
					const int nPrimitives = node.GetNumGeometries();
					const Box3& Box = node.GetBoundingVolume();
					int HitId = -1;
					if (!isPenetrate && Result->hitTimeMin < Option->MaxDist)
					{
						const RayCastOption tightened = MakeTightenedOption(Option, Result->hitTimeMin);
						HitId = RayIntersectPayloads(Ray, PrimitiveIndices, nPrimitives, PayloadIds, Box, &tightened, Result, Callback, Context);
					}
					else
					{
						HitId = RayIntersectPayloads(Ray, PrimitiveIndices, nPrimitives, PayloadIds, Box, Option, Result, Callback, Context);
					}
					if (HitId >= 0 && isAny)
					{
						Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
						return true;
					}
					break;
				}

				const uint32_t left = static_cast<uint32_t>(node.GetLeftNode());
				const uint32_t right = left + 1u;
				Result->AddTestCount(2);

				currentLimit = isPenetrate ? Option->MaxDist : std::min(Option->MaxDist, Result->hitTimeMin);
				float t1 = 0.0f;
				float t2 = 0.0f;
#if RIEMANN_AABBTREE_USE_SSE
				const __m128 limitV = _mm_set1_ps(currentLimit);
				const bool hit1 = HitBoxSSE(nodes[left], slabRay, limitV, t1);
				const bool hit2 = HitBoxSSE(nodes[right], slabRay, limitV, t2);
#else
				const bool hit1 = HitBox(nodes[left], slabRay, currentLimit, t1);
				const bool hit2 = HitBox(nodes[right], slabRay, currentLimit, t2);
#endif
				if (hit1 && hit2)
				{
					if (t1 < t2)
					{
						stack.Push(RayStackItem{right, t2});
						nodeIndex = left;
					}
					else
					{
						stack.Push(RayStackItem{left, t1});
						nodeIndex = right;
					}
				}
				else if (hit1)
				{
					nodeIndex = left;
				}
				else if (hit2)
				{
					nodeIndex = right;
				}
				else
				{
					break;
				}
			}
		}

		if (Result->hit || Result->hitGeometries.size() > 0)
		{
			Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
			return true;
		}
		return false;
	}

	void AABBTree::CollectAABBs(std::vector<Box3>* aabbs) const
	{
		if (aabbs == nullptr || m_Dirty || m_AABBTreeInference == nullptr)
		{
			return;
		}

		std::vector<const CacheFriendlyAABBTree*> stack;
		stack.push_back(m_AABBTreeInference);

		while (!stack.empty())
		{
			const CacheFriendlyAABBTree* node = stack.back();
			stack.pop_back();
			if (node == nullptr)
			{
				continue;
			}

			aabbs->push_back(node->GetBoundingVolume());
			if (!node->IsLeaf())
			{
				stack.push_back(node->GetLeftNode(m_AABBTreeInference));
				stack.push_back(node->GetRightNode(m_AABBTreeInference));
			}
		}
	}

	bool  AABBTree::RayCastBoundingBox(const Ray3& ray, const RayCastOption& Option, RayCastResult* Result) const
	{
		return RayCast(ray, nullptr, &Option, Result);
	}

	static bool OverlapGeometries(const Geometry* geometry, int* Indices, int NumIndices, Geometry** GeometryCollection, const IntersectOption* Option, IntersectResult* Result, AABBIntersectCallback Callback, void* Context)
	{
		assert(NumIndices > 0);
		if (GeometryCollection == nullptr)
		{
			return true;
		}

		for (int i = 0; i < NumIndices; ++i)
		{
			const int index = Indices[i];
			Geometry* candidate = GeometryCollection[index];

			if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, candidate->GetFilterData()))
			{
				continue;
			}

			Result->AddTestCount(1);

			bool overlap = Callback
				? Callback(geometry, candidate, Option, Result, Context)
				: geometry->Intersect(candidate);
			if (overlap)
			{
				Result->overlaps = true;
				if (Result->overlapGeoms.size() < Option->maxOverlaps)
				{
					Result->overlapGeoms.push_back(candidate);
				}

				if (Result->overlapGeoms.size() >= Option->maxOverlaps)
				{
					return true;
				}
			}
		}
		return Result->overlaps;
	}

	static bool OverlapPayloads(const Geometry* geometry, int* Indices, int NumIndices, const AABBTreePayloadId* PayloadIds, const IntersectOption* Option, IntersectResult* Result, AABBIntersectPayloadCallback Callback, void* Context)
	{
		assert(NumIndices > 0);
		if (PayloadIds == nullptr || Callback == nullptr)
		{
			return true;
		}

		for (int i = 0; i < NumIndices; ++i)
		{
			const int index = Indices[i];
			const AABBTreePayloadId payloadId = PayloadIds[index];
			if (Callback(geometry, payloadId, Option, Result, Context))
			{
				if (Result->overlapGeoms.size() >= Option->maxOverlaps)
				{
					return true;
				}
			}
		}
		return Result->overlaps;
	}

	bool AABBTree::Intersect(const Geometry* intersect_geometry, Geometry** ObjectCollection, const IntersectOption* Option, IntersectResult* Result) const
	{
		return Intersect(intersect_geometry, ObjectCollection, Option, Result, nullptr, nullptr);
	}

	bool AABBTree::Intersect(const Geometry* intersect_geometry, Geometry** ObjectCollection, const IntersectOption* Option, IntersectResult* Result, AABBIntersectCallback Callback, void* Context) const
	{
		Result->overlaps = false;
		Result->overlapGeoms.clear();
		if (m_Dirty)
		{
			return false;
		}

		const Box3& aabb = intersect_geometry->GetBounds();

		CacheFriendlyAABBTree* p = m_AABBTreeInference;
		if (p == nullptr || !aabb.Intersect(p->aabb.Min, p->aabb.Max))
		{
			return false;
		}

		HybridTreeStack<uint32_t, 256u> stack;
		stack.Push(0u);

		while (!stack.Empty())
		{
			p = m_AABBTreeInference + stack.Pop();
			while (p)
			{
				if (p->IsLeaf())
				{
					int* PrimitiveIndices = p->GetGeometryIndices(m_GeometryIndicesBase);
					int	 nPrimitives = p->GetNumGeometries();
					bool overlap = OverlapGeometries(intersect_geometry, PrimitiveIndices, nPrimitives, ObjectCollection, Option, Result, Callback, Context);
					if (overlap)
					{
						if (Result->overlapGeoms.size() >= Option->maxOverlaps)
						{
							return true;
						}
					}
					break;
				}

				Result->AddTestCount(2);

				CacheFriendlyAABBTree* Left = LEFT_NODE(p);
				CacheFriendlyAABBTree* Right = RIGHT_NODE(p);

				bool intersect1 = aabb.Intersect(Left->aabb.Min, Left->aabb.Max);
				bool intersect2 = aabb.Intersect(Right->aabb.Min, Right->aabb.Max);

				if (intersect1 && intersect2)
				{
					p = Left;
					stack.Push(static_cast<uint32_t>(Right - m_AABBTreeInference));
					continue;
				}
				else if (intersect1)
				{
					p = Left;
					continue;
				}
				else if (intersect2)
				{
					p = Right;
					continue;
				}

				break;
			}

		}

		return Result->overlaps;
	}

	bool AABBTree::Intersect(const Geometry* intersect_geometry, const AABBTreePayloadId* PayloadIds, const IntersectOption* Option, IntersectResult* Result, AABBIntersectPayloadCallback Callback, void* Context) const
	{
		Result->overlaps = false;
		Result->overlapGeoms.clear();
		if (m_Dirty)
		{
			return false;
		}

		const Box3& aabb = intersect_geometry->GetBounds();

		CacheFriendlyAABBTree* p = m_AABBTreeInference;
		if (p == nullptr || !aabb.Intersect(p->aabb.Min, p->aabb.Max))
		{
			return false;
		}

		HybridTreeStack<uint32_t, 256u> stack;
		stack.Push(0u);

		while (!stack.Empty())
		{
			p = m_AABBTreeInference + stack.Pop();
			while (p)
			{
				if (p->IsLeaf())
				{
					int* PrimitiveIndices = p->GetGeometryIndices(m_GeometryIndicesBase);
					int	 nPrimitives = p->GetNumGeometries();
					bool overlap = OverlapPayloads(intersect_geometry, PrimitiveIndices, nPrimitives, PayloadIds, Option, Result, Callback, Context);
					if (overlap)
					{
						if (Result->overlapGeoms.size() >= Option->maxOverlaps)
						{
							return true;
						}
					}
					break;
				}

				Result->AddTestCount(2);

				CacheFriendlyAABBTree* Left = LEFT_NODE(p);
				CacheFriendlyAABBTree* Right = RIGHT_NODE(p);

				bool intersect1 = aabb.Intersect(Left->aabb.Min, Left->aabb.Max);
				bool intersect2 = aabb.Intersect(Right->aabb.Min, Right->aabb.Max);

				if (intersect1 && intersect2)
				{
					p = Left;
					stack.Push(static_cast<uint32_t>(Right - m_AABBTreeInference));
					continue;
				}
				else if (intersect1)
				{
					p = Left;
					continue;
				}
				else if (intersect2)
				{
					p = Right;
					continue;
				}

				break;
			}

		}

		return Result->overlaps;
	}

	static int SweepGeometries(const Geometry* sweep_geometry, int* Geoms, const int NumGeoms, Geometry** GeometryCollection, const Vector3& Direction, const Box3& BV, const SweepOption* Option, SweepResult* Result, AABBSweepCallback Callback, void* Context)
	{
		(void)BV;
		assert(NumGeoms > 0);
		if (GeometryCollection == nullptr)
		{
			return -1;
		}

		int min_idx = -1;
		float min_t = FLT_MAX;
		Vector3 min_p;
		Vector3 min_n;
		for (int i = 0; i < NumGeoms; ++i)
		{
			const int index = Geoms[i];
			Geometry* candidate = GeometryCollection[index];
			assert(candidate);

			if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, candidate->GetFilterData()))
			{
				continue;
			}

			float t = FLT_MAX;
			Vector3 position = Vector3::Zero();
			Vector3 normal = Vector3::Zero();
			bool hit = Callback
				? Callback(sweep_geometry, candidate, Direction, Option, Result, Context)
				: sweep_geometry->Sweep(Direction, candidate, &position, &normal, &t);
			if (Callback && hit)
			{
				t = Result->hitTime;
				position = Result->hitPosition;
				normal = Result->hitNormal;
			}
			if (hit && t <= Option->MaxDist)
			{
				if (Option->Type == SweepOption::SWEEP_ANY)
				{
					min_idx = index;
					min_t = t;
					min_p = position;
					min_n = normal;
					break;
				}
				else if (Option->Type == SweepOption::SWEEP_PENETRATE)
				{
					Result->hitGeometries.push_back(candidate);
				}

				if (t < min_t)
				{
					min_idx = index;
					min_t = t;
					min_p = position;
					min_n = normal;
				}
			}
		}

		if (min_idx != -1)
		{
			Result->hit = true;
			Result->hitTime = min_t;
			if (min_t < Result->hitTimeMin)
			{
				Result->hitGeom = GeometryCollection[min_idx];
				Result->hitTimeMin = min_t;
				Result->hitNormal = min_n;
				Result->hitPosition = min_p;
			}
		}
		return min_idx;
	}

	static int SweepPayloads(const Geometry* sweep_geometry, int* Indices, const int NumIndices, const AABBTreePayloadId* PayloadIds, const Vector3& Direction, const SweepOption* Option, SweepResult* Result, AABBSweepPayloadCallback Callback, void* Context)
	{
		assert(NumIndices > 0);
		if (PayloadIds == nullptr || Callback == nullptr)
		{
			return -1;
		}

		int min_idx = -1;
		float min_t = FLT_MAX;
		for (int i = 0; i < NumIndices; ++i)
		{
			const int index = Indices[i];
			const AABBTreePayloadId payloadId = PayloadIds[index];
			if (Callback(sweep_geometry, Direction, payloadId, Option, Result, Context))
			{
				if (Option->Type == SweepOption::SWEEP_ANY)
				{
					min_idx = index;
					break;
				}

				if (Result->hitTime < min_t)
				{
					min_idx = index;
					min_t = Result->hitTime;
				}
			}
		}

		return min_idx;
	}

	bool AABBTree::Sweep(const Geometry* sweep_geometry, Geometry** ObjectCollection, const Vector3& Direction, const SweepOption* Option, SweepResult* Result) const
	{
		return Sweep(sweep_geometry, ObjectCollection, Direction, Option, Result, nullptr, nullptr);
	}

	bool AABBTree::Sweep(const Geometry* sweep_geometry, Geometry** ObjectCollection, const Vector3& Direction, const SweepOption* Option, SweepResult* Result, AABBSweepCallback Callback, void* Context) const
	{
		Result->Reset();
		if (m_Dirty)
		{
			return false;
		}

		float t1, t2;
		CacheFriendlyAABBTree* p = m_AABBTreeInference;
		if (p == nullptr || !sweep_geometry->SweepTestFast(Direction, p->aabb.Min, p->aabb.Max, &t1))
		{
			return false;
		}
		if (Option->Type != SweepOption::SWEEP_PENETRATE && t1 > Option->MaxDist)
		{
			return false;
		}

		HybridTreeStack<uint32_t, 256u> stack;
		stack.Push(0u);

		while (!stack.Empty())
		{
			p = m_AABBTreeInference + stack.Pop();
			while (p)
			{
				if (p->IsLeaf())
				{
					int* PrimitiveIndices = p->GetGeometryIndices(m_GeometryIndicesBase);
					int	 nPrimitives = p->GetNumGeometries();
					const Box3& Box = p->GetBoundingVolume();
					int HitId = SweepGeometries(sweep_geometry, PrimitiveIndices, nPrimitives, ObjectCollection, Direction, Box, Option, Result, Callback, Context);
					if (HitId >= 0)
					{
						if (Option->Type == SweepOption::SWEEP_ANY)
						{
							return true;
						}
					}
					break;
				}

				CacheFriendlyAABBTree* Left = LEFT_NODE(p);
				CacheFriendlyAABBTree* Right = RIGHT_NODE(p);

				Result->AddTestCount(2);

				bool hit1 = sweep_geometry->SweepTestFast(Direction, Left->aabb.Min, Left->aabb.Max, &t1);
				bool hit2 = sweep_geometry->SweepTestFast(Direction, Right->aabb.Min, Right->aabb.Max, &t2);

				if (Option->Type != SweepOption::SWEEP_PENETRATE)
				{
					hit1 = hit1 && t1 <= Result->hitTimeMin && t1 <= Option->MaxDist;
					hit2 = hit2 && t2 <= Result->hitTimeMin && t2 <= Option->MaxDist;
				}

				if (hit1 && hit2)
				{
					if (t1 < t2)
					{
						p = Left;
						stack.Push(static_cast<uint32_t>(Right - m_AABBTreeInference));
					}
					else
					{
						p = Right;
						stack.Push(static_cast<uint32_t>(Left - m_AABBTreeInference));
					}
					continue;
				}
				else if (hit1)
				{
					p = Left;
					continue;
				}
				else if (hit2)
				{
					p = Right;
					continue;
				}

				break;
			}

		}

		if (Result->hit || Result->hitGeometries.size() > 0)
		{
			return true;
		}
		return false;
	}

	bool AABBTree::Sweep(const Geometry* sweep_geometry, const AABBTreePayloadId* PayloadIds, const Vector3& Direction, const SweepOption* Option, SweepResult* Result, AABBSweepPayloadCallback Callback, void* Context) const
	{
		Result->Reset();
		if (m_Dirty)
		{
			return false;
		}

		float t1, t2;
		CacheFriendlyAABBTree* p = m_AABBTreeInference;
		if (p == nullptr || !sweep_geometry->SweepTestFast(Direction, p->aabb.Min, p->aabb.Max, &t1))
		{
			return false;
		}
		if (Option->Type != SweepOption::SWEEP_PENETRATE && t1 > Option->MaxDist)
		{
			return false;
		}

		HybridTreeStack<uint32_t, 256u> stack;
		stack.Push(0u);

		while (!stack.Empty())
		{
			p = m_AABBTreeInference + stack.Pop();
			while (p)
			{
				if (p->IsLeaf())
				{
					int* PrimitiveIndices = p->GetGeometryIndices(m_GeometryIndicesBase);
					int	 nPrimitives = p->GetNumGeometries();
					int HitId = SweepPayloads(sweep_geometry, PrimitiveIndices, nPrimitives, PayloadIds, Direction, Option, Result, Callback, Context);
					if (HitId >= 0)
					{
						if (Option->Type == SweepOption::SWEEP_ANY)
						{
							return true;
						}
					}
					break;
				}

				CacheFriendlyAABBTree* Left = LEFT_NODE(p);
				CacheFriendlyAABBTree* Right = RIGHT_NODE(p);

				Result->AddTestCount(2);

				bool hit1 = sweep_geometry->SweepTestFast(Direction, Left->aabb.Min, Left->aabb.Max, &t1);
				bool hit2 = sweep_geometry->SweepTestFast(Direction, Right->aabb.Min, Right->aabb.Max, &t2);

				if (Option->Type != SweepOption::SWEEP_PENETRATE)
				{
					hit1 = hit1 && t1 <= Result->hitTimeMin && t1 <= Option->MaxDist;
					hit2 = hit2 && t2 <= Result->hitTimeMin && t2 <= Option->MaxDist;
				}

				if (hit1 && hit2)
				{
					if (t1 < t2)
					{
						p = Left;
						stack.Push(static_cast<uint32_t>(Right - m_AABBTreeInference));
					}
					else
					{
						p = Right;
						stack.Push(static_cast<uint32_t>(Left - m_AABBTreeInference));
					}
					continue;
				}
				else if (hit1)
				{
					p = Left;
					continue;
				}
				else if (hit2)
				{
					p = Right;
					continue;
				}

				break;
			}

		}

		if (Result->hit || Result->hitGeometries.size() > 0)
		{
			return true;
		}
		return false;
	}

	void AABBTree::InitAABBTreeBuild(AABBTreeBuildData& params)
	{
		params.numGeometriesPerNode = std::max(1, std::min(16, params.numGeometriesPerNode));
		m_NumGeometries = params.numGeometries;
		m_GeometryIndicesBase = new int[params.numGeometries];
		for (int i = 0; i < params.numGeometries; ++i)
		{
			m_GeometryIndicesBase[i] = static_cast<int>(i);
		}

		params.pAABBTree = new AABBTreeOffline();
		params.pAABBTree->Init(params.numGeometries, params.numGeometriesPerNode);

		params.pIndicesBase = m_GeometryIndicesBase;
		params.pCenterBuffer = new Vector3[params.numGeometries + 1];
		for (int i = 0; i < params.numGeometries; i++)
		{
			params.pCenterBuffer[i] = params.pAABBArray[i].GetCenter();
		}

		return;
	}

}
