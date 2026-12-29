#pragma once

#include <limits.h>
#include <stdint.h>
#include <deque>
#include <mutex>
#include <vector>
#include <functional>
#include "../Core/StaticStack.h"
#include "../Maths/Transform.h"
#include "../Maths/Vector3.h"
#include "GeometryHandle.h"
#include "GeometryObject.h"

namespace Riemann
{
	class AABBTree;
	class PhysicsStateRecorder;
	class AABBPruner;
	class DynamicAABBTree;
	class Geometry;
	class RigidBody;

#define TREE_MAX_DEPTH			(32)

	struct RayCastCache
	{
		RayCastCache()
		{
			prevhitGeom = nullptr;
			prevStack.clear();
		}

		Geometry* prevhitGeom;
		StaticStack<uint32_t, TREE_MAX_DEPTH>	prevStack;
	};

	class CollisionFilter
	{
	public:
		virtual ~CollisionFilter() {}
		virtual bool IsCollidable(const CollisionData& data0, const CollisionData& data1) = 0;
		static CollisionFilter* CreateDefault();
		static CollisionFilter* CreateCollisionTable(unsigned int nLayers, unsigned char* LayerData);
		static CollisionFilter* CreateLayerMask();
		static CollisionFilter* CreateCallback(std::function<bool(const CollisionData&, const CollisionData&)> Callback);
		static bool Allows(CollisionFilter* Filter, const CollisionData& A, const CollisionData& B)
		{
			return !Filter || Filter->IsCollidable(A, B);
		}
	};

	struct RayCastOption
	{
		enum RayCastType
		{
			RAYCAST_NEAREST = 0,
			RAYCAST_ANY = 1,
			RAYCAST_PENETRATE = 2,
		};

		RayCastOption()
		{
			Type = RAYCAST_NEAREST;
			MaxDist = FLT_MAX;
			HitBothSides = false;
			MaxObjects = INT_MAX;
			Filter = nullptr;
		}

		RayCastType		Type;
		RayCastCache	Cache;
		bool			HitBothSides;
		float			MaxDist;
		int             MaxObjects;
		CollisionData 	FilterData;
		CollisionFilter* Filter;
		RigidBody* SourceBody = nullptr;
	};

	struct SceneQueryHit
	{
		Geometry* Shape;
		GeometryHandle Handle;
		uint32_t FaceIndex;
		float Distance;
		Vector3 Point, Normal;
	};

	struct RayCastResult
	{
		RayCastResult()
		{
			Reset();
		}

		void Reset()
		{
			hit = false;
			hitTime = FLT_MAX;
			hitTimeMin = FLT_MAX;
			hitPoint = Vector3::Zero();
			hitNormal = Vector3::UnitY();
			hitGeom = nullptr;
			hitFaceIndex = UINT32_MAX;
			hitHandle = GeometryHandle();
			hitGeometries.clear();
			hits.clear();
			hitTestCount = 0;
		}

		void Merge(const RayCastResult& rhs)
		{
			if (!hit)
			{
				*this = rhs;
				return;
			}
			hit = hit || rhs.hit;
			if (rhs.hit && rhs.hitTimeMin <= hitTimeMin)
			{
				hitPoint = rhs.hitPoint;
				hitNormal = rhs.hitNormal;
				hitGeom = rhs.hitGeom;
				hitFaceIndex = rhs.hitFaceIndex;
				hitHandle = rhs.hitHandle;
			}
			hitTime = hitTime < rhs.hitTime ? hitTime : rhs.hitTime;
			hitTimeMin = hitTimeMin < rhs.hitTimeMin ? hitTimeMin : rhs.hitTimeMin;
			hitGeometries.insert(hitGeometries.end(), rhs.hitGeometries.begin(), rhs.hitGeometries.end());
			hits.insert(hits.end(), rhs.hits.begin(), rhs.hits.end());
			hitTestCount += rhs.hitTestCount;
		}

		void AddTestCount(int Count)
		{
			hitTestCount += Count;
		}

		bool					hit;
		float					hitTime;            // temp val
		float					hitTimeMin;         // result
		Vector3					hitPoint;
		Vector3					hitNormal;
		Geometry* hitGeom;
		std::vector<Geometry*>  hitGeometries;
		std::vector<SceneQueryHit> hits;

		int						hitTestCount;       // debug
		// Index in the target mesh, or two times the terrain sample index plus its triangle slot.
		uint32_t hitFaceIndex;
		GeometryHandle hitHandle;
	};

	struct IntersectOption
	{
		IntersectOption()
		{
			maxOverlaps = 1;
			Filter = nullptr;
		}

		bool BoundsOnly = false;
		std::function<bool(const Geometry*)> PreFilter;
		unsigned int	maxOverlaps;
		CollisionData 	FilterData;
		CollisionFilter* Filter;
		RigidBody* SourceBody = nullptr;
	};

	struct IntersectResult
	{
		IntersectResult()
		{
			Reset();
		}

		void AddTestCount(int Count)
		{
			intersectTestCount += Count;
		}

		void Reset()
		{
			overlaps = false;
			overlapGeoms.clear();
			intersectTestCount = 0;
		}

		void Merge(const IntersectResult& rhs)
		{
			if (!overlaps)
			{
				*this = rhs;
				return;
			}
			overlaps = overlaps || rhs.overlaps;
			overlapGeoms.insert(overlapGeoms.end(), rhs.overlapGeoms.begin(), rhs.overlapGeoms.end());
			intersectTestCount += rhs.intersectTestCount;
		}

		bool					overlaps;
		std::vector<Geometry*>	overlapGeoms;

		int						intersectTestCount;       // debug
	};

	struct SweepOption
	{
		enum SweepType
		{
			SWEEP_NEAREST = 0,
			SWEEP_ANY = 1,
			SWEEP_PENETRATE = 2,
		};
		SweepOption() : Type(SWEEP_NEAREST), HitBothSides(false), MaxDist(FLT_MAX), Filter(nullptr) {}
		std::function<bool(const Geometry*)> PreFilter;
		std::function<bool(const Geometry*, const Vector3&, const Vector3&, float)> PostFilter;
		SweepType		Type;
		bool			HitBothSides;
		float			MaxDist;
		CollisionData 	FilterData;
		CollisionFilter* Filter;
		RigidBody* SourceBody = nullptr;
	};

	struct SweepResult
	{
		SweepResult()
		{
			Reset();
		}

		void Reset()
		{
			hit = false;
			hitTime = FLT_MAX;
			hitTimeMin = FLT_MAX;
			hitNormal = Vector3::Zero();
			hitPosition = Vector3::Zero();
			hitGeom = nullptr;
			hitFaceIndex = UINT32_MAX;
			hitHandle = GeometryHandle();
			hitGeometries.clear();
			hits.clear();
			hitTestCount = 0;
		}

		void Merge(const SweepResult& rhs)
		{
			if (!hit)
			{
				*this = rhs;
				return;
			}
			hit = hit || rhs.hit;
			if (rhs.hit && rhs.hitTimeMin <= hitTimeMin)
			{
				hitPosition = rhs.hitPosition;
				hitNormal = rhs.hitNormal;
				hitGeom = rhs.hitGeom;
				hitFaceIndex = rhs.hitFaceIndex;
				hitHandle = rhs.hitHandle;
			}
			hitGeometries.insert(hitGeometries.end(), rhs.hitGeometries.begin(), rhs.hitGeometries.end());
			hits.insert(hits.end(), rhs.hits.begin(), rhs.hits.end());
			hitTime = hitTime < rhs.hitTime ? hitTime : rhs.hitTime;
			hitTimeMin = hitTimeMin < rhs.hitTimeMin ? hitTimeMin : rhs.hitTimeMin;
			hitTestCount += rhs.hitTestCount;
		}

		void AddTestCount(int Count)
		{
			hitTestCount += Count;
		}

		bool					hit;
		float					hitTime;            // temp val
		float					hitTimeMin;         // result
		Vector3					hitNormal;
		Vector3					hitPosition;
		Geometry*				hitGeom;
		std::vector<Geometry*>  hitGeometries;
		std::vector<SceneQueryHit> hits;
		int						hitTestCount;       // debug
		// Index in the target mesh, or two times the terrain sample index plus its triangle slot.
		uint32_t hitFaceIndex;
		GeometryHandle hitHandle;
	};

	struct GeometryQueryProxy
	{
		GeometryQueryProxy()
			: Handle()
			, Geom(nullptr)
			, ShapeToWorld(nullptr)
			, WorldBounds(nullptr)
			, PrunerHandle(-1)
			, Flags(0)
		{
		}

		enum Flag : uint8_t
		{
			Active = 1 << 0,
			Dynamic = 1 << 1,
			Dirty = 1 << 2,
		};

		bool IsActive() const { return (Flags & Active) != 0; }
		bool IsDynamic() const { return (Flags & Dynamic) != 0; }
		bool IsDirty() const { return (Flags & Dirty) != 0; }
		void SetActive(bool active) { active ? Flags |= Active : Flags &= ~Active; }
		void SetDynamic(bool dynamic) { dynamic ? Flags |= Dynamic : Flags &= ~Dynamic; }
		void SetDirty(bool dirty) { dirty ? Flags |= Dirty : Flags &= ~Dirty; }

		GeometryHandle Handle;
		Geometry*	Geom;
		const Transform* ShapeToWorld;
		const Box3* WorldBounds;
		int			PrunerHandle;
		uint8_t		Flags;
	};

	struct GeometryQueryLocalState
	{
		Transform	ShapeToWorld;
		Box3		WorldBounds;
	};

	class GeometryQuery
	{
	public:
		GeometryQuery();
		void CaptureState(PhysicsStateRecorder& state);
		~GeometryQuery();
		void SetDefaultCollisionFilter(CollisionFilter* Filter) { m_DefaultFilter = Filter; }
		CollisionFilter* GetDefaultCollisionFilter() const { return m_DefaultFilter; }

	public:
		void		BuildStaticGeometry(const std::vector<Geometry*>& Objects, int nPrimitivePerNode);
		void		BuildStaticGeometry(const std::vector<Geometry*>& Objects, const std::vector<Box3>& Bounds, const std::vector<Transform>& ShapeToWorld, const std::vector<RigidBody*>& Bodies, int nPrimitivePerNode);
		void		ClearStaticGeometry();
		void		CreateDynamicGeometry();
		void		ClearDynamicGeometry();
		void		BuildDynamicGeometry(const std::vector<Geometry*>& Objects);
		void		BuildDynamicGeometry(const std::vector<Geometry*>& Objects, const std::vector<Box3>& Bounds);
		void		BuildDynamicGeometry(const std::vector<Geometry*>& Objects, const std::vector<Box3>& Bounds, const std::vector<Transform>& ShapeToWorld, const std::vector<RigidBody*>& Bodies);
		bool		AddGeometry(Geometry* Object);
		bool		AddGeometry(Geometry* Object, const Box3& Bounds);
		bool		AddGeometry(Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body = nullptr);
		bool		AddGeometry(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld);
		bool		AddGeometry(GeometryHandle Handle, Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body = nullptr);
		bool		RemoveGeometry(Geometry* Object);
		bool		RemoveGeometry(GeometryHandle Handle);
		bool		UpdateGeometry(Geometry* Object, const Vector3& displacement = Vector3::Zero());
		bool		UpdateGeometry(Geometry* Object, const Box3& Bounds, const Vector3& displacement = Vector3::Zero());
		bool		UpdateGeometry(Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body = nullptr, const Vector3& displacement = Vector3::Zero());
		bool		UpdateGeometry(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld, const Vector3& displacement = Vector3::Zero());
		bool		UpdateGeometry(GeometryHandle Handle, Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body = nullptr, const Vector3& displacement = Vector3::Zero());

		bool		RayCastQuery(const Vector3& Origin, const Vector3& Direction, const RayCastOption& Option, RayCastResult* Result);
		bool		IntersectQueryBox(const Vector3& Center, const Vector3& Extent, const IntersectOption& Option, IntersectResult* Result);
		bool		IntersectQuerySphere(const Vector3& Center, float Radius, const IntersectOption& Option, IntersectResult* Result);
		bool		IntersectQueryCapsule(const Vector3& x0, const Vector3& x1, float Radius, const IntersectOption& Option, IntersectResult* Result);
		bool		BoxCastQuery(const Vector3& Center, const Vector3& Extent, const Vector3& Direction, const SweepOption& Option, SweepResult* Result);
		bool		SphereCastQuery(const Vector3& Center, float Radius, const Vector3& Direction, const SweepOption& Option, SweepResult* Result);
		bool		CapsuleCastQuery(const Vector3& Center, float HalfH, float Radius, const Vector3& Direction, const SweepOption& Option, SweepResult* Result);
		bool SweepGeometry(const Geometry* Shape, const Vector3& Direction, const SweepOption& Option, SweepResult* Result);
		void		CollectAABBs(std::vector<Box3>* aabbs) const;
		const GeometryQueryProxy* GetProxy(const Geometry* Object) const;
		const GeometryQueryProxy* GetProxy(GeometryHandle Handle) const;
		GeometryQueryProxy* GetProxyByIndex(uint32_t Index);
		const GeometryQueryProxy* GetProxyByIndex(uint32_t Index) const;

		AABBTree* GetStaticTree();
		const AABBTree* GetStaticTree() const;

		DynamicAABBTree* GetDynamicTree()
		{
			return m_dynamicGeometry;
		}

		const DynamicAABBTree* GetDynamicTree() const
		{
			return m_dynamicGeometry;
		}

	private:
		bool		AddToStatic(Geometry* Object);
		bool		AddToStatic(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld);
		bool		AddToStatic(GeometryHandle Handle, Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body);
		bool		RemoveFromStatic(Geometry* Object);
		bool		RemoveFromStatic(GeometryHandle Handle);
		bool		UpdateStaticObject(Geometry* Object);
		bool		UpdateStaticObject(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld, const Vector3& displacement);
		bool		UpdateStaticObject(GeometryHandle Handle, Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body, const Vector3& displacement);
		int			AddToDynamic(Geometry* Object);
		int			AddToDynamic(Geometry* Object, const Box3& Bounds);
		int			AddToDynamic(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld);
		int			AddToDynamic(GeometryHandle Handle, Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body);
		void		RemoveFromDynamic(Geometry* Object);
		void		RemoveFromDynamic(GeometryHandle Handle);
		bool		UpdateDynamicObject(Geometry* Object, const Vector3& displacement);
		bool		UpdateDynamicObject(Geometry* Object, const Box3& Bounds, const Vector3& displacement);
		bool		UpdateDynamicObject(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld, const Vector3& displacement);
		bool		UpdateDynamicObject(GeometryHandle Handle, Geometry* Object, const Box3& Bounds, const Transform& ShapeToWorld, RigidBody* Body, const Vector3& displacement);
		bool		CommitStaticGeometry();
		void		MarkStaticGeometryDirty();
		bool		ContainsStaticGeometry(const Geometry* Object) const;
		bool		IntersectTest_Impl(const Geometry* geom, const IntersectOption& Option, IntersectResult* Result);
		bool		SweepTest_Impl(const Geometry* geom, const Vector3& Direction, const SweepOption& Option, SweepResult* Result);
		GeometryQueryProxy* FindProxy(Geometry* Object);
		const GeometryQueryProxy* FindProxy(const Geometry* Object) const;
		GeometryHandle AllocateLocalHandle();
		GeometryQueryLocalState* EnsureLocalState(GeometryHandle Handle);
		GeometryQueryProxy* EnsureProxy(GeometryHandle Handle);
		GeometryQueryProxy& UpdateProxy(GeometryHandle Handle, Geometry* Object, const Box3* Bounds, const Transform* ShapeToWorld, bool Dynamic);
		void		RemoveProxy(GeometryHandle Handle);
		void		RemoveProxy(Geometry* Object);

	private:
		std::vector<Geometry*>	m_Objects;
		CollisionFilter* m_DefaultFilter = nullptr;
		std::vector<Geometry*>	m_staticObjects;
		std::vector<uint32_t>	m_staticProxyIds;
		std::vector<GeometryQueryProxy> m_Proxies;
		std::deque<GeometryQueryLocalState> m_LocalStates;
		uint32_t			m_NextLocalHandle;

		AABBTree*			m_staticGeometry;
		AABBPruner*			m_staticBucket;
		int					m_staticPrimitivesPerNode;
		DynamicAABBTree*	m_dynamicGeometry;
		mutable std::mutex	m_StaticCommitMutex;
	};
}
