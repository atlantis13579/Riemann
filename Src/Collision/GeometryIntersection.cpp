
#include "GeometryObject.h"
#include "GeometryIntersection.h"
#include "GeometryDifference.h"
#include "../CollisionPrimitive/ConvexSweep.h"
#include "../CollisionPrimitive/Ray3.h"
#include "../CollisionPrimitive/DistanceFieldShape.h"
#include "EPAPenetration.h"
#include <limits>
#include <type_traits>

#include "../Maths/Transform.h"
#include "../CollisionPrimitive/AxisAlignedBox3.h"
#include "../CollisionPrimitive/Plane3.h"
#include "../CollisionPrimitive/Sphere3.h"
#include "../CollisionPrimitive/Triangle3.h"
#include "../CollisionPrimitive/HeightField3.h"
#include "../CollisionPrimitive/Cylinder3.h"
#include "../CollisionPrimitive/OrientedBox3.h"
#include "../CollisionPrimitive/Capsule3.h"
#include "../CollisionPrimitive/ConvexMesh.h"
#include "../CollisionPrimitive/TriangleMesh.h"
#include "../CollisionPrimitive/GJK.h"

namespace Riemann
{
	RayCastFunc		GeometryIntersection::raycastTable[(int)PrimitiveType::TYPE_COUNT] = { nullptr };
	IntersectFunc	GeometryIntersection::intersectTable[(int)PrimitiveType::TYPE_COUNT][(int)PrimitiveType::TYPE_COUNT] = { nullptr };
	PenetrationFunc	GeometryIntersection::penetrationTable[(int)PrimitiveType::TYPE_COUNT][(int)PrimitiveType::TYPE_COUNT] = { nullptr };
	SweepFunc		GeometryIntersection::sweepTable[(int)PrimitiveType::TYPE_COUNT][(int)PrimitiveType::TYPE_COUNT] = { nullptr };

	template <class T>
	inline bool			RayCastT(void* Obj, const Vector3& Origin, const Vector3& Direction, float* t)
	{
		T* p = static_cast<T*>(Obj);
		return p->IntersectRay(Origin, Direction, t);
	}

	bool 	IntersectNotSupport(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		return false;
	}

	template <class Shape>
	static bool IsValidSupportPrimitive(const Shape* shape)
	{
		return shape != nullptr;
	}

	static bool IsValidSupportPrimitive(const ConvexMesh* shape)
	{
		return shape != nullptr && shape->NumVertices > 0 && shape->Vertices != nullptr;
	}

	template <class Shape1, class Shape2>
	bool IntersectGJKSolverT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Shape1* s1 = static_cast<const Shape1*>(Obj1);
		const Shape2* s2 = static_cast<const Shape2*>(Obj2);
		if (!IsValidSupportPrimitive(s1) || !IsValidSupportPrimitive(s2))
		{
			return false;
		}
		const Transform pose1 = (t1 != nullptr) ? *t1 : Transform();
		const Transform pose2 = (t2 != nullptr) ? *t2 : Transform();
		TransformedMinkowskiSum<Shape1, Shape2> shape(s1, pose1, s2, pose2);
		GJKIntersection gjk;
		const GJK_status gjk_status = gjk.Solve(&shape);
		if (gjk_status == GJK_status::Intersect)
		{
			return true;
		}
		return false;
	}

	template <class Shape>
	bool IntersectTPlane(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Shape* shape = static_cast<const Shape*>(Obj1);
		const Plane3* plane = static_cast<const Plane3*>(Obj2);
		if (!IsValidSupportPrimitive(shape) || plane == nullptr)
		{
			return false;
		}
		const Transform2 trans(t1, t2);
		const Vector3 localNormal = trans.Local2ToLocal1Direction(plane->Normal).SafeUnit();
		if (localNormal.SquareLength() <= 1e-12f)
		{
			return false;
		}
		const Vector3 localOrigin = trans.Local2ToLocal1(plane->GetOrigin());
		const Vector3 minPt = shape->GetSupport(-localNormal);
		const Vector3 maxPt = shape->GetSupport(localNormal);
		const float minDist = (minPt - localOrigin).Dot(localNormal);
		const float maxDist = (maxPt - localOrigin).Dot(localNormal);
		return minDist <= 1e-6f && maxDist >= -1e-6f;
	}

	template <class Shape>
	bool IntersectPlaneT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		return IntersectTPlane<Shape>(Obj2, Obj1, t2, t1);
	}

	bool	IntersectPlanePlane(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Transform2 trans(t1, t2);
		const Plane3* plane1 = static_cast<const Plane3*>(Obj1);
		const Plane3* plane2 = static_cast<const Plane3*>(Obj2);
		Vector3 Normal = trans.Local1ToLocal2Direction(plane1->Normal);
		Vector3 Origin = trans.Local1ToLocal2(plane1->GetOrigin());
		Plane3 plane_new(Normal, Origin);
		return plane2->IntersectPlane(plane_new.Normal, plane_new.D);
	}

	bool	IntersectBoxBox(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const AxisAlignedBox3* box1 = static_cast<const AxisAlignedBox3*>(Obj1);
		const AxisAlignedBox3* box2 = static_cast<const AxisAlignedBox3*>(Obj2);
		OrientedBox3 obb1(t1->LocalToWorld(box1->GetCenter()), box1->GetExtent(), t1->quat.ToRotationMatrix3());
		OrientedBox3 obb2(t2->LocalToWorld(box2->GetCenter()), box2->GetExtent(), t2->quat.ToRotationMatrix3());
		return obb1.IntersectOBB(obb2);
	}

	bool	IntersectBoxPlane(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Transform2 trans(t1, t2);
		const Plane3* plane = static_cast<const Plane3*>(Obj2);
		Vector3 Normal = trans.Local2ToLocal1Direction(plane->Normal);
		Vector3 Origin = trans.Local2ToLocal1(plane->GetOrigin());
		Plane3 plane_new(Normal, Origin);
		const AxisAlignedBox3* box = static_cast<const AxisAlignedBox3*>(Obj1);
		return plane_new.IntersectAABB(box->Min, box->Max);
	}

	template <class T>
	bool	IntersectSphereT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Transform2 trans(t1, t2);
		const Sphere3* sphere = static_cast<const Sphere3*>(Obj1);
		float Radius = sphere->Radius;
		Vector3 Center = trans.Local1ToLocal2(sphere->Center);
		const T* p = static_cast<const T*>(Obj2);
		return p->IntersectSphere(Center, Radius);
	}

	template <class T>
	bool	IntersectCapsuleT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Transform2 trans(t1, t2);
		const Capsule3* capsule = static_cast<const Capsule3*>(Obj1);
		float Radius = capsule->Radius;
		Vector3 P0 = trans.Local1ToLocal2(capsule->X0);
		Vector3 P1 = trans.Local1ToLocal2(capsule->X1);
		const T* p = static_cast<const T*>(Obj2);
		return p->IntersectCapsule(P0, P1, Radius);
	}

	template <class T>
	bool	IntersectTTriangle(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Transform2 trans(t1, t2);
		const Triangle3* tri = static_cast<const Triangle3*>(Obj2);
		Vector3 A = trans.Local2ToLocal1(tri->v0);
		Vector3 B = trans.Local2ToLocal1(tri->v1);
		Vector3 C = trans.Local2ToLocal1(tri->v2);
		const T* p = static_cast<const T*>(Obj1);
		return p->IntersectTriangle(A, B, C);
	}

	template <class T>
	bool	IntersectBoxT_WS(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2)
	{
		const Transform2 trans(t1, t2);
		const AxisAlignedBox3* box1 = static_cast<const AxisAlignedBox3*>(Obj1);
		const T* p = static_cast<const T*>(Obj2);
		OrientedBox3 obb1(trans.Local1ToLocal2(box1->GetCenter()), box1->GetExtent(), trans.Local1ToLocal2RotationMatrix());
		return p->IntersectOBB(obb1.Center, obb1.Extent, obb1.Rotation);
	}

    template <class T>
    bool IntersectCapsuleT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
    {
        const Transform2 trans(t1, t2);
        const Capsule3* capsule = static_cast<const Capsule3*>(Obj1);
        float Radius = capsule->Radius;
        Vector3 P0 = trans.Local1ToLocal2(capsule->X0);
        Vector3 P1 = trans.Local1ToLocal2(capsule->X1);
        const T* p = static_cast<const T*>(Obj2);
        if (p->PenetrateCapsule(P0, P1, Radius, n, d))
        {
            *n = t2->LocalToWorldDirection(*n);
            return true;
        }
        return false;
    }

	template <class Shape1, class Shape2>
	bool PenetrateEPASolverT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		const Shape1* s1 = static_cast<const Shape1*>(Obj1);
		const Shape2* s2 = static_cast<const Shape2*>(Obj2);
		if (!IsValidSupportPrimitive(s1) || !IsValidSupportPrimitive(s2))
		{
			return false;
		}
		const Transform pose1 = (t1 != nullptr) ? *t1 : Transform();
		const Transform pose2 = (t2 != nullptr) ? *t2 : Transform();
		TransformedMinkowskiSum<Shape1, Shape2> shape(s1, pose1, s2, pose2);
		GJKIntersection gjk;
		const GJK_status gjk_status = gjk.Solve(&shape);
		if (gjk_status != GJK_status::Intersect)
		{
			return false;
		}

		EPAPenetration epa;
		const EPA_status epa_result = epa.Solve(gjk.result);
		if (epa_result == EPA_status::Failed || epa_result == EPA_status::FallBack)
		{
			return false;
		}

		if (n != nullptr)
		{
			*n = epa.penetration_normal;
		}
		if (d != nullptr)
		{
			*d = epa.penetration_depth;
		}
		return true;
	}

	template <class Shape>
	bool PenetrateTPlane(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		const Shape* shape = static_cast<const Shape*>(Obj1);
		const Plane3* plane = static_cast<const Plane3*>(Obj2);
		if (!IsValidSupportPrimitive(shape) || plane == nullptr)
		{
			return false;
		}
		const Transform pose1 = (t1 != nullptr) ? *t1 : Transform();
		const Transform pose2 = (t2 != nullptr) ? *t2 : Transform();
		const Transform2 trans(&pose1, &pose2);
		const Vector3 localNormal = trans.Local2ToLocal1Direction(plane->Normal).SafeUnit();
		if (localNormal.SquareLength() <= 1e-12f)
		{
			return false;
		}
		const Vector3 localOrigin = trans.Local2ToLocal1(plane->GetOrigin());
		const Vector3 lowestPt = shape->GetSupport(-localNormal);
		const float signedDist = (lowestPt - localOrigin).Dot(localNormal);
		if (signedDist > 0.0f)
		{
			return false;
		}
		const Vector3 worldPlaneNormal = pose2.LocalToWorldDirection(plane->Normal).SafeUnit();
		if (n != nullptr)
		{
			*n = -worldPlaneNormal;
		}
		if (d != nullptr)
		{
			*d = -signedDist;
		}
		return true;
	}

	template <class Shape>
	bool PenetratePlaneT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		if (PenetrateTPlane<Shape>(Obj2, Obj1, t2, t1, n, d))
		{
			if (n != nullptr)
			{
				*n = -(*n);
			}
			return true;
		}
		return false;
	}

	bool 	PenetrateNotSupport(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		return false;
	}

	bool	PenetrateBoxBox(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		const AxisAlignedBox3* box1 = static_cast<const AxisAlignedBox3*>(Obj1);
		const AxisAlignedBox3* box2 = static_cast<const AxisAlignedBox3*>(Obj2);
		OrientedBox3 obb1(t1->LocalToWorld(box1->GetCenter()), box1->GetExtent(), t1->quat.ToRotationMatrix3());
		OrientedBox3 obb2(t2->LocalToWorld(box2->GetCenter()), box2->GetExtent(), t2->quat.ToRotationMatrix3());
		return obb1.PenetrateOBB(obb2, n, d);
	}

	template <class T>
	bool	PenetrateBoxT_WS(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		const Transform2 trans(t1, t2);
		const AxisAlignedBox3* box1 = static_cast<const AxisAlignedBox3*>(Obj1);
		const T* p = static_cast<const T*>(Obj2);
		OrientedBox3 obb1(trans.Local1ToLocal2(box1->GetCenter()), box1->GetExtent(), trans.Local1ToLocal2RotationMatrix());
		Vector3 localNormal = Vector3::Zero();
		float depth = 0.0f;
		if (p->PenetrateOBB(obb1.Center, obb1.Extent, obb1.Rotation, &localNormal, &depth))
		{
			if (n != nullptr)
			{
				*n = t2->LocalToWorldDirection(localNormal);
			}
			if (d != nullptr)
			{
				*d = depth;
			}
			return true;
		}
		return false;
	}

	bool	PenetrateCapsuleBox(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		if (PenetrateBoxT_WS<Capsule3>(Obj2, Obj1, t2, t1, n, d))
		{
			if (n != nullptr)
			{
				*n = -(*n);
			}
			return true;
		}
		return false;
	}

	template <class T>
	bool	PenetrateSphereT(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, Vector3* n, float* d)
	{
		const Transform2 trans(t1, t2);
		const Sphere3* sphere = static_cast<const Sphere3*>(Obj1);
		float Radius = sphere->Radius;
		Vector3 Center = trans.Local1ToLocal2(sphere->Center);
		const T* p = static_cast<const T*>(Obj2);
		if (p->PenetrateSphere(Center, Radius, n, d))
		{
			*n = t2->LocalToWorldDirection(*n);
			return true;
		}
		return false;
	}

	template <class T>
	bool	SweepTBox(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
	{
		// Conservative advancement: the closest Minkowski point defines a separating
		// plane. Advance by distance / closing speed, then recompute the plane. Pure
		// translation keeps each advance conservative, including rotated box targets.
		const T* Moving = static_cast<const T*>(Obj1);
		const AxisAlignedBox3* Target = static_cast<const AxisAlignedBox3*>(Obj2);
		const Vector3 Direction = t1->LocalToWorldDirection(Dir);
		const float ClosingTolerance = std::numeric_limits<float>::epsilon() * Direction.Length();
		float Time = 0.0f;
		Vector3 Normal = -Direction.SafeUnit();
		for (int Iteration = 0; Iteration < GJK_MAX_ITERATIONS; ++Iteration)
		{
			Transform Pose = *t1;
			Pose.pos += Direction * Time;
			TransformedMinkowskiSum<AxisAlignedBox3, T> Difference(Target, *t2, Moving, Pose);
			GJKIntersection Distance;
			const GJK_status Status = Distance.Solve(&Difference);
			if (Status == GJK_status::Intersect || (Status == GJK_status::NotIntersect && Distance.distance <= GJK_MIN_DISTANCE))
			{
			    if (Normal.IsZero())
				Normal = Vector3::UnitY();
			    const Vector3 Support = Pose.LocalToWorld(Moving->GetSupport(Pose.WorldToLocalDirection(-Normal)));
			    Vector3 Point = t2->WorldToLocal(Support);
			    for (int Axis = 0; Axis < 3; ++Axis)
				Point[Axis] = std::max(Target->Min[Axis], std::min(Point[Axis], Target->Max[Axis]));
			    if (p)
				*p = t1->WorldToLocal(t2->LocalToWorld(Point));
			    if (n)
				*n = t1->WorldToLocalDirection(Normal);
			    if (t)
				*t = Time;
			    return true;
			}
			if (Status != GJK_status::NotIntersect || !std::isfinite(Distance.distance))
			    return false;
			const Vector3 Separation = Distance.closest.SafeUnit();
			const float ClosingSpeed = Direction.Dot(Separation);
			if (ClosingSpeed <= ClosingTolerance)
			{
				return false;
			}
			Normal = -Separation;
			const float SupportGap = Separation.Dot(Difference.Support(-Separation));
			if (SupportGap <= GJK_MIN_DISTANCE)
			{
				if (Normal.IsZero())
				{
					Normal = Vector3::UnitY();
				}
				const Vector3 Support = Pose.LocalToWorld(Moving->GetSupport(Pose.WorldToLocalDirection(-Normal)));
				Vector3 Point = t2->WorldToLocal(Support);
				for (int Axis = 0; Axis < 3; ++Axis)
				{
					Point[Axis] = std::max(Target->Min[Axis], std::min(Point[Axis], Target->Max[Axis]));
				}
				if (p != nullptr)
				{
					*p = t1->WorldToLocal(t2->LocalToWorld(Point));
				}
				if (n != nullptr)
				{
					*n = t1->WorldToLocalDirection(Normal);
				}
				if (t != nullptr)
				{
					*t = Time;
				}
				return true;
			}
			const float NextTime = Time + SupportGap / ClosingSpeed;
			if (!std::isfinite(NextTime) || NextTime <= Time)
			{
				return false;
			}
			Time = NextTime;
		}
		return false;
	}

	template <class T>
	bool	SweepTPlane(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
	{
		const Transform2 trans(t2, t1);
		const Plane3* plane = static_cast<const Plane3*>(Obj2);
		Vector3 OriginNew = trans.Local1ToLocal2(plane->GetOrigin());
		Vector3 NormalNew = trans.Local1ToLocal2Direction(plane->Normal);
		const T* obj = static_cast<const T*>(Obj1);
		// A plane is the boundary of a solid half-space. The first support point
		// is chosen along its normal, independently of the sweep direction.
		// Choosing support(Dir) underestimates an oblique capsule's radius.
		const float ParallelTolerance = 1.0e-7f;
		NormalNew.SafeNormalize();
		const Vector3 Support = obj->GetSupport(-NormalNew);
		const float Separation = (Support - OriginNew).Dot(NormalNew);
		const float ClosingSpeed = -Dir.Dot(NormalNew);
		if (Separation > 0.0f && ClosingSpeed <= ParallelTolerance)
		    return false;
		const float Distance = Separation <= 0.0f ? 0.0f : Separation / ClosingSpeed;
		if (t)
		    *t = Distance;
		if (n)
		    *n = NormalNew;
		if (p)
		    *p = Support + Dir * Distance - NormalNew * std::min(Separation, 0.0f);
		return true;
	}

	template <class T>
	bool	SweepTSphere(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
	{
		const Transform2 trans(t2, t1);
		const Sphere3* sphere = static_cast<const Sphere3*>(Obj2);
		float Radius = sphere->Radius;
        Vector3 Center = trans.Local1ToLocal2(sphere->Center);
		const T* obj = static_cast<const T*>(Obj1);
		return obj->SweepSphere(Dir, Center, Radius, p, n, t);
	}

    template <class T>
    bool    SweepTCylinder(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
    {
        const Transform2 trans(t2, t1);
        const Cylinder3* cy = static_cast<const Cylinder3*>(Obj2);
        float Radius = cy->Radius;
        Vector3 P0 = trans.Local1ToLocal2(cy->X0);
        Vector3 P1 = trans.Local1ToLocal2(cy->X1);
        const T* obj = static_cast<const T*>(Obj1);
        return obj->SweepCylinder(Dir, P0, P1, Radius, p, n, t);
    }

    template <class T>
    bool    SweepTCapsule(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
    {
        const Transform2 trans(t2, t1);
        const Capsule3* capsule = static_cast<const Capsule3*>(Obj2);
        float Radius = capsule->Radius;
        Vector3 P0 = trans.Local1ToLocal2(capsule->X0);
        Vector3 P1 = trans.Local1ToLocal2(capsule->X1);
        const T* obj = static_cast<const T*>(Obj1);
        return obj->SweepCapsule(Dir, P0, P1, Radius, p, n, t);
    }

	template<class Shape>
	struct PosedSupport
	{
		const Shape& Local;
		Transform Pose;
		Vector3 GetCenter() const { return Pose.LocalToWorld(Local.GetCenter()); }
		Vector3 GetSupport(const Vector3& Axis) const
		{
			return Pose.LocalToWorld(Local.GetSupport(Pose.WorldToLocalDirection(Axis)));
		}
	};

	template<class Moving, class Target>
	bool SweepPosedPair(const void* A, const void* B, const Transform* PoseA, const Transform* PoseB,
		const Vector3& Direction, Vector3* Position, Vector3* Normal, float* Time, uint32_t*)
	{
		const PosedSupport<Target> Other{ *static_cast<const Target*>(B), PoseA->TransformInv(*PoseB) };
		return SweepConvexPair(*static_cast<const Moving*>(A), Other, Direction, Position, Normal, Time);
	}

	struct TriangleSupport
	{
		Vector3 A, B, C;
		Vector3 GetCenter() const { return (A + B + C) / 3; }
		Vector3 GetSupport(const Vector3& Axis) const
		{
			const Vector3& Best = Axis.Dot(B - A) > 0 ? B : A;
			return Axis.Dot(C - Best) > 0 ? C : Best;
		}
	};

	struct PosedHull : PosedSupport<ConvexMesh>
	{
		PosedHull(const ConvexMesh& Hull, const Transform& Relative) : PosedSupport<ConvexMesh>{Hull, Relative} {}
		struct Cast
		{
			const PosedHull& Hull;
			Vector3 Direction;
			Vector3 Point, Normal;
			uint32_t Face = UINT32_MAX;

			static void Test(void* Context, uint32_t FaceIndex, const Vector3& A, const Vector3& B,
				const Vector3& C, float& Best)
			{
				Cast& Query = *static_cast<Cast*>(Context);
				float Time;
				Vector3 Point, Normal;
				if (SweepConvexPair(Query.Hull, TriangleSupport{A, B, C}, Query.Direction, &Point, &Normal, &Time)
					&& (Time < Best || (Time == Best && FaceIndex < Query.Face)))
				{
					Best = Time;
					Query.Face = FaceIndex;
					Query.Point = Point;
					Query.Normal = Normal;
				}
			}

			bool Write(float Best, Vector3* P, Vector3* N, float* T, uint32_t* Index) const
			{
				if (Face == UINT32_MAX)
					return false;
				if (P)
				{
					*P = Point;
				}
				if (N)
				{
					*N = Normal;
				}
				if (T)
				{
					*T = Best;
				}
				if (Index)
				{
					*Index = Face;
				}
				return true;
			}
		};

		bool SweepTriangleMesh(const Vector3& Direction, const TriangleMesh* Mesh, Vector3* P, Vector3* N,
			float* T, uint32_t* Index) const
		{
			if (!Local.NumVertices)
				return false;
			Cast Query{*this, Direction};
			float Best = FLT_MAX;
			Mesh->SweepBVH(Box3::Transform(Local.Bounds, Pose.pos, Pose.quat), Direction, Best, Cast::Test, &Query);
			return Query.Write(Best, P, N, T, Index);
		}

		bool SweepHeightField(const Vector3& Direction, const HeightField3* Field, Vector3* P, Vector3* N,
			float* T, uint32_t* Index) const
		{
			if (!Local.NumVertices || !Field->Cells || Field->nX < 2 || Field->nZ < 2)
				return false;
			const Box3 Bounds = Box3::Transform(Local.Bounds, Pose.pos, Pose.quat);
			float Enter = 0, Exit = FLT_MAX;
			for (int Axis = 0; Axis < 3; ++Axis)
				if (!Ray3::RayIntersectAABB_1D(0, Direction[Axis], Field->BV.Min[Axis] - Bounds.Max[Axis],
					Field->BV.Max[Axis] - Bounds.Min[Axis], &Enter, &Exit))
					return false;
			Box3 Swept(Bounds.Min + Enter * Direction, Bounds.Max + Enter * Direction);
			Swept.Encapsulate(Bounds.Min + Exit * Direction);
			Swept.Encapsulate(Bounds.Max + Exit * Direction);
			Box3 Region;
			if (!Swept.GetIntersection(Field->BV, Region))
				return false;
			const int MinX = std::max(0, (int)std::ceil((Region.Min.x - Field->BV.Min.x) * Field->InvDX) - 1);
			const int MinZ = std::max(0, (int)std::ceil((Region.Min.z - Field->BV.Min.z) * Field->InvDZ) - 1);
			const int MaxX = std::min((int)Field->nX - 2, (int)((Region.Max.x - Field->BV.Min.x) * Field->InvDX));
			const int MaxZ = std::min((int)Field->nZ - 2, (int)((Region.Max.z - Field->BV.Min.z) * Field->InvDZ));
			float Best = FLT_MAX;
			Cast Query{*this, Direction};
			for (int Z = MinZ; Z <= MaxZ; ++Z)
				for (int X = MinX; X <= MaxX; ++X)
				{
					Vector3 Points[6];
					const int Count = Field->GetCellTriangle(X, Z, Points);
					for (int I = 0; I < Count; I += 3)
						Cast::Test(&Query, Field->GetTriangleFaceIndex(X, Z, I / 3), Points[I], Points[I+1], Points[I+2], Best);
				}
			return Query.Write(Best, P, N, T, Index);
		}
	};

	static PosedHull MakeConcaveSweepShape(const ConvexMesh* Shape, const Transform* Pose, const Transform* Target)
	{
		return PosedHull(*Shape, Target->TransformInv(*Pose));
	}

	static Sphere3 MakeConcaveSweepShape(const Sphere3* Shape, const Transform* ShapeTransform, const Transform* ConcaveTransform)
	{
		return Sphere3(ConcaveTransform->WorldToLocal(ShapeTransform->LocalToWorld(Shape->Center)), Shape->Radius);
	}

	static Capsule3 MakeConcaveSweepShape(const Capsule3* Shape, const Transform* ShapeTransform, const Transform* ConcaveTransform)
	{
		return Capsule3(
			ConcaveTransform->WorldToLocal(ShapeTransform->LocalToWorld(Shape->X0)),
			ConcaveTransform->WorldToLocal(ShapeTransform->LocalToWorld(Shape->X1)),
			Shape->Radius);
	}

	static Cylinder3 MakeConcaveSweepShape(const Cylinder3* Shape, const Transform* ShapeTransform, const Transform* ConcaveTransform)
	{
		return Cylinder3(
			ConcaveTransform->WorldToLocal(ShapeTransform->LocalToWorld(Shape->X0)),
			ConcaveTransform->WorldToLocal(ShapeTransform->LocalToWorld(Shape->X1)),
			Shape->Radius);
	}

	static OrientedBox3 MakeConcaveSweepShape(const AxisAlignedBox3* Shape, const Transform* ShapeTransform, const Transform* ConcaveTransform)
	{
		const Quaternion RelativeRotation = ConcaveTransform->quat.Conjugate() * ShapeTransform->quat;
		return OrientedBox3(
			ConcaveTransform->WorldToLocal(ShapeTransform->LocalToWorld(Shape->GetCenter())),
			Shape->GetExtent(), RelativeRotation.ToRotationMatrix3());
	}

	template <class ConcaveType>
	struct ConcaveSweep;

	template <>
	struct ConcaveSweep<HeightField3>
	{
		template <class ShapeType>
		static bool Sweep(const ShapeType& Shape, const Vector3& Direction, const HeightField3* Concave,
			Vector3* Position, Vector3* Normal, float* Time, uint32_t* FaceIndex)
		{
			return Shape.SweepHeightField(Direction, Concave, Position, Normal, Time, FaceIndex);
		}
	};

	template <>
	struct ConcaveSweep<TriangleMesh>
	{
		template <class ShapeType>
		static bool Sweep(const ShapeType& Shape, const Vector3& Direction, const TriangleMesh* Concave,
			Vector3* Position, Vector3* Normal, float* Time, uint32_t* FaceIndex)
		{
			return Shape.SweepTriangleMesh(Direction, Concave, Position, Normal, Time, FaceIndex);
		}
	};

	template <class ShapeType, class ConcaveType>
	static bool SweepTConcave(const void* Obj1, const void* Obj2, const Transform* ShapeTransform, const Transform* ConcaveTransform,
		const Vector3& Direction, Vector3* Position, Vector3* Normal, float* Time, uint32_t* FaceIndex)
	{
		const ShapeType* Shape = static_cast<const ShapeType*>(Obj1);
		const ConcaveType* Concave = static_cast<const ConcaveType*>(Obj2);
		using CastShape = decltype(MakeConcaveSweepShape(Shape, ShapeTransform, ConcaveTransform));
		const CastShape TransformedShape =
			MakeConcaveSweepShape(Shape, ShapeTransform, ConcaveTransform);
		const Vector3 ConcaveDirection = ConcaveTransform->WorldToLocalDirection(ShapeTransform->LocalToWorldDirection(Direction));
		Vector3 ConcavePosition;
		Vector3 ConcaveNormal;
		if (!ConcaveSweep<ConcaveType>::Sweep(TransformedShape, ConcaveDirection, Concave, &ConcavePosition, &ConcaveNormal, Time, FaceIndex))
		{
			return false;
		}

		if (Position)
		{
			*Position = ShapeTransform->WorldToLocal(ConcaveTransform->LocalToWorld(ConcavePosition));
		}
		if (Normal)
		{
			*Normal = ShapeTransform->WorldToLocalDirection(ConcaveTransform->LocalToWorldDirection(ConcaveNormal));
		}
		return true;
	}

	template <class T>
	bool SweepTHeightfield(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2,
		const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
	{
		return SweepTConcave<T, HeightField3>(Obj1, Obj2, t1, t2, Dir, p, n, t, FaceIndex);
	}

	template <class T>
	bool SweepTTriangleMesh(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2,
		const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
	{
		return SweepTConcave<T, TriangleMesh>(Obj1, Obj2, t1, t2, Dir, p, n, t, FaceIndex);
	}

    bool SweepNotSuppoer(const void* Obj1, const void* Obj2, const Transform* t1, const Transform* t2, const Vector3& Dir, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex)
    {
        return false;
    }

#define	REG_RAYCAST_FUNC(_type, _name)					\
	raycastTable[(int)_type] = RayCastT<_name>;

#define REG_INTERSECT_FUNC(_type1, _type2, _func)		\
	intersectTable[(int)_type1][(int)_type2] = _func;

#define REG_PENETRATE_FUNC(_type1, _type2, _func)		\
	penetrationTable[(int)_type1][(int)_type2] = _func;

#define REG_SWEEP_FUNC(_type1, _type2, _func)			\
	sweepTable[(int)_type1][(int)_type2] = _func;

	GeometryIntersection::GeometryIntersection()
	{
		REG_RAYCAST_FUNC(PrimitiveType::BOX, AxisAlignedBox3)
		REG_RAYCAST_FUNC(PrimitiveType::PLANE, Plane3)
		REG_RAYCAST_FUNC(PrimitiveType::SPHERE, Sphere3)
		REG_RAYCAST_FUNC(PrimitiveType::CYLINDER, Cylinder3)
		REG_RAYCAST_FUNC(PrimitiveType::CAPSULE, Capsule3)
		REG_RAYCAST_FUNC(PrimitiveType::HEIGHTFIELD, HeightField3)
		REG_RAYCAST_FUNC(PrimitiveType::CONVEX_MESH, ConvexMesh)
		REG_RAYCAST_FUNC(PrimitiveType::TRIANGLE_MESH, TriangleMesh)
		REG_RAYCAST_FUNC(PrimitiveType::DISTANCE_FIELD, DistanceFieldShape)

		REG_INTERSECT_FUNC(PrimitiveType::BOX, PrimitiveType::BOX, IntersectBoxBox);
		REG_INTERSECT_FUNC(PrimitiveType::BOX, PrimitiveType::PLANE, IntersectBoxPlane);
		REG_INTERSECT_FUNC(PrimitiveType::BOX, PrimitiveType::HEIGHTFIELD, IntersectBoxT_WS<HeightField3>);
		REG_INTERSECT_FUNC(PrimitiveType::BOX, PrimitiveType::TRIANGLE_MESH, IntersectBoxT_WS<TriangleMesh>);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::BOX, IntersectPlaneT<AxisAlignedBox3>);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::PLANE, IntersectPlanePlane);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::SPHERE, IntersectPlaneT<Sphere3>);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::CYLINDER, IntersectPlaneT<Cylinder3>);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::CAPSULE, IntersectPlaneT<Capsule3>);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::CONVEX_MESH, IntersectPlaneT<ConvexMesh>);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::HEIGHTFIELD, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::PLANE, PrimitiveType::TRIANGLE_MESH, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::SPHERE, PrimitiveType::BOX, IntersectSphereT<AxisAlignedBox3>);
		REG_INTERSECT_FUNC(PrimitiveType::SPHERE, PrimitiveType::PLANE, IntersectSphereT<Plane3>);
		REG_INTERSECT_FUNC(PrimitiveType::SPHERE, PrimitiveType::SPHERE, IntersectSphereT<Sphere3>);
		REG_INTERSECT_FUNC(PrimitiveType::SPHERE, PrimitiveType::CAPSULE, IntersectSphereT<Capsule3>);
		REG_INTERSECT_FUNC(PrimitiveType::SPHERE, PrimitiveType::HEIGHTFIELD, IntersectSphereT<HeightField3>);
		REG_INTERSECT_FUNC(PrimitiveType::SPHERE, PrimitiveType::TRIANGLE_MESH, IntersectSphereT<TriangleMesh>);
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::BOX, (IntersectGJKSolverT<Cylinder3, AxisAlignedBox3>));
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::PLANE, IntersectTPlane<Cylinder3>);
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::SPHERE, (IntersectGJKSolverT<Cylinder3, Sphere3>));
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CYLINDER, (IntersectGJKSolverT<Cylinder3, Cylinder3>));
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CAPSULE, (IntersectGJKSolverT<Cylinder3, Capsule3>));
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::HEIGHTFIELD, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::CYLINDER, PrimitiveType::TRIANGLE_MESH, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::CAPSULE, PrimitiveType::BOX, IntersectCapsuleT<AxisAlignedBox3>);
		REG_INTERSECT_FUNC(PrimitiveType::CAPSULE, PrimitiveType::PLANE, IntersectCapsuleT<Plane3>);
		REG_INTERSECT_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CAPSULE, IntersectCapsuleT<Capsule3>);
		REG_INTERSECT_FUNC(PrimitiveType::CAPSULE, PrimitiveType::HEIGHTFIELD, IntersectCapsuleT<HeightField3>);
		REG_INTERSECT_FUNC(PrimitiveType::CAPSULE, PrimitiveType::TRIANGLE_MESH, IntersectCapsuleT<TriangleMesh>);
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::BOX, (IntersectGJKSolverT<ConvexMesh, AxisAlignedBox3>));
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::PLANE, IntersectTPlane<ConvexMesh>);
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::SPHERE, (IntersectGJKSolverT<ConvexMesh, Sphere3>));
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CYLINDER, (IntersectGJKSolverT<ConvexMesh, Cylinder3>));
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CAPSULE, (IntersectGJKSolverT<ConvexMesh, Capsule3>));
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CONVEX_MESH, (IntersectGJKSolverT<ConvexMesh, ConvexMesh>));
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::HEIGHTFIELD, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::TRIANGLE_MESH, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::HEIGHTFIELD, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::TRIANGLE_MESH, IntersectNotSupport);
		REG_INTERSECT_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::TRIANGLE_MESH, IntersectNotSupport);

		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::BOX, PenetrateBoxBox);
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::PLANE, PenetrateBoxT_WS<Plane3>);
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::SPHERE, PenetrateBoxT_WS<Sphere3>);
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::CAPSULE, PenetrateBoxT_WS<Capsule3>);
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::CYLINDER, (PenetrateEPASolverT<AxisAlignedBox3, Cylinder3>));
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::CONVEX_MESH, (PenetrateEPASolverT<AxisAlignedBox3, ConvexMesh>));
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::HEIGHTFIELD, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::BOX, PrimitiveType::TRIANGLE_MESH, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::PLANE, PrimitiveType::BOX, PenetratePlaneT<AxisAlignedBox3>);
		REG_PENETRATE_FUNC(PrimitiveType::PLANE, PrimitiveType::SPHERE, PenetratePlaneT<Sphere3>);
		REG_PENETRATE_FUNC(PrimitiveType::PLANE, PrimitiveType::CAPSULE, PenetratePlaneT<Capsule3>);
		REG_PENETRATE_FUNC(PrimitiveType::PLANE, PrimitiveType::CYLINDER, PenetratePlaneT<Cylinder3>);
		REG_PENETRATE_FUNC(PrimitiveType::PLANE, PrimitiveType::CONVEX_MESH, PenetratePlaneT<ConvexMesh>);
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::PLANE, PenetrateSphereT<Plane3>);
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::SPHERE, PenetrateSphereT<Sphere3>);
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::CAPSULE, PenetrateSphereT<Capsule3>);
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::CYLINDER, (PenetrateEPASolverT<Sphere3, Cylinder3>));
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::CONVEX_MESH, (PenetrateEPASolverT<Sphere3, ConvexMesh>));
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::HEIGHTFIELD, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::SPHERE, PrimitiveType::TRIANGLE_MESH, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::BOX, PenetrateCapsuleBox);
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::PLANE, PenetrateTPlane<Capsule3>);
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CAPSULE, IntersectCapsuleT<Capsule3>);
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CYLINDER, (PenetrateEPASolverT<Capsule3, Cylinder3>));
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CONVEX_MESH, (PenetrateEPASolverT<Capsule3, ConvexMesh>));
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::HEIGHTFIELD, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::CAPSULE, PrimitiveType::TRIANGLE_MESH, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::PLANE, PenetrateTPlane<Cylinder3>);
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::BOX, (PenetrateEPASolverT<Cylinder3, AxisAlignedBox3>));
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::SPHERE, (PenetrateEPASolverT<Cylinder3, Sphere3>));
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CYLINDER, (PenetrateEPASolverT<Cylinder3, Cylinder3>));
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CAPSULE, (PenetrateEPASolverT<Cylinder3, Capsule3>));
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CONVEX_MESH, (PenetrateEPASolverT<Cylinder3, ConvexMesh>));
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::HEIGHTFIELD, PenetrateNotSupport);
		REG_PENETRATE_FUNC(PrimitiveType::CYLINDER, PrimitiveType::TRIANGLE_MESH, PenetrateNotSupport);
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::BOX, (PenetrateEPASolverT<ConvexMesh, AxisAlignedBox3>));
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::PLANE, PenetrateTPlane<ConvexMesh>);
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::SPHERE, (PenetrateEPASolverT<ConvexMesh, Sphere3>));
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CAPSULE, (PenetrateEPASolverT<ConvexMesh, Capsule3>));
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CYLINDER, (PenetrateEPASolverT<ConvexMesh, Cylinder3>));
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CONVEX_MESH, (PenetrateEPASolverT<ConvexMesh, ConvexMesh>));
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::HEIGHTFIELD, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::TRIANGLE_MESH, nullptr);
		REG_PENETRATE_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::HEIGHTFIELD, PenetrateNotSupport);
		REG_PENETRATE_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::TRIANGLE_MESH, PenetrateNotSupport);
		REG_PENETRATE_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::TRIANGLE_MESH, PenetrateNotSupport);

        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::BOX, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::PLANE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::SPHERE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::CYLINDER, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::CAPSULE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::HEIGHTFIELD, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::CONVEX_MESH, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::PLANE, PrimitiveType::TRIANGLE_MESH, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::BOX, SweepTBox<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::PLANE, SweepTPlane<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::SPHERE, SweepTSphere<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::CYLINDER, SweepTCylinder<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::CAPSULE, SweepTCapsule<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::HEIGHTFIELD, SweepTHeightfield<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::CONVEX_MESH, (SweepPosedPair<AxisAlignedBox3, ConvexMesh>));
        REG_SWEEP_FUNC(PrimitiveType::BOX, PrimitiveType::TRIANGLE_MESH, SweepTTriangleMesh<AxisAlignedBox3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::BOX, SweepTBox<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::PLANE, SweepTPlane<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::SPHERE, SweepTSphere<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::CYLINDER, SweepTCylinder<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::CAPSULE, SweepTCapsule<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::HEIGHTFIELD, SweepTHeightfield<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::CONVEX_MESH, (SweepPosedPair<Sphere3, ConvexMesh>));
        REG_SWEEP_FUNC(PrimitiveType::SPHERE, PrimitiveType::TRIANGLE_MESH, SweepTTriangleMesh<Sphere3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::BOX, SweepTBox<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::PLANE, SweepTPlane<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::SPHERE, SweepTSphere<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CYLINDER, SweepTCylinder<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CAPSULE, SweepTCapsule<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::HEIGHTFIELD, SweepTHeightfield<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::CONVEX_MESH, (SweepPosedPair<Cylinder3, ConvexMesh>));
        REG_SWEEP_FUNC(PrimitiveType::CYLINDER, PrimitiveType::TRIANGLE_MESH, SweepTTriangleMesh<Cylinder3>);
        REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::BOX, SweepTBox<Capsule3>);
		REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::PLANE, SweepTPlane<Capsule3>);
		REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::SPHERE, SweepTSphere<Capsule3>);
		REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CYLINDER, SweepTCylinder<Capsule3>);
        REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CAPSULE, SweepTCapsule<Capsule3>);
        REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::HEIGHTFIELD, SweepTHeightfield<Capsule3>);
        REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::CONVEX_MESH, (SweepPosedPair<Capsule3, ConvexMesh>));
        REG_SWEEP_FUNC(PrimitiveType::CAPSULE, PrimitiveType::TRIANGLE_MESH, SweepTTriangleMesh<Capsule3>);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::BOX, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::PLANE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::SPHERE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::CYLINDER, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::CAPSULE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::HEIGHTFIELD, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::CONVEX_MESH, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::HEIGHTFIELD, PrimitiveType::TRIANGLE_MESH, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::BOX, (SweepPosedPair<ConvexMesh, AxisAlignedBox3>));
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::PLANE, SweepTPlane<ConvexMesh>);
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::SPHERE, (SweepPosedPair<ConvexMesh, Sphere3>));
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CYLINDER, (SweepPosedPair<ConvexMesh, Cylinder3>));
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CAPSULE, (SweepPosedPair<ConvexMesh, Capsule3>));
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::HEIGHTFIELD, SweepTHeightfield<ConvexMesh>);
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::CONVEX_MESH, (SweepPosedPair<ConvexMesh, ConvexMesh>));
        REG_SWEEP_FUNC(PrimitiveType::CONVEX_MESH, PrimitiveType::TRIANGLE_MESH, SweepTTriangleMesh<ConvexMesh>);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::BOX, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::PLANE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::SPHERE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::CYLINDER, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::CAPSULE, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::HEIGHTFIELD, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::CONVEX_MESH, SweepNotSuppoer);
        REG_SWEEP_FUNC(PrimitiveType::TRIANGLE_MESH, PrimitiveType::TRIANGLE_MESH, SweepNotSuppoer);
	}

	GeometryIntersection s_geom_registration;

	RayCastFunc GeometryIntersection::GetRayCastFunc(PrimitiveType Type)
	{
		RayCastFunc func = GeometryIntersection::raycastTable[(int)Type];
		assert(func);
		return func;
	}

	IntersectFunc GeometryIntersection::GetIntersectFunc(PrimitiveType Type1, PrimitiveType Type2)
	{
		IntersectFunc func = GeometryIntersection::intersectTable[(int)Type1][(int)Type2];
		return func;
	}

	PenetrationFunc GeometryIntersection::GetPenetrationFunc(PrimitiveType Type1, PrimitiveType Type2)
	{
		PenetrationFunc func = GeometryIntersection::penetrationTable[(int)Type1][(int)Type2];
		return func;
	}

	SweepFunc GeometryIntersection::GetSweepFunc(PrimitiveType Type1, PrimitiveType Type2)
	{
		SweepFunc func = GeometryIntersection::sweepTable[(int)Type1][(int)Type2];
		return func;
	}

	bool GJK_Solve(Geometry* Geom1, Geometry* Geom2)
	{
		GeometryDifference shape(Geom1, Geom2);
		GJKIntersection gjk;
		GJK_status gjk_status = gjk.Solve(&shape);
		if (gjk_status == GJK_status::Intersect)
		{
			return true;
		}
		return false;
	}

	float GJK_Solve_Distance(Geometry* Geom1, Geometry* Geom2)
	{
		GeometryDifference shape(Geom1, Geom2);
		GJKClosestDistance gjk;
		float distance = gjk.Solve(&shape);
		return distance;
	}

	bool GJK_Solve_Raycast(const Vector3& Origin, const Vector3& Direction, Geometry* Geom1, float* t)
	{
		TransformedGeometry shape(Geom1);
		GJKRaycast gjk;
		const GJK_status gjk_status = gjk.Solve(Origin, Direction, &shape);
		if (gjk_status == GJK_status::Intersect)
		{
			*t = gjk.time;
			return true;
		}
		return false;
	}

	bool GJK_Solve_Shapecast(const Vector3& Origin, const Vector3& Direction, Geometry* castGeom, Geometry* Geom, Vector3* p, Vector3* n, float* t)
	{
		if (castGeom == nullptr || Geom == nullptr)
		{
			return false;
		}
		Transform castPose = *castGeom->GetTransform();
		castPose.pos = Origin;
		TransformedMinkowskiSum<Geometry, Geometry> sum(Geom, Transform(), castGeom, Transform(Origin - castGeom->GetPosition(), Quaternion::One()));
		GJKRaycast gjk;
		const GJK_status status = gjk.Solve(Vector3::Zero(), Direction, &sum);
		if (status == GJK_status::Intersect)
		{
			if (t != nullptr)
			{
				*t = gjk.time;
			}
			if (n != nullptr)
			{
				*n = gjk.normal;
			}
			if (p != nullptr)
			{
				*p = Origin + Direction * gjk.time;
			}
			return true;
		}
		return false;
	}

	bool GJK_Solve_Shapecast(const Vector3& Direction, Geometry* castGeom, Geometry* Geom, Vector3* p, Vector3* n, float* t)
	{
		if (castGeom == nullptr || Geom == nullptr)
		{
			return false;
		}
		return GJK_Solve_Shapecast(castGeom->GetPosition(), Direction, castGeom, Geom, p, n, t);
	}
}
