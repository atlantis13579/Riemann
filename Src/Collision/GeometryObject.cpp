
#include "../RigidBodyDynamics/WorldState.h"
#include "GeometryObject.h"
#include "GeometryQuery.h"
#include "GeometryIntersection.h"
#include "DistanceFieldCollision.h"
#include "../CollisionPrimitive/DistanceFieldShape.h"
#include <stdexcept>

#include "../CollisionPrimitive/AxisAlignedBox3.h"
#include "../CollisionPrimitive/Plane3.h"
#include "../CollisionPrimitive/Sphere3.h"
#include "../CollisionPrimitive/Ray3.h"
#include "../CollisionPrimitive/Segment3.h"
#include "../CollisionPrimitive/Triangle3.h"
#include "../CollisionPrimitive/HeightField3.h"
#include "../CollisionPrimitive/Cylinder3.h"
#include "../CollisionPrimitive/Capsule3.h"
#include "../CollisionPrimitive/ConvexMesh.h"
#include "../CollisionPrimitive/TriangleMesh.h"

namespace Riemann
{
	void Geometry::CaptureState(PhysicsStateRecorder& state)
	{
		state.Save(m_Transform, m_Bounds, m_VolumeProperties, m_Density, m_Parent, m_FilterData, m_Flags,
			m_CollisionRevision, m_FilterRevision, m_ContactOffset, m_RestOffset, m_ContactOffsetRevision);
		switch (GetShapeType())
		{
		case PrimitiveType::BOX:
			state.Save(*GetShapeObj<AxisAlignedBox3>());
			break;
		case PrimitiveType::PLANE:
			state.Save(*GetShapeObj<Plane3>());
			break;
		case PrimitiveType::SPHERE:
			state.Save(*GetShapeObj<Sphere3>());
			break;
		case PrimitiveType::CAPSULE:
			state.Save(*GetShapeObj<Capsule3>());
			break;
		case PrimitiveType::CYLINDER:
			state.Save(*GetShapeObj<Cylinder3>());
			break;
		case PrimitiveType::DISTANCE_FIELD:
			state.Save(*GetShapeObj<DistanceFieldShape>());
			break;
		case PrimitiveType::HEIGHTFIELD:
		{
			HeightField3* field = GetShapeObj<HeightField3>();
			if (field->Cells != field->mCells.data())
			{
				throw std::logic_error("Cannot rewind externally owned terrain samples");
			}
			state.Save(*field);
			state.AfterRestore([field]() { field->Cells = field->mCells.data(); });
			break;
		}
		default:
			// Cooked mesh buffers are shared scene assets.
			break;
		}
	}

	int GeometryFactory::ObjectCount[(int)PrimitiveType::TYPE_COUNT] = { 0 };

	static Vector3 RaySurfaceNormal(const Sphere3& Shape, const Vector3& Point, uint32_t&)
	{
		return (Point - Shape.Center).SafeUnit();
	}

	static Vector3 RaySurfaceNormal(const Plane3& Shape, const Vector3&, uint32_t&)
	{
		return Shape.Normal.SafeUnit();
	}

	static Vector3 RaySurfaceNormal(const Capsule3& Shape, const Vector3& Point, uint32_t&)
	{
		return (Point - Segment3::ClosestPointOnSegmentToPoint(Point, Shape.X0, Shape.X1)).SafeUnit();
	}

	static Vector3 RaySurfaceNormal(const Cylinder3& Shape, const Vector3& Point, uint32_t&)
	{
		const Vector3 Axis = (Shape.X1 - Shape.X0).SafeUnit();
		const float Height = Axis.Dot(Point - Shape.X0);
		const Vector3 Radial = Point - Shape.X0 - Height * Axis;
		const float CapDistance = std::min(std::abs(Height), std::abs(Shape.Height - Height));
		if (CapDistance <= std::abs(Radial.Length() - Shape.Radius))
			return Height < Shape.Height / 2 ? -Axis : Axis;
		return Radial.SafeUnit();
	}

	static Vector3 RaySurfaceNormal(const AxisAlignedBox3& Shape, const Vector3& Point, uint32_t& Face)
	{
		float Best = FLT_MAX;
		Vector3 Normal = Vector3::Zero();
		for (int I = 0; I < 3; ++I)
			for (int Side = 0; Side < 2; ++Side)
			{
				const float Distance = std::abs(Point[I] - (Side ? Shape.Max[I] : Shape.Min[I]));
				if (Distance < Best)
				{
					Best = Distance;
					Face = 2 * I + Side;
					Normal = Vector3::Zero();
					Normal[I] = Side ? 1.0f : -1.0f;
				}
			}
		return Normal;
	}

	static Vector3 RaySurfaceNormal(const ConvexMesh& Shape, const Vector3& Point, uint32_t& Face)
	{
		float Best = -FLT_MAX;
		Vector3 Normal = Vector3::Zero();
		for (uint32_t I = 0; I < Shape.NumFaces; ++I)
		{
			const Plane3& Plane = Shape.Faces[I].plane;
			const float Distance = Plane.Normal.Dot(Point) + Plane.D;
			if (Distance > Best)
			{
				Best = Distance;
				Face = I;
				Normal = Plane.Normal;
			}
		}
		return Normal;
	}

	template<class GEOM_TYPE>
	static bool RayCastShape(const Geometry* GeometryObject, const GEOM_TYPE* Shape, const Transform& ShapeTransform, const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result)
	{
		if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, GeometryObject->GetFilterData()))
		{
			return false;
		}
		Result->AddTestCount(1);

		const Vector3 OriginLocal = ShapeTransform.WorldToLocal(Origin);
		const Vector3 DirLocal = ShapeTransform.WorldToLocalDirection(Direction);
		float t;
		if (Shape->IntersectRay(OriginLocal, DirLocal, &t) && t < Option->MaxDist)
		{
			Result->hitTime = t;
			if (t < Result->hitTimeMin)
			{
				Result->hitFaceIndex = UINT32_MAX;
				Result->hitNormal = ShapeTransform.LocalToWorldDirection(
					RaySurfaceNormal(*Shape, OriginLocal + DirLocal * t, Result->hitFaceIndex));
			}
			return true;
		}
		return false;
	}

	static bool RayCastShape(const Geometry* GeometryObject, const TriangleMesh* Shape, const Transform& ShapeTransform, const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result)
	{
		if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, GeometryObject->GetFilterData()))
		{
			return false;
		}

		TriMeshHitOption HitOption;
		HitOption.hitBothSides = Option->HitBothSides;
		HitOption.hitNearest = Option->Type != RayCastOption::RAYCAST_ANY;
		HitOption.maxDist = Option->MaxDist;

		TriMeshHitResult HitResult = { 0 };
		const Vector3 OriginLocal = ShapeTransform.WorldToLocal(Origin);
		const Vector3 DirLocal = ShapeTransform.WorldToLocalDirection(Direction);
		const bool Ret = Shape->IntersectRay(OriginLocal, DirLocal, HitOption, &HitResult);
		if (Ret && HitResult.hitTime < Result->hitTimeMin)
		{
			Result->hitFaceIndex = HitResult.hitIndex;
			Result->hitNormal = ShapeTransform.LocalToWorldDirection(
				HitResult.hitNormal.Dot(DirLocal) > 0 ? -HitResult.hitNormal : HitResult.hitNormal);
		}
		Result->hitTime = HitResult.hitTime;
		Result->AddTestCount(HitResult.hitTestCount);
		return Ret;
	}

	static bool RayCastShape(const Geometry* GeometryObject, const HeightField3* Shape, const Transform& ShapeTransform, const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result)
	{
		if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, GeometryObject->GetFilterData()))
		{
			return false;
		}

		HeightFieldHitOption HitOption;
		HitOption.hitBothSides = Option->HitBothSides;
		HitOption.maxDist = Option->MaxDist;

		HeightFieldHitResult HitResult = { 0 };
		const Vector3 OriginLocal = ShapeTransform.WorldToLocal(Origin);
		const Vector3 DirLocal = ShapeTransform.WorldToLocalDirection(Direction);
		const bool Ret = Shape->IntersectRay(OriginLocal, DirLocal, HitOption, &HitResult);
		if (Ret && HitResult.hitTime < Result->hitTimeMin)
		{
			Result->hitFaceIndex = HitResult.faceIndex;
			Result->hitNormal = ShapeTransform.LocalToWorldDirection(
				HitResult.hitNormal.Dot(DirLocal) > 0 ? -HitResult.hitNormal : HitResult.hitNormal);
		}
		Result->hitTime = HitResult.hitTime;
		Result->AddTestCount(HitResult.hitTestCount);
		return Ret;
	}

	static bool RayCastShape(const Geometry* GeometryObject, const DistanceFieldShape* Shape, const Transform& ShapeTransform,
		const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result)
	{
	    if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, GeometryObject->GetFilterData()))
		return false;
	    DistanceFieldRayHit Hit;
	    DistanceFieldQueryStats Stats;
	    const bool Found = Shape->GetField().RayCast(ShapeTransform.WorldToLocal(Origin), ShapeTransform.WorldToLocalDirection(Direction), Option->MaxDist, Hit, true, &Stats);
	    Result->AddTestCount((int)std::min<uint64_t>(Stats.CellTests, INT_MAX));
	    if (!Found || Hit.Time >= Option->MaxDist)
		return false;
	    Result->hitTime = Hit.Time;
	    if (Hit.Time < Result->hitTimeMin)
	    {
		Result->hitFaceIndex = UINT32_MAX;
		Result->hitNormal = ShapeTransform.LocalToWorldDirection(Hit.Normal);
	    }
	    return true;
	}

	template<class GEOM_TYPE>
	class TGeometry : public Geometry, public GEOM_TYPE
	{
	public:
		TGeometry()
		{
			m_Type = GEOM_TYPE::StaticType();
			GeometryFactory::ObjectCount[(int)m_Type]++;
		}
		virtual ~TGeometry() override
		{
			GeometryFactory::ObjectCount[(int)m_Type]--;
		}

		virtual void			UpdateVolumeProperties() override final
		{
			GEOM_TYPE::CalculateVolumeProperties(&m_VolumeProperties, m_Density);
			// Shape edits invalidate cached contact anchors even when the bounds stay equal.
			MarkCollisionDirty();
			UpdateBounds();
		}

		virtual Vector3			CalculateSupport_LocalSpace(const Vector3& Direction) const override final
		{
			return GEOM_TYPE::GetSupport(Direction);
		}

		virtual Vector3			GetCenter_LocalSpace() const override final
		{
			return GEOM_TYPE::GetCenter();
		}

		virtual void			CalculateSupportFace_LocalSpace(const Vector3& Direction, SupportFace& Face) const override final
		{
			Face.resize(GEOM_TYPE::GetSupportFace(Direction, Face.data()));
		}

		virtual bool			RayCast(const Transform& ShapeTransform, const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result) const override final
		{
			return RayCastShape(this, static_cast<const GEOM_TYPE*>(this), ShapeTransform, Origin, Direction, Option, Result);
		}

		virtual bool			RayCast(const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result) const override final
		{
			return RayCast(m_Transform, Origin, Direction, Option, Result);
		}
	};

	// The query buffers must remain large and aligned enough for every placed primitive.
	static_assert(sizeof(TGeometry<AxisAlignedBox3>) <= sizeof(GeometryPlacementStorage<AxisAlignedBox3>::Data), "Query geometry storage is too small");
	static_assert(alignof(TGeometry<AxisAlignedBox3>) <= alignof(GeometryPlacementStorage<AxisAlignedBox3>), "Query geometry storage is misaligned");
	static_assert(sizeof(TGeometry<Sphere3>) <= sizeof(GeometryPlacementStorage<Sphere3>::Data), "Query geometry storage is too small");
	static_assert(alignof(TGeometry<Sphere3>) <= alignof(GeometryPlacementStorage<Sphere3>), "Query geometry storage is misaligned");
	static_assert(sizeof(TGeometry<Capsule3>) <= sizeof(GeometryPlacementStorage<Capsule3>::Data), "Query geometry storage is too small");
	static_assert(alignof(TGeometry<Capsule3>) <= alignof(GeometryPlacementStorage<Capsule3>), "Query geometry storage is misaligned");

	template<>
	bool				TGeometry<TriangleMesh>::RayCast(const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result) const
	{
		return RayCast(m_Transform, Origin, Direction, Option, Result);
	}

	template<>
	bool				TGeometry<HeightField3>::RayCast(const Vector3& Origin, const Vector3& Direction, const RayCastOption* Option, RayCastResult* Result) const
	{
		return RayCast(m_Transform, Origin, Direction, Option, Result);
	}

	Geometry::Geometry()
	{
		m_Density = 1.0f;
		m_Parent = nullptr;
		m_Flags = GeometryFlag_Query | GeometryFlag_Simulation;
	}

	uint32_t Geometry::GetFaceMaterial(uint32_t Face) const
	{
		if (const TriangleMesh* Mesh = GetShapeObj<TriangleMesh>())
			return Face < Mesh->TriangleMaterials.size() ? Mesh->TriangleMaterials[Face] : UINT32_MAX;
		if (const HeightField3* Field = GetShapeObj<HeightField3>())
		{
			const uint32_t Cell = Face / 2;
			if (Field->Cells && Cell < uint64_t(Field->nX) * Field->nZ)
				return (Face & 1 ? Field->Cells[Cell].Tessellation1 : Field->Cells[Cell].Tessellation0) & 0x7f;
		}
		return UINT32_MAX;
	}

	Geometry::~Geometry()
	{

	}

	// static
	Transform		Geometry::CalculateCenterOfMassPoseMultibody(const std::vector<Geometry*>& geoms)
	{
		Transform p;
		p.pos = Vector3::Zero();
		float totalMass = 0.0f;

		for (size_t i = 0; i < geoms.size(); ++i)
		{
			Geometry* g = geoms[i];
			const float mass = g->GetMassParameters()->Mass;
			p.pos += g->GetPosition() * mass;
			totalMass += mass;
		}
		if (totalMass > 1e-6f)
		{
			p.pos = p.pos / totalMass;
		}

		p.quat = (geoms.size() == 1) ? geoms[0]->GetRotation() : Quaternion::One();

		return p;
	}

	bool		Geometry::Intersect(const Geometry* Geom) const
	{
		return Intersect(m_Transform, Geom, *Geom->GetTransform());
	}

	bool		Geometry::Intersect(const Transform& ShapeTransform, const Geometry* Geom, const Transform& GeomTransform) const
	{
	    if (DistanceFieldCollision::HasField(this, Geom))
		return DistanceFieldCollision::Intersect(this, ShapeTransform, Geom, GeomTransform);
	    IntersectFunc func = GeometryIntersection::GetIntersectFunc(m_Type, Geom->GetShapeType());
	    if (func)
	    {
		return func(GetShapeObjPtr(), Geom->GetShapeObjPtr(), &ShapeTransform, &GeomTransform);
	    }

		func = GeometryIntersection::GetIntersectFunc(Geom->GetShapeType(), m_Type);
		if (func)
		{
			return func(Geom->GetShapeObjPtr(), GetShapeObjPtr(), &GeomTransform, &ShapeTransform);
		}

		assert(false);
		return false;
	}

	bool		Geometry::Penetration(const Geometry* Geom, Vector3* Normal, float* Depth) const
	{
		if (DistanceFieldCollision::HasField(this, Geom))
		{
			std::vector<DistanceFieldContact> Contacts;
			DistanceFieldCollision::Generate(this, m_Transform, Geom, *Geom->GetTransform(), 0.0f, Contacts);
			const DistanceFieldContact* Deepest = nullptr;
			for (const Riemann::DistanceFieldContact& C : Contacts)
			{
				if (C.Separation <= 0.0f && (!Deepest || C.Separation < Deepest->Separation))
				{
					Deepest = &C;
				}
			}
			if (!Deepest)
			{
				return false;
			}
			if (Normal != nullptr)
			{
				*Normal = Deepest->Normal;
			}
			if (Depth != nullptr)
			{
				*Depth = -Deepest->Separation;
			}
			return true;
		}
		PenetrationFunc func = GeometryIntersection::GetPenetrationFunc(m_Type, Geom->GetShapeType());
		if (func)
		{
			return func(GetShapeObjPtr(), Geom->GetShapeObjPtr(), &m_Transform, Geom->GetTransform(), Normal, Depth);
		}

		func = GeometryIntersection::GetPenetrationFunc(Geom->GetShapeType(), m_Type);
		if (func)
		{
			const bool succ = func(Geom->GetShapeObjPtr(), GetShapeObjPtr(), Geom->GetTransform(), &m_Transform, Normal, Depth);
			if (succ)
			{
				if (Normal != nullptr)
				{
					*Normal = -*Normal;
				}
				return true;
			}
			return false;
		}

		assert(false);
		return false;
	}

	bool		Geometry::SweepTestFast(const Vector3& Direction, const Vector3& Bmin, const Vector3& Bmax, float* t) const
	{
		return SweepTestFast(m_Transform, Direction, Bmin, Bmax, t);
	}

	bool		Geometry::SweepTestFast(const Transform& ShapeTransform, const Vector3& Direction, const Vector3& Bmin, const Vector3& Bmax, float* t) const
	{
		Box3 box = Box3::Transform(m_VolumeProperties.BoundingVolume, ShapeTransform.pos, ShapeTransform.quat);
		const Vector3 Extent = box.GetExtent();
		const Vector3 BminExtend = Bmin - Extent;
		const Vector3 BmaxExtend = Bmax + Extent;
		const Vector3 Center = box.GetCenter();
		// A broad-phase sweep needs the entry time, including zero when already
		// inside an expanded node. A surface ray returns the exit in that case,
		// which incorrectly prunes short casts inside large scene-tree bounds.
		if (Center.x >= BminExtend.x && Center.x <= BmaxExtend.x
			&& Center.y >= BminExtend.y && Center.y <= BmaxExtend.y
			&& Center.z >= BminExtend.z && Center.z <= BmaxExtend.z)
		{
		    if (t)
			*t = 0.0f;
		    return true;
		}
		return Ray3::RayIntersectAABB(Center, Direction, BminExtend, BmaxExtend, t);
	}

	bool		Geometry::Sweep(const Vector3& Direction, const Geometry* Geom, Vector3* position, Vector3* normal, float* t, uint32_t* FaceIndex) const
	{
		return Sweep(m_Transform, Direction, Geom, *Geom->GetTransform(), position, normal, t, FaceIndex);
	}

	bool		Geometry::Sweep(const Transform& ShapeTransform, const Vector3& Direction, const Geometry* Geom, const Transform& GeomTransform, Vector3* position, Vector3* normal, float* t, uint32_t* FaceIndex) const
	{
	    if (FaceIndex)
		*FaceIndex = UINT32_MAX;
	    if ((m_Type == PrimitiveType::CONVEX_MESH && !GetShapeObj<ConvexMesh>()->NumVertices)
		|| (Geom->GetShapeType() == PrimitiveType::CONVEX_MESH && !Geom->GetShapeObj<ConvexMesh>()->NumVertices))
		return false;
	    if (DistanceFieldCollision::HasField(this, Geom))
		return DistanceFieldCollision::Sweep(this, ShapeTransform, Geom, GeomTransform, Direction, position, normal, t);
	    SweepFunc func = GeometryIntersection::GetSweepFunc(m_Type, Geom->GetShapeType());
	    assert(func);
	    Vector3 HitPosition;
	    if (!func(GetShapeObjPtr(), Geom->GetShapeObjPtr(), &ShapeTransform, &GeomTransform, Direction, &HitPosition, normal, t, FaceIndex))
		return false;
	    if (position)
		*position = HitPosition;
	    if (FaceIndex && (Geom->GetShapeType() == PrimitiveType::CONVEX_MESH || Geom->GetShapeType() == PrimitiveType::BOX))
	    {
		const Vector3 LocalPoint = GeomTransform.WorldToLocal(ShapeTransform.LocalToWorld(HitPosition));
		if (Geom->GetShapeType() == PrimitiveType::CONVEX_MESH)
			RaySurfaceNormal(*Geom->GetShapeObj<ConvexMesh>(), LocalPoint, *FaceIndex);
		else
			RaySurfaceNormal(*Geom->GetShapeObj<AxisAlignedBox3>(), LocalPoint, *FaceIndex);
	    }
	    return true;
	}

	void 		Geometry::UpdateBounds()
	{
		m_Bounds = Box3::Transform(m_VolumeProperties.BoundingVolume, m_Transform.pos, m_Transform.quat);
	}

	Vector3		Geometry::GetCenter() const
	{
		Vector3 CenterLocal = GetCenter_LocalSpace();
		Vector3 Center = m_Transform.LocalToWorld(CenterLocal);
		return Center;
	}

	Vector3		Geometry::GetSupport(const Vector3& Direction) const
	{
		Vector3 DirLocal = m_Transform.WorldToLocalDirection(Direction);
		Vector3 SupportLocal = CalculateSupport_LocalSpace(DirLocal);
		Vector3 Support = m_Transform.LocalToWorld(SupportLocal);
		return Support;
	}

	void		Geometry::GetSupportFace(const Vector3& Direction, SupportFace& Face) const
	{
		Vector3 DirLocal = m_Transform.WorldToLocalDirection(Direction);
		CalculateSupportFace_LocalSpace(DirLocal, Face);
		for (int i = 0; i < Face.size(); ++i)
		{
			Face[i] = m_Transform.LocalToWorld(Face[i]);
		}
	}

	Matrix3		Geometry::GetInertiaTensor_LocalSpace() const
	{
		return m_VolumeProperties.InertiaMat;
	}

	void Geometry::SetContactOffsets(float ContactOffset, float RestOffset)
	{
		if (!std::isfinite(ContactOffset) || !std::isfinite(RestOffset) || ContactOffset < 0.0f || RestOffset > ContactOffset)
			throw std::invalid_argument("Contact offsets require finite contactOffset >= max(restOffset, 0)");
		if (m_ContactOffset == ContactOffset && m_RestOffset == RestOffset)
		    return;
		m_ContactOffset = ContactOffset;
		m_RestOffset = RestOffset;
		++m_ContactOffsetRevision;
		MarkCollisionDirty();
	}

	void 		GeometryFactory::DeleteGeometry(Geometry* Geom)
	{
		delete Geom;
	}

	Geometry* GeometryFactory::CreateOBB_placement(void* pBuf, const Vector3& Center, const Vector3& HalfExtent, const Quaternion& Rot)
	{
		TGeometry<AxisAlignedBox3>* p = pBuf ? new (pBuf) TGeometry<AxisAlignedBox3>() : new TGeometry<AxisAlignedBox3>();
		p->Min = -HalfExtent;
		p->Max = HalfExtent;
		p->UpdateVolumeProperties();
		p->SetTransform(Center, Rot);

		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateSphere_placement(void* pBuf, const Vector3& Center, float Radius)
	{
		TGeometry<Sphere3>* p = pBuf ? new (pBuf)TGeometry<Sphere3>() : new TGeometry<Sphere3>();
		p->Center = Vector3::Zero();
		p->Radius = Radius;
		p->UpdateVolumeProperties();
		p->SetTransform(Center, Quaternion::One());
		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateCapsule_placement(void* pBuf, const Vector3& x0, const Vector3& x1, float Radius)
	{
		Quaternion quat = Quaternion::One();
		if (!(x1 - x0).IsZero())
		{
			quat.FromTwoAxis(Vector3::UnitY(), x1 - x0);
		}
		Vector3 Center = (x0 + x1) * 0.5f;
		const float HalfHeight = (x1 - x0).Length() * 0.5f;
		TGeometry<Capsule3>* p = pBuf ? new (pBuf)TGeometry<Capsule3>() : new TGeometry<Capsule3>();
		p->Init(Vector3(0.0f, -HalfHeight, 0.0f), Vector3(0.0f, HalfHeight, 0.0f), Radius);
		p->UpdateVolumeProperties();
		p->SetTransform(Center, quat);
		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateOBB(const Vector3& Center, const Vector3& HalfExtent, const Quaternion& Rot)
	{
		TGeometry<AxisAlignedBox3>* p = new TGeometry<AxisAlignedBox3>();
		return CreateOBB_placement(p, Center, HalfExtent, Rot);
	}

	Geometry* GeometryFactory::CreatePlane(const Vector3& Center, const Vector3& Normal)
	{
		TGeometry<Plane3>* p = new TGeometry<Plane3>();
		p->Normal = Vector3::UnitY();
		p->D = 0.0f;
		Quaternion quat;
		quat.FromTwoAxis(Vector3::UnitY(), Normal);
		p->UpdateVolumeProperties();
		p->SetTransform(Center, quat);
		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateSphere(const Vector3& Center, float Radius)
	{
		TGeometry<Sphere3>* p = new TGeometry<Sphere3>();
		return CreateSphere_placement(p, Center, Radius);
	}

	Geometry* GeometryFactory::CreateCylinder(const Vector3& x0, const Vector3& x1, float Radius)
	{
		Quaternion quat = Quaternion::One();
		if ((x1 - x0).SquareLength() > 1e-6)
		{
			quat.FromTwoAxis(Vector3::UnitY(), x1 - x0);
		}
		Vector3 Center = (x0 + x1) * 0.5f;
		const float HalfHeight = (x1 - x0).Length() * 0.5f;
		TGeometry<Cylinder3>* p = new TGeometry<Cylinder3>();
		p->Init(Vector3(0.0f, -HalfHeight, 0.0f), Vector3(0.0f, HalfHeight, 0.0f), Radius);
		p->UpdateVolumeProperties();
		p->SetTransform(Center, quat);
		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateCapsule(const Vector3& x0, const Vector3& x1, float Radius)
	{
		TGeometry<Capsule3>* p = new TGeometry<Capsule3>();
		return CreateCapsule_placement(p, x0, x1, Radius);
	}

	Geometry* GeometryFactory::CreateConvexMesh()
	{
		TGeometry<ConvexMesh>* p = new TGeometry<ConvexMesh>();
		p->UpdateVolumeProperties();
		p->SetTransform(Vector3::Zero(), Quaternion::One());
		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateHeightField(const Box3& Bv, int nRows, int nCols)
	{
		TGeometry<HeightField3>* p = new TGeometry<HeightField3>();
		p->Init(Bv, nRows, nCols);
		p->UpdateVolumeProperties();
		p->SetTransform(Vector3::Zero(), Quaternion::One());
		return (Geometry*)p;
	}

	Geometry* GeometryFactory::CreateDistanceField(const DistanceFieldShape& Field, const Vector3& Center, const Quaternion& Rotation)
	{
	    if (!Field.IsValid())
		throw std::invalid_argument("Cannot create geometry from an uncooked SDF");
	    Riemann::TGeometry<Riemann::DistanceFieldShape> *Shape = new TGeometry<DistanceFieldShape>();
	    static_cast<DistanceFieldShape &>(*Shape) = Field;
	    Shape->UpdateVolumeProperties();
	    Shape->SetTransform(Center, Rotation);
	    return Shape;
	}

	Geometry* GeometryFactory::CreateTriangleMesh()
	{
		TGeometry<TriangleMesh>* p = new TGeometry<TriangleMesh>();
		p->UpdateVolumeProperties();
		p->SetTransform(Vector3::Zero(), Quaternion::One());
		return (Geometry*)p;
	}
}
