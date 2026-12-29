#pragma once

#include <stdint.h>
#include <cstring>
#include <unordered_set>
#include <vector>
#include "../Collision/GeometryAggregate.h"
#include "../Collision/GeometryHandle.h"
#include "../Maths/Transform.h"
#include "../Maths/Box3.h"

namespace Riemann
{
	class PhysicsStateRecorder;
	class Geometry;
	class RigidBody;
	class RigidBodyStatic;
	class RigidBodyDynamic;
	class RigidBodyKinematics;
	class Ragdoll;
	struct PhysicsMaterial;

	static const float kMinimumInvMass = 1e-6f;

	enum class RigidType : uint8_t
	{
		Static,
		Dynamic,
		Kinematic,
	};

	enum class MorionType : uint8_t
	{
		Discrete,
		Continuous,
	};

	struct RigidBodyParam
	{
		RigidBodyParam()
		{
			memset((void*)this, 0, sizeof(RigidBodyParam));
			invMass = 1.0f;
			linearDamping = 0.999f;
			angularDamping = 0.999f;
			contactReportThreshold = 0.1f;
			maxContactImpulse = 10.0f;
			sleepThreshold = 0.01f;
			freezeThreshold = 0.01f;
			disableGravity = false;
			rigidType = RigidType::Static;
			motionType = MorionType::Discrete;
		}

		float		invMass;
		Matrix3		inertia;
		Vector3		linearVelocity;
		Vector3		angularVelocity;
		float		linearDamping;
		float		angularDamping;
		float		contactReportThreshold;
		float		maxContactImpulse;
		float		sleepThreshold;
		float		freezeThreshold;
		bool		disableGravity;
		RigidType	rigidType;
		MorionType	motionType;
	};

	struct GeometryWorldState
	{
		GeometryWorldState()
			: Handle()
			, Geom(nullptr)
			, Body(nullptr)
			, Displacement(Vector3::Zero())
			, Version(0)
			, FrameId(0)
			, Moved(false)
			, MovingRigid(false)
		{
		}

		GeometryHandle	Handle;
		Geometry*		Geom;
		RigidBody*		Body;
		Transform		BodyToWorld;
		Transform		ShapeToWorld;
		Box3			WorldBounds;
		Vector3			Displacement;
		uint64_t		Version;
		uint64_t		FrameId;
		bool			Moved;
		bool			MovingRigid;
		// Bodyless surface and field proxies participate in the shared broad-phase filter.
		bool			NonRigid = false;
		// Extra travel reserved by the world for reuse of one frame's candidates.
		float FrameMotion = 0.0f;
	};

	struct GeometryWorldStateSpan
	{
		GeometryWorldStateSpan()
			: States(nullptr)
			, Count(0)
		{
		}

		GeometryWorldStateSpan(const GeometryWorldState* const* InStates, size_t InCount)
			: States(InStates)
			, Count(InCount)
		{
		}

		size_t size() const { return Count; }
		bool empty() const { return Count == 0; }
		const GeometryWorldState& operator[](size_t Index) const { return *States[Index]; }
		const GeometryWorldState& at(size_t Index) const { return *States[Index]; }

		const GeometryWorldState* const* States;
		size_t Count;
	};

	class RigidBody
	{
	public:
		std::vector<Geometry*>	mGeometries;
		std::vector<GeometryHandle>	mGeometryHandles;
		RigidType				mRigidType;
		uint64_t				mGuid;

		// State variable
		Vector3		X;				// Position
		Quaternion	Q;				// Rotation Quaternion
		Vector3		V;				// Linear Velocity
		Vector3		W;				// Angular Velocity

		// Constant quantities
		Vector3		CM;				// Center of mass of multiple Geometries
		float		InvMass;		// Inverse of Total Mass
		Matrix3		InvInertia;		// Inverse of Inertia Tensor
		GeometryAggregate* Parent;	// Parent aggregate, e.g. destruction, cloth, deformable body
		void*		CollisionGroup;
		bool		EnableCollisionWithinGroup;
		Ragdoll* ReducedRagdoll = nullptr;
		size_t RagdollLink = 0;
		mutable int m_IslandNodeSlot = -1;
		mutable int m_SolverBodySlot = -1;

	private:
		short		mMaterialId;
		float		mRestitutionOverride;
		float mFrictionDynamicOverride = -1.0f;
		float mFrictionStaticOverride = -1.0f;
		std::unordered_set<RigidBody*> mIgnoredCollisionBodies;

	public:
		void ClearCollisionIgnores();
		void CaptureState(PhysicsStateRecorder& state);
		RigidBody();
		virtual ~RigidBody();

		void			AddGeometry(Geometry* Geom);
		void			GetGeometries(std::vector<Geometry*>* Geometries);
		inline std::vector<Geometry*>& Geometries() { return mGeometries; }
		inline const std::vector<Geometry*>& Geometries() const { return mGeometries; }
		size_t			GetNumGeometries() const;
		GeometryHandle	GetGeometryHandle(size_t Index) const;
		void			SetGeometryHandle(size_t Index, GeometryHandle Handle);
		GeometryHandle	FindGeometryHandle(const Geometry* Geom) const;
		size_t			FindGeometryIndex(const Geometry* Geom) const;
		void			ReleaseGeometries();

		uint64_t		GetGuid() const { return mGuid; }
		void			SetGuid(uint64_t guid) { mGuid = guid; }

		void			IgnoreCollisionWith(RigidBody* Other, bool Ignore = true);
		bool			IsCollisionIgnoredWith(const RigidBody* Other) const;
		bool			CanCollideWith(const RigidBody* Other) const;

		const Matrix3& GetInverseInertia() const { return InvInertia; }
		Matrix3			GetInverseInertia_WorldSpace() const;
		float GetInverseMass() const;
		const Vector3& GetLinearVelocity() const { return V; }
		Vector3			GetLinearMomentum() const { return GetInverseMass() > kMinimumInvMass ? V / GetInverseMass() : Vector3::Zero(); }
		const Vector3& GetAngularVelocity() const { return W; }
		Vector3			GetAngularMomentum() const
		{
			const Matrix3 worldInvI = GetInverseInertia_WorldSpace();
			return worldInvI.Invertible() ? worldInvI.Inverse() * W : Vector3::Zero();
		}
		void			SetLinearVelocity(const Vector3& v) { V = v; }
		void			SetAngularVelocity(const Vector3& w) { W = w; }
		void			SetLinearMomentum(const Vector3& p) { V = InvMass * p; }
		void			SetAngularMomentum(const Vector3& l) { W = GetInverseInertia_WorldSpace() * l; }
		void			AddLinearVelocity(const Vector3& dv) { V += dv; }
		void			AddAngularVelocity(const Vector3& dw) { W += dw; }
		void			AddLinearMomentum(const Vector3& dp) { V += InvMass * dp; }
		void			AddAngularMomentum(const Vector3& dl) { W += GetInverseInertia_WorldSpace() * dl; }

		Vector3			BodyLocalToWorld(const Vector3& Position) const;
		Vector3			BodyLocalToWorldDirection(const Vector3& Direction) const;
		Vector3			WorldToBodyLocal(const Vector3& Position) const;
		Vector3			WorldToBodyLocalDirection(const Vector3& Direction) const;
		Transform		GetGeometryTransform(const Geometry* Geom) const;
		Box3			GetGeometryBounds(const Geometry* Geom) const;

		void			UpdateGeometries();
		void			UpdateMassParameters();

		RigidBodyStatic* CastStatic() { return mRigidType == RigidType::Static ? (RigidBodyStatic*)this : nullptr; }
		RigidBodyDynamic* CastDynamic() { return mRigidType == RigidType::Dynamic ? (RigidBodyDynamic*)this : nullptr; }
		RigidBodyKinematics* CastKinematic() { return mRigidType == RigidType::Kinematic ? (RigidBodyKinematics*)this : nullptr; }

		float			GetKinematicsEnergy() const;
		float			GetLinearKinematicsEnergy() const;
		float			GetAngularKinematicsEnergy() const;
		void			SetDefaultPhysicsMaterial(uint16_t idx);
		void			SetRestitution(float restitution);
		void SetFriction(float Dynamic, float Static);

		float			GetRestitution() const;
		float			GetFrictionDynamic() const;
		float			GetFrictionStatic() const;

		static RigidBody* CreateRigidBody(const RigidBodyParam& param, const Transform& init_pose);
	};

	class RigidBodyStatic : public RigidBody
	{
	public:
		virtual ~RigidBodyStatic() {}

		static RigidBodyStatic* CreateRigidBody(const RigidBodyParam& param, const Transform& init_pose);

	private:
		RigidBodyStatic(const RigidBodyParam& param, const Transform& init_pose);
	};

	class RigidBodyDynamic : public RigidBody
	{
	public:
		virtual ~RigidBodyDynamic() {}

		Vector3		ExtForce;
		Vector3		ExtTorque;

		MorionType	mMotionType;
		float		LinearDamping;
		float		AngularDamping;
		float		MaxContactImpulse;
		float		SleepThreshold;
		float		FreezeThreshold;
		bool		DisableGravity;
		bool IslandSleepManaged = false;
		uint64_t GetWakeRevision() const { return m_WakeRevision; }
		bool		Sleeping;
		bool		Freezing;
		Vector3		SolverV;
		Vector3		SolverW;
		bool CCDPoseResolved = false;
		Vector3 CCDTargetPosition;
		Quaternion CCDTargetRotation;
		float		CCDMotionFraction;
		bool		HadCCDContact;
		Vector3		CCDPreSolveVelocity;
		Vector3		CCDPreSolveAngularVelocity;

		void		ApplyForce(const Vector3& Force);
		void		ApplyTorgue(const Vector3& Torque);
		void		ApplyTorgue(const Vector3& RelativePosToCenterOfMass, const Vector3& Force);
		void		ApplyLinearAcceleration(const Vector3& LinAcc);
		void		ApplyAngularAcceleration(const Vector3& AngAcc);

		bool		AutoSleep();
		void		Sleep();
		void		Wakeup();
		void		Freeze();
		void		Defreeze();

		static RigidBodyDynamic* CreateRigidBody(const RigidBodyParam& param, const Transform& init_pose);

	private:
		friend class PhysicsWorld;
		friend class PhysicsFieldSystem;
		friend class Ragdoll;
		uint64_t m_WakeRevision = 0;
		Vector3 m_DeferredForce = Vector3::Zero(), m_DeferredTorque = Vector3::Zero();
		Vector3 m_StepUserForce = Vector3::Zero(), m_StepUserTorque = Vector3::Zero();
		RigidBodyDynamic(const RigidBodyParam& param, const Transform& init_pose);
	};

	class RigidBodyKinematics : public RigidBody
	{
	public:
		RigidBodyKinematics();
		virtual	~RigidBodyKinematics() {}
		void	SetPosition(const Vector3& pos);
		void	SetRotation(const Quaternion& quat);
		void	SetTransform(const Vector3& pos, const Quaternion& quat);
	};

	void	GetAllGeometries(std::vector<RigidBody*> bodies, std::vector<Geometry*>* geometries);
}
