#include "../RigidBodyDynamics/WorldState.h"
#include "PBDSolver.h"
#include "../Collision/GeometryObject.h"
#include "../RigidBodyDynamics/RigidBody.h"
#include "../RigidBodyDynamics/Island.h"
#include "../RigidBodyDynamics/Constraints.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace Riemann
{
	namespace
	{
		bool Finite(const Vector3& Value)
		{
			return std::isfinite(Value.x) && std::isfinite(Value.y) && std::isfinite(Value.z);
		}

		float NonNegative(float Value, float Default)
		{
			return std::isfinite(Value) && Value >= 0.0f ? Value : Default;
		}

		float InverseMass(RigidBody* Body)
		{
			RigidBodyDynamic* Dynamic = Body ? Body->CastDynamic() : nullptr;
			return Dynamic && !Dynamic->Freezing ? Dynamic->InvMass : 0.0f;
		}
		Vector3 WorldAnchor(RigidBody* Body, const Vector3& Anchor)
		{
			return Body ? Body->BodyLocalToWorld(Anchor) : Anchor;
		}

		Vector3 PointVelocity(RigidBody* Body, const Vector3& Point)
		{
		    if (!Body || Body->mRigidType == RigidType::Static)
			return Vector3::Zero();
		    RigidBodyDynamic *Dynamic = Body->CastDynamic();
		    return Dynamic && Dynamic->Freezing ? Vector3::Zero() : Body->V + Body->W.Cross(Point - Body->X);
		}

		Vector3 RotationVector(Quaternion Rotation)
		{
			Rotation = Rotation.Unit();
			if (Rotation.w < 0.0f)
			    Rotation = -Rotation;
			const Vector3 Vector(Rotation.x, Rotation.y, Rotation.z);
			const float Length = Vector.Length();
			return Length > 1.0e-8f ? Vector * (2.0f * std::atan2(Length, Rotation.w) / Length) : Vector * 2.0f;
		}

		void Rotate(RigidBody* Body, const Vector3& Rotation)
		{
			const float Angle = Rotation.Length();
			if (Angle <= 1.0e-8f)
			    return;
			Quaternion Delta;
			Delta.FromRotationAxis(Rotation / Angle, Angle);
			Body->Q = (Delta * Body->Q).Unit();
		}
		float MaximumImpulse(RigidBody* Body)
		{
			RigidBodyDynamic* Dynamic = Body ? Body->CastDynamic() : nullptr;
			return Dynamic ? std::max(0.0f, Dynamic->MaxContactImpulse) : std::numeric_limits<float>::max();
		}
	}

	PBDSolver::PBDSolver(const PBDSolverSettings& Settings)
	{
		SetSettings(Settings);
	}

	void PBDSolver::SetSettings(const PBDSolverSettings& Settings)
	{
		if (!m_BackendConfigured || Settings.Backend != m_Settings.Backend
			|| Settings.AllowBackendFallback != m_Settings.AllowBackendFallback)
		{
			m_BackendConfigured = m_Backend.Configure(Settings.Backend, Settings.AllowBackendFallback);
			if (!m_BackendConfigured)
			    throw std::runtime_error(m_Backend.GetStatistics().Message);
		}
		m_Settings = Settings;
		m_Settings.PositionIterations = std::max(1, std::min(256, Settings.PositionIterations));
		m_Settings.VelocityIterations = std::max(1, std::min(256, Settings.VelocityIterations));
		m_Settings.PenetrationSlop = NonNegative(Settings.PenetrationSlop, 0.001f);
		m_Settings.MaxPositionCorrection = std::max(1.0e-6f, NonNegative(Settings.MaxPositionCorrection, 0.2f));
		m_Settings.MaxAngularCorrection = std::max(1.0e-6f, std::min(0.5f, NonNegative(Settings.MaxAngularCorrection, 0.2f)));
		m_Settings.RestitutionThreshold = NonNegative(Settings.RestitutionThreshold, 1.0f);
		m_Settings.SleepTimeThreshold = NonNegative(Settings.SleepTimeThreshold, 0.25f);
	}

	void PBDSolver::CaptureState(PhysicsStateRecorder& state)
	{
		m_Friction.CaptureState(state);
		state.Save(m_FrictionFrame, m_StepDt, m_Bodies, m_Contacts, m_PreSolveContacts, m_JointContacts, m_Geometries, m_Manifolds, m_QuietTimes);
		state.AfterRestore([this]()
		{
			m_ManifoldPointers.clear();
			for (ContactManifold& manifold : m_Manifolds)
			{
				m_ManifoldPointers.push_back(&manifold);
			}
		});
	}

	void PBDSolver::ResetState()
	{
		ClearStep();
		m_Friction.Reset();
		m_FrictionFrame = 0;
		m_QuietTimes.clear();
	}

	void PBDSolver::ClearStep()
	{
		m_Bodies.clear();
		m_Contacts.clear();
		m_PreSolveContacts.clear();
		m_JointContacts.clear();
		m_Geometries.clear();
		m_Manifolds.clear();
		m_ManifoldPointers.clear();
		m_StepDt = 0.0f;
	}

	void PBDSolver::BeginStep(const std::vector<RigidBodyDynamic*>& Bodies, float Dt)
	{
		ClearStep();
		m_Friction.BeginFrame(++m_FrictionFrame);
		m_Friction.BeginSolve();
		if (!std::isfinite(Dt) || Dt <= 0.0f)
		    return;
		m_StepDt = Dt;
		m_Bodies.reserve(Bodies.size());
		for (RigidBodyDynamic* Body : Bodies)
		{
		    if (!Body)
			continue;
		    BodyState State;
		    State.Body = Body;
		    State.PreviousPosition = State.PredictedPosition = Body->X;
		    State.PreviousRotation = State.PredictedRotation = Body->Q;
		    State.PredictedVelocity = Body->V;
		    State.PredictedAngularVelocity = Body->W;
		    m_Bodies.push_back(State);
		}
	}

	void PBDSolver::PredictPoses(float Dt)
	{
	    if (!std::isfinite(Dt) || Dt <= 0.0f)
		return;
	    for (BodyState &State : m_Bodies)
	    {
		RigidBodyDynamic *Body = State.Body;
		State.PredictedVelocity = Body->V;
		State.PredictedAngularVelocity = Body->W;
		if (!Body->Sleeping && !Body->Freezing)
		{
		    if (Body->CCDPoseResolved)
		    {
			Body->X = Body->CCDTargetPosition;
			Body->Q = Body->CCDTargetRotation;
			Body->CCDPoseResolved = false;
		    }
		    else
		    {
			const float Fraction = Body->HadCCDContact ? Body->CCDMotionFraction : 1.0f;
			const Vector3 Velocity = Body->HadCCDContact ? Body->CCDPreSolveVelocity : Body->V;
			const Vector3 Angular = Body->HadCCDContact ? Body->CCDPreSolveAngularVelocity : Body->W;
			Body->X += Velocity * (Dt * Fraction);
			Rotate(Body, Angular * (Dt * Fraction));
		    }
		}
		State.PredictedPosition = Body->X;
		State.PredictedRotation = Body->Q;
		State.PreviousPosition = Body->X;
		State.PreviousRotation = Body->Q;
	    }
	}

	Vector3 PBDSolver::GetPredictedPointVelocity(RigidBody* Body, const Vector3& Point) const
	{
	    if (!Body || Body->mRigidType == RigidType::Static)
		return Vector3::Zero();
	    RigidBodyDynamic *Dynamic = Body->CastDynamic();
	    if (Dynamic && Dynamic->Freezing)
		return Vector3::Zero();
	    for (const BodyState &State : m_Bodies)
	    {
		if (State.Body == Body)
		    return State.PredictedVelocity + State.PredictedAngularVelocity.Cross(Point - State.PredictedPosition);
	    }
		return PointVelocity(Body, Point);
	}

	bool PBDSolver::ContactState::Matches(Geometry* A, Geometry* B, const Contact& Point, const Vector3& UnitNormal) const
	{
		return GeometryA == A && GeometryB == B && Normal.Dot(UnitNormal) > 0.98f
			&& (WorldAnchor(BodyA, AnchorA) - Point.PositionWorldA).SquareLength()
				+ (WorldAnchor(BodyB, AnchorB) - Point.PositionWorldB).SquareLength() < 0.002f;
	}

	void PBDSolver::ContactState::UpdateSurface(const ContactSurface& Surface)
	{
		const float Restitution = std::max(BodyA ? BodyA->GetRestitution() : 0.0f, BodyB ? BodyB->GetRestitution() : 0.0f);
		const float Dynamic = (BodyA ? BodyA->GetFrictionDynamic() : 0.0f) * (BodyB ? BodyB->GetFrictionDynamic() : 0.0f);
		const float Static = (BodyA ? BodyA->GetFrictionStatic() : 0.0f) * (BodyB ? BodyB->GetFrictionStatic() : 0.0f);
		RestitutionVelocity = Surface.ResolveRestitution(Restitution) * ImpactSpeed;
		DynamicFriction = Surface.ResolveDynamicFriction(std::sqrt(std::max(0.0f, Dynamic)));
		StaticFriction = Surface.ResolveStaticFriction(std::sqrt(std::max(0.0f, Static)));
		SurfaceVelocity = Surface.TargetVelocity;
	}

	void PBDSolver::DiscardContact(Geometry* A, Geometry* B, uint32_t Patch, const Contact* Point)
	{
		const Vector3 Normal = Point ? Point->Normal.SafeUnit() : Vector3::Zero();
		m_Contacts.erase(std::remove_if(m_Contacts.begin(), m_Contacts.end(), [&](const ContactState& State)
		{
			return State.GeometryA == A && State.GeometryB == B && State.PatchId == Patch
				&& (!Point || State.Matches(A, B, *Point, Normal));
		}), m_Contacts.end());
	}
	void PBDSolver::AddContacts(const std::vector<Geometry*>& Geometries, const std::vector<ContactManifold*>& Manifolds)
	{
		for (const ContactManifold* Manifold : Manifolds)
		{
			if (!Manifold || Manifold->indexA < 0 || Manifold->indexB < 0
				|| (size_t)Manifold->indexA >= Geometries.size() || (size_t)Manifold->indexB >= Geometries.size())
				continue;
			Geometry* GeometryA = Geometries[(size_t)Manifold->indexA];
			Geometry* GeometryB = Geometries[(size_t)Manifold->indexB];
			if (!GeometryA || !GeometryB || GeometryA->IsTriggerEnabled() || GeometryB->IsTriggerEnabled()
				|| !GeometryA->IsSimulationEnabled() || !GeometryB->IsSimulationEnabled())
				continue;
			RigidBody* A = GeometryA->GetParent<RigidBody>();
			RigidBody* B = GeometryB->GetParent<RigidBody>();
			if (A == B || InverseMass(A) + InverseMass(B) <= 1.0e-9f)
			    continue;
			for (int Index = 0; Index < Manifold->NumContactPointCount; ++Index)
			{
				const Contact& ContactPoint = Manifold->ContactPoints[Index];
				if (!Finite(ContactPoint.Normal) || !Finite(ContactPoint.PositionWorldA) || !Finite(ContactPoint.PositionWorldB))
				    continue;
				const Vector3 Normal = ContactPoint.Normal.SafeUnit();
				if (Normal.SquareLength() < 0.5f)
				    continue;
				bool Existing = false;
				for (ContactState& State : m_Contacts)
				{
					if (State.PatchId == Manifold->PatchId && State.Matches(GeometryA, GeometryB, ContactPoint, Normal))
					{
						State.UpdateSurface(ContactPoint.Surface);
						Existing = true;
						break;
					}
				}
				if (Existing)
				    continue;
				ContactState State;
				State.PatchId = Manifold->PatchId;
				State.FeatureA = ContactPoint.FeatureA; State.FeatureB = ContactPoint.FeatureB;
				State.GeometryA = GeometryA; State.GeometryB = GeometryB;
				State.BodyA = A; State.BodyB = B;
				// Narrow-phase PositionLocal fields are world-space lever arms. Store
				// actual body-local anchors so rotation and compound COMs are respected.
				State.AnchorA = A ? A->WorldToBodyLocal(ContactPoint.PositionWorldA) : ContactPoint.PositionWorldA;
				State.AnchorB = B ? B->WorldToBodyLocal(ContactPoint.PositionWorldB) : ContactPoint.PositionWorldB;
				State.Normal = Normal;
				Normal.GetPerpVectors(State.Tangent, State.Binormal);
				State.InitialDepth = ContactPoint.SolverSlop >= 0.0f ? ContactPoint.PenetrationDepth : std::max(0.0f, ContactPoint.PenetrationDepth);
				State.RestOffset = ContactPoint.RestOffset;
				State.SolverSlop = ContactPoint.SolverSlop;
				const float Speed = (GetPredictedPointVelocity(B, ContactPoint.PositionWorldB)
					- GetPredictedPointVelocity(A, ContactPoint.PositionWorldA)).Dot(Normal);
				State.ImpactSpeed = State.InitialDepth >= 0 && Speed < -m_Settings.RestitutionThreshold ? -Speed : 0.0f;
				State.UpdateSurface(ContactPoint.Surface);
				m_Contacts.push_back(State);
			}
		}
	}



	void PBDSolver::ExecuteBackend(float Dt, PBDBackendStage Stage, bool JointContactsOnly)
	{
		if (m_Contacts.empty())
		{
			return;
		}
		m_BackendBodies.clear();
		m_BackendContacts.clear();
		m_BackendBodyPointers.clear();
		uint32_t NullBodyIndex = std::numeric_limits<uint32_t>::max();
		struct VectorCallable
		{
			PBDBackendVector operator()(const Vector3& Value, float W = 0.0f) const
			{
				return {Value.x, Value.y, Value.z, W};
			}
		};
		VectorCallable Vector{};
		struct BodyIndexCallable
		{
			PBDSolver* capturedOwner;
			uint32_t& NullBodyIndex;
			VectorCallable& Vector;

			uint32_t operator()(RigidBody* Body) const
			{
				if (Body == nullptr)
				{
					if (NullBodyIndex != std::numeric_limits<uint32_t>::max())
					{
						return NullBodyIndex;
					}
				}
				else
				{
					const int ExistingSlot = Body->m_SolverBodySlot;
					if (ExistingSlot >= 0
						&& (size_t)ExistingSlot < capturedOwner->m_BackendBodyPointers.size()
						&& capturedOwner->m_BackendBodyPointers[(size_t)ExistingSlot] == Body)
					{
						return (uint32_t)ExistingSlot;
					}
				}
				const uint32_t Index = (uint32_t)capturedOwner->m_BackendBodies.size();
				PBDBackendBody Packed = {};
				Packed.Rotation.w = 1.0f;
				Packed.LinearVelocity.w = std::numeric_limits<float>::max();
				if (Body)
				{
					RigidBodyDynamic* Dynamic = Body->CastDynamic();
					const bool Frozen = Dynamic && Dynamic->Freezing;
					Packed.Position = Vector(Body->X, InverseMass(Body));
					Packed.Rotation = {Body->Q.x, Body->Q.y, Body->Q.z, Body->Q.w};
					Packed.LinearVelocity = Vector(Body->V, MaximumImpulse(Body));
					Packed.AngularVelocity = Vector(Body->W);
					Packed.Flags.x = Dynamic && !Frozen ? 1 : 0;
					Packed.Flags.y = Body->mRigidType != RigidType::Static && !Frozen ? 1 : 0;
					if (Packed.Flags.x)
					{
						Packed.InverseInertia0 = {Body->InvInertia.mat[0][0], Body->InvInertia.mat[0][1], Body->InvInertia.mat[0][2], 0};
						Packed.InverseInertia1 = {Body->InvInertia.mat[1][0], Body->InvInertia.mat[1][1], Body->InvInertia.mat[1][2], 0};
						Packed.InverseInertia2 = {Body->InvInertia.mat[2][0], Body->InvInertia.mat[2][1], Body->InvInertia.mat[2][2], 0};
					}
					Body->m_SolverBodySlot = (int)Index;
				}
				else
				{
					NullBodyIndex = Index;
				}
				capturedOwner->m_BackendBodies.push_back(Packed);
				capturedOwner->m_BackendBodyPointers.push_back(Body);
				return Index;
			}
		};
		BodyIndexCallable BodyIndex{this, NullBodyIndex, Vector};
		m_BackendContacts.reserve(m_Contacts.size());
		std::vector<size_t> ContactIndices;
		ContactIndices.reserve(m_Contacts.size());
		for (size_t Index = 0; Index < m_Contacts.size(); ++Index)
		{
			if (JointContactsOnly && (Index >= m_JointContacts.size() || !m_JointContacts[Index]))
			{
				continue;
			}
			const ContactState& State = m_Contacts[Index];
			PBDBackendContact Contact = {};
			Contact.Bodies.x = BodyIndex(State.BodyA);
			Contact.Bodies.y = BodyIndex(State.BodyB);
			Contact.Bodies.z = State.SolverSlop >= 0.0f ? 1 : 0;
			Contact.Bodies.w = m_Friction.GetSettings().Enabled ? 1 : 0;
			Contact.AnchorA = Vector(State.BodyA ? State.AnchorA - State.BodyA->CM : State.AnchorA, State.SolverSlop);
			Contact.AnchorB = Vector(State.BodyB ? State.AnchorB - State.BodyB->CM : State.AnchorB);
			Contact.Normal = Vector(State.Normal);
			Contact.Tangent = Vector(State.Tangent, State.SurfaceVelocity.Dot(State.Tangent));
			Contact.Binormal = Vector(State.Binormal, State.SurfaceVelocity.Dot(State.Binormal));
			Contact.Lambda = {State.PositionLambda, State.VelocityLambda, State.TangentLambda, State.BinormalLambda};
			Contact.Material = {State.RestitutionVelocity, State.DynamicFriction, State.StaticFriction, State.RestOffset};
			m_BackendContacts.push_back(Contact);
			ContactIndices.push_back(Index);
		}
		for (RigidBody* PackedBody : m_BackendBodyPointers)
		{
			if (PackedBody != nullptr)
			{
				PackedBody->m_SolverBodySlot = -1;
			}
		}
	    if (m_BackendContacts.empty())
		return;
	    PBDBackendParameters Parameters;
	    Parameters.DeltaTime = Dt;
	    Parameters.Alpha = (float)std::min((double)std::numeric_limits<float>::max(), (double)GetContactCompliance() / ((double)Dt * Dt));
	    Parameters.PenetrationSlop = m_Settings.PenetrationSlop;
	    Parameters.MaxPositionCorrection = m_Settings.MaxPositionCorrection;
	    Parameters.MaxAngularCorrection = m_Settings.MaxAngularCorrection;
	    if (!m_Backend.Execute(m_BackendBodies, m_BackendContacts, Parameters, Stage))
	    {
		m_BackendConfigured = false;
		throw std::runtime_error(m_Backend.GetStatistics().Message);
	    }
		for (size_t Index = 0; Index < m_BackendBodies.size(); ++Index)
		{
			const PBDBackendBody& Packed = m_BackendBodies[Index];
			if (!Packed.Flags.z)
			    continue;
			RigidBodyDynamic* Body = m_BackendBodyPointers[Index]->CastDynamic();
			Body->X = Vector3(Packed.Position.x, Packed.Position.y, Packed.Position.z);
			Body->Q = Quaternion(Packed.Rotation.x, Packed.Rotation.y, Packed.Rotation.z, Packed.Rotation.w);
			Body->V = Vector3(Packed.LinearVelocity.x, Packed.LinearVelocity.y, Packed.LinearVelocity.z);
			Body->W = Vector3(Packed.AngularVelocity.x, Packed.AngularVelocity.y, Packed.AngularVelocity.z);
			Body->Wakeup();
		}
		for (size_t Index = 0; Index < ContactIndices.size(); ++Index)
		{
			const PBDBackendVector& Lambda = m_BackendContacts[Index].Lambda;
			ContactState& State = m_Contacts[ContactIndices[Index]];
			State.PositionLambda = Lambda.x;
			State.VelocityLambda = Lambda.y;
			State.TangentLambda = Lambda.z;
			State.BinormalLambda = Lambda.w;
		}
	}

	void PBDSolver::SolvePositions(float Dt)
	{
	    if (!std::isfinite(Dt) || Dt <= 0.0f)
		return;
	    for (BodyState &State : m_Bodies)
	    {
		if (State.Body->Freezing)
		    continue;
		// Joint and deformable-attachment projection occur between contact
		// iterations. Preserve their pose correction separately from geometric
		// contact depenetration; each correction contributes to velocity once.
		State.JointTranslation += State.Body->X - State.PreviousPosition;
		State.JointRotation = (State.Body->Q * State.PreviousRotation.Conjugate() * State.JointRotation).Unit();
	    }
		ExecuteBackend(Dt, PBDBackendStage::Position);
		for (BodyState& State : m_Bodies)
		{
			State.PreviousPosition = State.Body->X;
			State.PreviousRotation = State.Body->Q;
		}
	}

	void PBDSolver::ReconstructVelocities(float Dt)
	{
	    if (!std::isfinite(Dt) || Dt <= 0.0f)
		return;
	    for (const BodyState &State : m_Bodies)
	    {
		RigidBodyDynamic *Body = State.Body;
		if (Body->Freezing || Body->Sleeping)
		    continue;
		// A CCD-truncated path retains its post-impact physical velocity. Joint
		// corrections contribute pose-derived velocities, while contact correction
		// uses the final Jacobian below to avoid nonlinear depenetration energy.
		Body->V = State.PredictedVelocity + State.JointTranslation / Dt;
		Body->W = State.PredictedAngularVelocity + RotationVector(State.JointRotation) / Dt;
	    }
		ExecuteBackend(Dt, PBDBackendStage::Reconstruct);
	}

	void PBDSolver::SolveJoints(const std::vector<PositionConstraint*>& Joints, float Dt, bool Position)
	{
		m_JointContacts.assign(m_Contacts.size(), false);
		if (Joints.empty() || !std::isfinite(Dt) || Dt <= 0.0f)
		    return;
		// Owned contact indices survive narrow-phase pool reuse. Rebuilding after
		// contact insertion also captures components joined by a new collision.
		ConstraintGraph Graph;
		Graph.Begin();
		for (size_t Index = 0; Index < m_Contacts.size(); ++Index)
			Graph.AddContact(m_Contacts[Index].BodyA, m_Contacts[Index].BodyB, nullptr, Index);
		for (PositionConstraint *Joint : Joints)
		    Graph.AddJoint(Joint);
		Graph.Finish();
		for (const ConstraintIsland& Island : Graph.GetIslands())
		{
			if (!Island.Joints.empty())
			    for (size_t Index : Island.ContactIndices)
				m_JointContacts[Index] = true;
			for (PositionConstraint* Joint : Island.Joints)
			{
			    if (Position)
				Joint->SolvePosition(Dt);
			    else
				Joint->SolveVelocity(Dt);
			}
		}
		// The following contact sweep batches all islands on the selected backend.
		// Independent components commute, so one global dispatch is equivalent to
		// one dispatch per island. Contact/XPBD multipliers stay in m_Contacts and
		// backend writeback completes before the next joint sweep reads the bodies.
	}

	void PBDSolver::SolveJointPositions(const std::vector<PositionConstraint*>& Joints, float Dt)
	{
		SolveJoints(Joints, Dt, true);
	}

	void PBDSolver::SolveJointVelocities(const std::vector<PositionConstraint*>& Joints, float Dt)
	{
		SolveJoints(Joints, Dt, false);
	}

	void PBDSolver::SolveSpeculativeContacts(const std::vector<Geometry*>& Geometries,
		const std::vector<ContactManifold*>& Manifolds, float Dt, const std::vector<PositionConstraint*>& Joints, int JointIterations, bool FrictionOnly)
	{
		AddContacts(Geometries, Manifolds);
		const int Iterations = std::max(m_Settings.VelocityIterations, Joints.empty() || FrictionOnly ? 0 : JointIterations);
		for (int Iteration = 0; Iteration < Iterations; ++Iteration)
		{
		    if (!FrictionOnly)
			SolveJointVelocities(Joints, Dt);
		    SolveVelocities(Dt, Iteration >= m_Settings.VelocityIterations);
		}
		if (FrictionOnly)
		{
			// Use the trial normal response to estimate friction capacity, then
			// remove ONLY that normal impulse. Normal motion must still be predicted
			// and projected, especially for XPBD's compliant equilibrium. No joint
			// sweeps run in this trial, so the retained velocity change is friction.
			for (ContactState& State : m_Contacts)
			{
				const Vector3 Impulse = State.Normal * State.VelocityLambda;
				struct RetractCallable
				{

					void operator()(RigidBody* Body, const Vector3& Anchor, const Vector3& Value) const
					{
						RigidBodyDynamic* Dynamic = Body ? Body->CastDynamic() : nullptr;
						if (!Dynamic || Dynamic->Freezing)
						    return;
						Dynamic->V += Value * Dynamic->InvMass;
						Dynamic->W += Dynamic->GetInverseInertia_WorldSpace() * (WorldAnchor(Body, Anchor) - Body->X).Cross(Value);
					}
				};
				RetractCallable Retract{};
				Retract(State.BodyA, State.AnchorA, Impulse);
				Retract(State.BodyB, State.AnchorB, -Impulse);
				State.VelocityLambda = 0.0f;
			}
		}
		// The resulting velocity is captured by PredictPoses. Fresh position contacts
		// will own subsequent multipliers, avoiding a replay of this predictive impulse.
		if (m_Friction.GetSettings().Enabled)
		    m_PreSolveContacts = m_Contacts;
		m_Contacts.clear();
		m_Friction.BeginSolve({}, nullptr, !FrictionOnly);
	}

	void PBDSolver::SolveVelocities(float Dt, bool JointContactsOnly)
	{
	    if (!std::isfinite(Dt) || Dt <= 0.0f)
		return;
	    ExecuteBackend(Dt, PBDBackendStage::Velocity, JointContactsOnly);
	    if (m_Friction.GetSettings().Enabled)
		SolveFriction(Dt, JointContactsOnly);
	}

	void PBDSolver::SolveFriction(float Dt, bool JointContactsOnly)
	{
		m_FrictionContacts.resize(m_Contacts.size());
		std::vector<FrictionContact> Inputs;
		for (size_t Index = 0; Index < m_Contacts.size(); ++Index)
		{
		    if (JointContactsOnly && (Index >= m_JointContacts.size() || !m_JointContacts[Index]))
			continue;
		    const ContactState &State = m_Contacts[Index];
		    Contact &Point = m_FrictionContacts[Index];
		    Point.PositionWorldA = WorldAnchor(State.BodyA, State.AnchorA);
		    Point.PositionWorldB = WorldAnchor(State.BodyB, State.AnchorB);
		    Point.Surface.DynamicFriction = State.DynamicFriction;
		    Point.Surface.StaticFriction = State.StaticFriction;
		    Point.Surface.TargetVelocity = State.SurfaceVelocity;
		    Point.Normal = State.Normal;
		    Point.Tangent = State.Tangent;
		    Point.Binormal = State.Binormal;
		    Point.PenetrationDepth = (Point.PositionWorldA - Point.PositionWorldB).Dot(State.Normal) + State.RestOffset;
		    Point.totalImpulseNormal = std::max(0.0f, State.PositionLambda / Dt + State.VelocityLambda);
		    Inputs.push_back({State.GeometryA, State.GeometryB, State.PatchId, &Point});
		}
		m_Friction.Prepare(Inputs, Dt);
		m_Friction.Solve(Dt);
		for (size_t Index = 0; Index < m_Contacts.size(); ++Index)
		{
		    if (JointContactsOnly && (Index >= m_JointContacts.size() || !m_JointContacts[Index]))
			continue;
		    m_Contacts[Index].TangentLambda = m_FrictionContacts[Index].totalImpulseTangent;
		    m_Contacts[Index].BinormalLambda = m_FrictionContacts[Index].totalImpulseBinormal;
		}
	}

	void PBDSolver::EndStep(float Dt)
	{
		m_Geometries.clear(); m_Manifolds.clear(); m_ManifoldPointers.clear();
		if (!std::isfinite(Dt) || Dt <= 0.0f)
		    return;
		// The sticking pre-pass applies physical impulses before pose prediction.
		// Preserve them in reports while final contact multipliers stay independent.
		std::vector<ContactState> MergedReports;
		if (!m_PreSolveContacts.empty())
		    MergedReports = m_Contacts;
		std::vector<ContactState>& Reports = m_PreSolveContacts.empty() ? m_Contacts : MergedReports;
		for (const ContactState& Before : m_PreSolveContacts)
		{
			ContactState* Match = nullptr;
			bool HasPatch = false;
			const Riemann::FrictionPatchSettings& Settings = m_Friction.GetSettings();
			float Distance = Settings.AnchorMatchDistance * Settings.AnchorMatchDistance * 2.0f;
			for (ContactState& After : Reports)
			{
				if (Before.GeometryA != After.GeometryA || Before.GeometryB != After.GeometryB || Before.PatchId != After.PatchId
					|| Before.Normal.Dot(After.Normal) < Settings.NormalCosine)
					continue;
				HasPatch = true;
				const float Candidate = (Before.AnchorA - After.AnchorA).SquareLength() + (Before.AnchorB - After.AnchorB).SquareLength();
				if (Candidate < Distance)
				{
				    Match = &After;
				    Distance = Candidate;
				}
			}
			if (Match)
			    Match->VelocityLambda += (Before.PositionLambda / Dt + Before.VelocityLambda) * Before.Normal.Dot(Match->Normal);
			else
			{
				Reports.push_back(Before);
				if (HasPatch)
				    Reports.back().TangentLambda = Reports.back().BinormalLambda = 0.0f;
			}
		}
		struct GeometryIndexCallable
		{
			PBDSolver* capturedOwner;

			int operator()(Geometry* GeometryObject) const
			{
				const auto Found = std::find(capturedOwner->m_Geometries.begin(), capturedOwner->m_Geometries.end(), GeometryObject);
				if (Found != capturedOwner->m_Geometries.end())
				    return (int)(Found - capturedOwner->m_Geometries.begin());
				capturedOwner->m_Geometries.push_back(GeometryObject);
				return (int)capturedOwner->m_Geometries.size() - 1;
			}
		};
		GeometryIndexCallable GeometryIndex{this};
		for (const ContactState& State : Reports)
		{
			const int A = GeometryIndex(State.GeometryA), B = GeometryIndex(State.GeometryB);
			ContactManifold* Manifold = nullptr;
			for (ContactManifold& Existing : m_Manifolds)
			{
				if (Existing.indexA == A && Existing.indexB == B && Existing.PatchId == State.PatchId && Existing.NumContactPointCount < MAX_CONTACT_POINTS)
				{
					Manifold = &Existing; break;
				}
			}
			if (!Manifold)
			{
				m_Manifolds.emplace_back();
				Manifold = &m_Manifolds.back();
				Manifold->indexA = A; Manifold->indexB = B;
				Manifold->PatchId = State.PatchId;
			}
			Contact& Point = Manifold->ContactPoints[Manifold->NumContactPointCount++];
			Point.FeatureA = State.FeatureA; Point.FeatureB = State.FeatureB;
			Point.PositionWorldA = WorldAnchor(State.BodyA, State.AnchorA);
			Point.PositionWorldB = WorldAnchor(State.BodyB, State.AnchorB);
			Point.PositionLocalA = State.BodyA ? Point.PositionWorldA - State.BodyA->X : Point.PositionWorldA;
			Point.PositionLocalB = State.BodyB ? Point.PositionWorldB - State.BodyB->X : Point.PositionWorldB;
			Point.Normal = State.Normal;
			Point.Tangent = State.Tangent;
			Point.Binormal = State.Binormal;
			Point.PenetrationDepth = (Point.PositionWorldA - Point.PositionWorldB).Dot(State.Normal) + State.RestOffset;
			Point.RestOffset = State.RestOffset;
			Point.SolverSlop = State.SolverSlop;
			Point.totalImpulseNormal = std::max(0.0f, State.PositionLambda / Dt + State.VelocityLambda);
			Point.totalImpulseTangent = State.TangentLambda;
			Point.totalImpulseBinormal = State.BinormalLambda;
		}
		for (ContactManifold& Manifold : m_Manifolds)
		{
			m_ManifoldPointers.push_back(&Manifold);
		}

		std::unordered_map<const RigidBodyDynamic*, float> NextQuietTimes;
		NextQuietTimes.reserve(m_Bodies.size());
		for (const BodyState& State : m_Bodies)
		{
			const RigidBodyDynamic* Body = State.Body;
			if (Body == nullptr || Body->Sleeping || Body->Freezing || Body->SleepThreshold <= 0.0f)
			{
				continue;
			}
			const float Energy = Body->GetKinematicsEnergy();
			if (std::isfinite(Energy) && Energy < Body->SleepThreshold)
			{
				float PreviousQuiet = 0.0f;
				std::unordered_map<const RigidBodyDynamic*, float>::const_iterator Found = m_QuietTimes.find(Body);
				if (Found != m_QuietTimes.end())
				{
					PreviousQuiet = Found->second;
				}
				NextQuietTimes.emplace(Body, PreviousQuiet + Dt);
			}
		}
		m_QuietTimes.swap(NextQuietTimes);
	}

	float PBDSolver::GetContactPositionLambda(size_t Index) const
	{
		return Index < m_Contacts.size() ? m_Contacts[Index].PositionLambda : 0.0f;
	}

	bool PBDSolver::CanSleep(const RigidBodyDynamic* Body) const
	{
		if (Body == nullptr || m_StepDt <= 0.0f || Body->SleepThreshold <= 0.0f)
		{
			return false;
		}
		const float Energy = Body->GetKinematicsEnergy();
		if (!std::isfinite(Energy) || Energy >= Body->SleepThreshold)
		{
			return false;
		}
		std::unordered_map<const RigidBodyDynamic*, float>::const_iterator Found = m_QuietTimes.find(Body);
		const float QuietTime = Found != m_QuietTimes.end() ? Found->second : 0.0f;
		return QuietTime >= std::max(0.0f, m_Settings.SleepTimeThreshold);
	}
}
