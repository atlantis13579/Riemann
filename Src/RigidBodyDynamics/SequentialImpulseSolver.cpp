
#include "../Core/JobSystem.h"
#include "CollidingContact.h"
#include "Ragdoll.h"
#include "Constraints.h"
#include "Island.h"
#include "FrictionPatch.h"
#include "Jacobian.h"
#include "RigidBody.h"
#include "WorldState.h"
#include "SequentialImpulseSolver.h"
#include "WarmStart.h"
#include "../Collision/GeometryObject.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <stdexcept>

namespace Riemann
{
	void ConstraintSolver::ResolveIslands(const std::vector<Geometry*>& Geometries,
		const std::vector<ConstraintIsland*>& Islands, float Dt, int Iterations, JobSystem*)
	{
		for (ConstraintIsland* Island : Islands)
		{
			ResolveConstraints(Geometries, Island->Contacts, Island->Joints, Dt, Iterations);
		}
	}

	class SequentialImpulseSolver : public ConstraintSolver
	{
	public:
		explicit SequentialImpulseSolver(const ContactPersistenceSettings& Settings, const SequentialImpulseSettings& Iterations)
			: m_PersistenceSettings(Settings), m_ImpulseCache(Settings)
		{
		    if (!Iterations.IsValid())
			throw std::invalid_argument("Invalid sequential impulse iteration settings");
		    m_nMaxPositionIterations = Iterations.PositionIterations;
		    m_nMaxVelocityIterations = Iterations.VelocityIterations;
		}

		virtual ~SequentialImpulseSolver()
		{
		}

		void BeginFrame(uint64_t Frame) override
		{
			m_ImpulseCache.BeginFrame(Frame);
			m_Friction.BeginFrame(Frame);
			m_WarmStartContactCount = 0;
		}
		void CaptureState(PhysicsStateRecorder& state) override
		{
			m_ImpulseCache.CaptureState(state);
			m_Friction.CaptureState(state);
			state.Save(m_WarmStartContactCount, m_WarmStartingEnabled);
		}
		void ResetState() override { m_ImpulseCache.Reset(); m_Friction.Reset(); m_WarmStartContactCount = 0; }
		void SetFrictionPatchSettings(const FrictionPatchSettings& Settings) override { m_Friction.SetSettings(Settings); }
		void SetWarmStartingEnabled(bool Enabled) override
		{
		    if (m_WarmStartingEnabled != Enabled)
			ResetState();
		    m_WarmStartingEnabled = Enabled;
		    m_Friction.SetWarmStartingEnabled(Enabled);
		}
		int GetWarmStartContactCount() const override { return m_WarmStartContactCount; }

		virtual void	PreResolve(const std::vector<Geometry*>& geoms, const std::vector<PositionConstraint*>& Joints) override final
		{
			m_GeometryToBodySlot.assign(geoms.size(), -1);
			m_Bodies.clear();
			m_Bodies.reserve(geoms.size() + Joints.size() * 2u);

			for (size_t GeometryIndex = 0; GeometryIndex < geoms.size(); ++GeometryIndex)
			{
				Geometry* Geom = geoms[GeometryIndex];
				RigidBody* Body = Geom ? Geom->GetParent<RigidBody>() : nullptr;
				if (Body == nullptr)
				{
					continue;
				}

				const int ExistingSlot = Body->m_SolverBodySlot;
				if (ExistingSlot >= 0 && (size_t)ExistingSlot < m_Bodies.size() && m_Bodies[(size_t)ExistingSlot] == Body)
				{
					m_GeometryToBodySlot[GeometryIndex] = ExistingSlot;
				}
				else
				{
					const int BodySlot = (int)m_Bodies.size();
					Body->m_SolverBodySlot = BodySlot;
					m_Bodies.push_back(Body);
					m_GeometryToBodySlot[GeometryIndex] = BodySlot;
				}
			}

			for (Riemann::PositionConstraint* Joint : Joints)
			{
				if (Joint && Joint->IsEnabled())
				{
					for (Riemann::RigidBody* Body : {Joint->GetBodyA(), Joint->GetBodyB()})
					{
						if (Body)
						{
							const int ExistingSlot = Body->m_SolverBodySlot;
							if (ExistingSlot < 0 || (size_t)ExistingSlot >= m_Bodies.size() || m_Bodies[(size_t)ExistingSlot] != Body)
							{
								Body->m_SolverBodySlot = (int)m_Bodies.size();
								m_Bodies.push_back(Body);
							}
						}
					}
				}
			}

			std::unordered_set<Ragdoll*> Owners;
			for (size_t I = 0; I < m_Bodies.size(); ++I)
			{
				if (m_Bodies[I]->ReducedRagdoll && Owners.insert(m_Bodies[I]->ReducedRagdoll).second)
				{
					for (Riemann::RigidBodyDynamic* Link : m_Bodies[I]->ReducedRagdoll->GetBodies())
					{
						if (Link)
						{
							const int ExistingSlot = Link->m_SolverBodySlot;
							if (ExistingSlot < 0 || (size_t)ExistingSlot >= m_Bodies.size() || m_Bodies[(size_t)ExistingSlot] != Link)
							{
								Link->m_SolverBodySlot = (int)m_Bodies.size();
								m_Bodies.push_back(Link);
							}
						}
					}
				}
			}

			for (RigidBody* Body : m_Bodies)
			{
				Body->m_SolverBodySlot = -1;
			}

			const int BodyCount = (int)m_Bodies.size();
			m_Buffer.resize((size_t)BodyCount);
			for (int BodySlot = 0; BodySlot < BodyCount; ++BodySlot)
			{
				RigidBody* Body = m_Bodies[(size_t)BodySlot];
				m_Buffer[(size_t)BodySlot].v = Body->GetLinearVelocity();
				m_Buffer[(size_t)BodySlot].w = Body->GetAngularVelocity();
			}
			if (Owners.empty())
			{
				m_ReducedRagdolls.Begin({}, nullptr);
			}
			else
			{
				m_ReducedRagdolls.Begin(m_Bodies, m_Buffer.data());
			}
			m_Friction.BeginSolve(m_Bodies, m_Buffer.data(), true, &m_ReducedRagdolls);
		}

		void ResolveContact(const std::vector<Geometry*>& Geometries, std::vector<ContactManifold*>& Manifolds, float Dt) override
		{
			ResolveIsland(Geometries, Manifolds, {}, Dt, 0);
		}
		void ResolveConstraints(const std::vector<Geometry*>& Geometries, std::vector<ContactManifold*>& Manifolds,
			const std::vector<PositionConstraint*>& Joints, float Dt, int Iterations) override
		{
			ResolveIsland(Geometries, Manifolds, Joints, Dt, Iterations);
		}
		void ResolveIslands(const std::vector<Geometry*>& Geometries, const std::vector<ConstraintIsland*>& Islands,
			float Dt, int Iterations, JobSystem* Jobs) override
		{
			if (!Jobs || Jobs->GetWorkerCount() < 2 || Islands.empty())
			{
				ConstraintSolver::ResolveIslands(Geometries, Islands, Dt, Iterations, Jobs);
				return;
			}

			if (Islands.size() == 1)
			{
				ConstraintIsland& Island = *Islands.front();
				ResolveIsland(Geometries, Island.Contacts, Island.Joints, Dt, Iterations, false, nullptr, Jobs);
				return;
			}

			// Keep cache lookup, persistent IDs and externally visible order independent
			// of worker scheduling. Only the disjoint velocity solves run concurrently.
			std::vector<std::shared_ptr<FrictionPatchSolver::Batch>> Friction(Islands.size());
			for (size_t I = 0; I < Islands.size(); ++I)
			{
				if (m_Friction.GetSettings().Enabled)
				{
					Friction[I] = m_Friction.PrepareIsland(Geometries, Islands[I]->Contacts, Dt);
				}
				for (ContactManifold* Manifold : Islands[I]->Contacts)
				{
					RestoreImpulses(Geometries, *Manifold);
				}
			}
			Jobs->ParallelFor(Islands.size(), 1, [&](size_t I)
			{
				ConstraintIsland& Island = *Islands[I];
				ResolveIsland(Geometries, Island.Contacts, Island.Joints, Dt, Iterations, true, Friction[I].get());
			});
			if (m_Friction.GetSettings().Enabled)
			{
				for (size_t I = 0; I < Islands.size(); ++I)
				{
					m_Friction.MergeIslandStatistics(Friction[I].get());
				}
			}
			if (m_WarmStartingEnabled)
			{
				for (ConstraintIsland* Island : Islands)
				{
					for (ContactManifold* Manifold : Island->Contacts)
					{
						StoreImpulses(Geometries, *Manifold, Dt);
					}
				}
			}
		}

		void RestoreImpulses(const std::vector<Geometry*>& Geometries, ContactManifold& Manifold)
		{
			// A second solve in the same frame must not replay a historical load.
			for (int Point = 0; Point < Manifold.NumContactPointCount; ++Point)
			{
				Contact& C = Manifold.ContactPoints[Point];
				C.totalImpulseNormal = C.totalImpulseTangent = C.totalImpulseBinormal = C.CachedDt = 0.0f;
			}
			if (m_WarmStartingEnabled)
			{
				m_WarmStartContactCount += m_ImpulseCache.Match(MakeState(Geometries[Manifold.indexA]),
					MakeState(Geometries[Manifold.indexB]), &Manifold, true);
			}
		}

		void StoreImpulses(const std::vector<Geometry*>& Geometries, ContactManifold& Manifold, float Dt)
		{
			m_ImpulseCache.Store(MakeState(Geometries[Manifold.indexA]), MakeState(Geometries[Manifold.indexB]),
				Manifold, Dt, true, true);
		}
		void ResolveIsland(const std::vector<Geometry*>& geoms, std::vector<ContactManifold*>& manifolds,
			const std::vector<PositionConstraint*>& Joints, float dt, int JointIterations, bool Prepared = false,
			FrictionPatchSolver::Batch* Friction = nullptr, JobSystem* Jobs = nullptr)
		{
			if ((manifolds.empty() && Joints.empty()) || m_Bodies.empty() || dt <= 0.0f)
				return;

			JointVelocityPass JointPass(m_Bodies, m_Buffer.data(), Joints);
			const bool PatchFriction = m_Friction.GetSettings().Enabled;
			if (PatchFriction && !Prepared)
			{
				m_Friction.Prepare(geoms, manifolds, dt);
			}
			const int CoupledIterations = Joints.empty() ? 0 : std::max(1, JointIterations);
			struct GetBodySlotCallable
			{
				SequentialImpulseSolver* capturedOwner;
				const std::vector<Geometry *>& geoms;

				int operator()(int GeometryIndex, RigidBody*& Body) const
				{
					Body = nullptr;
					if (GeometryIndex < 0 || (size_t)GeometryIndex >= geoms.size() ||
						(size_t)GeometryIndex >= capturedOwner->m_GeometryToBodySlot.size() || geoms[(size_t)GeometryIndex] == nullptr)
					{
						return -1;
					}

					const int BodySlot = capturedOwner->m_GeometryToBodySlot[(size_t)GeometryIndex];
					if (BodySlot < 0 || (size_t)BodySlot >= capturedOwner->m_Bodies.size())
					{
						return -1;
					}

					Body = capturedOwner->m_Bodies[(size_t)BodySlot];
					if (Body == nullptr || geoms[(size_t)GeometryIndex]->GetParent<RigidBody>() != Body)
					{
						Body = nullptr;
						return -1;
					}
					return BodySlot;
				}
			};
			GetBodySlotCallable GetBodySlot{this, geoms};

			struct ManifoldContext
			{
				ContactManifold* Manifold;
				RigidBody* BodyA;
				RigidBody* BodyB;
				int BodySlotA;
				int BodySlotB;
			};

			std::vector<ManifoldContext> ValidManifolds;
			for (size_t i = 0; i < manifolds.size(); ++i)
			{
				ContactManifold* manifold = manifolds[i];
				if (manifold == nullptr || manifold->NumContactPointCount <= 0)
				{
					continue;
				}

				RigidBody* bodyA = nullptr;
				RigidBody* bodyB = nullptr;
				const int BodySlotA = GetBodySlot(manifold->indexA, bodyA);
				const int BodySlotB = GetBodySlot(manifold->indexB, bodyB);
				if (BodySlotA < 0 || BodySlotB < 0 || BodySlotA == BodySlotB)
				{
					continue;
				}
				ValidManifolds.push_back({ manifold, bodyA, bodyB, BodySlotA, BodySlotB });
				if (!Prepared)
				{
					RestoreImpulses(geoms, *manifold);
				}
			}

			std::vector<RigidBody*> IslandBodies;
			for (const ManifoldContext &Context : ValidManifolds)
			{
			    IslandBodies.push_back(Context.BodyA);
			    IslandBodies.push_back(Context.BodyB);
			}
			ContactSweepSchedule Schedule;
			const bool SplitSweep = Jobs && ValidManifolds.size() >= 32;
			std::vector<ContactJacobianSolver> velocityConstraints;
			for (const ManifoldContext& Context : ValidManifolds)
			{
				const size_t Begin = velocityConstraints.size();
				const int ContactCount = std::min(Context.Manifold->NumContactPointCount, MAX_CONTACT_POINTS);
				for (int j = 0; j < ContactCount; ++j)
				{
					velocityConstraints.push_back(ContactJacobianSolver(
						m_Buffer.data(), Context.BodySlotA, Context.BodySlotB, Context.BodyA, Context.BodyB, &m_ReducedRagdolls));
					velocityConstraints.back().SetupPositionPass(&Context.Manifold->ContactPoints[j], dt);
					velocityConstraints.back().UsePatchFriction = PatchFriction;
				}
				if (SplitSweep)
				{
					Schedule.Add(WritableKey(Context.BodyA), WritableKey(Context.BodyB), Begin, velocityConstraints.size());
				}
			}

			if (!velocityConstraints.empty())
			{
				if (m_WarmStartingEnabled)
				    for (ContactJacobianSolver &Constraint : velocityConstraints)
					WarmStart::Apply(Constraint, dt, m_PersistenceSettings);
				int it = 0;
				const float kStopPositionIterationThreshold = 1e-6f;
				while (it++ < std::max(m_nMaxPositionIterations, CoupledIterations))
				{
					m_ReducedRagdolls.SolveControls(dt, IslandBodies);
					float sumSqrError = JointPass.Solve(dt);
					SweepRows(velocityConstraints.size(), Schedule, Jobs, [&](size_t Index)
					{
						ContactJacobianSolver& Row = velocityConstraints[Index];
						Row.Solve();
						if (PatchFriction)
						{
							Row.m_contact->totalImpulseNormal = Row.m_jN.m_totalLambda;
						}
					});
					for (const ContactJacobianSolver& Row : velocityConstraints)
					{
						sumSqrError += Row.GetSquaredError();
					}

					if (PatchFriction)
					{
						sumSqrError += m_Friction.Solve(dt, Friction);
					}
					const size_t errorTermCount = velocityConstraints.size() + Joints.size();
					if (errorTermCount > 0)
					{
						sumSqrError /= (float)errorTermCount;
					}
					if (sumSqrError < kStopPositionIterationThreshold)
					{
						break;
					}
				}

				std::vector<float> PositionImpulses;
				if (PatchFriction)
				{
					PositionImpulses.resize(velocityConstraints.size(), 0.0f);
				}
				for (size_t k = 0; k < velocityConstraints.size(); ++k)
				{
					if (PatchFriction)
					{
						PositionImpulses[k] = velocityConstraints[k].m_jN.m_totalLambda;
					}
					else
					{
						velocityConstraints[k].Finalize(false);
					}
				}

				for (ContactJacobianSolver& Constraint : velocityConstraints)
				{
					Constraint.SetupVelocityPass(Constraint.m_contact, dt, 0);
				}

				it = 0;
				while (it++ < std::max(m_nMaxVelocityIterations, CoupledIterations))
				{
					m_ReducedRagdolls.SolveControls(dt, IslandBodies);
					JointPass.Solve(dt);
					SweepRows(velocityConstraints.size(), Schedule, Jobs, [&](size_t Index)
					{
						ContactJacobianSolver& Row = velocityConstraints[Index];
						Row.Solve();
						if (PatchFriction)
						{
							Row.m_contact->totalImpulseNormal = PositionImpulses[Index] + Row.m_jN.m_totalLambda;
						}
					});
					if (PatchFriction)
					{
						m_Friction.Solve(dt, Friction);
					}
				}

				for (size_t k = 0; k < velocityConstraints.size(); ++k)
				{
					if (!PatchFriction)
					{
						velocityConstraints[k].Finalize(true);
					}
				}
				if (m_WarmStartingEnabled && !Prepared)
				{
					for (const ManifoldContext& Context : ValidManifolds)
					{
						StoreImpulses(geoms, *Context.Manifold, dt);
					}
				}

				return;
			}
			for (int Iteration = 0; Iteration < CoupledIterations; ++Iteration)
			    JointPass.Solve(dt);
		}

		virtual void	PostResolve(const std::vector<Geometry*>& geoms) override final
		{
			(void)geoms;
			const int BodyCount = (int)m_Bodies.size();
			if (m_Buffer.size() < (size_t)BodyCount)
			{
				return;
			}

			for (int BodySlot = 0; BodySlot < BodyCount; ++BodySlot)
			{
				RigidBody* Body = m_Bodies[(size_t)BodySlot];
				RigidBodyDynamic* body = Body ? Body->CastDynamic() : nullptr;
				if (body)
				{
					const Vector3& nextV = m_Buffer[(size_t)BodySlot].v;
					const Vector3& nextW = m_Buffer[(size_t)BodySlot].w;
					if (body->Sleeping && !body->Freezing
						&& ((nextV - body->GetLinearVelocity()).SquareLength() > 1.0e-12f
							|| (nextW - body->GetAngularVelocity()).SquareLength() > 1.0e-12f))
					{
						body->Wakeup();
					}
					body->SetLinearVelocity(nextV);
					body->SetAngularVelocity(nextW);
					body->SolverV = nextV;
					body->SolverW = nextW;
				}
			}
			m_ReducedRagdolls.Commit();
		}

	private:
		static const void* WritableKey(RigidBody* Body)
		{
			RigidBodyDynamic* Dynamic = Body->CastDynamic();
			if (!Dynamic || Dynamic->Freezing)
			{
				return nullptr;
			}
			return Body->ReducedRagdoll ? static_cast<const void*>(Body->ReducedRagdoll) : Body;
		}

		template<class Function>
		static void SweepRows(size_t Count, const ContactSweepSchedule& Schedule, JobSystem* Jobs, const Function& Run)
		{
			if (Schedule.GetLevels().empty())
			{
				for (size_t I = 0; I < Count; ++I)
				{
					Run(I);
				}
				return;
			}
			for (const std::vector<ContactSweepSchedule::Range>& Level : Schedule.GetLevels())
			{
				Jobs->ParallelFor(Level.size(), 8, [&](size_t Block)
				{
					for (size_t I = Level[Block].Begin; I < Level[Block].End; ++I)
					{
						Run(I);
					}
				});
			}
		}
		RagdollVelocityContext m_ReducedRagdolls;
		static GeometryWorldState MakeState(Geometry* Shape)
		{
			GeometryWorldState State;
			State.Geom = Shape;
			State.Body = Shape->GetParent<RigidBody>();
			State.ShapeToWorld = State.Body ? State.Body->GetGeometryTransform(Shape) : *Shape->GetTransform();
			if (State.Body)
			    State.Handle = State.Body->FindGeometryHandle(Shape);
			return State;
		}
		ContactPersistenceSettings m_PersistenceSettings;
		ContactManifoldManager m_ImpulseCache;
		FrictionPatchSolver m_Friction;
		bool m_WarmStartingEnabled = true;
		int m_WarmStartContactCount = 0;
		int 	m_nMaxPositionIterations;
		int 	m_nMaxVelocityIterations;

		std::vector<PositionConstraint*>	m_PositionConstraints;
		std::vector<int>					m_GeometryToBodySlot;
		std::vector<RigidBody*>			m_Bodies;
		std::vector<GeneralizedVelocity>	m_Buffer;
	};

	ConstraintSolver* ConstraintSolver::CreateSequentialImpulseSolver(const ContactPersistenceSettings* Settings, const SequentialImpulseSettings* Iterations)
	{
		return new SequentialImpulseSolver(Settings ? *Settings : ContactPersistenceSettings(),
			Iterations ? *Iterations : SequentialImpulseSettings());
	}
}
