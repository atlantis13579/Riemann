
#include "BroadPhase.h"
#include "RigidSweepDevice.h"
#include "WorldState.h"
#include "../Collision/DynamicAABBTree.h"
#include "../Collision/GeometryObject.h"
#include "../Collision/GeometryQuery.h"
#include "../Collision/SAP_Incremental.h"

#include <algorithm>
#include <numeric>
#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
#include "../Core/GPUCompute.h"
#endif
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <vector>

namespace Riemann
{
	void BroadPhaseResult::Clear()
	{
		States.clear(); Pairs.clear(); m_Objects.clear();
		for (std::vector<unsigned int> &Indices : m_PairIndices)
		    Indices.clear();
		++m_Revision;
	}
	void BroadPhaseResult::SetObject(int Index, BroadPhaseObjectType Type, void* Owner)
	{
		m_Objects.resize(States.size()); m_Objects[Index] = { Type, Owner };
	}
	void BroadPhaseResult::DispatchPairs(size_t Begin)
	{
	    if (Begin == 0)
		for (std::vector<unsigned int> &Indices : m_PairIndices)
		    Indices.clear();
	    if (m_Objects.empty())
		return;
	    for (size_t I = Begin; I < Pairs.size(); ++I)
	    {
		const Riemann::OverlapPair &P = Pairs[I];
		Riemann::BroadPhaseObjectType A = GetObjectType(P.index1), B = GetObjectType(P.index2);
		if (B < A)
		    std::swap(A, B);
		BroadPhasePairType Type = BroadPhasePairType::Count;
		if (B == BroadPhaseObjectType::Aerodynamics)
		    Type = BroadPhasePairType::Aerodynamics;
		else if (A == BroadPhaseObjectType::Rigid)
		    Type = B == BroadPhaseObjectType::Rigid   ? BroadPhasePairType::Rigid
			   : B == BroadPhaseObjectType::Cloth ? BroadPhasePairType::ClothRigid
							      : BroadPhasePairType::DeformableRigid;
		else if (A == B)
		    Type = A == BroadPhaseObjectType::Cloth ? BroadPhasePairType::Cloth : BroadPhasePairType::Deformable;
		if (Type != BroadPhasePairType::Count)
		    m_PairIndices[(size_t)Type].push_back((uint32_t)I);
	    }
	}
	BroadPhasePairView BroadPhaseResult::GetPairs(BroadPhasePairType Type) const
	{
	    if (m_Objects.empty())
		return {Pairs, nullptr, Type == BroadPhasePairType::Rigid ? Pairs.size() : 0};
	    const std::vector<unsigned int> &Indices = m_PairIndices[(size_t)Type];
	    return {Pairs, &Indices, Indices.size()};
	}
	void BroadPhase::BuildStandalone(const std::vector<Geometry*>& Geometries, BroadPhaseResult& Result, BroadPhaseObjectType Type)
	{
		Result.Clear();
		for (Riemann::Geometry *G : Geometries)
		    if (G)
		    {
			GeometryWorldState S; S.Geom = G; S.WorldBounds = G->GetBounds(); S.ShapeToWorld = *G->GetTransform();
			S.NonRigid = true; S.MovingRigid = true; Result.States.push_back(S);
			Result.SetObject((int)Result.States.size() - 1, Type);
		}
		std::unique_ptr<BroadPhase> Pipeline(BroadPhase::Create_Bruteforce());
		Pipeline->ProduceOverlaps(Result.States, &Result.Pairs);
		Result.DispatchPairs();
	}
	void BroadPhase::ProduceOverlaps(GeometryWorldStateSpan States, std::vector<OverlapPair>* Overlaps)
	{
		bool Expand = m_ContactSettings.SpeculativeContacts;
		for (size_t Index = 0; Index < States.size() && !Expand; ++Index)
			Expand = States[Index].FrameMotion > 0.0f || ((m_ContactSettings.UseShapeOffsets || States[Index].NonRigid) && States[Index].Geom && States[Index].Geom->GetContactOffset() > 0.0f);
		if (!Expand)
		{
		    ProduceOverlapsImpl(States, Overlaps);
		    return;
		}
		m_ExpandedStates.resize(States.size());
		m_ExpandedPointers.resize(States.size());
		for (size_t Index = 0; Index < States.size(); ++Index)
		{
			m_ExpandedStates[Index] = States[Index];
			m_ExpandedStates[Index].WorldBounds = ContactGeneration::Bounds(States[Index], m_ContactSettings, m_Dt);
			m_ExpandedPointers[Index] = &m_ExpandedStates[Index];
		}
		ProduceOverlapsImpl(GeometryWorldStateSpan(m_ExpandedPointers.data(), m_ExpandedPointers.size()), Overlaps);
	}

	void BroadPhase::ProduceOverlaps(const std::vector<GeometryWorldState>& states, std::vector<OverlapPair>* overlaps)
	{
		std::vector<const GeometryWorldState*> statePtrs;
		statePtrs.reserve(states.size());
		for (const GeometryWorldState& state : states)
		{
			statePtrs.push_back(&state);
		}
		ProduceOverlaps(GeometryWorldStateSpan(statePtrs.data(), statePtrs.size()), overlaps);
	}

	static void* EncodeBroadPhaseProxyId(uint32_t index)
	{
		return reinterpret_cast<void*>((uintptr_t)index + 1);
	}

	static uint32_t DecodeBroadPhaseProxyId(void* userData)
	{
		const uintptr_t encoded = reinterpret_cast<uintptr_t>(userData);
		return encoded == 0 ? kInvalidGeometryHandleIndex : (uint32_t)(encoded - 1);
	}

	static bool IsMovingRigid(const GeometryWorldState& state)
	{
		return state.MovingRigid;
	}

	static bool IsValidPair(const GeometryWorldState& state1, const GeometryWorldState& state2, CollisionFilter* Filter)
	{
		Geometry* geom1 = state1.Geom;
		Geometry* geom2 = state2.Geom;
		if (geom1 == nullptr || geom2 == nullptr || !CollisionFilter::Allows(Filter, geom1->GetFilterData(), geom2->GetFilterData()))
		{
			return false;
		}
		const bool simulationPair = (geom1->IsSimulationEnabled() || state1.NonRigid)
			&& (geom2->IsSimulationEnabled() || state2.NonRigid);
		const bool triggerPair = geom1->IsTriggerEnabled() || geom2->IsTriggerEnabled();
		if (!simulationPair && !triggerPair)
		{
			return false;
		}
		if (geom1 == geom2 || (geom1->GetParent<void*>() == geom2->GetParent<void*>() && !(state1.NonRigid && state2.NonRigid)))
		{
			return false;
		}
		RigidBody* body1 = state1.Body;
		RigidBody* body2 = state2.Body;
		if (body1 && body2 && !body1->CanCollideWith(body2))
		{
			return false;
		}
		return IsMovingRigid(state1) || IsMovingRigid(state2);
	}
	bool BroadPhase::AllowsPair(const GeometryWorldState& A, const GeometryWorldState& B, CollisionFilter* Filter)
	{
		return IsValidPair(A, B, Filter);
	}

	class BroadPhaseAllPairsImplementation : public BroadPhase
	{
	public:
		virtual ~BroadPhaseAllPairsImplementation() {}

		virtual void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* overlaps) override final
		{
			overlaps->clear();

			int n = (int)states.size();
			for (int i = 0; i < n; ++i)
			for (int j = i + 1; j < n; ++j)
			{
				if (!IsValidPair(states[i], states[j], m_Filter))
				{
					continue;
				}
				overlaps->emplace_back(i, j);
			}
		}
	};

	class BroadPhaseBruteforceImplementation : public BroadPhase
	{
	public:
		virtual ~BroadPhaseBruteforceImplementation() {}

		virtual void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* overlaps) override final
		{
			overlaps->clear();

			int n = (int)states.size();
			for (int i = 0; i < n; ++i)
			for (int j = i + 1; j < n; ++j)
			{
				const GeometryWorldState& state1 = states[i];
				const GeometryWorldState& state2 = states[j];
				if (!IsValidPair(state1, state2, m_Filter))
					continue;

				if (state1.WorldBounds.Intersect(state2.WorldBounds))
				{
					overlaps->emplace_back(i, j);
				}
			}
		}

	};

	class BroadPhaseSAPImplementation : public BroadPhase, public SAP::BoundingVolumeProxy
	{
	public:
		BroadPhaseSAPImplementation()
			: m_SAP(nullptr)
			, m_pStates(nullptr)
		{
			m_SAP = new IncrementalSAP(this, { 0, 1, 2 });
		}

		virtual ~BroadPhaseSAPImplementation()
		{
			if (m_SAP)
			{
				delete m_SAP;
			}
		}

		void CaptureState(PhysicsStateRecorder& state) override
		{
			// SAP endpoints borrow the frame's expanded bounds.
			state.AfterRestore([this]() { m_SAP->SetDirty(); });
		}

	public:

		virtual void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* overlaps) override final
		{
			overlaps->clear();
			if (states.empty())
			{
				return;
			}

			m_pStates = &states;
			m_SAP->IncrementalPrune(&m_Overlaps);

			for (OverlapKey it : m_Overlaps)
			{
				int i, j;
				SAP::UnpackOverlapKey(it, &i, &j);
				if (!IsValidPair(states[i], states[j], m_Filter))
					continue;
				overlaps->emplace_back(i, j);
			}
		}

	private:
		virtual int     GetBoundingVolumeCount() const override final
		{
			return (int)m_pStates->size();
		}

		virtual float* GetBoundingVolumeCoordinate(int bv_i, bool left, int axis) const override final
		{
			const Box3& box = m_pStates->at(bv_i).WorldBounds;
			float* p = (float*)&box;
			return left ? p + axis : p + 3 + axis;
		}

		virtual bool    Overlaps(int bv_i, int bv_j) const override final
		{
			const Box3& box1 = m_pStates->at(bv_i).WorldBounds;
			const Box3& box2 = m_pStates->at(bv_j).WorldBounds;
			return box1.Intersect(box2);
		}

		virtual uint64_t	CalculateBoundingVolumeHash() const override final
		{
			if (m_pStates == nullptr || m_pStates->empty())
			{
				return 0;
			}

			uint64_t hash = 0;
			for (size_t i = 0; i < m_pStates->size(); ++i)
			{
				const GeometryWorldState& state = m_pStates->at(i);
				const uint64_t id = state.Handle.IsValid()
					? (((uint64_t)state.Handle.Generation << 32) | state.Handle.Index)
					: reinterpret_cast<uint64_t>(state.Geom);
				hash ^= id;
				hash *= static_cast<uint64_t>(1099511628211ULL);
			}
			return hash;
		}

	private:
		IncrementalSAP* m_SAP;
		std::set<OverlapKey>			m_Overlaps;
		const GeometryWorldStateSpan* m_pStates;
	};

	class BroadPhaseABPImplementation : public BroadPhase
	{
	public:
		virtual ~BroadPhaseABPImplementation() {}

		virtual void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* overlaps) override final
		{
			overlaps->clear();
			m_States = &states;
			m_Overlaps = overlaps;
			m_UniquePairs.clear();

			if (states.size() < 2)
			{
				return;
			}

			std::vector<int> sortedObjects;
			sortedObjects.reserve(states.size());
			for (size_t i = 0; i < states.size(); ++i)
			{
				sortedObjects.push_back((int)i);
			}
			SortByMinX(&sortedObjects);
			PruneRecursive(sortedObjects, 0);
		}

	private:
		enum
		{
			BucketCount = 5,
			PruneThreshold = 512,
			MaxDepth = 8,
		};

		bool OverlapsYZ(const Box3& box1, const Box3& box2) const
		{
			if (box1.Min.y > box2.Max.y || box2.Min.y > box1.Max.y)
			{
				return false;
			}

			if (box1.Min.z > box2.Max.z || box2.Min.z > box1.Max.z)
			{
				return false;
			}

			return true;
		}

		void SortByMinX(std::vector<int>* indices) const
		{
			std::sort(indices->begin(), indices->end(), [this](int lhs, int rhs)
				{
					const Box3& box1 = m_States->at(lhs).WorldBounds;
					const Box3& box2 = m_States->at(rhs).WorldBounds;
					if (box1.Min.x == box2.Min.x)
					{
						return lhs < rhs;
					}
					return box1.Min.x < box2.Min.x;
				});
		}

		void AddPair(int id1, int id2)
		{
			if (id1 == id2)
			{
				return;
			}

			if (id1 > id2)
			{
				std::swap(id1, id2);
			}

			const GeometryWorldState& state1 = m_States->at(id1);
			const GeometryWorldState& state2 = m_States->at(id2);
			if (!IsValidPair(state1, state2, m_Filter))
			{
				return;
			}

			const Box3& box1 = state1.WorldBounds;
			const Box3& box2 = state2.WorldBounds;
			if (!box1.Intersect(box2))
			{
				return;
			}

			const OverlapKey key = SAP::PackOverlapKey(id1, id2);
			if (!m_UniquePairs.insert(key).second)
			{
				return;
			}

			m_Overlaps->emplace_back(id1, id2);
		}

		void CompleteBoxPruning(const std::vector<int>& sortedObjects)
		{
			const size_t n = sortedObjects.size();
			for (size_t i = 0; i < n; ++i)
			{
				const int id1 = sortedObjects[i];
				const Box3& box1 = m_States->at(id1).WorldBounds;

				for (size_t j = i + 1; j < n; ++j)
				{
					const int id2 = sortedObjects[j];
					const Box3& box2 = m_States->at(id2).WorldBounds;
					if (box2.Min.x > box1.Max.x)
					{
						break;
					}

					if (OverlapsYZ(box1, box2))
					{
						AddPair(id1, id2);
					}
				}
			}
		}

		void BipartiteBoxPruning(const std::vector<int>& sortedObjects1, const std::vector<int>& sortedObjects2)
		{
			const size_t n1 = sortedObjects1.size();
			const size_t n2 = sortedObjects2.size();
			if (n1 == 0 || n2 == 0)
			{
				return;
			}

			size_t running2 = 0;
			for (size_t i = 0; i < n1 && running2 < n2; ++i)
			{
				const int id1 = sortedObjects1[i];
				const Box3& box1 = m_States->at(id1).WorldBounds;
				while (running2 < n2 && m_States->at(sortedObjects2[running2]).WorldBounds.Min.x < box1.Min.x)
				{
					++running2;
				}

				for (size_t j = running2; j < n2; ++j)
				{
					const int id2 = sortedObjects2[j];
					const Box3& box2 = m_States->at(id2).WorldBounds;
					if (box2.Min.x > box1.Max.x)
					{
						break;
					}

					if (OverlapsYZ(box1, box2))
					{
						AddPair(id1, id2);
					}
				}
			}

			size_t running1 = 0;
			for (size_t i = 0; i < n2 && running1 < n1; ++i)
			{
				const int id2 = sortedObjects2[i];
				const Box3& box2 = m_States->at(id2).WorldBounds;
				while (running1 < n1 && m_States->at(sortedObjects1[running1]).WorldBounds.Min.x <= box2.Min.x)
				{
					++running1;
				}

				for (size_t j = running1; j < n1; ++j)
				{
					const int id1 = sortedObjects1[j];
					const Box3& box1 = m_States->at(id1).WorldBounds;
					if (box1.Min.x > box2.Max.x)
					{
						break;
					}

					if (OverlapsYZ(box1, box2))
					{
						AddPair(id1, id2);
					}
				}
			}
		}

		int ClassifyBox(const Box3& box, float limitY, float limitZ) const
		{
			static const int Codes[16] = { 4, 4, 4, -1, 4, 3, 2, -1, 4, 1, 0, -1, -1, -1, -1, -1 };

			const bool upperPart = box.Min.z > limitZ;
			const bool rightPart = box.Min.y > limitY;
			const bool lowerPart = box.Max.z < limitZ;
			const bool leftPart = box.Max.y < limitY;

			const int code = (rightPart ? 1 : 0) | (leftPart ? 2 : 0) | (upperPart ? 4 : 0) | (lowerPart ? 8 : 0);
			const int bucket = Codes[code];
			return bucket >= 0 ? bucket : 4;
		}

		bool SplitBuckets(const std::vector<int>& sortedObjects, std::array<std::vector<int>, BucketCount>* buckets)
		{
			if (sortedObjects.size() < 2)
			{
				return false;
			}

			float minY = std::numeric_limits<float>::max();
			float minZ = std::numeric_limits<float>::max();
			float maxY = -std::numeric_limits<float>::max();
			float maxZ = -std::numeric_limits<float>::max();

			for (int id : sortedObjects)
			{
				const Box3& box = m_States->at(id).WorldBounds;
				minY = std::min(minY, box.Min.y);
				minZ = std::min(minZ, box.Min.z);
				maxY = std::max(maxY, box.Max.y);
				maxZ = std::max(maxZ, box.Max.z);
			}

			const float limitY = (minY + maxY) * 0.5f;
			const float limitZ = (minZ + maxZ) * 0.5f;
			for (std::vector<int>& bucket : *buckets)
			{
				bucket.clear();
			}

			for (int id : sortedObjects)
			{
				const Box3& box = m_States->at(id).WorldBounds;
				(*buckets)[ClassifyBox(box, limitY, limitZ)].push_back(id);
			}

			for (const std::vector<int>& bucket : *buckets)
			{
				if (bucket.size() == sortedObjects.size())
				{
					return false;
				}
			}

			return true;
		}

		void PruneRecursive(const std::vector<int>& sortedObjects, int depth)
		{
			if (sortedObjects.size() <= PruneThreshold || depth >= MaxDepth)
			{
				CompleteBoxPruning(sortedObjects);
				return;
			}

			std::array<std::vector<int>, BucketCount> buckets;
			if (!SplitBuckets(sortedObjects, &buckets))
			{
				CompleteBoxPruning(sortedObjects);
				return;
			}

			for (int i = 0; i < BucketCount; ++i)
			{
				if (!buckets[i].empty())
				{
					PruneRecursive(buckets[i], depth + 1);
				}
			}

			const std::vector<int>& crossBucket = buckets[BucketCount - 1];
			if (!crossBucket.empty())
			{
				for (int i = 0; i < BucketCount - 1; ++i)
				{
					BipartiteBoxPruning(buckets[i], crossBucket);
				}
			}
		}

	private:
		const GeometryWorldStateSpan* m_States = nullptr;
		std::vector<OverlapPair>* m_Overlaps = nullptr;
		std::set<OverlapKey> m_UniquePairs;
	};

	class BroadPhaseMBPImplementation : public BroadPhase
	{
	public:
		virtual ~BroadPhaseMBPImplementation() {}

		virtual void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* overlaps) override final
		{
			overlaps->clear();
			m_States = &states;
			m_Overlaps = overlaps;
			m_UniquePairs.clear();

			if (states.size() < 2)
			{
				return;
			}

			Box3 sceneBounds;
			if (!BuildSceneBounds(&sceneBounds))
			{
				return;
			}

			const Vector3 sceneSize = sceneBounds.GetSize();
			const Vector3 step(sceneSize.x / (float)AxisDivisions, sceneSize.y / (float)AxisDivisions, sceneSize.z / (float)AxisDivisions);

			std::array<std::vector<int>, RegionCount> regions;
			for (int i = 0; i < (int)states.size(); ++i)
			{
				const Box3& box = states[i].WorldBounds;
				const int minX = AxisCell(box.Min.x, sceneBounds.Min.x, step.x);
				const int maxX = AxisCell(box.Max.x, sceneBounds.Min.x, step.x);
				const int minY = AxisCell(box.Min.y, sceneBounds.Min.y, step.y);
				const int maxY = AxisCell(box.Max.y, sceneBounds.Min.y, step.y);
				const int minZ = AxisCell(box.Min.z, sceneBounds.Min.z, step.z);
				const int maxZ = AxisCell(box.Max.z, sceneBounds.Min.z, step.z);

				for (int z = minZ; z <= maxZ; ++z)
				{
					for (int y = minY; y <= maxY; ++y)
					{
						for (int x = minX; x <= maxX; ++x)
						{
							regions[RegionIndex(x, y, z)].push_back(i);
						}
					}
				}
			}

			for (std::vector<int>& regionObjects : regions)
			{
				if (regionObjects.size() < 2)
				{
					continue;
				}

				SortByMinX(&regionObjects);
				CompleteBoxPruning(regionObjects);
			}
		}

	private:
		enum
		{
			AxisDivisions = 2,
			RegionCount = AxisDivisions * AxisDivisions * AxisDivisions,
		};

		bool OverlapsYZ(const Box3& box1, const Box3& box2) const
		{
			if (box1.Min.y > box2.Max.y || box2.Min.y > box1.Max.y)
			{
				return false;
			}

			if (box1.Min.z > box2.Max.z || box2.Min.z > box1.Max.z)
			{
				return false;
			}

			return true;
		}

		void SortByMinX(std::vector<int>* indices) const
		{
			std::sort(indices->begin(), indices->end(), [this](int lhs, int rhs)
				{
					const Box3& box1 = m_States->at(lhs).WorldBounds;
					const Box3& box2 = m_States->at(rhs).WorldBounds;
					if (box1.Min.x == box2.Min.x)
					{
						return lhs < rhs;
					}
					return box1.Min.x < box2.Min.x;
				});
		}

		void AddPair(int id1, int id2)
		{
			if (id1 == id2)
			{
				return;
			}

			if (id1 > id2)
			{
				std::swap(id1, id2);
			}

			const GeometryWorldState& state1 = m_States->at(id1);
			const GeometryWorldState& state2 = m_States->at(id2);
			if (!IsValidPair(state1, state2, m_Filter))
			{
				return;
			}

			const Box3& box1 = state1.WorldBounds;
			const Box3& box2 = state2.WorldBounds;
			if (!box1.Intersect(box2))
			{
				return;
			}

			const OverlapKey key = SAP::PackOverlapKey(id1, id2);
			if (!m_UniquePairs.insert(key).second)
			{
				return;
			}

			m_Overlaps->emplace_back(id1, id2);
		}

		void CompleteBoxPruning(const std::vector<int>& sortedObjects)
		{
			const size_t n = sortedObjects.size();
			for (size_t i = 0; i < n; ++i)
			{
				const int id1 = sortedObjects[i];
				const Box3& box1 = m_States->at(id1).WorldBounds;

				for (size_t j = i + 1; j < n; ++j)
				{
					const int id2 = sortedObjects[j];
					const Box3& box2 = m_States->at(id2).WorldBounds;
					if (box2.Min.x > box1.Max.x)
					{
						break;
					}

					if (OverlapsYZ(box1, box2))
					{
						AddPair(id1, id2);
					}
				}
			}
		}

		bool BuildSceneBounds(Box3* bounds) const
		{
			if (m_States->empty())
			{
				return false;
			}

			*bounds = m_States->at(0).WorldBounds;
			for (size_t i = 1; i < m_States->size(); ++i)
			{
				bounds->Encapsulate(m_States->at(i).WorldBounds);
			}
			return true;
		}

		static int ClampCell(int cell)
		{
			if (cell < 0)
			{
				return 0;
			}
			if (cell >= AxisDivisions)
			{
				return AxisDivisions - 1;
			}
			return cell;
		}

		static int AxisCell(float value, float origin, float step)
		{
			if (step <= std::numeric_limits<float>::epsilon())
			{
				return 0;
			}
			return ClampCell((int)std::floor((value - origin) / step));
		}

		static int RegionIndex(int x, int y, int z)
		{
			return x + y * AxisDivisions + z * AxisDivisions * AxisDivisions;
		}

	private:
		const GeometryWorldStateSpan* m_States = nullptr;
		std::vector<OverlapPair>* m_Overlaps = nullptr;
		std::set<OverlapKey> m_UniquePairs;
	};

	class BroadPhaseDynamicAABBImplementation : public BroadPhase
	{
	public:
		void CaptureState(PhysicsStateRecorder& state) override
		{
			state.Save(m_tree, m_Proxies, m_SyncId);
		}
		BroadPhaseDynamicAABBImplementation() {}
		virtual ~BroadPhaseDynamicAABBImplementation() {}

		virtual void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* overlaps) override final
		{
			overlaps->clear();
			if (states.empty())
			{
				ClearProxies();
				return;
			}

			SyncProxies(states);

			std::vector<void*> result;
			int n = (int)states.size();
			for (int i = 0; i < n; ++i)
			{
				const GeometryWorldState& state1 = states[i];
				Geometry* gi = state1.Geom;
				if (!IsMovingRigid(state1))
					continue;

				m_tree.Query(state1.WorldBounds, &result);
				for (int j = 0; j < (int)result.size(); ++j)
				{
					BroadPhaseProxy* proxy = GetProxyByIndex(DecodeBroadPhaseProxyId(result[j]));
					if (proxy == nullptr)
					{
						continue;
					}

					const int index2 = proxy->StateIndex;
					if (index2 < 0 || index2 >= n)
					{
						continue;
					}
					const GeometryWorldState& state2 = states[index2];
					if (index2 == i)
					{
						continue;
					}

					if (!IsValidPair(state1, state2, m_Filter))
					{
						continue;
					}

					if (IsMovingRigid(state2) && index2 < i)
					{
						continue;
					}

					if (!state1.WorldBounds.Intersect(state2.WorldBounds))
					{
						continue;
					}

					overlaps->emplace_back(std::min(i, index2), std::max(i, index2));
				}
			}
		}

	private:
		void ClearProxies()
		{
			m_tree.Clear();
			m_Proxies.clear();
		}

		BroadPhaseProxy* GetProxyByIndex(uint32_t Index)
		{
			if (Index >= m_Proxies.size() || !m_Proxies[Index].Active)
			{
				return nullptr;
			}
			return &m_Proxies[Index];
		}

		void SyncProxies(GeometryWorldStateSpan states)
		{
			++m_SyncId;

			for (int i = 0; i < (int)states.size(); ++i)
			{
				const GeometryWorldState& state = states[i];
				if (state.Geom == nullptr
					|| (!state.Geom->IsSimulationEnabled() && !state.Geom->IsTriggerEnabled() && !state.NonRigid))
				{
					continue;
				}

				const GeometryHandle handle = state.Handle.IsValid() ? state.Handle : GeometryHandle((uint32_t)i, 1);
				if (handle.Index >= m_Proxies.size())
				{
					m_Proxies.resize((size_t)handle.Index + 1);
				}

				BroadPhaseProxy& proxy = m_Proxies[handle.Index];
				if (proxy.Active && proxy.Handle.Generation != handle.Generation)
				{
					if (proxy.PrunerHandle >= 0)
					{
						m_tree.Remove(proxy.PrunerHandle);
					}
					proxy = BroadPhaseProxy();
				}

				const bool isNew = !proxy.Active || proxy.PrunerHandle < 0;
				const bool moved = isNew
					|| state.Moved
					|| !(proxy.WorldBounds == state.WorldBounds)
					|| proxy.MovingRigid != state.MovingRigid
					|| proxy.Version != state.Version;

				proxy.Handle = handle;
				proxy.WorldBounds = state.WorldBounds;
				proxy.Displacement = state.Displacement;
				proxy.Version = state.Version;
				proxy.FrameId = state.FrameId;
				proxy.SyncId = m_SyncId;
				proxy.StateIndex = i;
				proxy.Moved = moved;
				proxy.MovingRigid = state.MovingRigid;
				proxy.Active = true;

				if (isNew)
				{
					proxy.PrunerHandle = m_tree.Add(proxy.WorldBounds, EncodeBroadPhaseProxyId(handle.Index));
					continue;
				}

				if (moved)
				{
					m_tree.Widen(proxy.PrunerHandle, proxy.WorldBounds);
				}
			}

			for (BroadPhaseProxy& proxy : m_Proxies)
			{
				if (!proxy.Active || proxy.SyncId == m_SyncId)
				{
					continue;
				}

				if (proxy.PrunerHandle >= 0)
				{
					m_tree.Remove(proxy.PrunerHandle);
				}
				proxy = BroadPhaseProxy();
			}
		}

		DynamicAABBTree m_tree;
		std::vector<BroadPhaseProxy> m_Proxies;
		uint64_t m_SyncId = 0;
	};

	BroadPhase* BroadPhase::Create_SAP()
	{
		return new BroadPhaseSAPImplementation();
	}

	BroadPhase* BroadPhase::Create_ABP()
	{
		return new BroadPhaseABPImplementation();
	}

	BroadPhase* BroadPhase::Create_MBP()
	{
		return new BroadPhaseMBPImplementation();
	}

	BroadPhase* BroadPhase::Create_DynamicAABB()
	{
		return new BroadPhaseDynamicAABBImplementation();
	}

#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
	namespace
	{
		const char* SweepShader = R"(
			RWByteAddressBuffer Bounds : register(u0);
			RWByteAddressBuffer Rows : register(u1);
			RWByteAddressBuffer Pairs : register(u2);
			cbuffer Params : register(b0) { uint Count; uint Begin; uint End; uint Emit; };
			[numthreads(256, 1, 1)]
			void Sweep(uint3 id : SV_DispatchThreadID)
			{
				uint row = Begin + id.x;
				if (row >= End)
				{
					return;
				}
				float4 lo = asfloat(Bounds.Load4(32 * row));
				float4 hi = asfloat(Bounds.Load4(32 * row + 16));
				bool rowMoving = lo.w > 0.5f;
				uint offset = 0;
				if (Emit)
				{
					offset = Rows.Load(4 * id.x);
				}
				uint found = 0;
				for (uint other = row + 1; other < Count; ++other)
				{
					float4 b = asfloat(Bounds.Load4(32 * other));
					if (b.x > hi.x)
					{
						break;
					}
					if (!rowMoving && b.w <= 0.5f)
					{
						continue;
					}
					float4 t = asfloat(Bounds.Load4(32 * other + 16));
					if (all(b.yz <= hi.yz) && all(t.yz >= lo.yz))
					{
						if (Emit)
						{
							Pairs.Store(4 * (offset + found), other);
						}
						++found;
					}
				}
				if (!Emit)
				{
					Rows.Store(4 * id.x, found);
				}
			}
		)";
		class DirectComputeSweep final : public ShaderRigidSweep<DX11Compute::DX11Device, DX11Compute::Constants>
		{
		public:
			DirectComputeSweep() : ShaderRigidSweep(SweepShader) {}
			DX11Compute::DX11Device* GetDirectComputeDevice() override { return &m_Device; }
		};
	}
#endif
	namespace
	{
		class ComputeBroadPhase final : public BroadPhase
		{
		public:
			ComputeBroadPhase(SolverBackend backend, std::unique_ptr<RigidSweepDevice> device)
				: m_Backend(backend), m_Device(std::move(device)) {}
			SolverBackend GetBackend() const override { return m_Backend; }
			DX11Compute::DX11Device* GetComputeDevice() override { return m_Device->GetDirectComputeDevice(); }
			void ProduceOverlapsImpl(GeometryWorldStateSpan states, std::vector<OverlapPair>* pairs) override
			{
				pairs->clear();
				if (states.size() < 2)
				{
					return;
				}
				const size_t count = states.size();
				std::vector<int> order(count);
				std::iota(order.begin(), order.end(), 0);
				std::stable_sort(order.begin(), order.end(), [&](int a, int b)
				{
					return states[a].WorldBounds.Min.x < states[b].WorldBounds.Min.x;
				});
				struct PackedSweepBounds
				{
					float MinX, MinY, MinZ, Moving;
					float MaxX, MaxY, MaxZ, Padding;
				};
				static_assert(sizeof(PackedSweepBounds) == 32, "Packed sweep bounds layout mismatch");
				std::vector<PackedSweepBounds> bounds;
				bounds.reserve(count);
				for (int index : order)
				{
					const GeometryWorldState& state = states[index];
					bounds.push_back({
						state.WorldBounds.Min.x, state.WorldBounds.Min.y, state.WorldBounds.Min.z,
						state.MovingRigid ? 1.0f : 0.0f,
						state.WorldBounds.Max.x, state.WorldBounds.Max.y, state.WorldBounds.Max.z,
						0.0f
					});
				}
				std::vector<uint32_t> counts(count);
				m_Device->Count(&bounds.front().MinX, static_cast<uint32_t>(count), counts.data());
				// Compact consecutive sweep rows in bounded batches without losing dense overlaps.
				for (size_t first = 0; first < count;)
				{
					size_t last = first;
					uint32_t total = 0;
					std::vector<uint32_t> offsets;
					do
					{
						offsets.push_back(total);
						total += counts[last++];
					} while (last < count && total + counts[last] <= (1u << 20));
					if (total > 0)
					{
						std::vector<uint32_t> indices(total);
						m_Device->Emit(static_cast<uint32_t>(first), static_cast<uint32_t>(last - first),
							offsets.data(), total, indices.data());
						for (size_t row = first; row < last; ++row)
						{
							const int a = order[row];
							for (uint32_t k = 0; k < counts[row]; ++k)
							{
								const int b = order[indices[offsets[row - first] + k]];
								if (AllowsPair(states[a], states[b], m_Filter))
								{
									pairs->emplace_back(std::min(a, b), std::max(a, b));
								}
							}
						}
					}
					first = last;
				}
				std::sort(pairs->begin(), pairs->end(), [](const OverlapPair& a, const OverlapPair& b)
				{
					return a.index1 < b.index1 || (a.index1 == b.index1 && a.index2 < b.index2);
				});
			}
		private:
			SolverBackend m_Backend;
			std::unique_ptr<RigidSweepDevice> m_Device;
		};
	}

	BroadPhase* BroadPhase::Create_Compute(SolverBackend backend)
	{
		std::unique_ptr<RigidSweepDevice> device;
		switch (backend)
		{
#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
		case SolverBackend::ComputeShader:
			if (DX11Compute::QueryBackendInfo().Available)
			{
				device = std::make_unique<DirectComputeSweep>();
			}
			break;
#endif
#if defined(RIEMANN_ENABLE_CUDA)
		case SolverBackend::CUDA:
			device = CreateCUDARigidSweep();
			break;
#endif
#if defined(RIEMANN_ENABLE_METAL)
		case SolverBackend::Metal:
			device = CreateMetalRigidSweep();
			break;
#endif
		default:
			break;
		}
		return device ? new ComputeBroadPhase(backend, std::move(device)) : nullptr;
	}

	BroadPhase* BroadPhase::Create_Bruteforce()
	{
		return new BroadPhaseBruteforceImplementation();
	}

	BroadPhase* BroadPhase::Create_AllPairs()
	{
		return new BroadPhaseAllPairsImplementation();
	}
}
