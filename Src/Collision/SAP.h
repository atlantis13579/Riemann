#pragma once

#include <algorithm>
#include <map>
#include <set>
#include <vector>
#include "../Maths/Box3.h"

// Sweep and Prune (SAP) algorithm
// http://www.codercorner.com/SAP.pdf

namespace Riemann
{
	typedef uint64_t OverlapKey;

	static_assert(sizeof(OverlapKey) == 8, "sizeof OverlapKey is not valid");

	class SAP
	{
	public:
		class BoundingVolumeProxy
		{
		public:
			virtual ~BoundingVolumeProxy() = default;
			virtual int			GetBoundingVolumeCount() const = 0;
			virtual float* GetBoundingVolumeCoordinate(int bv_i, bool left, int axis) const = 0;
			virtual bool		Overlaps(int bv_i, int bv_j) const = 0;
			virtual uint64_t	CalculateBoundingVolumeHash() const = 0;
		};

		SAP(BoundingVolumeProxy* Proxy, const std::vector<int>& axis_list)
		{
			m_Proxy = Proxy;
			for (int axis : axis_list) {
				m_AxisList.push_back(axis);
			}
			m_Axis.resize(m_AxisList.size());
			m_Hash = Proxy->CalculateBoundingVolumeHash();
		}

		void Prune(std::set<OverlapKey>* overlaps)
		{
			if (overlaps == nullptr)
			{
				return;
			}
			overlaps->clear();
			if (m_Proxy == nullptr || m_AxisList.empty())
			{
				return;
			}

			for (size_t k = 0; k < m_AxisList.size(); ++k)
			{
				InitAxis((int)k, m_AxisList[k]);
				std::sort(m_Axis[k].begin(), m_Axis[k].end(), Less);
			}

			std::vector<int> active;
			const std::vector<SweepPoint>& primaryAxis = m_Axis[0];
			for (size_t idx = 0; idx < primaryAxis.size(); ++idx)
			{
				const SweepPoint& curr = primaryAxis[idx];
				const int curr_id = curr.id();
				if (curr.left())
				{
					for (size_t a = 0; a < active.size(); ++a)
					{
						const int active_id = active[a];
						bool allOverlap = true;
						for (size_t k = 1; k < m_AxisList.size(); ++k)
						{
							const int axis = m_AxisList[k];
							const float minCurr = *m_Proxy->GetBoundingVolumeCoordinate(curr_id, true, axis);
							const float maxCurr = *m_Proxy->GetBoundingVolumeCoordinate(curr_id, false, axis);
							const float minAct = *m_Proxy->GetBoundingVolumeCoordinate(active_id, true, axis);
							const float maxAct = *m_Proxy->GetBoundingVolumeCoordinate(active_id, false, axis);
							if (maxCurr < minAct || maxAct < minCurr)
							{
								allOverlap = false;
								break;
							}
						}
						if (allOverlap)
						{
							overlaps->insert(PackOverlapKey(curr_id, active_id));
						}
					}
					active.push_back(curr_id);
				}
				else
				{
					for (size_t a = 0; a < active.size(); ++a)
					{
						if (active[a] == curr_id)
						{
							active[a] = active.back();
							active.pop_back();
							break;
						}
					}
				}
			}
		}

		static OverlapKey PackOverlapKey(int id1, int id2)
		{
			if (id1 > id2)
			{
				const int t = id1;
				id1 = id2;
				id2 = t;
			}
			return ((OverlapKey)(uint32_t)id1 << 32) | (OverlapKey)(uint32_t)id2;
		}

		static void UnpackOverlapKey(OverlapKey key, int* id1, int* id2)
		{
			*id1 = (int)(key >> 32);
			*id2 = (int)(key & 0xFFFFFFFFu);
		}

	protected:

		struct SweepPoint
		{
			SweepPoint()
				: data(0)
				, pvalue(nullptr)
			{
			}
			SweepPoint(int id, bool left, float* pval)
			{
				data = left ? ((1u << 31) | ((uint32_t)id & 0x7FFFFFFFu)) : ((uint32_t)id & 0x7FFFFFFFu);
				pvalue = pval;
			}

			inline bool left() const
			{
				return (data & (1u << 31)) != 0u;
			}

			inline int id() const
			{
				return (int)(data & 0x7FFFFFFFu);
			}

			inline float value() const
			{
				return *pvalue;
			}

			uint32_t	data;
			float* pvalue;
		};

		static bool Less(const SweepPoint& A, const SweepPoint& B)
		{
			if (A.value() != B.value())
			{
				return A.value() < B.value();
			}
			if (A.left() != B.left())
			{
				return A.left();
			}
			return A.id() < B.id();
		}

		void InitAxis(int i, int axis)
		{
			std::vector<SweepPoint>& Axis = m_Axis[i];

			int nBV = m_Proxy->GetBoundingVolumeCount();
			Axis.resize(2 * nBV);

			for (int i = 0; i < nBV; ++i)
			{
				float* val1 = m_Proxy->GetBoundingVolumeCoordinate(i, true, axis);
				float* val2 = m_Proxy->GetBoundingVolumeCoordinate(i, false, axis);
				Axis[2 * i] = SweepPoint(i, true, val1);
				Axis[2 * i + 1] = SweepPoint(i, false, val2);
			}
		}

		static void PruneAxis(const std::vector<SweepPoint>& axis, std::map<OverlapKey, int>& overlaps_count, int filter)
		{
			std::set<int> active;

			for (const SweepPoint& curr : axis)
			{
				const int curr_id = curr.id();
				if (curr.left())
				{
					for (int active_id : active)
					{
						OverlapKey key = PackOverlapKey(curr_id, active_id);
						if (overlaps_count.find(key) == overlaps_count.end())
						{
							overlaps_count.emplace(key, filter);
						}
						else
						{
							overlaps_count[key] |= filter;
						}
					}

					active.insert(curr_id);
				}
				else
				{
					active.erase(curr_id);
				}
			}
		}

	protected:
		BoundingVolumeProxy* m_Proxy;
		std::vector<std::vector<SweepPoint>>	m_Axis;
		std::vector<int>						m_AxisList;
		uint64_t								m_Hash;
	};
}
