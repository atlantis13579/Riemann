#pragma once

#include <algorithm>
#include <vector>

#include "../Maths/Vector3.h"

namespace Riemann
{
	class KDTree
	{
	public:
		KDTree()
		{
			m_offset = 0;
			m_root = -1;
			m_size = 0;
		}

		~KDTree()
		{
		}

		void Build(const std::vector<Vector3>& vB, int vpNum, float eps)
		{
			if (vpNum <= 0 || vB.empty())
			{
				m_vb.clear();
				m_nodes.clear();
				m_size = 0;
				m_offset = 0;
				m_root = -1;
				return;
			}
			const int clampedCount = std::min(vpNum, (int)vB.size());
			m_vb = vB;
			m_size = clampedCount;
			m_offset = 0;
			std::vector<int> indices((size_t)clampedCount);
			for (int i = 0; i < clampedCount; ++i)
			{
				indices[i] = i;
			}
			m_nodes.assign((size_t)clampedCount, Node());
			m_root = _Build(indices.data(), 0, m_size, 0, eps);
		}

		void Query(const Vector3& center, float radius, std::vector<int>& v_hit) const
		{
			if (m_root < 0 || m_size <= 0 || m_nodes.empty() || radius < 0.0f)
			{
				return;
			}
			_Query(m_root, center, radius * radius, v_hit);
		}

		Vector3 FindNearest_Bruteforce(const Vector3 &center)
		{
			float min_sqr = FLT_MAX;
			int idx = -1;
			for (size_t i = 0; i < m_vb.size(); ++i)
			{
				const float sqr = (center - m_vb[i]).SquareLength();
				if (sqr < min_sqr)
				{
					min_sqr = sqr;
					idx = (int)i;
				}
			}

			if (idx >= 0)
			{
				return m_vb[idx];
			}

			// should never comes here
			return center;
		}

	private:
		void _Query(int node, const Vector3& center, float sqr_radius, std::vector<int>& v_hit) const
		{
			const Vector3 closest = center.Max(m_nodes[node].minBound).Min(m_nodes[node].maxBound);
			if ((closest - center).SquareLength() > sqr_radius)
			{
				return;
			}
			int vIndex = m_nodes[node].index;

			if ((m_vb[vIndex] - center).SquareLength() <= sqr_radius)
			{
				v_hit.push_back(vIndex);
			}

			if (m_nodes[node].left != -1)
			{
				_Query(m_nodes[node].left, center, sqr_radius, v_hit);
			}

			if (m_nodes[node].right != -1)
			{
				_Query(m_nodes[node].right, center, sqr_radius, v_hit);
			}
		}


		struct Vector3Cmp
		{
			int Dim;
			Vector3* vB;
			Vector3Cmp(int _D, Vector3* _vB)
			{
				this->Dim = _D;
				this->vB = _vB;
			}
			bool operator()(int vp1, int vp2) const
			{
				if (Dim == 0)
				{
					return vB[vp1].x < vB[vp2].x;
				}
				else if (Dim == 1)
				{
					return vB[vp1].y < vB[vp2].y;
				}
				return vB[vp1].z < vB[vp2].z;
			}
		};

		int _Build(int* indices, int l, int r, int dim, float eps)
		{
			if (l >= r)
			{
				return -1;
			}
			int mid = (l + r) >> 1;
			std::nth_element(indices + l, indices + mid, indices + r, Vector3Cmp(dim, m_vb.data()));
			int tIndex = m_offset;
			++m_offset;
			int midIndex = indices[mid];
			m_nodes[tIndex].index = midIndex;
			m_nodes[tIndex].dim = dim;
			m_nodes[tIndex].maxBound = m_vb[midIndex] + eps;
			m_nodes[tIndex].minBound = m_vb[midIndex] - eps;
			m_nodes[tIndex].left = _Build(indices, l, mid, (dim + 1) % 3, eps);
			if (m_nodes[tIndex].left != -1)
			{
				m_nodes[tIndex].maxBound = ElementMax(m_nodes[m_nodes[tIndex].left].maxBound, m_nodes[tIndex].maxBound);
				m_nodes[tIndex].minBound = ElementMin(m_nodes[m_nodes[tIndex].left].minBound, m_nodes[tIndex].minBound);
			}
			m_nodes[tIndex].right = _Build(indices, mid + 1, r, (dim + 1) % 3, eps);
			if (m_nodes[tIndex].right != -1)
			{
				m_nodes[tIndex].maxBound = ElementMax(m_nodes[m_nodes[tIndex].right].maxBound, m_nodes[tIndex].maxBound);
				m_nodes[tIndex].minBound = ElementMin(m_nodes[m_nodes[tIndex].right].minBound, m_nodes[tIndex].minBound);
			}
			return tIndex;
		}

		static inline Vector3 ElementMax(const Vector3& v1, const Vector3& v2) { return v1.Max(v2); }
		static inline Vector3 ElementMin(const Vector3& v1, const Vector3& v2) { return v1.Min(v2); }

		struct Node
		{
			int index;
			int left;
			int right;
			Vector3 minBound;
			Vector3 maxBound;
			int dim;
			Node()
			{
				index = -1;
				left = -1;
				right = -1;
				minBound = Vector3::Zero();
				maxBound = Vector3::Zero();
				dim = 0;
			}
		};

		std::vector<Node> m_nodes;
		std::vector<Vector3> m_vb;
		int m_offset;
		int m_size;
		int m_root;
	};

}