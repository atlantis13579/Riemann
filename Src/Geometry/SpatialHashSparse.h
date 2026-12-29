#pragma once

#include <cfloat>
#include <cstdint>
#include <functional>
#include <math.h>
#include <vector>

#include "../Maths/Vector2.h"
#include "../Maths/Vector3.h"

namespace Riemann
{
	inline uint32_t hash_id_2d(int x, int y, int bucketSize)
	{
		if (bucketSize <= 0)
		{
			return 0;
		}
		const uint32_t h1 = 0x8da6b343u;
		const uint32_t h2 = 0xd8163841u;
		const uint32_t n = h1 * static_cast<uint32_t>(x) + h2 * static_cast<uint32_t>(y);
		return n % static_cast<uint32_t>(bucketSize);
	}

	template<class T>
	class SpatialHashSparse2
	{
	public:
		struct Element
		{
			Element(const Vector2& _pos, const T& _value, int _cx, int _cy)
				: pos(_pos), value(_value), cx(_cx), cy(_cy)
			{
			}
			Vector2	pos;
			T		value;
			int		cx;
			int		cy;
		};

		SpatialHashSparse2(float cellsize, int bucket_size)
		{
			const float safeCellSize = cellsize > 1.0e-8f ? cellsize : 1.0f;
			const int safeBucketSize = bucket_size > 0 ? bucket_size : 1;
			m_Origin = Vector2::Zero();
			m_CellSize = Vector2(safeCellSize, safeCellSize);
			m_InvCellSize = Vector2(1.0f) / m_CellSize;
			m_Buckets.resize((size_t)safeBucketSize);
		}

		~SpatialHashSparse2()
		{
			m_Buckets.clear();
		}

		int GetBucketSize() const
		{
			return (int)m_Buckets.size();
		}

		void Insert(const Vector2& pos, const T& val)
		{
			const int cx = static_cast<int>(floorf((pos.x - m_Origin.x) * m_InvCellSize.x));
			const int cy = static_cast<int>(floorf((pos.y - m_Origin.y) * m_InvCellSize.y));
			const uint32_t idx = hash_id_2d(cx, cy, GetBucketSize());
			m_Buckets[idx].emplace_back(pos, val, cx, cy);
		}

		bool Reomve(const Vector2& pos, const T& val)
		{
			const int cx = static_cast<int>(floorf((pos.x - m_Origin.x) * m_InvCellSize.x));
			const int cy = static_cast<int>(floorf((pos.y - m_Origin.y) * m_InvCellSize.y));
			const uint32_t idx = hash_id_2d(cx, cy, GetBucketSize());
			std::vector<Element>& bucket = m_Buckets[idx];
			for (size_t i = 0; i < bucket.size(); ++i)
			{
				if (bucket[i].cx == cx && bucket[i].cy == cy && bucket[i].value == val)
				{
					bucket[i] = bucket[bucket.size() - 1];
					bucket.pop_back();
					return true;
				}
			}
			return false;
		}

		bool Remove(const Vector2& pos, const T& val)
		{
			return Reomve(pos, val);
		}

		void AllIteration(std::function<void(const Vector2&, const T&)> func) const
		{
			for (size_t j = 0; j < m_Buckets.size(); ++j)
			{
				const std::vector<Element>& bucket = m_Buckets[j];
				for (size_t i = 0; i < bucket.size(); ++i)
				{
					const Element& e = bucket[i];
					func(e.pos, e.value);
				}
			}
		}

		void RangeIteration(const Vector2& center, float radius, std::function<void(const Vector2&, const T&)> func) const
		{
			if (m_Buckets.empty() || radius < 0.0f)
			{
				return;
			}
			const int x1 = static_cast<int>(floorf((center.x - radius - m_Origin.x) * m_InvCellSize.x));
			const int y1 = static_cast<int>(floorf((center.y - radius - m_Origin.y) * m_InvCellSize.y));
			const int x2 = static_cast<int>(floorf((center.x + radius - m_Origin.x) * m_InvCellSize.x));
			const int y2 = static_cast<int>(floorf((center.y + radius - m_Origin.y) * m_InvCellSize.y));
			const float radius2 = radius * radius;
			for (int x = x1; x <= x2; ++x)
			{
				for (int y = y1; y <= y2; ++y)
				{
					const uint32_t idx = hash_id_2d(x, y, GetBucketSize());
					const std::vector<Element>& bucket = m_Buckets[idx];
					for (size_t i = 0; i < bucket.size(); ++i)
					{
						const Element& e = bucket[i];
						if (e.cx != x || e.cy != y)
						{
							continue;
						}
						const float sqr = (e.pos - center).SquareLength();
						if (sqr <= radius2)
						{
							func(e.pos, e.value);
						}
					}
				}
			}
		}

		bool RangeQuery(const Vector2& center, float radius, std::vector<T>& Results) const
		{
			RangeIteration(center, radius,
				[&](const Vector2& pos, const T& value)
				{
					Results.push_back(value);
				}
			);
			return Results.size() > 0;
		}

		bool FindNearest(const Vector2& center, float radius, T& val)
		{
			float sqr_min = FLT_MAX;
			RangeIteration(center, radius,
				[&](const Vector2& pos, const T& value)
				{
					const float sqr = (pos - center).SquareLength();
					if (sqr < sqr_min)
					{
						sqr_min = sqr;
						val = value;
					}
				}
			);
			return sqr_min != FLT_MAX;
		}

		uint32_t ComputeHashBucketIndex2D(const Vector2& Pos) const
		{
			int x = (int)(floorf((Pos.x - m_Origin.x) * m_InvCellSize.x));
			int y = (int)(floorf((Pos.y - m_Origin.y) * m_InvCellSize.y));
			return hash_id_2d(x, y, GetBucketSize());
		}

	private:
		Vector2								m_Origin;
		Vector2								m_CellSize;
		Vector2								m_InvCellSize;
		std::vector<std::vector<Element>>	m_Buckets;
	};

	inline uint32_t hash_id_3d(int x, int y, int z, int bucketSize)
	{
		if (bucketSize <= 0)
		{
			return 0;
		}
		const uint32_t h1 = 0x8da6b343u;
		const uint32_t h2 = 0xd8163841u;
		const uint32_t h3 = 0xcb1ab31fu;
		const uint32_t n = h1 * static_cast<uint32_t>(x) + h2 * static_cast<uint32_t>(y) + h3 * static_cast<uint32_t>(z);
		return n % static_cast<uint32_t>(bucketSize);
	}

	template<typename T>
	class SpatialHashSparse3
	{
	public:
		struct Element
		{
			Element(const Vector3 &_pos, const T &_value, int _cx, int _cy, int _cz)
				: pos(_pos), value(_value), cx(_cx), cy(_cy), cz(_cz)
			{
			}
			Vector3	pos;
			T		value;
			int		cx;
			int		cy;
			int		cz;
		};

		SpatialHashSparse3(float cellsize, int bucket_size)
		{
			const float safeCellSize = cellsize > 1.0e-8f ? cellsize : 1.0f;
			const int safeBucketSize = bucket_size > 0 ? bucket_size : 1;
			m_Origin = Vector3::Zero();
			m_CellSize = Vector3(safeCellSize, safeCellSize, safeCellSize);
			m_InvCellSize = Vector3(1.0f) / m_CellSize;
			m_Buckets.resize((size_t)safeBucketSize);
		}

		~SpatialHashSparse3()
		{
			m_Buckets.clear();
		}

		inline int GetBucketSize() const
		{
			return (int)m_Buckets.size();
		}

		void Insert(const Vector3 &pos, const T& val)
		{
			const int cx = static_cast<int>(floorf((pos.x - m_Origin.x) * m_InvCellSize.x));
			const int cy = static_cast<int>(floorf((pos.y - m_Origin.y) * m_InvCellSize.y));
			const int cz = static_cast<int>(floorf((pos.z - m_Origin.z) * m_InvCellSize.z));
			const uint32_t idx = hash_id_3d(cx, cy, cz, GetBucketSize());
			m_Buckets[idx].emplace_back(pos, val, cx, cy, cz);
		}

		bool Reomve(const Vector3& pos, const T& val)
		{
			const int cx = static_cast<int>(floorf((pos.x - m_Origin.x) * m_InvCellSize.x));
			const int cy = static_cast<int>(floorf((pos.y - m_Origin.y) * m_InvCellSize.y));
			const int cz = static_cast<int>(floorf((pos.z - m_Origin.z) * m_InvCellSize.z));
			const uint32_t idx = hash_id_3d(cx, cy, cz, GetBucketSize());
			std::vector<Element> &bucket = m_Buckets[idx];
			for (size_t i = 0; i < bucket.size(); ++i)
			{
				if (bucket[i].cx == cx && bucket[i].cy == cy && bucket[i].cz == cz && bucket[i].value == val)
				{
					bucket[i] = bucket[bucket.size() - 1];
					bucket.pop_back();
					return true;
				}
			}
			return false;
		}

		bool Remove(const Vector3& pos, const T& val)
		{
			return Reomve(pos, val);
		}

		void AllIteration(std::function<void(const Vector3&, const T&)> func) const
		{
			for (size_t j = 0; j < m_Buckets.size(); ++j)
			{
				const std::vector<Element>& bucket = m_Buckets[j];
				for (size_t i = 0; i < bucket.size(); ++i)
				{
					const Element& e = bucket[i];
					func(e.pos, e.value);
				}
			}
		}

		void RangeIteration(const Vector3& center, float radius, std::function<void(const Vector3&, const T&)> func) const
		{
			if (m_Buckets.empty() || radius < 0.0f)
			{
				return;
			}
			const int x1 = static_cast<int>(floorf((center.x - radius - m_Origin.x) * m_InvCellSize.x));
			const int y1 = static_cast<int>(floorf((center.y - radius - m_Origin.y) * m_InvCellSize.y));
			const int z1 = static_cast<int>(floorf((center.z - radius - m_Origin.z) * m_InvCellSize.z));
			const int x2 = static_cast<int>(floorf((center.x + radius - m_Origin.x) * m_InvCellSize.x));
			const int y2 = static_cast<int>(floorf((center.y + radius - m_Origin.y) * m_InvCellSize.y));
			const int z2 = static_cast<int>(floorf((center.z + radius - m_Origin.z) * m_InvCellSize.z));
			const float radius2 = radius * radius;
			for (int x = x1; x <= x2; ++x)
			{
				for (int y = y1; y <= y2; ++y)
				{
					for (int z = z1; z <= z2; ++z)
					{
						const uint32_t idx = hash_id_3d(x, y, z, GetBucketSize());
						const std::vector<Element>& bucket = m_Buckets[idx];
						for (size_t i = 0; i < bucket.size(); ++i)
						{
							const Element& e = bucket[i];
							if (e.cx != x || e.cy != y || e.cz != z)
							{
								continue;
							}
							const float sqr = (e.pos - center).SquareLength();
							if (sqr <= radius2)
							{
								func(e.pos, e.value);
							}
						}
					}
				}
			}
		}

		bool RangeQuery(const Vector3& center, float radius, std::vector<T> &Results) const
		{
			RangeIteration(center, radius,
				[&](const Vector3& pos, const T& value)
				{
					Results.push_back(value);
				}
			);
			return Results.size() > 0;
		}

		bool FindNearest(const Vector3& center, float radius, T &val)
		{
			float sqr_min = FLT_MAX;
			RangeIteration(center, radius,
				[&](const Vector3& pos, const T& value)
				{
					const float sqr = (pos - center).SquareLength();
					if (sqr < sqr_min)
					{
						sqr_min = sqr;
						val = value;
					}
				}
			);
			return sqr_min != FLT_MAX;
		}

		uint32_t ComputeHashBucketIndex3D(const Vector3& Pos) const
		{
			int x = (int)(floorf((Pos.x - m_Origin.x) * m_InvCellSize.x));
			int y = (int)(floorf((Pos.y - m_Origin.y) * m_InvCellSize.y));
			int z = (int)(floorf((Pos.z - m_Origin.z) * m_InvCellSize.z));
			return hash_id_3d(x, y, z, GetBucketSize());
		}

	private:
		Vector3								m_Origin;
		Vector3								m_CellSize;
		Vector3								m_InvCellSize;
		std::vector<std::vector<Element>>	m_Buckets;
	};
}
