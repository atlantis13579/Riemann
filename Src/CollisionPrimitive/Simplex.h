#pragma once

#include <assert.h>
#include <cstring>
#include <float.h>
#include "../Maths/Vector3.h"
#include "MinkowskiSum.h"

namespace Riemann
{
	#define SIMPLEX1_EPS (1e-9f)
	#define SIMPLEX2_EPS (1e-9f)
	#define SIMPLEX3_EPS (1e-9f)
	#define SIMPLEX4_EPS (1e-9f)

	class Simplex
	{
	public:
		struct Vertex
		{
			Vector3	dir, pos;		// dir and position
			Vector3	p1, p2;			// witness support points on shape 1 and shape 2
		};
		Vertex			v[4];
		float			w[4];			// barycentric coordinate
		int				dimension;
		const GjkShape*	m_shape;

	public:
		Simplex()
		{
			Init(nullptr);
		}

		void Init(const GjkShape* _shape)
		{
			m_shape = _shape;
			dimension = 0;
			for (int i = 0; i < 4; ++i)
			{
				w[i] = 0.0f;
			}
		}

		Simplex& operator=(const Simplex& rhs)
		{
			memcpy((void*)this, &rhs, sizeof(Simplex));
			return *this;
		}

		const Vector3& LastPoint() const
		{
			return v[dimension - 1].pos;
		}

		void SetPoints(int n, Vector3 p[4])
		{
			dimension = n;
			for (int i = 0; i < n; ++i)
			{
				v[i].dir = Vector3::Zero();
				v[i].pos = p[i];
				v[i].p1 = p[i];
				v[i].p2 = Vector3::Zero();
			}
		}

		void AddPoint(const Vector3& dir)
		{
			assert(dimension <= 3);
			v[dimension].dir = dir.SafeUnit();
			if (v[dimension].dir.SquareLength() <= 0.0f)
			{
				v[dimension].dir = Vector3::UnitX();
			}
			v[dimension].pos = m_shape->Support(v[dimension].dir);
			v[dimension].p1 = m_shape->Support1(v[dimension].dir);
			v[dimension].p2 = m_shape->Support2(-v[dimension].dir);
			dimension++;
		}

		void RemovePoint()
		{
			dimension--;
			assert(dimension >= 1);
		}

		void Update(const int mask)
		{
			int new_dimension = 0;
			for (int i = 0; i < dimension; ++i)
			{
				if (mask & (1 << i))
				{
					v[new_dimension] = v[i];
					new_dimension++;
				}
			}
			dimension = new_dimension;
			return;
		}

		bool GetClosestToOrigin(Vector3& proj, unsigned int& mask)
		{
			switch (dimension)
			{
			case 4:
				return GetClosestToOrigin_Tetrahedral(v[0].pos, v[1].pos, v[2].pos, v[3].pos, proj, mask);
			case 3:
				return GetClosestToOrigin_Triangle(v[0].pos, v[1].pos, v[2].pos, proj, mask);
			case 2:
				return GetClosestToOrigin_Segment(v[0].pos, v[1].pos, proj, mask);
			case 1:
				return GetClosestToOrigin_Point(v[0].pos, proj, mask);
			default:
				assert(false);
				break;
			}
			return false;
		}

		bool EncloseOrigin()
		{
			if (EncloseOriginWithTolerance(1e-6f))
			{
				return true;
			}
			return EncloseOriginWithTolerance(2e-4f);
		}

	private:
		static bool OriginInsideTetrahedron(
			const Vector3& a,
			const Vector3& b,
			const Vector3& c,
			const Vector3& d,
			float planeTolerance)
		{
			const float det = ScalarTripleProduct(a - d, b - d, c - d);
			if (fabsf(det) <= SIMPLEX4_EPS)
			{
				return false;
			}

			const float signDet = det > 0.0f ? 1.0f : -1.0f;

			const Vector3 n0 = CrossProduct(c - d, b - d);
			const Vector3 n1 = CrossProduct(a - d, c - d);
			const Vector3 n2 = CrossProduct(b - d, a - d);
			const Vector3 n3 = CrossProduct(b - a, c - a);

			const float l0 = n0.Length();
			const float l1 = n1.Length();
			const float l2 = n2.Length();
			const float l3 = n3.Length();
			if (l0 <= SIMPLEX3_EPS || l1 <= SIMPLEX3_EPS || l2 <= SIMPLEX3_EPS || l3 <= SIMPLEX3_EPS)
			{
				return false;
			}

			const float d0 = -ScalarTripleProduct(d, b, c) * signDet;
			const float d1 = -ScalarTripleProduct(a, d, c) * signDet;
			const float d2 = -ScalarTripleProduct(a, b, d) * signDet;
			const float d3 = ScalarTripleProduct(a, b, c) * signDet;

			if (d0 < -planeTolerance * l0)
			{
				return false;
			}
			if (d1 < -planeTolerance * l1)
			{
				return false;
			}
			if (d2 < -planeTolerance * l2)
			{
				return false;
			}
			if (d3 < -planeTolerance * l3)
			{
				return false;
			}
			return true;
		}

		bool EncloseOriginWithTolerance(float planeTolerance)
		{
			switch (dimension)
			{
			case 1:
			{
				for (int i = 0; i < 3; ++i)
				{
					Vector3 axis = Vector3(0, 0, 0);
					axis[i] = 1.0f;
					AddPoint(axis);
					if (EncloseOriginWithTolerance(planeTolerance))
					{
						return true;
					}
					RemovePoint();
					AddPoint(-axis);
					if (EncloseOriginWithTolerance(planeTolerance))
					{
						return true;
					}
					RemovePoint();
				}
				break;
			}
			case 2:
			{
				const Vector3 d = v[1].pos - v[0].pos;
				for (int i = 0; i < 3; ++i)
				{
					Vector3 axis = Vector3(0, 0, 0);
					axis[i] = 1.0f;
					const Vector3 p = CrossProduct(d, axis);
					if (p.SquareLength() > SIMPLEX2_EPS)
					{
						AddPoint(p);
						if (EncloseOriginWithTolerance(planeTolerance))
						{
							return true;
						}
						RemovePoint();
						AddPoint(-p);
						if (EncloseOriginWithTolerance(planeTolerance))
						{
							return true;
						}
						RemovePoint();
					}
				}
				break;
			}
			case 3:
			{
				const Vector3 n = CrossProduct(v[1].pos - v[0].pos, v[2].pos - v[0].pos);
				if (n.SquareLength() > SIMPLEX3_EPS)
				{
					const float signedOffset = DotProduct(v[0].pos, n);
					const Vector3 firstDir = signedOffset > 0.0f ? -n : n;
					AddPoint(firstDir);
					if (EncloseOriginWithTolerance(planeTolerance))
					{
						return true;
					}
					RemovePoint();
					AddPoint(-firstDir);
					if (EncloseOriginWithTolerance(planeTolerance))
					{
						return true;
					}
					RemovePoint();
				}
				for (int i = 0; i < 3; ++i)
				{
					Vector3 axis = Vector3(0, 0, 0);
					axis[i] = 1.0f;
					AddPoint(axis);
					if (EncloseOriginWithTolerance(planeTolerance))
					{
						return true;
					}
					RemovePoint();
					AddPoint(-axis);
					if (EncloseOriginWithTolerance(planeTolerance))
					{
						return true;
					}
					RemovePoint();
				}
				break;
			}
			case 4:
			{
				if (OriginInsideTetrahedron(v[0].pos, v[1].pos, v[2].pos, v[3].pos, planeTolerance))
				{
					return true;
				}
				break;
			}
			}
			return false;
		}

		static bool GetClosestToOrigin_Point(const Vector3& a, Vector3& proj, unsigned int& mask)
		{
			proj = a;
			mask = 0b0001;
			return true;
		}

		static bool GetClosestToOrigin_Segment(const Vector3& a, const Vector3& b, Vector3& proj, unsigned int& mask)
		{
			const Vector3 d = b - a;
			const float l = d.SquareLength();
			if (l <= SIMPLEX2_EPS)
			{
				proj = a;
				mask = 0b0001;
				return true;
			}

			const float t = -DotProduct(a, d) / l;
			if (t >= 1.0f)
			{
				proj = b;
				mask = 0b0010;
			}
			else if (t <= 0.0f)
			{
				proj = a;
				mask = 0b0001;
			}
			else
			{
				proj = a + d * t;
				mask = 0b0011;
			}
			return true;
		}

		static bool GetClosestToOrigin_Triangle(const Vector3& a, const Vector3& b, const Vector3& c, Vector3& proj, unsigned int& mask)
		{
			const Vector3 v[] = { a, b, c };
			const Vector3 dl[] = { a - b, b - c, c - a };
			const Vector3 n = CrossProduct(dl[0], dl[1]);

			const float l = n.SquareLength();
			if (l <= SIMPLEX3_EPS)
			{
				Vector3 bestProj = a;
				unsigned int bestMask = 0b0001;
				float bestDistSq = a.SquareLength();
				for (int i = 0; i < 3; ++i)
				{
					const int j = (i + 1) % 3;
					Vector3 segProj;
					unsigned int segMask = 0;
					if (GetClosestToOrigin_Segment(v[i], v[j], segProj, segMask))
					{
						const float distSq = segProj.SquareLength();
						if (distSq < bestDistSq)
						{
							bestDistSq = distSq;
							bestProj = segProj;
							bestMask = ((segMask & 1u) ? (1u << i) : 0u) | ((segMask & 2u) ? (1u << j) : 0u);
						}
					}
				}
				proj = bestProj;
				mask = bestMask;
				return true;
			}

			Vector3 subpos;
			unsigned int submask = 0;
			float min_sqr_dist = FLT_MAX;
			for (int i = 0; i < 3; ++i)
			{
				const Vector3 ns = CrossProduct(dl[i], n);
				const float dp = DotProduct(v[i], ns);
				if (dp > 0.0f)
				{
					const int j = (i + 1) % 3;
					if (GetClosestToOrigin_Segment(v[i], v[j], subpos, submask) && subpos.SquareLength() < min_sqr_dist)
					{
						min_sqr_dist = subpos.SquareLength();
						proj = subpos;
						mask = ((submask & 1u) ? (1u << i) : 0u) + ((submask & 2u) ? (1u << j) : 0u);
					}
				}
			}
			if (min_sqr_dist == FLT_MAX)
			{
				const float signedProjLen = DotProduct(a, n) / l;
				proj = n * signedProjLen;
				mask = 0b0111;
			}
			return true;
		}

		static bool GetClosestToOrigin_Tetrahedral(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d, Vector3& proj, unsigned int& mask)
		{
			const Vector3* vt[] = { &a, &b, &c, &d };
			const Vector3 dl[] = { a - d, b - d, c - d };
			const Vector3 n = CrossProduct(b - c, a - b);
			const float vl = ScalarTripleProduct(dl[0], dl[1], dl[2]);
			const float dp = DotProduct(a, n);

			if (fabsf(vl) <= SIMPLEX4_EPS)
			{
				const int faces[4][3] = {
					{ 0, 1, 2 },
					{ 0, 1, 3 },
					{ 1, 2, 3 },
					{ 2, 0, 3 }
				};
				float bestSq = FLT_MAX;
				for (int f = 0; f < 4; ++f)
				{
					Vector3 triProj;
					unsigned int triMask = 0;
					if (GetClosestToOrigin_Triangle(*vt[faces[f][0]], *vt[faces[f][1]], *vt[faces[f][2]], triProj, triMask))
					{
						const float sq = triProj.SquareLength();
						if (sq < bestSq)
						{
							bestSq = sq;
							proj = triProj;
							mask = ((triMask & 1u) ? (1u << faces[f][0]) : 0u)
								| ((triMask & 2u) ? (1u << faces[f][1]) : 0u)
								| ((triMask & 4u) ? (1u << faces[f][2]) : 0u);
						}
					}
				}
				return bestSq < FLT_MAX;
			}

			Vector3 subpos;
			unsigned int submask = 0;
			float min_sqr_dist = FLT_MAX;
			if (vl * dp > 0.0f)
			{
				if (GetClosestToOrigin_Triangle(a, b, c, subpos, submask))
				{
					min_sqr_dist = subpos.SquareLength();
					proj = subpos;
					mask = submask & 0b0111u;
				}
			}
			for (int i = 0; i < 3; ++i)
			{
				const int j = (i + 1) % 3;
				const float s = vl * DotProduct(d, CrossProduct(dl[i], dl[j]));
				if (s > 0.0f)
				{
					if (GetClosestToOrigin_Triangle(*vt[i], *vt[j], d, subpos, submask) && subpos.SquareLength() < min_sqr_dist)
					{
						min_sqr_dist = subpos.SquareLength();
						proj = subpos;
						mask = ((submask & 1u) ? (1u << i) : 0u) + ((submask & 2u) ? (1u << j) : 0u) + ((submask & 4u) ? 8u : 0u);
					}
				}
			}
			if (min_sqr_dist == FLT_MAX)
			{
				proj = Vector3::Zero();
				mask = 0b1111;
			}
			return true;
		}
	};
}
