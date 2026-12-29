
#include "EPAPenetration.h"
#include <algorithm>
#include <cmath>
#include "../Core/StaticList.h"
#include "../Core/StaticPool.h"

namespace Riemann
{
	// Expanding Polytope Algorithm
	// http://allenchou.net/2013/12/game-physics-contact-generation-epa/

	#define EPA_ACCURACY (0.0001f)
	#define EPA_PLANE_EPS (0.00001f)
	#define EPA_AREA_EPS (1e-12f)
	#define EPA_INSIDE_EPS (0.01f)
	#define EPA_MAX_VERTICES (128)
	#define EPA_MAX_FACES (EPA_MAX_VERTICES * 2)

	static void ComputeClosestPointOnTriangleToOrigin(
		const Vector3& a,
		const Vector3& b,
		const Vector3& c,
		Vector3& outClosest,
		float outWeights[3])
	{
		const Vector3 ab = b - a;
		const Vector3 ac = c - a;

		const float d1 = -DotProduct(ab, a);
		const float d2 = -DotProduct(ac, a);
		if (d1 <= 0.0f && d2 <= 0.0f)
		{
			outWeights[0] = 1.0f;
			outWeights[1] = 0.0f;
			outWeights[2] = 0.0f;
			outClosest = a;
			return;
		}

		const float d3 = -DotProduct(ab, b);
		const float d4 = -DotProduct(ac, b);
		if (d3 >= 0.0f && d4 <= d3)
		{
			outWeights[0] = 0.0f;
			outWeights[1] = 1.0f;
			outWeights[2] = 0.0f;
			outClosest = b;
			return;
		}

		const float vc = d1 * d4 - d3 * d2;
		if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
		{
			const float denom = d1 - d3;
			const float v = denom > 0.0f ? (d1 / denom) : 0.0f;
			outWeights[0] = 1.0f - v;
			outWeights[1] = v;
			outWeights[2] = 0.0f;
			outClosest = a + ab * v;
			return;
		}

		const float d5 = -DotProduct(ab, c);
		const float d6 = -DotProduct(ac, c);
		if (d6 >= 0.0f && d5 <= d6)
		{
			outWeights[0] = 0.0f;
			outWeights[1] = 0.0f;
			outWeights[2] = 1.0f;
			outClosest = c;
			return;
		}

		const float vb = d5 * d2 - d1 * d6;
		if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
		{
			const float denom = d2 - d6;
			const float w = denom > 0.0f ? (d2 / denom) : 0.0f;
			outWeights[0] = 1.0f - w;
			outWeights[1] = 0.0f;
			outWeights[2] = w;
			outClosest = a + ac * w;
			return;
		}

		const float va = d3 * d6 - d5 * d4;
		if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
		{
			const float denom = (d4 - d3) + (d5 - d6);
			const float w = denom > 0.0f ? ((d4 - d3) / denom) : 0.0f;
			outWeights[0] = 0.0f;
			outWeights[1] = 1.0f - w;
			outWeights[2] = w;
			outClosest = b + (c - b) * w;
			return;
		}

		const float sum = va + vb + vc;
		if (sum > 0.0f)
		{
			const float invDenom = 1.0f / sum;
			const float v = vb * invDenom;
			const float w = vc * invDenom;
			const float u = 1.0f - v - w;
			outWeights[0] = u;
			outWeights[1] = v;
			outWeights[2] = w;
			outClosest = a * u + b * v + c * w;
			return;
		}

		outWeights[0] = 1.0f;
		outWeights[1] = 0.0f;
		outWeights[2] = 0.0f;
		outClosest = a;
	}

	struct EpaFace
	{
		Vector3 normal;
		float planeDist;
		float dist;
		Vector3 closest;
		float weights[3];
		Simplex::Vertex* v[3];
		EpaFace* adjacent[3];
		EpaFace* next, * prev;
		uint8_t edge[3];
		uint8_t pass;

		static void Bind(EpaFace* fa, uint8_t ea, EpaFace* fb, uint8_t eb)
		{
			fa->edge[ea] = eb;
			fa->adjacent[ea] = fb;
			fb->edge[eb] = ea;
			fb->adjacent[eb] = fa;
		}
	};

	class PolytopeBuilder
	{
	public:
		struct Horizon
		{
			EpaFace* cf;
			EpaFace* ff;
			int nf;
			Horizon() : cf(nullptr), ff(nullptr), nf(0) {}
		};

		PolytopeBuilder()
		{
		}

		EpaFace* NewFace(Simplex::Vertex* a, Simplex::Vertex* b, Simplex::Vertex* c, EPA_status& result, bool forced)
		{
			if (m_face_pool.empty())
			{
				result = EPA_status::OutOfFaces;
				return nullptr;
			}

			EpaFace* face = m_face_pool.pop();
			m_poly.append(face);
			face->pass = 0;
			face->v[0] = a;
			face->v[1] = b;
			face->v[2] = c;
			face->normal = CrossProduct(b->pos - a->pos, c->pos - a->pos);

			const float l = face->normal.Length();
			if (l > EPA_AREA_EPS)
			{
				face->normal = face->normal * (1.0f / l);
				face->planeDist = DotProduct(a->pos, face->normal);
				ComputeClosestPointOnTriangleToOrigin(a->pos, b->pos, c->pos, face->closest, face->weights);
				face->dist = face->closest.Length();

				if (forced || face->planeDist >= -EPA_PLANE_EPS)
				{
					return face;
				}
				else
				{
					result = EPA_status::NonConvex;
				}
			}
			else
			{
				result = EPA_status::Degenerated;
			}

			m_poly.remove(face);
			m_face_pool.append(face);
			return nullptr;
		}

		bool Expand(uint8_t pass, Simplex::Vertex* w, EpaFace* f, uint8_t e, EPA_status& result, Horizon& horizon)
		{
			if (f->pass == pass)
			{
				return false;
			}

			const int e1 = (e + 1) % 3;
			if ((DotProduct(f->normal, w->pos) - f->planeDist) < -EPA_PLANE_EPS)
			{
				EpaFace* nf = NewFace(f->v[e1], f->v[e], w, result, false);
				if (nf)
				{
					EpaFace::Bind(nf, 0, f, e);
					if (horizon.cf)
					{
						EpaFace::Bind(horizon.cf, 1, nf, 2);
					}
					else
					{
						horizon.ff = nf;
					}
					horizon.cf = nf;
					++horizon.nf;
					return true;
				}
			}
			else
			{
				const int e2 = (e + 2) % 3;
				f->pass = pass;
				if (Expand(pass, w, f->adjacent[e1], f->edge[e1], result, horizon) &&
					Expand(pass, w, f->adjacent[e2], f->edge[e2], result, horizon))
				{
					m_poly.remove(f);
					m_face_pool.append(f);
					return true;
				}
			}
			return false;
		}

		EpaFace* FindClosestToOrigin()
		{
			EpaFace* closest = m_poly.back();
			float min_dist = closest->dist;
			for (EpaFace* f = closest->next; f; f = f->next)
			{
				if (f->dist < min_dist)
				{
					closest = f;
					min_dist = f->dist;
				}
			}
			return closest;
		}

		int NumFaces() const
		{
			return m_poly.size();
		}

		Simplex::Vertex* AddVertex()
		{
			return m_vertex_pool.get();
		}

		void Remove(EpaFace* f)
		{
			m_poly.remove(f);
			m_face_pool.append(f);
		}

	private:
		List<EpaFace>									m_poly;
		StaticList<EpaFace, EPA_MAX_FACES>				m_face_pool;
		StaticPool<Simplex::Vertex, EPA_MAX_VERTICES>	m_vertex_pool;
	};

	EPA_status EPAPenetration::Solve(const Simplex& _src)
	{
		result = _src;

		if (result.dimension > 1 && result.EncloseOrigin())
		{
			status = EPA_status::Valid;

			if (ScalarTripleProduct(result.v[0].pos - result.v[3].pos,
				result.v[1].pos - result.v[3].pos,
				result.v[2].pos - result.v[3].pos) < 0.0f)
			{
				std::swap(result.v[0], result.v[1]);
			}

			PolytopeBuilder polytope;
			EpaFace* tetra[] = { polytope.NewFace(&result.v[0], &result.v[1], &result.v[2], status, true),
								polytope.NewFace(&result.v[1], &result.v[0], &result.v[3], status, true),
								polytope.NewFace(&result.v[2], &result.v[1], &result.v[3], status, true),
								polytope.NewFace(&result.v[0], &result.v[2], &result.v[3], status, true) };

			if (polytope.NumFaces() == 4)
			{
				EpaFace* best = polytope.FindClosestToOrigin();
				EpaFace candidate = *best;
				uint8_t pass = 0;
				EpaFace::Bind(tetra[0], 0, tetra[1], 0);
				EpaFace::Bind(tetra[0], 1, tetra[2], 0);
				EpaFace::Bind(tetra[0], 2, tetra[3], 0);
				EpaFace::Bind(tetra[1], 1, tetra[3], 2);
				EpaFace::Bind(tetra[1], 2, tetra[2], 1);
				EpaFace::Bind(tetra[2], 2, tetra[3], 1);

				status = EPA_status::Valid;

				int iter = 0;
				const int kMaxIterations = 255;
				while (iter++ < kMaxIterations)
				{
					Simplex::Vertex* v = polytope.AddVertex();
					if (v == nullptr)
					{
						status = EPA_status::OutOfVertices;
						break;
					}

					best->pass = ++pass;

					v->dir = best->normal.Unit();
					v->pos = result.m_shape->Support(v->dir);
					v->p1 = result.m_shape->Support1(v->dir);
					v->p2 = result.m_shape->Support2(-v->dir);

					const float new_dist = DotProduct(best->normal, v->pos) - best->planeDist;
					if (new_dist <= EPA_ACCURACY)
					{
						candidate = *best;
						status = EPA_status::AccuraryReached;
						break;
					}

					PolytopeBuilder::Horizon horizon;
					bool valid = true;
					for (int j = 0; j < 3 && valid; ++j)
					{
						valid = valid && polytope.Expand(pass, v, best->adjacent[j], best->edge[j], status, horizon);
					}

					if (valid && horizon.nf >= 3)
					{
						EpaFace::Bind(horizon.cf, 1, horizon.ff, 2);
						polytope.Remove(best);
						best = polytope.FindClosestToOrigin();
						candidate = *best;
					}
					else
					{
						status = EPA_status::InvalidHull;
						break;
					}
				}

				Simplex::Vertex v[3] = { *candidate.v[0], *candidate.v[1], *candidate.v[2] };
				Vector3 closestPoint = Vector3::Zero();
				float clampedWeights[3] = { 1.0f, 0.0f, 0.0f };
				ComputeClosestPointOnTriangleToOrigin(v[0].pos, v[1].pos, v[2].pos, closestPoint, clampedWeights);

				const float closestLen = closestPoint.Length();
				if (closestLen > 1e-7f)
				{
					Vector3 dir = closestPoint * (1.0f / closestLen);
					if (DotProduct(dir, candidate.normal) < 0.0f)
					{
						dir = -dir;
					}
					penetration_normal = dir;
					penetration_depth = closestLen;
				}
				else
				{
					penetration_normal = candidate.normal;
					penetration_depth = std::max(0.0f, candidate.planeDist);
				}

				result.dimension = 3;
				result.v[0] = v[0];
				result.v[1] = v[1];
				result.v[2] = v[2];
				result.w[0] = clampedWeights[0];
				result.w[1] = clampedWeights[1];
				result.w[2] = clampedWeights[2];
				p1 = v[0].p1 * clampedWeights[0] + v[1].p1 * clampedWeights[1] + v[2].p1 * clampedWeights[2];
				p2 = v[0].p2 * clampedWeights[0] + v[1].p2 * clampedWeights[1] + v[2].p2 * clampedWeights[2];
				return status;
			}
		}

		status = EPA_status::FallBack;
		penetration_normal = result.m_shape->Center();
		const float nl = penetration_normal.Length();
		if (nl > 0.0f)
		{
			penetration_normal = penetration_normal * (1.0f / nl);
		}
		else
		{
			penetration_normal = Vector3(1, 0, 0);
		}
		penetration_depth = 0.0f;
		p1 = Vector3(0, 0, 0);
		p2 = Vector3(0, 0, 0);
		result.dimension = 1;
		result.w[0] = 1.0f;
		return status;
	}
}