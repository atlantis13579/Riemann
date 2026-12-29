#include "Polygon3.h"
#include "../CollisionPrimitive/Triangle3.h"

namespace Riemann
{
#define POLY_STACK_SIZE		64

	float TriangleArea3D(const Vector3& A, const Vector3& B, const Vector3& C)
	{
		float cx = (B.y - A.y) * (C.z - A.z) - (C.y - A.y) * (B.z - A.z);
		float cy = (B.z - A.z) * (C.x - A.x) - (C.z - A.z) * (B.x - A.x);
		float cz = (B.x - A.x) * (C.y - A.y) - (C.x - A.x) * (B.y - A.y);
		return 0.5f * sqrtf(cx * cx + cy * cy + cz * cz);
	}

	float PolygonArea3D(const Vector3* polygon, int nvert)
	{
		if (polygon == nullptr || nvert < 3)
		{
			return 0.0f;
		}

		float area = 0.0f;
		for (int i = 1; i < nvert - 1; ++i)
		{
			area += TriangleArea3D(polygon[0], polygon[i], polygon[i + 1]);
		}
		return area;
	}

	void ClipPolygonByPlane3D(const Vector3* polygon, int n, const Vector3& Origin, const Vector3& Normal, Vector3* clipped, int* nc)
	{
		if (nc == nullptr)
		{
			return;
		}
		*nc = 0;
		if (polygon == nullptr || clipped == nullptr || n <= 0)
		{
			return;
		}

		const float kPlaneEps = 1.0e-6f;
		Vector3 e1 = polygon[n - 1];
		float prev_proj = (Origin - e1).Dot(Normal);

		for (int j = 0; j < n; ++j)
		{
			const Vector3& e2 = polygon[j];
			const float curr_proj = (Origin - e2).Dot(Normal);
			const bool prev_strict_in = prev_proj < -kPlaneEps;
			const bool prev_strict_out = prev_proj > kPlaneEps;
			const bool cur_strict_in = curr_proj < -kPlaneEps;
			const bool cur_strict_out = curr_proj > kPlaneEps;

			if ((prev_strict_in && cur_strict_out) || (prev_strict_out && cur_strict_in))
			{
				const Vector3 e12 = e2 - e1;
				const float d = e12.Dot(Normal);
				if (fabsf(d) > 1.0e-12f && *nc < POLY_STACK_SIZE)
				{
					clipped[(*nc)++] = e1 + (prev_proj / d) * e12;
				}
			}

			if (!cur_strict_out && *nc < POLY_STACK_SIZE)
			{
				clipped[(*nc)++] = e2;
			}

			prev_proj = curr_proj;
			e1 = e2;
		}
	}

	void ClipPolygonByProjectPolygon3D(const Vector3* polygon, int n1, const Vector3* polyProj, int n2, const Vector3& projNormal, Vector3* clipped, int* nc)
	{
		Vector3 tmp[2][POLY_STACK_SIZE];
		int ntmp[2] = { 0 };
		int idx = 0;

		*nc = 0;

		const Vector3* src = nullptr;
		Vector3* dst = nullptr;
		int* nsrc = nullptr, * ndst = nullptr;

		for (int i = 0; i < n2; ++i)
		{
			Vector3 clip_e1 = polyProj[i];
			Vector3 clip_e2 = polyProj[(i + 1) % n2];
			Vector3 clip_normal = projNormal.Cross(clip_e2 - clip_e1);

			if (i == 0)
			{
				src = polygon;
				nsrc = &n1;
			}
			else
			{
				src = tmp[idx];
				nsrc = &ntmp[idx];
			}

			idx = 1 - idx;

			if (i == n2 - 1)
			{
				dst = clipped;
				ndst = nc;
			}
			else
			{
				dst = tmp[idx];
				ndst = &ntmp[idx];
			}

			ClipPolygonByPlane3D(src, *nsrc, clip_e1, clip_normal, dst, ndst);

			if (*ndst < 3)
			{
				*nc = 0;
				break;
			}
		}
	}

	void ClipPolygonByProjectSegment3D(const Vector3* polygon, int n, const Vector3& P0,
		const Vector3& P1, const Vector3& Normal, Vector3* clipped, int* nc)
	{
		if (nc == nullptr)
		{
			return;
		}
		*nc = 0;
		if (polygon == nullptr || clipped == nullptr || n < 3)
		{
			return;
		}

		Vector3 edge = P1 - P0;
		Vector3 edge_normal = Normal.Cross(edge);
		Vector3 polygon_normal = (polygon[2] - polygon[0]).Cross(polygon[1] - polygon[0]);
		float sqr_dist = polygon_normal.SquareLength();
		if (sqr_dist <= 1.0e-12f)
		{
			return;
		}
		Vector3 v1 = P0 + polygon_normal.Dot(polygon[0] - P0) * polygon_normal / sqr_dist;
		Vector3 v2 = P1 + polygon_normal.Dot(polygon[0] - P1) * polygon_normal / sqr_dist;
		Vector3 v12 = v2 - v1;
		float v12_sqr_dist = v12.SquareLength();
		if (v12_sqr_dist <= 1.0e-12f)
		{
			return;
		}

		Vector3 e1 = polygon[n - 1];
		float prev_proj = (P0 - e1).Dot(edge_normal);
		bool prev_inside = prev_proj < 0.0f;

		float min_proj = FLT_MAX;
		float max_proj = -FLT_MAX;

		for (int j = 0; j < n; ++j)
		{
			Vector3 e2 = polygon[j];
			float curr_proj = (P0 - e2).Dot(edge_normal);
			bool cur_inside = curr_proj < 0.0f;
			if (cur_inside != prev_inside)
			{
				Vector3 e12 = e2 - e1;
				float d = e12.Dot(edge_normal);
				if (fabsf(d) > 1.0e-12f && *nc < POLY_STACK_SIZE)
				{
					Vector3 clipped_point = e1 + (prev_proj / d) * e12;
					float projection = (clipped_point - v1).Dot(v12);
					min_proj = std::min(min_proj, projection);
					max_proj = std::max(max_proj, projection);
					if (projection < 0.0f)
					{
						clipped[(*nc)++] = v1;
					}
					else if (projection > v12_sqr_dist)
					{
						clipped[(*nc)++] = v2;
					}
					else
					{
						clipped[(*nc)++] = clipped_point;
					}
				}
			}

			prev_proj = curr_proj;
			prev_inside = cur_inside;
			e1 = e2;
		}

		if (max_proj < 0.0f || min_proj > v12_sqr_dist)
		{
			*nc = 0;
		}
	}

	void ClipPolygonByAABB3D(const Vector3* polygon, int n, const Vector3& Min, const Vector3& Max, Vector3* clipped, int* nc)
	{
		Vector3 tmp[2][POLY_STACK_SIZE];
		int ntmp[2] = { 0 };
		int idx = 0;

		*nc = 0;

		const Vector3* src = nullptr;
		Vector3* dst = nullptr;
		int* nsrc = nullptr, * ndst = nullptr;

		for (int axis = 0; axis < 3; ++axis)
		{
			for (int side = 0; side < 2; ++side)
			{
				Vector3 origin = Vector3::Zero(), normal = Vector3::Zero();
				if (side == 0)
				{
					normal[axis] = 1.0f;
					origin[axis] = Min[axis];
				}
				else
				{
					normal[axis] = -1.0f;
					origin[axis] = Max[axis];
				}

				if (idx == 0)
				{
					src = polygon;
					nsrc = &n;
				}
				else
				{
					src = tmp[idx & 1];
					nsrc = &ntmp[idx & 1];
				}

				idx++;

				if (idx == 6)
				{
					dst = clipped;
					ndst = nc;
				}
				else
				{
					dst = tmp[idx & 1];
					ndst = &ntmp[idx & 1];
				}

				ClipPolygonByPlane3D(src, *nsrc, origin, normal, dst, ndst);
				if (*ndst < 3)
				{
					*nc = 0;
					return;
				}
			}
		}

	}

	bool ClipPolygonAgainPolygon3D(const Vector3* poly1, int n1, const Vector3* poly2, int n2, const Vector3& proj_normal,
		float maxsqrDistFactor, Vector3* clipped1, int* c1, Vector3* clipped2, int* c2)
	{

	    if (c1)
		*c1 = 0;
	    if (c2)
		*c2 = 0;

	    if (n1 < 2 || n2 < 3)
		return false;

	    Vector3 clipped_face[POLY_STACK_SIZE];
	    int nc = 0;

	    if (n1 >= 3)
	    {
		ClipPolygonByProjectPolygon3D(poly2, n2, poly1, n1, proj_normal, clipped_face, &nc);
	    }
		else if (n1 == 2)
		{
			ClipPolygonByProjectSegment3D(poly2, n2, poly1[0], poly1[1], proj_normal, clipped_face, &nc);
		}

		Vector3 plane_origin = poly1[0];
		Vector3 plane_normal;
		Vector3 e = poly1[1] - plane_origin;
		if (n1 >= 3)
		{
			plane_normal = e.Cross(poly1[2] - plane_origin);
		}
		else
		{
			plane_normal = e.Cross(proj_normal).Cross(e);
		}

		bool succ = false;
		const float sqr_dist = plane_normal.SquareLength();
		if (sqr_dist > 0.0f)
		{
			for (int i = 0; i < nc; ++i)
			{
				const Vector3& p2 = clipped_face[i];
				const float dist = (p2 - plane_origin).Dot(plane_normal);
				if (dist <= 0.0f || dist * dist < maxsqrDistFactor * sqr_dist)
				{
					Vector3 p1 = p2 - (dist / sqr_dist) * plane_normal;
					if (clipped1 && c1)
						clipped1[(*c1)++] = p1;
					if (clipped2 && c2)
						clipped2[(*c2)++] = p2;
					succ = true;
				}
			}
		}

		return succ;
	}

	bool IsConvexQuadrilateral(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		Vector3 bda = CrossProduct(d - b, a - b);
		Vector3 bdc = CrossProduct(d - b, c - b);
		if (DotProduct(bda, bdc) >= 0.0f)
			return false;
		Vector3 acd = CrossProduct(c - a, d - a);
		Vector3 acb = CrossProduct(c - a, b - a);
		return DotProduct(acd, acb) < 0.0f;
	}

	static bool PointOutsideOfPlane(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c)
	{
		return (p - a).Dot((b - a).Cross(c - a)) >= 0.0f; // [AP AB AC] >= 0
	}

	Vector3 ClosestPtTetrahedronToPoint(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d)
	{
		Vector3 closestPt = p;
		float min_dist = FLT_MAX;
		if (PointOutsideOfPlane(p, a, b, c))
		{
			const Vector3 q = Triangle3::ClosestPointOnTriangleToPoint(p, a, b, c);
			const float dist = DotProduct(q - p, q - p);
			if (dist < min_dist)
			{
				min_dist = dist;
				closestPt = q;
			}
		}

		if (PointOutsideOfPlane(p, a, c, d))
		{
			const Vector3 q = Triangle3::ClosestPointOnTriangleToPoint(p, a, c, d);
			const float dist = DotProduct(q - p, q - p);
			if (dist < min_dist)
			{
				min_dist = dist;
				closestPt = q;
			}
		}

		if (PointOutsideOfPlane(p, a, d, b))
		{
			const Vector3 q = Triangle3::ClosestPointOnTriangleToPoint(p, a, d, b);
			const float dist = DotProduct(q - p, q - p);
			if (dist < min_dist)
			{
				min_dist = dist;
				closestPt = q;
			}
		}

		if (PointOutsideOfPlane(p, b, d, c))
		{
			const Vector3 q = Triangle3::ClosestPointOnTriangleToPoint(p, b, d, c);
			const float dist = DotProduct(q - p, q - p);
			if (dist < min_dist)
			{
				min_dist = dist;
				closestPt = q;
			}
		}
		return closestPt;
	}
}