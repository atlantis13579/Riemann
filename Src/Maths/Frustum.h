#pragma once

#include "Box3.h"

namespace Maths
{
	class Frustum
	{
	private:
		enum FrustumSide
		{
			RIGHT = 0,
			LEFT = 1,
			BOTTOM = 2,
			TOP = 3,
			BACK = 4,
			FRONT = 5
		};

	public:
		void CalculateFrustum(const float projMat[16], const float modelView[16])
		{
			// Row-major column-vector convention: clip = projMat * modelView
			float clip[16];
			for (int i = 0; i < 4; ++i)
			{
				for (int j = 0; j < 4; ++j)
				{
					clip[i * 4 + j] =
						projMat[i * 4 + 0] * modelView[0 * 4 + j] +
						projMat[i * 4 + 1] * modelView[1 * 4 + j] +
						projMat[i * 4 + 2] * modelView[2 * 4 + j] +
						projMat[i * 4 + 3] * modelView[3 * 4 + j];
				}
			}

			m_Planes[RIGHT][0] = clip[12] - clip[0];
			m_Planes[RIGHT][1] = clip[13] - clip[1];
			m_Planes[RIGHT][2] = clip[14] - clip[2];
			m_Planes[RIGHT][3] = clip[15] - clip[3];
			NormalizePlane(m_Planes[RIGHT]);

			m_Planes[LEFT][0] = clip[12] + clip[0];
			m_Planes[LEFT][1] = clip[13] + clip[1];
			m_Planes[LEFT][2] = clip[14] + clip[2];
			m_Planes[LEFT][3] = clip[15] + clip[3];
			NormalizePlane(m_Planes[LEFT]);

			m_Planes[BOTTOM][0] = clip[12] + clip[4];
			m_Planes[BOTTOM][1] = clip[13] + clip[5];
			m_Planes[BOTTOM][2] = clip[14] + clip[6];
			m_Planes[BOTTOM][3] = clip[15] + clip[7];
			NormalizePlane(m_Planes[BOTTOM]);

			m_Planes[TOP][0] = clip[12] - clip[4];
			m_Planes[TOP][1] = clip[13] - clip[5];
			m_Planes[TOP][2] = clip[14] - clip[6];
			m_Planes[TOP][3] = clip[15] - clip[7];
			NormalizePlane(m_Planes[TOP]);

			m_Planes[BACK][0] = clip[12] - clip[8];
			m_Planes[BACK][1] = clip[13] - clip[9];
			m_Planes[BACK][2] = clip[14] - clip[10];
			m_Planes[BACK][3] = clip[15] - clip[11];
			NormalizePlane(m_Planes[BACK]);

			m_Planes[FRONT][0] = clip[12] + clip[8];
			m_Planes[FRONT][1] = clip[13] + clip[9];
			m_Planes[FRONT][2] = clip[14] + clip[10];
			m_Planes[FRONT][3] = clip[15] + clip[11];
			NormalizePlane(m_Planes[FRONT]);

			m_Points[0] = IntersectPlanes(m_Planes[LEFT], m_Planes[BOTTOM], m_Planes[FRONT]);
			m_Points[1] = IntersectPlanes(m_Planes[RIGHT], m_Planes[BOTTOM], m_Planes[FRONT]);
			m_Points[2] = IntersectPlanes(m_Planes[RIGHT], m_Planes[TOP], m_Planes[FRONT]);
			m_Points[3] = IntersectPlanes(m_Planes[LEFT], m_Planes[TOP], m_Planes[FRONT]);
			m_Points[4] = IntersectPlanes(m_Planes[LEFT], m_Planes[BOTTOM], m_Planes[BACK]);
			m_Points[5] = IntersectPlanes(m_Planes[RIGHT], m_Planes[BOTTOM], m_Planes[BACK]);
			m_Points[6] = IntersectPlanes(m_Planes[RIGHT], m_Planes[TOP], m_Planes[BACK]);
			m_Points[7] = IntersectPlanes(m_Planes[LEFT], m_Planes[TOP], m_Planes[BACK]);
		}

		bool FrustumIntersectAABB_Fast(const Vector3& mMin, const Vector3& mMax) const
		{
			for (int i = 0; i < 6; i++)
			{
				if (m_Planes[i][0] * mMin.x + m_Planes[i][1] * mMin.y + m_Planes[i][2] * mMin.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMax.x + m_Planes[i][1] * mMin.y + m_Planes[i][2] * mMin.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMin.x + m_Planes[i][1] * mMax.y + m_Planes[i][2] * mMin.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMax.x + m_Planes[i][1] * mMax.y + m_Planes[i][2] * mMin.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMin.x + m_Planes[i][1] * mMin.y + m_Planes[i][2] * mMax.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMax.x + m_Planes[i][1] * mMin.y + m_Planes[i][2] * mMax.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMin.x + m_Planes[i][1] * mMax.y + m_Planes[i][2] * mMax.z + m_Planes[i][3] > 0)
					continue;
				if (m_Planes[i][0] * mMax.x + m_Planes[i][1] * mMax.y + m_Planes[i][2] * mMax.z + m_Planes[i][3] > 0)
					continue;
				return false;
			}

			return true;
		}

		// https://iquilezles.org/articles/frustumcorrect/
		bool FrustumIntersectAABB(const Vector3& mMin, const Vector3& mMax) const
		{
			if (!FrustumIntersectAABB_Fast(mMin, mMax))
			{
				return false;
			}

			int out;
			out = 0;
			for (int i = 0; i < 8; i++)
			    out += ((m_Points[i].x > mMax.x) ? 1 : 0);
			if (out == 8)
			    return false;
			out = 0;
			for (int i = 0; i < 8; i++)
			    out += ((m_Points[i].x < mMin.x) ? 1 : 0);
			if (out == 8)
			    return false;
			out = 0;
			for (int i = 0; i < 8; i++)
			    out += ((m_Points[i].y > mMax.y) ? 1 : 0);
			if (out == 8)
			    return false;
			out = 0;
			for (int i = 0; i < 8; i++)
			    out += ((m_Points[i].y < mMin.y) ? 1 : 0);
			if (out == 8)
			    return false;
			out = 0;
			for (int i = 0; i < 8; i++)
			    out += ((m_Points[i].z > mMax.z) ? 1 : 0);
			if (out == 8)
			    return false;
			out = 0;
			for (int i = 0; i < 8; i++)
			    out += ((m_Points[i].z < mMin.z) ? 1 : 0);
			if (out == 8)
			    return false;

			return true;
		}

		bool PointInFrustum(const Vector3& vec) const
		{
			for (int i = 0; i < 6; i++)
			{
				if (m_Planes[i][0] * vec.x + m_Planes[i][1] * vec.y + m_Planes[i][2] * vec.z + m_Planes[i][3] <= 0)
				{
					return false;
				}
			}

			return true;
		}

	private:
		static void NormalizePlane(float plane[4])
		{
			const float magnitude = sqrtf(plane[0] * plane[0] + plane[1] * plane[1] + plane[2] * plane[2]);
			if (magnitude <= 1e-12f)
			{
				return;
			}
			const float inv = 1.0f / magnitude;
			plane[0] *= inv;
			plane[1] *= inv;
			plane[2] *= inv;
			plane[3] *= inv;
		}

		static Vector3 IntersectPlanes(const float plane1[4], const float plane2[4], const float plane3[4])
		{
			float det = plane1[0] * (plane2[1] * plane3[2] - plane2[2] * plane3[1]) -
						plane1[1] * (plane2[0] * plane3[2] - plane2[2] * plane3[0]) +
						plane1[2] * (plane2[0] * plane3[1] - plane2[1] * plane3[0]);

			if (fabsf(det) <= 1e-12f)
			{
				return Vector3::Zero();
			}

			const float inv_det = 1.0f / det;
			float x = -(plane1[3] * (plane2[1] * plane3[2] - plane2[2] * plane3[1]) -
						plane2[3] * (plane1[1] * plane3[2] - plane1[2] * plane3[1]) +
						plane3[3] * (plane1[1] * plane2[2] - plane1[2] * plane2[1])) * inv_det;

			float y = -(plane1[0] * (plane2[3] * plane3[2] - plane2[2] * plane3[3]) -
						plane2[0] * (plane1[3] * plane3[2] - plane1[2] * plane3[3]) +
						plane3[0] * (plane1[3] * plane2[2] - plane1[2] * plane2[3])) * inv_det;

			float z = -(plane1[0] * (plane2[1] * plane3[3] - plane2[3] * plane3[1]) -
						plane2[0] * (plane1[1] * plane3[3] - plane1[3] * plane3[1]) +
						plane3[0] * (plane1[1] * plane2[3] - plane1[3] * plane2[1])) * inv_det;

			return Vector3(x, y, z);
		}

		float	m_Planes[6][4];
		Vector3	m_Points[8];
	};
}

using Frustum = Maths::Frustum;