
#include "Spline.h"
#include "math.h"

#include "../Solver/NewtonRaphsonIteration.h"

namespace Riemann
{
	static float Combination(int n, int m)
	{
		static std::vector<std::vector<float>> cache;
		if (n < cache.size() && m < cache[n].size())
		{
			return cache[n][m];
		}
		int ret = 1;
		for (int i = 0; i < m; i++) {
			ret = ret * (n - i) / (i + 1);
		}
		return float(ret);
	}

	Vector3 Bezier::Calculate(const std::vector<Vector3>& control_points, float time)
	{
		if (control_points.empty())
		{
			return Vector3::Zero();
		}
		Vector3 pos(0.0f, 0.0f, 0.0f);
		const int n = (int)control_points.size() - 1;
		for (int i = 0; i <= n; ++i)
		{
			const Vector3& p = control_points[i];
			const float b0 = (n - i == 0) ? 1.0f : powf(1.0f - time, (float)(n - i));
			const float b1 = (i == 0) ? 1.0f : powf(time, (float)i);
			pos = pos + p * (b0 * b1 * Combination(n, i));
		}
		return pos;
	}

	Vector3 Bezier::Calculate(const Vector3& p0, const Vector3& p1, const Vector3& p2, float time)
	{
		Vector3 pos = p0 * ((1.0f - time) * (1.0f - time)) + p1 * ((1.0f - time) * time * 2.0f) + p2 * (time * time);
		return pos;
	}

	Vector3 Bezier::CalculateTangent(const std::vector<Vector3>& control_points, float time)
	{
		if (control_points.size() < 2)
		{
			return Vector3::Zero();
		}
		Vector3 pos(0.0f, 0.0f, 0.0f);
		const int n = (int)control_points.size() - 1;
		for (int i = 0; i <= n; ++i)
		{
			const Vector3& p = control_points[i];
			const float comb = Combination(n, i);
			float coeff = 0.0f;
			if (n - i > 0)
			{
				const float t1 = (n - i - 1 == 0) ? 1.0f : powf(1.0f - time, (float)(n - i - 1));
				const float t2 = (i == 0) ? 1.0f : powf(time, (float)i);
				coeff -= (float)(n - i) * t1 * t2 * comb;
			}
			if (i > 0)
			{
				const float t1 = (n - i == 0) ? 1.0f : powf(1.0f - time, (float)(n - i));
				const float t2 = (i - 1 == 0) ? 1.0f : powf(time, (float)(i - 1));
				coeff += (float)i * t1 * t2 * comb;
			}
			pos = pos + p * coeff;
		}
		return pos;
	}

	Vector3 Bezier::CalculateTangent(const Vector3& p0, const Vector3& p1, const Vector3& p2, float time)
	{
		Vector3 pos = p0 * (2.0f * time - 2.0f) + p1 * (2.0f - 4.0f * time) + p2 * (2.0f * time);
		return pos;
	}

	float CalculateSegmentLength(const std::vector<Vector3>& points)
	{
		if (points.size() < 2)
		{
			return 0.0f;
		}
		float sum = 0.0f;
		for (size_t i = 0; i < points.size() - 1; ++i)
		{
			float len = (points[i + 1] - points[i]).Length();
			sum += len;
		}
		return sum;
	}

	std::vector<Vector3>  Bezier::Interpolation(const std::vector<Vector3>& points, const Vector3& end, float delta)
	{
		if (points.size() < 2)
		{
			return points;
		}
		const Vector3& p0 = points.front();
		const Vector3& p1 = points.back();
		Vector3 p2 = p1 + (end - p1) * delta;

		Vector3 cross = (p0 - p1).Cross(p2 - p1);
		if (cross.SquareLength() < 1.0f)
		{
			return points;
		}

		// float oldLen = ::CalculateSegmentLength(points);
		// float curveLen = Bezier::CalculateLength(p0, p1, p2);
		// if (curveLen < oldLen)
		//	return points;

		std::vector<Vector3> interp;
		interp.push_back(points[0]);

		float time = 0.0f;
		for (size_t i = 0; i < points.size() - 1; ++i)
		{
			float len = (points[i + 1] - points[i]).Length();

			struct FCallable
			{
				const Vector3& p0;
				const Vector3& p1;
				Vector3& p2;
				std::vector<Vector3>& interp;
				size_t& i;
				float& len;

				float operator()(float t) const
				{
					Vector3 pos = Bezier::Calculate(p0, p1, p2, t);
					float dist = (pos - interp[i]).Length();
					return dist - len;
				}
			};
			FCallable f{p0, p1, p2, interp, i, len};

			// auto df = [&](float t) {
			//	Vector3 pos = Bezier::Calculate(p0, p1, p2, t);
			//	Vector3 dev = Bezier::CalculateTangent(p0, p1, p2, t);
			//	return 2.0f * pos.Dot(dev);
			// };

			float guess = time + 1.0f / points.size();
			time = NewtonRaphson::FindRoot(f, guess);
			time = std::max(0.0f, std::min(1.0f, time));

			Vector3 pos = Bezier::Calculate(p0, p1, p2, time);
			interp.push_back(pos);
		}

		// float newLen = ::CalculateSegmentLength(interp);

		return interp;
	}

	float Bezier::CalculateLength(const Vector3& p0, const Vector3& p1, const Vector3& p2)
	{
		const Vector3 a = p0 - 2.0f * p1 + p2;
		const Vector3 b = 2.0f * (p1 - p0);
		const float A = 4.0f * a.SquareLength();
		const float B = 4.0f * a.Dot(b);
		const float C = b.SquareLength();

		if (A > 1.0e-10f)
		{
			const float Sabc = 2.0f * sqrtf(std::max(0.0f, A + B + C));
			const float A_2 = sqrtf(A);
			const float A_32 = 2.0f * A * A_2;
			const float C_2 = 2.0f * sqrtf(std::max(0.0f, C));
			const float BA = B / A_2;
			const float denom = BA + C_2;
			const float numer = 2.0f * A_2 + BA + Sabc;
			const float disc = 4.0f * C * A - B * B;
			if (denom > 1.0e-6f && numer > 1.0e-6f && disc > 1.0e-8f * A * (C + 1.0f))
			{
				return (A_32 * Sabc +
					A_2 * B * (Sabc - C_2) +
					disc * logf(numer / denom)) / (4.0f * A_32);
			}
		}

		// Fallback composite Simpson quadrature for linear or collinear quadratic curves.
		const int kSubdivisions = 16;
		const float h = 1.0f / (float)kSubdivisions;
		float sum = Bezier::CalculateTangent(p0, p1, p2, 0.0f).Length() +
			Bezier::CalculateTangent(p0, p1, p2, 1.0f).Length();
		for (int k = 1; k < kSubdivisions; ++k)
		{
			const float weight = (k % 2 == 1) ? 4.0f : 2.0f;
			sum += weight * Bezier::CalculateTangent(p0, p1, p2, (float)k * h).Length();
		}
		return sum * (h / 3.0f);
	}

	// https://en.wikipedia.org/wiki/Cubic_Hermite_spline
	Vector3 CubicHermite::Calculate(const Vector3& p0, const Vector3& p1, const Vector3& t0, const Vector3& t1, float t)
	{
		float A = (2.0f * t * t * t - 3.0f * t * t + 1.0f);
		float B = (t * t * t - 2.0f * t * t + t);
		float C = (-2.0f * t * t * t + 3.0f * t * t);
		float D = (t * t * t - t * t);
		Vector3 Pos = A * p0 + B * t0 + C * p1 + D * t1;
		return Pos;
	}

	// https://en.wikipedia.org/wiki/Cubic_Hermite_spline#Catmull%E2%80%93Rom_spline
	Vector3 CatmullRom::Calculate(const Vector3& p0, const Vector3& p1, const Vector3& p2, const Vector3& p3, float t)
	{
		t = std::max(0.0f, std::min(t, 1.0f));
		Vector3 a = 2.0f * p1;
		Vector3 b = p2 - p0;
		Vector3 c = 2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3;
		Vector3 d = -p0 + 3.0f * p1 - 3.0f * p2 + p3;
		Vector3 Pos = 0.5f * (a + (b * t) + (c * t * t) + (d * t * t * t));
		return Pos;
	}

	// https://en.wikipedia.org/wiki/Curvature#General_expressions
	float CatmullRom::Curvature(const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d, float t)
	{
		float tt = t * t;
		// float dx = 3.0f * a.x * tt + 2.0f * b.x * t + c.x;
		// float ddx = 6.0f * a.x * t + 2.0f * b.x;
		// float dy = 3.0f * a.y * tt + 2.0f * b.y * t + c.y;
		// float ddy = 6.0f * a.y * t + 2.0f * b.y;
		// float dz = 3.0f * a.z * tt + 2.0f * b.z * t + c.z;
		// float ddz = 6.0f * a.z * t + 2.0f * b.z;
		// float curvature = sqrtf((ddz * dy - ddy * dz) * (ddz * dy - ddy * dz) +
		//						(ddx * dz - ddz * dx) * (ddx * dz - ddz * dx) +
		//						(ddy * dx - ddx * dy) * (ddy * dx - ddx * dy)) / powf(dx * dx + dy * dy + dz * dz, 1.5f);
		Vector3 DL = 3.0f * a * tt + 2.0f * b * t + c;
		Vector3 DDL = 6.0f * a * t + 2.0f * b;
		float curvature = (DL.Cross(DDL)).Length() / std::max(powf(DL.SquareLength(), 1.5f), 1e-6f);
		curvature = curvature < 1e-6f ? 0.0f : curvature;
		return curvature;
	}

	// https://qroph.github.io/2018/07/30/smooth-paths-using-catmull-rom-splines.html
	std::vector<SplineNode> CatmullRom::Smoothing(const std::vector<Vector3>& points, float dlen, float alpha, float tension)
	{
		std::vector<SplineNode> smoothed;
		if (points.size() == 0)
		{
			return smoothed;
		}
		else if (points.size() == 1)
		{
			smoothed.emplace_back(points[0], 0.0f);
			return smoothed;
		}

		const float safeDlen = dlen > 1.0e-6f ? dlen : 1.0e-6f;
		for (size_t i = 0; i < points.size() - 1; ++i)
		{
			Vector3 p0 = i == 0 ? 2.0f * points[0] - points[1] : points[i - 1];
			Vector3 p1 = points[i];
			Vector3 p2 = points[i + 1];
			Vector3 p3 = i == points.size() - 2 ? 2.0f * points[points.size() - 1] - points[points.size() - 2] : points[i + 2];

			const float segLen = (p1 - p2).Length();
			if (segLen <= 1.0e-8f)
			{
				continue;
			}

			float t01 = powf((p0 - p1).Length(), alpha);
			float t12 = powf(segLen, alpha);
			float t23 = powf((p2 - p3).Length(), alpha);

			Vector3 m1;
			if (t01 <= 1.0e-8f || (t01 + t12) <= 1.0e-8f)
			{
				m1 = (1.0f - tension) * (p2 - p1);
			}
			else
			{
				m1 = (1.0f - tension) *
					(p2 - p1 + t12 * ((p1 - p0) / t01 - (p2 - p0) / (t01 + t12)));
			}

			Vector3 m2;
			if (t23 <= 1.0e-8f || (t12 + t23) <= 1.0e-8f)
			{
				m2 = (1.0f - tension) * (p2 - p1);
			}
			else
			{
				m2 = (1.0f - tension) *
					(p2 - p1 + t12 * ((p3 - p2) / t23 - (p3 - p1) / (t12 + t23)));
			}

			Vector3 a = 2.0f * (p1 - p2) + m1 + m2;
			Vector3 b = -3.0f * (p1 - p2) - m1 - m1 - m2;
			Vector3 c = m1;
			Vector3 d = p1;

			int n = (int)(segLen / safeDlen + 0.5f);
			if (n < 1)
			{
				n = 1;
			}
			for (int step = 0; step < n; ++step)
			{
				float t = (float)step / (float)n;
				Vector3 point = a * t * t * t + b * t * t + c * t + d;
				float curvature = Curvature(a, b, c, d, t);
				smoothed.emplace_back(point, curvature);
			}
		}

		smoothed.emplace_back(points.back(), 0.0f);
		// return std::move(smoothed);
		return smoothed;
	}
}