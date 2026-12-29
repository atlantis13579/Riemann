#pragma once

#include <float.h>
#include "MinkowskiSum.h"
#include "Simplex.h"

namespace Riemann
{
	enum class GJK_status
	{
		NotIntersect,
		Intersect,
		Failed
	};

	#define GJK_MAX_ITERATIONS		(128)
	#define GJK_ACCURACY			(0.0001f)
	#define GJK_MIN_DISTANCE		(0.0001f)
	#define GJK_DUPLICATED_EPS		(0.0001f)

	// Gilbert–Johnson–Keerthi algorithm
	// http://allenchou.net/2013/12/game-physics-collision-detection-gjk/
	// https://en.wikipedia.org/wiki/Gilbert%E2%80%93Johnson%E2%80%93Keerthi_distance_algorithm
	class GJKIntersection
	{
	public:
		Simplex			result;
		float			distance;
		Vector3			closest;

		GJK_status Solve(const GjkShape* shape)
		{
			Vector3 InitGuess = shape->Center();

			distance = -1.0f;
			closest = Vector3::Zero();
			result.Init(shape);
			result.AddPoint(InitGuess.SquareLength() > 0.0f ? InitGuess : -Vector3::UnitX());
			Vector3 v = result.v[0].pos;

			int nlastp = 0;
			Vector3 lastp[4] = { v, v, v, v };

			const int maxIterations = GJK_MAX_ITERATIONS;
			float max_acc = 0.0f;
			bool terminated = false;
			for (int iter = 0; iter < maxIterations; ++iter)
			{
				distance = v.Length();
				closest = v;
				if (distance < GJK_MIN_DISTANCE)
				{
					return GJK_status::Intersect;
				}

				result.AddPoint(-v);

				const Vector3& p = result.LastPoint();
				if (CheckDuplicated(lastp, p))
				{
					terminated = true;
					break;
				}
				else
				{
					nlastp = (nlastp + 1) & 3;
					lastp[nlastp] = p;
				}

				const float acc = DotProduct(v, p) / distance;
				max_acc = acc > max_acc ? acc : max_acc;

				// Exceed accuracy, stop searching
				if (distance - max_acc <= GJK_ACCURACY * distance)
				{
					terminated = true;
					break;
				}

				unsigned int mask = 0;
				const float prev_sq_length = v.SquareLength();
				if (!result.GetClosestToOrigin(v, mask))
				{
					terminated = true;
					break;
				}

				const float sq_length = v.SquareLength();
				if (mask == 0b1111 || sq_length <= GJK_MIN_DISTANCE * GJK_MIN_DISTANCE)
				{
					result.Update(mask);
					distance = sqrtf(sq_length);
					closest = v;
					return GJK_status::Intersect;
				}

				if (sq_length >= prev_sq_length)
				{
					terminated = true;
					break;
				}

				result.Update(mask);
			}

			return terminated ? GJK_status::NotIntersect : GJK_status::Failed;
		}

		template<class Shape1, class Shape2>
		GJK_status Solve(const Shape1* shape1, const Shape2* shape2)
		{
			MinkowskiSum<Shape1, Shape2> sum(shape1, shape2);
			GJK_status status = Solve(&sum);
			return status;
		}

	private:
		static bool CheckDuplicated(Vector3 lastp[4], const Vector3& p)
		{
			const float epsSq = GJK_DUPLICATED_EPS * GJK_DUPLICATED_EPS;
			for (int i = 0; i < 4; ++i)
			{
				const Vector3 diff = p - lastp[i];
				if (diff.SquareLength() < epsSq)
				{
					return true;
				}
			}
			return false;
		}
	};

	class GJKClosestDistance
	{
	public:
		static float Solve(GjkShape* Shape)
		{
			GJKIntersection gjk;
			GJK_status status = gjk.Solve(Shape);

			if (status == GJK_status::NotIntersect)
			{
				return gjk.distance;
			}
			if (status == GJK_status::Intersect)
			{
				return -1.0f;
			}
			return FLT_MAX;
		}
	};

	// Ray Casting against General Convex Objects with Application to Continuous Collision Detection
	// http://dtecta.com/papers/jgt04raycast.pdf
	class GJKRaycast
	{
	public:
		float	time;
		Vector3	normal;
		Vector3 position;

		GJK_status Solve(const Vector3& Origin, const Vector3& Direction, const GjkShape* shape)
		{
			time = FLT_MAX;
			normal = Vector3::Zero();
			position = Vector3::Zero();
			Vector3		mY[4];
			Vector3		mP[4];
			int			dimension = 0;
			Simplex		result;
			const float max_t = FLT_MAX;

			float ht = 0.0f;
			Vector3 x = Origin;
			Vector3 v = x - shape->Center();
			if (v.SquareLength() <= 1e-12f)
			{
				v = -Direction.SafeUnit();
				if (v.SquareLength() <= 1e-12f)
				{
					v = Vector3::UnitX();
				}
			}
			Vector3 lastNormal = -Direction.SafeUnit();
			if (lastNormal.SquareLength() <= 1e-12f)
			{
				lastNormal = v.SafeUnit();
			}
			bool allow_restart = false;

			const int maxIterations = GJK_MAX_ITERATIONS;
			bool terminated = false;
			for (int iter = 0; iter < maxIterations; ++iter)
			{
				const Vector3 p = shape->Support(v);
				const Vector3 w = x - p;

				const float vw = v.Dot(w);

				bool advanced = false;
				if (vw > 0.0f)
				{
					const float vr = v.Dot(Direction);
					if (vr >= 0.0f)
					{
						terminated = true;
						break;
					}

					const float delta = vw / vr;
					const float nextHt = ht - delta;
					if (!std::isfinite(nextHt) || nextHt >= max_t)
					{
						terminated = true;
						break;
					}
					ht = nextHt;
					lastNormal = v;
					advanced = true;

					x = Origin + ht * Direction;

					// We allow rebuilding the simplex once after x changes because the simplex was built
					// for another x and numerical round off builds up as you keep adding points to an
					// existing simplex
					allow_restart = true;
				}

				if (dimension == 4)
				{
					mP[3] = p;
				}
				else
				{
					mP[dimension++] = p;
				}

				for (int i = 0; i < dimension; ++i)
				{
					mY[i] = x - mP[i];
				}

				result.SetPoints(dimension, mY);

				const float prev_sq_length = (advanced || iter == 0) ? FLT_MAX : v.SquareLength();
				unsigned int mask = 0;
				if (!result.GetClosestToOrigin(v, mask))
				{
					if (!allow_restart)
					{
						terminated = true;
						break;
					}

					allow_restart = false;
					mP[0] = p;
					dimension = 1;
					v = x - p;
					if (v.SquareLength() <= GJK_MIN_DISTANCE * GJK_MIN_DISTANCE)
					{
						time = ht;
						position = x;
						normal = lastNormal.SafeUnit();
						return GJK_status::Intersect;
					}
					continue;
				}

				const float sq_length = v.SquareLength();
				if (mask == 0b1111 || sq_length <= GJK_MIN_DISTANCE * GJK_MIN_DISTANCE)
				{
					time = ht;
					position = x;
					normal = lastNormal.SafeUnit();
					return GJK_status::Intersect;
				}

				if (sq_length >= prev_sq_length)
				{
					if (allow_restart)
					{
						allow_restart = false;
						mP[0] = p;
						dimension = 1;
						v = x - p;
						if (v.SquareLength() <= GJK_MIN_DISTANCE * GJK_MIN_DISTANCE)
						{
							time = ht;
							position = x;
							normal = lastNormal.SafeUnit();
							return GJK_status::Intersect;
						}
						continue;
					}
					terminated = true;
					break;
				}

				result.Update(mask);
				int newDimension = 0;
				for (int i = 0; i < dimension; ++i)
				{
					if (mask & (1u << i))
					{
						mP[newDimension++] = mP[i];
					}
				}
				dimension = newDimension;
			}

			return terminated ? GJK_status::NotIntersect : GJK_status::Failed;
		}
	};

	class GJKShapecast
	{
	public:
		template<class CastShape, class Shape>
		bool Solve(const Vector3& Direction, const CastShape* cast_shape, const Shape* shape, Vector3* p, Vector3* n, float* t)
		{
			MinkowskiSum<Shape, CastShape> sum(shape, cast_shape);
			GJKRaycast gjk;
			const GJK_status status = gjk.Solve(Vector3::Zero(), Direction, &sum);
			if (status == GJK_status::Intersect)
			{
				if (t != nullptr)
				{
					*t = gjk.time;
				}
				if (n != nullptr)
				{
					*n = gjk.normal;
				}
				if (p != nullptr)
				{
					*p = gjk.position;
				}
				return true;
			}
			return false;
		}
	};
}
