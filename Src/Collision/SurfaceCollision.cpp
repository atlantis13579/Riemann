#include "SurfaceCollision.h"
#include "GeometryObject.h"
#include "../CollisionPrimitive/AxisAlignedBox3.h"
#include "../CollisionPrimitive/Capsule3.h"
#include "../CollisionPrimitive/ConvexMesh.h"
#include "../CollisionPrimitive/Sphere3.h"
#include "../CollisionPrimitive/TriangleMesh.h"
#include "../RigidBodyDynamics/RigidBody.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <vector>

namespace Riemann
{
	/* Surface features are convex sets with one, two or three vertices: points,
	   edges and filled triangles. The same barycentric witness supports cloth
	   vertex/face and edge/edge contacts, rigid mesh faces, soft-body boundaries,
	   and rounded primitives. A sphere is a point with added thickness; a capsule
	   is a segment with added thickness. Triangle/capsule distance must include
	   segment/face intersection, not just distances from triangle vertices.

	   Closest-feature queries enumerate boundary candidates plus admissible face
	   or interior-edge candidates. Exact degeneracy reduces to edges or points.
	   Relative coordinates keep world translation out of the witness calculation.
	   The squared cross product gives the parallel-segment determinant directly.
	   A separating plane through the support features bounds the error of a
	   single-precision witness. Ambiguous contacts promote the inputs
	   to double before coordinate differences or trajectory interpolation.

	   Sweep assumes LINEAR vertex trajectories over a normalized interval [0,1].
	   For any barycentric pair, relative displacement is a convex combination of
	   vertex-pair displacements. Their maximum length bounds the rate at which
	   feature distance can decrease. Advancing less than (distance-thickness)/rate
	   therefore cannot step across first contact. This also handles coplanar and
	   grazing paths without relying on a sign change of the oriented volume.
	   DistanceTolerance + RelativeTolerance*featureSize is a numerical contact
	   skin. It scales with feature dimensions, not world translation or speed.

	   A normal points from B to A; barycentric weights reconstruct the witnesses
	   at Time and later distribute equal/opposite contact impulses. Coincident
	   witnesses have no unique normal. A caller's previous normal takes priority;
	   otherwise face/edge orientation and relative motion choose a deterministic
	   fallback. Initial intersecting surfaces still need an application policy for
	   which side should separate; CCD cannot recover an unknown previous ordering.

	   A finite work budget cannot prove every grazing query. On exhaustion or
	   arithmetic stagnation we return Conservative=true at the last tested safe
	   time, rather than silently report no collision. Callers must either refine
	   that interval or restrict its motion to Time; a distant witness is not an
	   ordinary penetration contact. Iterations makes this fallback observable.
	   Rigid rotation must be sampled with a conservative angular envelope or split
	   into bounded arcs by its adapter; linear endpoint chords alone are not CCD
	   for a rotating rigid body. This layer deliberately owns no bodies or solver.

	   References: Ericson, "Real-Time Collision Detection" (2005), closest-point
	   feature regions; Bridson, Fedkiw and Anderson, "Robust Treatment of Collisions,
	   Contact and Friction for Cloth Animation" (2002), vertex/face and edge/edge
	   events; conservative advancement via a Lipschitz bound on distance. */
	namespace
	{
		using DVector = Maths::TVector3<double>;
		template <typename Scalar> Maths::TVector3<Scalar> Coordinates(const Vector3& v)
		{
			return Maths::TVector3<Scalar>(v.x, v.y, v.z);
		}
		template <typename Scalar> Vector3 ToFloat(const Maths::TVector3<Scalar>& v)
		{
			return Vector3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
		}
		bool Finite(const Vector3& V)
		{
			return std::isfinite(V.x) && std::isfinite(V.y) && std::isfinite(V.z);
		}
		void Validate(const Vector3* Points, int Count)
		{
			if (!Points || Count < 1 || Count > 3)
			{
				throw std::invalid_argument("Surface feature must contain one to three vertices");
			}
			for (int I = 0; I < Count; ++I)
			{
				if (!Finite(Points[I]))
				{
					throw std::invalid_argument("Non-finite surface vertex");
				}
			}
		}
		template <typename Scalar> struct FeatureDistance
		{
			using Vec = Maths::TVector3<Scalar>;
			static Scalar ClampUnit(Scalar X)
			{
				return std::max(Scalar(0), std::min(Scalar(1), X));
			}
			static Vec UnitWeight(int I)
			{
				Vec W(0);
				W[I] = 1;
				return W;
			}
			static Vec Weighted(const Vec* P, const Vec& W)
			{
				return P[0] * W.x + P[1] * W.y + P[2] * W.z;
			}
			struct Witness
			{
				Vec A = Vec(0), B = Vec(0), WeightsA = Vec(0), WeightsB = Vec(0);
				Scalar SquareDistance = std::numeric_limits<Scalar>::infinity();
			};
			static void Consider(Witness& Best, const Vec& A, const Vec& B, const Vec& WA, const Vec& WB)
			{
				const Vec difference = A - B;
				const Scalar SquareDistance = difference.SquareLength();
				const Vec previous = Best.A - Best.B;
				// Large normal gaps can round equal while the tangential error differs.
				if (SquareDistance < Best.SquareDistance || (SquareDistance == Best.SquareDistance &&
					(difference - previous).Dot(difference + previous) < 0))
				{
					Best.A = A;
					Best.B = B;
					Best.WeightsA = WA;
					Best.WeightsB = WB;
					Best.SquareDistance = SquareDistance;
				}
			}
			static Witness Swapped(const Witness& W)
			{
				Witness R = W;
				std::swap(R.A, R.B);
				std::swap(R.WeightsA, R.WeightsB);
				return R;
			}
			static Scalar SegmentParameter(const Vec& P, const Vec& A, const Vec& B)
			{
				const Vec Edge = B - A;
				const Scalar SquareLength = Edge.SquareLength();
				return SquareLength > 0 ? ClampUnit((P - A).Dot(Edge) / SquareLength) : 0;
			}
			static bool FaceWeights(const Vec& P, const Vec* Triangle, Vec& Weights)
			{
				const Vec U = Triangle[1] - Triangle[0], V = Triangle[2] - Triangle[0], N = U.Cross(V),
						  Offset = P - Triangle[0];
				const Scalar Denominator = N.SquareLength();
				if (!(Denominator > 0))
				{
					return false;
				}
				const Scalar B = Offset.Cross(V).Dot(N) / Denominator, C = U.Cross(Offset).Dot(N) / Denominator;
				Weights = Vec(1 - B - C, B, C);
				return Weights.x >= 0 && B >= 0 && C >= 0;
			}
			static Witness PointTriangle(const Vec& P, const Vec* Triangle)
			{
				Witness Best;
				for (int I = 0; I < 3; ++I)
				{
					const int J = (I + 1) % 3;
					const Scalar T = SegmentParameter(P, Triangle[I], Triangle[J]);
					const Vec Weights = UnitWeight(I) * (1 - T) + UnitWeight(J) * T;
					Consider(Best, P, Weighted(Triangle, Weights), UnitWeight(0), Weights);
				}
				Vec Weights;
				if (FaceWeights(P, Triangle, Weights))
				{
					Consider(Best, P, Weighted(Triangle, Weights), UnitWeight(0), Weights);
				}
				return Best;
			}
			static Witness SegmentSegment(const Vec* A, const Vec* B)
			{
				Witness Best;
				const Vec U = A[1] - A[0], V = B[1] - B[0];
				for (int I = 0; I < 2; ++I)
				{
					const Scalar T = SegmentParameter(A[I], B[0], B[1]);
					Consider(Best, A[I], B[0] + V * T, UnitWeight(I), Vec(1 - T, T, 0));
					const Scalar S = SegmentParameter(B[I], A[0], A[1]);
					Consider(Best, A[0] + U * S, B[I], Vec(1 - S, S, 0), UnitWeight(I));
				}
				const Vec Cross = U.Cross(V), Offset = B[0] - A[0];
				const Scalar Denominator = Cross.SquareLength();
				if (Denominator > 0)
				{
					const Scalar S = Offset.Cross(V).Dot(Cross) / Denominator, T = Offset.Cross(U).Dot(Cross) / Denominator;
					if (S >= 0 && S <= 1 && T >= 0 && T <= 1)
					{
						Consider(Best, A[0] + U * S, B[0] + V * T, Vec(1 - S, S, 0), Vec(1 - T, T, 0));
					}
				}
				return Best;
			}
			static Witness SegmentTriangle(const Vec* Segment, const Vec* Triangle)
			{
				Witness Best;
				for (int I = 0; I < 2; ++I)
				{
					Witness W = PointTriangle(Segment[I], Triangle);
					Consider(Best, W.A, W.B, UnitWeight(I), W.WeightsB);
				}
				for (int I = 0; I < 3; ++I)
				{
					const int J = (I + 1) % 3;
					const Vec Edge[2] = {Triangle[I], Triangle[J]};
					const Witness W = SegmentSegment(Segment, Edge);
					Consider(Best, W.A, W.B, W.WeightsA, UnitWeight(I) * W.WeightsB.x + UnitWeight(J) * W.WeightsB.y);
				}
				const Vec Normal = (Triangle[1] - Triangle[0]).Cross(Triangle[2] - Triangle[0]),
						  Direction = Segment[1] - Segment[0];
				const Scalar Denominator = Direction.Dot(Normal);
				if (Denominator != 0)
				{
					const Scalar T = (Triangle[0] - Segment[0]).Dot(Normal) / Denominator;
					Vec Weights;
					const Vec Point = Segment[0] + Direction * T;
					if (T >= 0 && T <= 1 && FaceWeights(Point, Triangle, Weights))
					{
						Consider(Best, Point, Point, Vec(1 - T, T, 0), Weights);
					}
				}
				return Best;
			}
			static Witness Closest(const Vec* A, int CountA, const Vec* B, int CountB)
			{
				if (CountA > CountB)
				{
					return Swapped(Closest(B, CountB, A, CountA));
				}
				if (CountA == 1)
				{
					if (CountB == 3)
					{
						return PointTriangle(A[0], B);
					}
					Witness Best;
					const Scalar T = CountB == 2 ? SegmentParameter(A[0], B[0], B[1]) : 0;
					Consider(Best, A[0], CountB == 2 ? B[0] + (B[1] - B[0]) * T : B[0], UnitWeight(0), Vec(1 - T, T, 0));
					return Best;
				}
				if (CountA == 2)
				{
					return CountB == 2 ? SegmentSegment(A, B) : SegmentTriangle(A, B);
				}
				Witness Best;
				for (int I = 0; I < 3; ++I)
				{
					const int J = (I + 1) % 3;
					const Vec EdgeA[2] = {A[I], A[J]}, EdgeB[2] = {B[I], B[J]};
					Witness W = SegmentTriangle(EdgeA, B);
					Consider(Best, W.A, W.B, UnitWeight(I) * W.WeightsA.x + UnitWeight(J) * W.WeightsA.y, W.WeightsB);
					W = SegmentTriangle(EdgeB, A);
					Consider(Best, W.B, W.A, W.WeightsB, UnitWeight(I) * W.WeightsA.x + UnitWeight(J) * W.WeightsA.y);
				}
				return Best;
			}
			static SurfaceContact ContactFrom(const Witness& W)
			{
				SurfaceContact Contact;
				Contact.PointA = ToFloat(W.A);
				Contact.PointB = ToFloat(W.B);
				Contact.WeightsA = ToFloat(W.WeightsA);
				Contact.WeightsB = ToFloat(W.WeightsB);
				Contact.Distance = std::sqrt(W.SquareDistance);
				if (Contact.Distance > 0)
				{
					Contact.Normal = ToFloat((W.A - W.B) / static_cast<Scalar>(Contact.Distance));
				}
				return Contact;
			}
		};
		using PreciseFeatures = FeatureDistance<double>;
		using FloatFeatures = FeatureDistance<float>;

		float MaxComponent(const Vector3& v)
		{
			return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
		}

		bool InFloatRange(float extent)
		{
			// The segment and face denominators contain fourth powers of feature lengths.
			return extent >= 1.0e-8f && extent <= 1.0e8f;
		}

		bool PreservesEdges(const Vector3* points, const Vector3* local, int count)
		{
			for (int i = 0; i < count; ++i)
			{
				for (int j = 0; j < i; ++j)
				{
					const Vector3 edge = points[i] - points[j];
					const Vector3 rounded = local[i] - local[j];
					if (MaxComponent(rounded - edge) > 4.0f * std::numeric_limits<float>::epsilon() * MaxComponent(edge))
					{
						return false;
					}
				}
			}
			return true;
		}

		Vector3 WorldWitness(const Vector3* points, int count, const Vector3& weights)
		{
			int anchor = 0;
			for (int i = 1; i < count; ++i)
			{
				if (weights[i] > weights[anchor])
				{
					anchor = i;
				}
			}
			Vector3 offset = Vector3::Zero();
			for (int i = 0; i < count; ++i)
			{
				offset += (points[i] - points[anchor]) * weights[i];
			}
			return points[anchor] + offset;
		}

		template <typename Scalar>
		bool Certified(const Maths::TVector3<Scalar>* a, int countA, const Maths::TVector3<Scalar>* b, int countB,
					   const SurfaceContact& contact, Scalar error)
		{
			if (!(contact.Distance > error) || !std::isfinite(contact.Distance))
			{
				return false;
			}
			// Project every vertex. The smallest separation along the witness normal
			// bounds the true distance from below, including for nearly parallel edges.
			const Maths::TVector3<Scalar> normal = Coordinates<Scalar>(contact.Normal);
			Scalar minA = a[0].Dot(normal);
			Scalar maxB = b[0].Dot(normal);
			for (int i = 1; i < countA; ++i)
			{
				minA = std::min(minA, a[i].Dot(normal));
			}
			for (int i = 1; i < countB; ++i)
			{
				maxB = std::max(maxB, b[i].Dot(normal));
			}
			return static_cast<Scalar>(contact.Distance) - (minA - maxB) <= error;
		}
		template <typename Scalar>
		Maths::TVector3<Scalar> FallbackNormal(const Maths::TVector3<Scalar>* A, int CountA, const Maths::TVector3<Scalar>* B,
											   int CountB, const Maths::TVector3<Scalar>& Relative, const Vector3& Hint)
		{
			using Vec = Maths::TVector3<Scalar>;
			Vec Normal = Coordinates<Scalar>(Hint);
			if (Normal.SquareLength() > 0)
			{
				return Normal / Normal.Length();
			}
			if (CountB == 3)
			{
				Normal = (B[1] - B[0]).Cross(B[2] - B[0]);
			}
			if (Normal.SquareLength() == 0 && CountA == 3)
			{
				Normal = -(A[1] - A[0]).Cross(A[2] - A[0]);
			}
			if (Normal.SquareLength() == 0 && CountA >= 2 && CountB >= 2)
			{
				Normal = (A[1] - A[0]).Cross(B[1] - B[0]);
			}
			if (Normal.SquareLength() == 0)
			{
				Normal = -Relative;
			}
			if (Normal.SquareLength() == 0)
			{
				const Vec Edge = CountA >= 2 ? A[1] - A[0] : CountB >= 2 ? B[1] - B[0] : Vec(0);
				const Vec Axis = std::abs(Edge.x) < std::abs(Edge.y) ? Vec(1, 0, 0) : Vec(0, 1, 0);
				Normal = Edge.Cross(Axis);
				if (Normal.SquareLength() == 0)
				{
					Normal = Vec(0, 0, 1);
				}
			}
			if (Normal.Dot(Relative) > 0)
			{
				Normal = -Normal;
			}
			return Normal / Normal.Length();
		}
	}
	bool SurfaceCollisionSettings::IsValid() const
	{
		return std::isfinite(Thickness) && Thickness >= 0 && std::isfinite(DistanceTolerance) && DistanceTolerance > 0
			&& std::isfinite(RelativeTolerance) && RelativeTolerance >= 0 && std::isfinite(AdvanceFraction)
			&& AdvanceFraction > 0 && AdvanceFraction < 1 && MaxIterations > 0;
	}
	SurfaceContact SurfaceCollision::Closest(const Vector3* A, int CountA, const Vector3* B, int CountB)
	{
		Validate(A, CountA);
		Validate(B, CountB);
		Vector3 localA[3], localB[3];
		const Vector3 origin = A[0].Min(B[0]);
		float extent = 0;
		for (int i = 0; i < CountA; ++i)
		{
			localA[i] = A[i] - origin;
			extent = std::max(extent, MaxComponent(localA[i]));
		}
		for (int i = 0; i < CountB; ++i)
		{
			localB[i] = B[i] - origin;
			extent = std::max(extent, MaxComponent(localB[i]));
		}
		if (InFloatRange(extent) && PreservesEdges(A, localA, CountA) && PreservesEdges(B, localB, CountB))
		{
			SurfaceContact contact = FloatFeatures::ContactFrom(FloatFeatures::Closest(localA, CountA, localB, CountB));
			if (Certified(localA, CountA, localB, CountB, contact, 8.0f * std::numeric_limits<float>::epsilon() * extent))
			{
				contact.PointA = WorldWitness(A, CountA, contact.WeightsA);
				contact.PointB = WorldWitness(B, CountB, contact.WeightsB);
				return contact;
			}
		}
		DVector preciseA[3], preciseB[3];
		for (int i = 0; i < CountA; ++i)
		{
			preciseA[i] = Coordinates<double>(A[i]);
		}
		for (int i = 0; i < CountB; ++i)
		{
			preciseB[i] = Coordinates<double>(B[i]);
		}
		return PreciseFeatures::ContactFrom(PreciseFeatures::Closest(preciseA, CountA, preciseB, CountB));
	}
	template<typename Scalar>
	static bool SweepFeatures(const SurfaceMotion& a, const SurfaceMotion& b, const SurfaceCollisionSettings& settings,
		SurfaceContact& contact, const Vector3& hint, double begin, double end, bool& refine)
	{
		using Vec = Maths::TVector3<Scalar>;
		using Features = FeatureDistance<Scalar>;
		const bool single = std::is_same<Scalar, float>::value;
		const Vec origin = single ? Coordinates<Scalar>(a.Start[0].Min(b.Start[0])) : Vec(0);
		Vec starts[2][3] = {}, velocities[2][3] = {};
		const SurfaceMotion* motions[] = {&a, &b};
		Scalar extent = 0, featureSize = static_cast<Scalar>(settings.Thickness), speed = 0;
		for (int side = 0; side < 2; ++side)
		{
			const SurfaceMotion& motion = *motions[side];
			for (int i = 0; i < motion.Count; ++i)
			{
				const Vec start = Coordinates<Scalar>(motion.Start[i]) - origin;
				const Vec delta = Coordinates<Scalar>(motion.End[i]) - Coordinates<Scalar>(motion.Start[i]);
				starts[side][i] = start + delta * static_cast<Scalar>(begin);
				velocities[side][i] = delta * static_cast<Scalar>(end - begin);
				// Interpolating tiny subintervals still incurs error at the scale of the full motion.
				const Vec envelope = start.Abs().Max(delta.Abs());
				extent = std::max({extent, envelope.x, envelope.y, envelope.z});
				for (int j = 0; j < i; ++j)
				{
					const Vec edge = starts[side][i] - starts[side][j];
					const Vec endEdge = edge + (velocities[side][i] - velocities[side][j]);
					featureSize = std::max({featureSize, edge.Length(), endEdge.Length()});
				}
			}
		}
		const Scalar skin = static_cast<Scalar>(settings.DistanceTolerance)
			+ static_cast<Scalar>(settings.RelativeTolerance) * featureSize;
		const Scalar error = 4 * std::numeric_limits<Scalar>::epsilon() * extent;
		if (single && (!InFloatRange(static_cast<float>(extent)) || 4 * error > skin))
		{
			refine = true;
			return false;
		}
		for (int i = 0; i < a.Count; ++i)
		{
			for (int j = 0; j < b.Count; ++j)
			{
				speed = std::max(speed, (velocities[0][i] - velocities[1][j]).Length());
			}
		}
		Scalar time = 0;
		Vector3 lastNormal = hint;
		for (int iteration = 0; iteration < settings.MaxIterations; ++iteration)
		{
			Vec pa[3], pb[3];
			for (int i = 0; i < a.Count; ++i)
			{
				pa[i] = starts[0][i] + velocities[0][i] * time;
			}
			for (int i = 0; i < b.Count; ++i)
			{
				pb[i] = starts[1][i] + velocities[1][i] * time;
			}
			const typename Features::Witness witness = Features::Closest(pa, a.Count, pb, b.Count);
			SurfaceContact current = Features::ContactFrom(witness);
			if (single && !Certified(pa, a.Count, pb, b.Count, current, error))
			{
				refine = true;
				return false;
			}
			current.Time = time;
			current.Iterations = iteration + 1;
			current.PointA += ToFloat(origin);
			current.PointB += ToFloat(origin);
			if (current.Distance > 0)
			{
				lastNormal = current.Normal;
			}
			else
			{
				Vec relative(0);
				for (int i = 0; i < a.Count; ++i)
				{
					relative += velocities[0][i] * witness.WeightsA[i];
				}
				for (int i = 0; i < b.Count; ++i)
				{
					relative -= velocities[1][i] * witness.WeightsB[i];
				}
				current.Normal = ToFloat(FallbackNormal(pa, a.Count, pb, b.Count, relative, lastNormal));
			}
			const Scalar distance = static_cast<Scalar>(current.Distance);
			const Scalar thickness = static_cast<Scalar>(settings.Thickness);
			current.InitialOverlap = time == 0 && distance <= thickness;
			if (distance <= thickness + skin)
			{
				contact = current;
				return true;
			}
			const Scalar remaining = 1 - time;
			const Scalar gap = distance - thickness - skin / 2;
			if (speed == 0 || gap > speed * remaining)
			{
				return false;
			}
			const Scalar step = gap / speed;
			const Scalar next = step >= remaining ? Scalar(1) : time + static_cast<Scalar>(settings.AdvanceFraction) * step;
			if (single && !(next > time) && iteration + 1 < settings.MaxIterations)
			{
				refine = true;
				return false;
			}
			if (iteration + 1 == settings.MaxIterations || !(next > time))
			{
				current.Conservative = true;
				contact = current;
				return true;
			}
			time = next;
		}
		return false;
	}

	static bool SweepInterval(const SurfaceMotion& a, const SurfaceMotion& b, const SurfaceCollisionSettings& settings,
		SurfaceContact& contact, const Vector3& hint, double begin, double end)
	{
		contact = SurfaceContact();
		bool refine = false;
		const bool hit = SweepFeatures<float>(a, b, settings, contact, hint, begin, end, refine);
		if (refine)
		{
			return SweepFeatures<double>(a, b, settings, contact, hint, begin, end, refine);
		}
		return hit;
	}
	bool SurfaceCollision::Sweep(const SurfaceMotion& A, const SurfaceMotion& B, const SurfaceCollisionSettings& Settings, SurfaceContact& Contact, const Vector3& NormalHint)
	{
		Validate(A.Start, A.Count); Validate(A.End, A.Count); Validate(B.Start, B.Count); Validate(B.End, B.Count);
		if (!Settings.IsValid() || !Finite(NormalHint))
		    throw std::invalid_argument("Invalid surface sweep settings");
		return SweepInterval(A, B, Settings, Contact, NormalHint, 0, 1);
	}
	bool SurfaceCollision::SweepRefined(const SurfaceMotion& A, const SurfaceMotion& B, const SurfaceCollisionSettings& Settings,
		int MaxRefinements, SurfaceContact& Contact, const Vector3& NormalHint)
	{
		/* Conservative advancement may exhaust its iterations before reaching an
		   impact, especially with fast tangential motion. A distant last-safe point
		   is not a contact. Bisect the unresolved time interval and search its left
		   child first, retaining the original motion rather than chaining rounded
		   endpoints. A false result certifies every visited interval; a budget exit
		   still reports Conservative and the earliest unresolved time. Callers must
		   not send that result to a physical contact constraint. */
		if (MaxRefinements < 0)
		    throw std::invalid_argument("Invalid surface sweep refinement budget");
		Validate(A.Start, A.Count); Validate(A.End, A.Count); Validate(B.Start, B.Count); Validate(B.End, B.Count);
		if (!Settings.IsValid() || !Finite(NormalHint))
		    throw std::invalid_argument("Invalid surface sweep settings");
		struct Interval { double Start, End; };
		std::vector<Interval> Pending = { { 0, 1 } }; int Refinements = 0, Iterations = 0;
		while (!Pending.empty())
		{
			const Interval Range = Pending.back(); Pending.pop_back(); SurfaceContact Hit;
			if (!SweepInterval(A, B, Settings, Hit, NormalHint, Range.Start, Range.End))
			    continue;
			Iterations += Hit.Iterations;
			Hit.Time = Range.Start + (Range.End - Range.Start) * Hit.Time;
			Hit.InitialOverlap = Hit.InitialOverlap && Hit.Time == 0;
			const double Middle = (Hit.Time + Range.End) / 2;
			if (!Hit.Conservative || Refinements == MaxRefinements || !(Middle > Hit.Time && Middle < Range.End))
			{
				Contact = Hit; Contact.Iterations = Iterations; return true;
			}
			++Refinements; Pending.push_back({ Middle, Range.End }); Pending.push_back({ Hit.Time, Middle });
		}
		Contact = SurfaceContact(); Contact.Iterations = Iterations; return false;
	}

	/* Broad phase stores swept triangle and edge bounds, including the supplied
	   surface margin. Vertex queries use their complete start/end segment. Linear
	   interpolation stays inside these bounds even when a triangle collapses.
	   The existing balanced dynamic AABB tree is reused with zero EXTRA padding:
	   its default rigid-body margin would overwhelm very small cloth triangles.
	   Update refits/reinserts leaves as needed, retaining stable feature indices.

	   Self candidates include vertex/triangle and unique edge/edge pairs. Shared
	   vertices are always excluded; optional one-ring exclusion also prevents
	   elastic neighbors from treating their own material as a collision obstacle.
	   Cross-mesh queries emit vertex/triangle in BOTH directions and all edge/edge
	   pairs. A small rigid triangle or vertex can otherwise pass through a large
	   cloth face without any cloth vertex approaching the obstacle. The caller
	   selects mesh pairs, handles layer/group policy and runs the narrow queries.

	   Topology is immutable and owned. Position arrays are borrowed only for the
	   duration of Update. Sorted query results make contact order independent of
	   tree balancing history. No pointer into the caller's mesh survives a call.
	   A topology change creates a new index; candidate indices are local to that
	   index and must never be reused across topology replacement. */
	namespace
	{
		bool ValidBounds(const Box3& B) { return Finite(B.Min) && Finite(B.Max) && B.Min.x <= B.Max.x && B.Min.y <= B.Max.y && B.Min.z <= B.Max.z; }
	}
	SurfaceCollisionMesh::SurfaceCollisionMesh(int VertexCount, const std::vector<Index3>& Triangles, const std::vector<SurfaceEdge>& AdditionalEdges,
		SurfaceAcceleration Acceleration)
		: m_VertexCount(VertexCount), m_Triangles(Triangles), m_TriangleTree(0), m_EdgeTree(0), m_Acceleration(Acceleration)
	{
	    if (VertexCount < 1)
		throw std::invalid_argument("Surface index requires vertices");
	    std::set<std::array<int, 3>> Faces;
	    std::set<std::pair<int, int>> Edges;
	    m_Neighbors.resize(VertexCount);
	    m_VertexBounds.resize(VertexCount);
	    for (const Index3 &T : Triangles)
	    {
		std::array<int, 3> Key = {T.a, T.b, T.c};
		std::sort(Key.begin(), Key.end());
		if (Key[0] < 0 || Key[2] >= VertexCount || Key[0] == Key[1] || Key[1] == Key[2] || !Faces.insert(Key).second)
		    throw std::invalid_argument("Invalid surface index triangle");
		for (int I = 0; I < 3; ++I)
		{
		    const int A = T[I], B = T[(I + 1) % 3];
		    Edges.emplace(std::min(A, B), std::max(A, B));
		}
		}
		for (const Riemann::SurfaceEdge& E : AdditionalEdges)
		{
		    if (E.A < 0 || E.B < 0 || E.A >= VertexCount || E.B >= VertexCount || E.A == E.B)
			throw std::invalid_argument("Invalid surface index edge");
		    Edges.emplace(std::min(E.A, E.B), std::max(E.A, E.B));
		}
		for (const std::pair<int, int>& E : Edges)
		{
			m_Edges.push_back({ E.first, E.second }); m_Neighbors[E.first].push_back(E.second); m_Neighbors[E.second].push_back(E.first);
		}
		for (std::vector<int> &Neighbors : m_Neighbors)
		    std::sort(Neighbors.begin(), Neighbors.end());
		m_TriangleEntries.resize(Triangles.size()); m_EdgeEntries.resize(m_Edges.size());
		for (size_t I = 0; I < m_TriangleEntries.size(); ++I)
		    m_TriangleEntries[I].Index = (int)I;
		for (size_t I = 0; I < m_EdgeEntries.size(); ++I)
		    m_EdgeEntries[I].Index = (int)I;
	}
	void SurfaceCollisionMesh::Update(const std::vector<Vector3>& Start, const std::vector<Vector3>& End, float Margin)
	{
		if (Start.size() != (size_t)m_VertexCount || End.size() != Start.size() || !std::isfinite(Margin) || Margin < 0)
			throw std::invalid_argument("Invalid surface index update");
		// Validate into temporary bounds before touching the live index, so a bad
		// position does not leave half of the leaves on a different time interval.
		std::vector<Box3> Bounds(Start.size()); const Vector3 Expansion(Margin);
		for (size_t I = 0; I < Start.size(); ++I)
		{
		    if (!Finite(Start[I]) || !Finite(End[I]))
			throw std::invalid_argument("Non-finite surface index position");
		    Bounds[I] = Box3(Start[I].Min(End[I]) - Expansion, Start[I].Max(End[I]) + Expansion);
		    if (!ValidBounds(Bounds[I]))
			throw std::invalid_argument("Unrepresentable surface index bounds");
		}
		m_VertexBounds.swap(Bounds);
		const bool Hashed = m_Acceleration == SurfaceAcceleration::HierarchicalHash;
		if (Hashed)
		    m_FeatureBounds.resize(m_Triangles.size());
		for (size_t I = 0; I < m_Triangles.size(); ++I)
		{
			const Index3& T = m_Triangles[I]; Riemann::SurfaceCollisionMesh::Entry& E = m_TriangleEntries[I]; E.Bounds = Box3(Box3(m_VertexBounds[T.a], m_VertexBounds[T.b]), m_VertexBounds[T.c]);
			if (Hashed)
			    m_FeatureBounds[I] = E.Bounds;
			else if (E.Node < 0)
			    E.Node = m_TriangleTree.Add(E.Bounds, &E);
			else
			    m_TriangleTree.Update(E.Node, E.Bounds, Vector3::Zero());
		}
		if (Hashed)
		{
		    m_TriangleHash.Build(m_FeatureBounds, Margin);
		    m_FeatureBounds.resize(m_Edges.size());
		}
		for (size_t I = 0; I < m_Edges.size(); ++I)
		{
			const Riemann::SurfaceEdge& Edge = m_Edges[I]; Riemann::SurfaceCollisionMesh::Entry& E = m_EdgeEntries[I]; E.Bounds = Box3(m_VertexBounds[Edge.A], m_VertexBounds[Edge.B]);
			if (Hashed)
			    m_FeatureBounds[I] = E.Bounds;
			else if (E.Node < 0)
			    E.Node = m_EdgeTree.Add(E.Bounds, &E);
			else
			    m_EdgeTree.Update(E.Node, E.Bounds, Vector3::Zero());
		}
		if (Hashed)
		    m_EdgeHash.Build(m_FeatureBounds, Margin);
		m_Ready = true;
	}
	void SurfaceCollisionMesh::RequireReady() const
	{
	    if (!m_Ready)
		throw std::logic_error("Surface index needs a position update before querying");
	}
	void SurfaceCollisionMesh::Query(const DynamicAABBTree& Tree, const Box3& Bounds, std::vector<int>& Indices)
	{
	    if (!ValidBounds(Bounds))
		throw std::invalid_argument("Invalid surface query bounds");
	    std::vector<void *> Entries;
	    Tree.Query(Bounds, &Entries);
	    Indices.clear();
	    Indices.reserve(Entries.size());
	    for (const void *Item : Entries)
		Indices.push_back(static_cast<const Entry *>(Item)->Index);
	    std::sort(Indices.begin(), Indices.end());
	}
	void SurfaceCollisionMesh::QueryTriangles(const Box3& Bounds, std::vector<int>& Triangles) const
	{
		RequireReady();
		if (m_Acceleration == SurfaceAcceleration::HierarchicalHash)
		    m_TriangleHash.Query(Bounds, Triangles);
		else
		    Query(m_TriangleTree, Bounds, Triangles);
	}
	void SurfaceCollisionMesh::QueryEdges(const Box3& Bounds, std::vector<int>& Edges) const
	{
		RequireReady();
		if (m_Acceleration == SurfaceAcceleration::HierarchicalHash)
		    m_EdgeHash.Query(Bounds, Edges);
		else
		    Query(m_EdgeTree, Bounds, Edges);
	}
	bool SurfaceCollisionMesh::Related(int A, int B, bool IncludeNeighbors) const
	{
		return A == B || (IncludeNeighbors && std::binary_search(m_Neighbors[A].begin(), m_Neighbors[A].end(), B));
	}
	void SurfaceCollisionMesh::FindSelfCandidates(std::vector<SurfaceCandidate>& Candidates, bool ExcludeNeighbors) const
	{
		RequireReady(); Candidates.clear(); std::vector<int> Hits;
		for (int I = 0; I < m_VertexCount; ++I)
		{
			QueryTriangles(m_VertexBounds[I], Hits);
			for (int J : Hits)
			{
			    const Index3 &T = m_Triangles[J];
			    if (Related(I, T.a, ExcludeNeighbors) || Related(I, T.b, ExcludeNeighbors) || Related(I, T.c, ExcludeNeighbors))
				continue;
			    Candidates.push_back({SurfacePairType::VertexTriangle, I, J});
			}
		}
		for (size_t I = 0; I < m_Edges.size(); ++I)
		{
			QueryEdges(m_EdgeEntries[I].Bounds, Hits); const Riemann::SurfaceEdge& A = m_Edges[I];
			for (int J : Hits)
			{
				const Riemann::SurfaceEdge& B = m_Edges[J]; if ((size_t)J <= I || Related(A.A, B.A, ExcludeNeighbors) || Related(A.A, B.B, ExcludeNeighbors)
					|| Related(A.B, B.A, ExcludeNeighbors) || Related(A.B, B.B, ExcludeNeighbors))
					continue;
				Candidates.push_back({ SurfacePairType::EdgeEdge, (int)I, J });
			}
		}
	}
	void SurfaceCollisionMesh::FindCandidates(const SurfaceCollisionMesh& Other, std::vector<SurfaceCandidate>& Candidates) const
	{
	    RequireReady();
	    Other.RequireReady();
	    if (this == &Other)
	    {
		FindSelfCandidates(Candidates);
		return;
	    }
		Candidates.clear(); std::vector<int> Hits;
		for (int I = 0; I < m_VertexCount; ++I)
		{
		    Other.QueryTriangles(m_VertexBounds[I], Hits);
		    for (int J : Hits)
			Candidates.push_back({SurfacePairType::VertexTriangle, I, J});
		}
		for (int J = 0; J < Other.m_VertexCount; ++J)
		{
		    QueryTriangles(Other.m_VertexBounds[J], Hits);
		    for (int I : Hits)
			Candidates.push_back({SurfacePairType::TriangleVertex, I, J});
		}
		for (size_t I = 0; I < m_Edges.size(); ++I)
		{
		    Other.QueryEdges(m_EdgeEntries[I].Bounds, Hits);
		    for (int J : Hits)
			Candidates.push_back({SurfacePairType::EdgeEdge, (int)I, J});
		}
	}

	/* Shared prescribed collision geometry
	   ------------------------------------
	   Cloth and strand contacts own a geometry snapshot and borrow only its body.
	   Explicit registration selects colliders; shape edits require re-registration.
	   A source pointer is an identity for removal and is never dereferenced later.
	   Body removal must unregister snapshots before freeing that body.
	   Convex planes support signed interior recovery; triangle/edge BVHs select
	   witnesses for the common SurfaceCollision kernels. Rounded colliders retain
	   their true centerline/radius instead of a tessellated approximation.
	   Swept vertices follow linear chords between shortest-arc pose samples. The
	   sagitta r*(1-cos(theta/2)) bounds rotational deviation within each interval.
	   Callers budget angular subdivisions and commit history only after success. */
	namespace
	{
		Transform BodyPose(const RigidBody* body)
		{
			if (!body)
			{
				return Transform();
			}
			const Quaternion& q = body->Q;
			const float scale = std::max({std::fabs(q.x), std::fabs(q.y), std::fabs(q.z), std::fabs(q.w)});
			if (!Finite(body->X) || !(scale > 0) || !std::isfinite(scale))
			{
				throw std::invalid_argument("Invalid surface collider pose");
			}
			const Quaternion scaled(q.x / scale, q.y / scale, q.z / scale, q.w / scale);
			const float norm = scaled.Length();
			if (!std::isfinite(norm))
			{
				throw std::invalid_argument("Invalid surface collider rotation");
			}
			const Quaternion rotation = scaled * (1.0f / norm);
			const Vector3 position = body->X - rotation * body->CM;
			if (!Finite(position))
			{
				throw std::invalid_argument("Invalid surface collider center");
			}
			return Transform(position, rotation);
		}

		float RotationChord(const Quaternion& start, const Quaternion& end)
		{
			const Quaternion difference = start.Dot(end) < 0 ? start + end : start - end;
			return std::hypot(std::hypot(difference.x, difference.y), std::hypot(difference.z, difference.w));
		}
	}
	bool SurfaceCollider::Initialize(Geometry* Shape)
	{
	    if (!Shape)
		return false;
	    Riemann::SurfaceCollider *C = this;
	    C->Body = Shape->GetParent<RigidBody>();
	    C->Source = Shape;
	    const Transform ShapePose = C->Body ? C->Body->GetGeometryTransform(Shape) : *Shape->GetTransform();
	    const Transform LocalPose = BodyPose(C->Body).TransformInv(ShapePose);
	    if (const Riemann::Sphere3 *S = Shape->GetShapeObj<Sphere3>())
	    {
		C->Local = {S->Center};
		C->Radius = S->Radius;
	    }
	    else if (const Riemann::Capsule3 *S = Shape->GetShapeObj<Capsule3>())
	    {
		C->Local = {S->X0, S->X1};
		C->Radius = S->Radius;
	    }
		else if (const Riemann::AxisAlignedBox3* S = Shape->GetShapeObj<AxisAlignedBox3>())
		{
		    if (!Finite(S->Min) || !Finite(S->Max) || S->Min.x >= S->Max.x || S->Min.y >= S->Max.y || S->Min.z >= S->Max.z)
			return false;
		    for (int I = 0; I < 8; ++I)
			C->Local.emplace_back(I & 1 ? S->Max.x : S->Min.x, I & 2 ? S->Max.y : S->Min.y, I & 4 ? S->Max.z : S->Min.z);
		    for (int Axis = 0; Axis < 3; ++Axis)
			for (int Side = 0; Side < 2; ++Side)
			{
				const int Base = Side << Axis, U = 1 << ((Axis + 1) % 3), V = 1 << ((Axis + 2) % 3);
				C->Triangles.emplace_back(Base, Base | U, Base | U | V); C->Triangles.emplace_back(Base, Base | U | V, Base | V);
				Vector3 Normal = Vector3::Zero(); Normal[Axis] = Side ? 1.0f : -1.0f;
				C->Planes.push_back({ C->Local[Base], Normal });
			}
		}
		else if (const Riemann::ConvexMesh* S = Shape->GetShapeObj<ConvexMesh>())
		{
			// BuildFromPoints intentionally omits the optional rigid edge table.
			// Validate the face soup we consume; SurfaceCollisionMesh derives edges.
			if (S->NumVertices < 4 || S->NumFaces < 4 || !S->Vertices || !S->Faces || !S->Indices)
			    return false;
			C->Local.assign(S->Vertices, S->Vertices + S->NumVertices);
			for (int I = 0; I < S->NumFaces; ++I)
			{
				const Riemann::ConvexMeshFace& F = S->Faces[I];
				if (F.numVerties < 3 || (size_t)F.first + F.numVerties > S->NumIndices)
				    return false;
				for (int J = 0; J < F.numVerties; ++J)
				    if (S->Indices[F.first + J] >= S->NumVertices)
					return false;
				const int A = S->Indices[F.first];
				if (!Finite(F.plane.Normal) || F.plane.Normal.IsZero())
				    return false;
				C->Planes.push_back({ S->Vertices[A], F.plane.Normal.Unit() });
				for (int J = 1; J + 1 < F.numVerties; ++J)
				    C->Triangles.emplace_back(A, S->Indices[F.first + J], S->Indices[F.first + J + 1]);
			}
		}
		else if (const Riemann::TriangleMesh* S = Shape->GetShapeObj<TriangleMesh>())
		{
		    if (!S->Vertices || !S->Indices || !S->NumTriangles || S->NumVertices > (uint32_t)std::numeric_limits<int>::max())
			return false;
		    C->Local.assign(S->Vertices, S->Vertices + S->NumVertices);
		    for (uint32_t I = 0; I < S->NumTriangles; ++I)
		    {
			uint32_t A, B, D;
			S->GetVertIndices(I, A, B, D);
			if (A >= S->NumVertices || B >= S->NumVertices || D >= S->NumVertices)
			    return false;
			C->Triangles.emplace_back((int)A, (int)B, (int)D);
		    }
		}
		else
			return false;
		if (!std::isfinite(C->Radius) || C->Radius < 0 || (C->Triangles.empty() && C->Radius <= 0))
		    return false;
		for (Vector3 &P : C->Local)
		    P = LocalPose.LocalToWorld(P);
		for (Riemann::SurfaceColliderPlane &P : C->Planes)
		{
		    P.Point = LocalPose.LocalToWorld(P.Point);
		    P.Normal = LocalPose.quat * P.Normal;
		}
		return Prepare();
	}
	bool SurfaceCollider::InitializeCapsule(RigidBody* Owner, float InputRadius, const Vector3& A, const Vector3& B)
	{
	    if (!std::isfinite(InputRadius) || InputRadius <= 0 || !Finite(A) || !Finite(B))
		return false;
	    Body = Owner;
	    Radius = InputRadius;
	    Local.push_back(Body ? Body->WorldToBodyLocal(A) : A);
	    if (A != B)
		Local.push_back(Body ? Body->WorldToBodyLocal(B) : B);
	    return Prepare();
	}
	SurfaceCollider::SurfaceCollider(const SurfaceCollider& other)
		: Body(other.Body), Source(other.Source), Radius(other.Radius), ArcBound(other.ArcBound),
		RotationRadius(other.RotationRadius), Local(other.Local), Start(other.Start), End(other.End),
		Triangles(other.Triangles), Planes(other.Planes), Previous(other.Previous), FrameEnd(other.FrameEnd),
		StepStart(other.StepStart), StepEnd(other.StepEnd), SweptBounds(other.SweptBounds)
	{
		if (other.Index)
		{
			Index = std::make_unique<SurfaceCollisionMesh>(static_cast<int>(Local.size()), Triangles);
			if (other.Index->IsReady())
			{
				Index->Update(SweptBounds ? Start : End, End, ArcBound);
			}
		}
	}
	bool SurfaceCollider::Prepare()
	{
	    if (Local.empty() || Local.size() > (size_t)std::numeric_limits<int>::max())
		return false;
		RotationRadius = 0;
		for (const Vector3& point : Local)
		{
			if (!Finite(point))
			{
				return false;
			}
			const float radius = std::hypot(std::hypot(point.x, point.y), point.z);
			// A diagonal from finite float coordinates can exceed FLT_MAX.
			const double length = std::isfinite(radius) ? radius :
				std::hypot(std::hypot(static_cast<double>(point.x), static_cast<double>(point.y)), static_cast<double>(point.z));
			RotationRadius = std::max(RotationRadius, length);
		}
		try
		{
			Previous=BodyPose(Body); FrameEnd=StepStart=StepEnd=Previous; Start.resize(Local.size()); End.resize(Local.size());
			if (!Triangles.empty())
			    Index.reset(new SurfaceCollisionMesh((int)Local.size(), Triangles));
		}
		catch (const std::invalid_argument &)
		{
		    return false;
		}
		return true;
	}
	void SurfaceCollider::CaptureFrame() { FrameEnd=BodyPose(Body); }
	double SurfaceCollider::FrameAngle() const
	{
		// The shortest quaternion chord is 2 sin(theta / 4), including near identity.
		return 4.0f * std::asin(std::min(1.0f, 0.5f * RotationChord(Previous.quat, FrameEnd.quat)));
	}
	void SurfaceCollider::Update(float StartFraction, float EndFraction, bool Continuous)
	{
		struct SampleCallable
		{
			SurfaceCollider* capturedOwner;

			Transform operator()(float T) const
			{ return Transform(capturedOwner->Previous.pos+(capturedOwner->FrameEnd.pos-capturedOwner->Previous.pos)*T,Quaternion::Slerp(capturedOwner->Previous.quat,capturedOwner->FrameEnd.quat,T).Unit()); }
		};
		SampleCallable Sample{this};
		StepStart=Sample(StartFraction); StepEnd=Sample(EndFraction);
		for (size_t I = 0; I < Local.size(); ++I)
		{
		    Start[I] = StepStart.LocalToWorld(Local[I]);
		    End[I] = StepEnd.LocalToWorld(Local[I]);
		}
		ArcBound = 0;
		if (Continuous)
		{
			const float chord = RotationChord(StepStart.quat, StepEnd.quat);
			if (RotationRadius <= std::numeric_limits<float>::max())
			{
				ArcBound = (static_cast<float>(RotationRadius) * (0.5f * chord)) * chord;
			}
			else
			{
				const double bound = (RotationRadius * (0.5 * chord)) * chord;
				if (bound > std::numeric_limits<float>::max())
				{
					throw std::invalid_argument("Surface collider rotation bound overflow");
				}
				ArcBound = static_cast<float>(bound);
			}
			if (!std::isfinite(ArcBound))
			{
				throw std::invalid_argument("Surface collider rotation bound overflow");
			}
		}
		SweptBounds = Continuous;
		if (Index)
		    Index->Update(Continuous ? Start : End, End, ArcBound);
	}
}
