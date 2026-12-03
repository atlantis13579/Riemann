#pragma once

#include "SupportSimplex.h"

namespace Riemann
{
	// Both support maps and the translation are expressed in the same local frame.
	// Advance only to a separating support plane, retaining the target witnesses
	// across simplex reductions so the reported position lies on the struck shape.
	template<class MovingShape, class TargetShape>
	bool SweepConvexPair(const MovingShape& Moving, const TargetShape& Target, const Vector3& Direction,
		Vector3* Position, Vector3* Normal, float* Time)
	{
		using namespace SupportSimplex;
		Vector3 Axis = Moving.GetCenter() - Target.GetCenter();
		if (Axis.IsZero())
			Axis = Vector3::UnitX();
		Vector3 LastNormal = -Direction.SafeUnit();
		if (LastNormal.IsZero())
			LastNormal = Axis.SafeUnit();
		SupportVertex Vertices[SimplexCapacity];
		int Count = 0;
		float Travel = 0;
		const float Tolerance = 2e-6f;
		for (int Iteration = 0; Iteration < 128; ++Iteration)
		{
			Axis = Axis.SafeUnit();
			SupportVertex Next;
			Next.A = Moving.GetSupport(-Axis);
			Next.B = Target.GetSupport(Axis);
			Next.Difference = Next.A - Next.B + Travel * Direction;
			const float Gap = Axis.Dot(Next.Difference);
			if (Gap > Tolerance)
			{
				const float Closing = -Axis.Dot(Direction);
				if (Closing <= 0)
					return false;
				const float NewTravel = Travel + Gap / Closing;
				if (!std::isfinite(NewTravel))
					return false;
				Travel = NewTravel;
				LastNormal = Axis;
				for (int I = 0; I < Count; ++I)
					Vertices[I].Difference = Vertices[I].A - Vertices[I].B + Travel * Direction;
				Next.Difference = Next.A - Next.B + Travel * Direction;
			}
			Vertices[Count++] = Next;
			Vector3 PointA, PointB;
			if (!ReduceSimplex(Vertices, Count, Axis, PointA, PointB))
				return false;
			const float Precision = Tolerance + 4 * std::numeric_limits<float>::epsilon() *
				std::max(PointA.Length(), PointB.Length());
			if (Axis.SquareLength() <= Precision * Precision)
			{
				if (Position)
					*Position = PointB;
				if (Normal)
					*Normal = LastNormal;
				if (Time)
					*Time = Travel;
				return true;
			}
			if (Count == SimplexCapacity)
				return false;
		}
		return false;
	}
}
