#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include "../Maths/Vector3.h"

namespace Riemann
{
	namespace SupportSimplex
	{
		const int SimplexCapacity = 4;
		struct SupportVertex { Vector3 Difference, A, B; };
		inline float DifferenceOfProducts(float A, float B, float C, float D)
		{
			const float CD = C * D;
			return std::fma(A, B, -CD) + std::fma(-C, D, CD);
		}

		inline Vector3 Cross(const Vector3& A, const Vector3& B)
		{
			return Vector3(DifferenceOfProducts(A.y, B.z, A.z, B.y), DifferenceOfProducts(A.z, B.x, A.x, B.z),
				DifferenceOfProducts(A.x, B.y, A.y, B.x));
		}

		inline bool ClosestOnFeature(const Vector3* P, const int* Indices, int Size, float* Weights, Vector3& Point)
		{
			Weights[0] = 1.0f;
			if (Size == 1)
			{
				Point = P[Indices[0]];
				return true;
			}
			const Vector3 Origin = P[Indices[0]];
			const Vector3 U = P[Indices[1]] - Origin;
			if (Size == 2)
			{
				const float Scale = std::max({std::abs(U.x), std::abs(U.y), std::abs(U.z)});
				if (Scale == 0.0f)
				{
					return false;
				}
				const Vector3 Axis = U / Scale;
				Weights[1] = -Origin.Dot(Axis) / U.Dot(Axis);
				Point = Cross(Axis, Cross(Origin, Axis)) / Axis.SquareLength();
			}
			else
			{
				const Vector3 V = P[Indices[2]] - Origin;
				const Vector3 N = Cross(U, V);
				if (Size == 3)
				{
					const float Scale = std::max({std::abs(N.x), std::abs(N.y), std::abs(N.z)});
					if (Scale == 0.0f)
					{
						return false;
					}
					const Vector3 Axis = N / Scale;
					const float Area = N.Dot(Axis);
					Weights[1] = Cross(-Origin, V).Dot(Axis) / Area;
					Weights[2] = Cross(U, -Origin).Dot(Axis) / Area;
					// Evaluate the orthogonal projection independently of the weights.
					// Summing tangential witnesses can tilt the normal of a flat box face.
					Point = Axis * (Origin.Dot(Axis) / Axis.SquareLength());
				}
				else
				{
					const Vector3 W = P[Indices[3]] - Origin;
					const float Volume = W.Dot(N);
					if (Volume == 0.0f)
					{
						return false;
					}
					Weights[1] = -Origin.Dot(Cross(V, W)) / Volume;
					Weights[2] = -Origin.Dot(Cross(W, U)) / Volume;
					Weights[3] = -Origin.Dot(N) / Volume;
					Point = Vector3::Zero();
				}
			}
			for (int I = 1; I < Size; ++I)
			{
				if (!(Weights[I] >= 0.0f && Weights[I] <= 1.0f))
				{
					return false;
				}
				Weights[0] -= Weights[I];
			}
			return Weights[0] >= 0.0f;
		}

		inline bool ReduceSimplex(SupportVertex* Vertices, int& Count, Vector3& Closest, Vector3& PointA, Vector3& PointB)
		{
			if (Count <= 0 || Count > SimplexCapacity)
			{
				return false;
			}
			float MaxCoordinate = 0.0f;
			for (int I = 0; I < Count; ++I)
			{
				const Vector3& P = Vertices[I].Difference;
				if (!std::isfinite(P.x) || !std::isfinite(P.y) || !std::isfinite(P.z))
				{
					return false;
				}
				MaxCoordinate = std::max({MaxCoordinate, std::abs(P.x), std::abs(P.y), std::abs(P.z)});
			}
			// Feature comparisons use one binary length scale. Cross products give
			// triangle areas directly without squaring the conditioning of slender faces.
			int Exponent = 0;
			if (MaxCoordinate > 256.0f || MaxCoordinate < 1.0f / 256.0f)
			{
				std::frexp(MaxCoordinate, &Exponent);
			}
			Vector3 P[SimplexCapacity];
			for (int I = 0; I < Count; ++I)
			{
				P[I] = Vertices[I].Difference;
				if (Exponent != 0)
				{
					P[I] = Vector3(std::scalbn(P[I].x, -Exponent), std::scalbn(P[I].y, -Exponent),
						std::scalbn(P[I].z, -Exponent));
				}
			}
			float BestDistance = std::numeric_limits<float>::infinity();
			float BestWeights[SimplexCapacity] = {};
			int BestMask = 0;
			Vector3 BestPoint = Vector3::Zero();
			for (int Mask = 1; Mask < (1 << Count); ++Mask)
			{
				int Indices[SimplexCapacity], Size = 0;
				for (int I = 0; I < Count; ++I)
				{
					if (Mask & (1 << I))
					{
						Indices[Size++] = I;
					}
				}
				float Weights[SimplexCapacity] = {};
				Vector3 Point;
				if (!ClosestOnFeature(P, Indices, Size, Weights, Point))
				{
					continue;
				}
				const float Distance = std::hypot(std::hypot(Point.x, Point.y), Point.z);
				// Equal rounded lengths can hide a tangential error on a broad face.
				// Compare the difference of squared lengths before that error is lost.
				const bool CloserAtSameLength = Distance == BestDistance &&
					(Point - BestPoint).Dot(Point + BestPoint) < 0.0f;
				if (Distance < BestDistance || CloserAtSameLength)
				{
					BestDistance = Distance;
					BestMask = Mask;
					BestPoint = Point;
					for (int I = 0; I < Size; ++I)
					{
						BestWeights[Indices[I]] = Weights[I];
					}
				}
			}
			if (BestMask == 0)
			{
				return false;
			}
			Closest = Vector3(std::scalbn(BestPoint.x, Exponent), std::scalbn(BestPoint.y, Exponent),
				std::scalbn(BestPoint.z, Exponent));
			PointA = PointB = Vector3::Zero();
			int Kept = 0;
			for (int I = 0; I < Count; ++I)
			{
				if (BestMask & (1 << I))
				{
					PointA += Vertices[I].A * BestWeights[I];
					PointB += Vertices[I].B * BestWeights[I];
					Vertices[Kept++] = Vertices[I];
				}
			}
			Count = Kept;
			return true;
		}
	}
}
