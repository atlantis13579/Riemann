#pragma once

#include <cmath>

// Solve A * X = B , A is square Matrix of size N, B is Vector of size N
// 
// https://en.wikipedia.org/wiki/Gauss%E2%80%93Seidel_method

namespace Maths
{
namespace LinearAlgebra
{

template<typename T>
class GaussSeidelIteration
{
public:
	// Relaxation:
	// In numerical linear algebra, the method of successive over - relaxation(SOR)
	// is a variant of the Gauss Seidel method for solving a linear system of equations,
	// resulting in faster convergence.
	// http://www.gamedev.ru/community/gd_physcomm/articles/?id=709
	static bool Solve(const T* A, const T* B, int N, T* X, const int MaxIteration, const T kEps = (T)0.00001, const T Relaxation = (T)1)
	{
		if (N <= 0 || A == nullptr || B == nullptr || X == nullptr)
		{
			return false;
		}
		int Iter = 0;
		while (Iter++ < MaxIteration)
		{
			T Norm = (T)0;
			for (int i = 0; i < N; ++i)
			{
				T denom = A[(size_t)i * (size_t)N + (size_t)i];
				if (std::abs(denom) <= (T)1e-12)
				{
					continue;
				}
				T beta = (T)0;
				for (int j = 0; j < i; ++j)
				{
					beta += A[(size_t)i * (size_t)N + (size_t)j] * X[j];
				}
				for (int j = i + 1; j < N; ++j)
				{
					beta += A[(size_t)i * (size_t)N + (size_t)j] * X[j];
				}
				T delta = (B[i] - beta) / denom;
				Norm += (X[i] - delta) * (X[i] - delta);
				X[i] += Relaxation * (delta - X[i]);
			}

			if (Norm < kEps)
			{
				return true;
			}
		}
		return false;
	}
};

}	// namespace LinearAlgebra
}	// namespace Maths