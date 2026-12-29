#pragma once

#include <cmath>
#include <string.h>

// given a b, where a is n*n matrix, b is a n*1 matrix
// solve ax = b
// https://en.wikipedia.org/wiki/Conjugate_gradient_method

namespace Maths
{
namespace LinearAlgebra
{

template<typename T>
class ConjugateGradientSolver
{
public:
	static bool Solve(const T* A, const T* B, int n, T* X, const int maxIterations = 100, const T Eps = (T)0.0001)
	{
		if (n <= 0 || A == nullptr || B == nullptr || X == nullptr)
		{
			return false;
		}

		T stack_mem[1024 * 3 * 3];
		T* heap_mem = nullptr;
		if ((size_t)(3 * n) > sizeof(stack_mem) / sizeof(stack_mem[0]))
		{
			heap_mem = new T[(size_t)(3 * n)];
		}
		T* r = heap_mem ? heap_mem : stack_mem;
		T* d = r + n;
		T* q = r + 2 * n;

		for (int i = 0; i < n; ++i)
		{
			T ri = B[i] - Dot(A + (size_t)i * (size_t)n, X, n);
			r[i] = ri;
			d[i] = ri;
			q[i] = (T)0;
		}

		int it = 0;
		T deltaNew = Dot(r, r, n);
		T delta0 = deltaNew;
		const double epsSq = static_cast<double>(Eps) * static_cast<double>(Eps);
		const double tolSq = epsSq * (static_cast<double>(delta0) > epsSq ? static_cast<double>(delta0) : 1.0);

		bool converged = (static_cast<double>(deltaNew) <= tolSq);
		while (!converged && it < maxIterations)
		{
			it++;
			for (int i = 0; i < n; i++)
			{
				q[i] = Dot(A + (size_t)i * (size_t)n, d, n);
			}

			const T dq = Dot(d, q, n);
			if (std::fabs(static_cast<double>(dq)) <= 1e-30)
			{
				break;
			}
			const T alpha = deltaNew / dq;

			for (int i = 0; i < n; i++)
			{
				X[i] = X[i] + alpha * d[i];
			}

			if (it % 50 == 0)
			{
				for (int i = 0; i < n; ++i)
				{
					r[i] = B[i] - Dot(A + (size_t)i * (size_t)n, X, n);
				}
			}
			else
			{
				for (int i = 0; i < n; ++i)
				{
					r[i] = r[i] - alpha * q[i];
				}
			}

			T deltaOld = deltaNew;
			deltaNew = Dot(r, r, n);
			if (static_cast<double>(deltaNew) <= tolSq)
			{
				converged = true;
				break;
			}
			if (std::fabs(static_cast<double>(deltaOld)) <= 1e-30)
			{
				break;
			}
			const T beta = deltaNew / deltaOld;

			for (int i = 0; i < n; ++i)
			{
				d[i] = r[i] + beta * d[i];
			}
		}

		if (heap_mem)
		{
			delete[] heap_mem;
		}

		return converged;
	}

	static T Dot(const T* a, const T* b, int n)
	{
		T dp = (T)0;
		for (int i = 0; i < n; ++i)
		{
			dp += a[i] * b[i];
		}
		return dp;
	}
};

}	// namespace LinearAlgebra
}	// namespace Maths