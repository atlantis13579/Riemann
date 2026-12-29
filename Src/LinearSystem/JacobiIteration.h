#pragma once

#include <cmath>
#include <string.h>

namespace Maths
{
namespace LinearAlgebra
{

// Solve A * X = B , A is square Matrix of size N, B is Vector of size N
// https://en.wikipedia.org/wiki/Jacobi_method
template<typename T>
class JacobiIteration_CPU
{
public:
	static bool Solve(const T* A, const T* B, int N, T* X, const int MaxIteration, const T kEps = (T)0.00001)
	{
		if (N <= 0 || A == nullptr || B == nullptr || X == nullptr)
		{
			return false;
		}
		T stack_mem[1024];
		T* heap_mem = nullptr;
		if ((size_t)N > sizeof(stack_mem) / sizeof(stack_mem[0]))
		{
			heap_mem = new T[N];
		}
		T* x0 = heap_mem ? heap_mem : stack_mem;

		bool succ = false;
		int Iter = 0;
		while (Iter++ < MaxIteration)
		{
			for (int i = 0; i < N; ++i)
			{
				T denom = A[(size_t)i * (size_t)N + (size_t)i];
				if (std::abs(denom) <= (T)1e-12)
				{
					x0[i] = X[i];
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
				x0[i] = (B[i] - beta) / denom;
			}

			T Norm = (T)0;
			for (int i = 0; i < N; i++)
			{
				Norm += (X[i] - x0[i]) * (X[i] - x0[i]);
			}

			memcpy(X, &x0[0], sizeof(X[0]) * (size_t)N);

			if (Norm < kEps)
			{
				succ = true;
				break;
			}
		}

		if (heap_mem)
		{
			delete[] heap_mem;
		}
		return succ;
	}
};

}	// namespace LinearAlgebra
}	// namespace Maths