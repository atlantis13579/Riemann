#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string.h>

namespace Maths
{
namespace LinearAlgebra
{

#define matInvM(i, j)		(InvM[(size_t)(i) * (size_t)nDim + (size_t)(j)])

template<typename T>
class GaussianElimination
{
public:
	bool operator()(const T* M, int nDim, T* InvM, T* Determinant) const
	{
		if (nDim <= 0 || M == nullptr)
		{
			if (Determinant)
			{
				*Determinant = (T)0;
			}
			return false;
		}

		alignas(T) alignas(int) char stack_mem[8 * 64 * 64 + 3 * 4 * 64];
		char* heap_mem = nullptr;

		const size_t nSize = (size_t)nDim * (size_t)nDim;
		int* colIndex = nullptr;
		const bool needInverse = InvM != nullptr;

		const size_t matBytes = !needInverse ? ((sizeof(T) * nSize + alignof(int) - 1) & ~(alignof(int) - 1)) : 0;
		const size_t mem_size = matBytes + sizeof(int) * 3 * (size_t)nDim;
		if (mem_size > sizeof(stack_mem))
		{
			heap_mem = new char[mem_size];
		}

		char* base_mem = heap_mem ? heap_mem : stack_mem;
		if (!needInverse)
		{
			InvM = reinterpret_cast<T*>(base_mem);
			colIndex = reinterpret_cast<int*>(base_mem + matBytes);
		}
		else
		{
			colIndex = reinterpret_cast<int*>(base_mem);
		}

		int* rowIndex = colIndex + nDim;
		int* pivoted = colIndex + 2 * nDim;

		if (InvM != M)
		{
			memcpy(InvM, M, nSize * sizeof(T));
		}
		memset(pivoted, 0, sizeof(pivoted[0]) * (size_t)nDim);

		const T zero = (T)0;
		const T one = (T)1;
		bool odd = false;
		if (Determinant)
		{
			*Determinant = one;
		}

		int i1, i2, row = 0, col = 0;
		for (int i0 = 0; i0 < nDim; ++i0)
		{
			T maxVal = zero;
			for (i1 = 0; i1 < nDim; ++i1)
			{
				if (pivoted[i1] != 0)
				{
					continue;
				}
				
				for (i2 = 0; i2 < nDim; ++i2)
				{
					if (pivoted[i2] != 0)
					{
						continue;
					}
					
					T Val = matInvM(i1, i2);
					T absVal = (Val >= zero ? Val : -Val);
					if (absVal > maxVal)
					{
						maxVal = absVal;
						row = i1;
						col = i2;
					}
				}
			}

			if (fabs(maxVal) <= (T)1e-12)
			{
				if (needInverse)
				{
					memset(InvM, 0, nSize * sizeof(T));
				}
				if (Determinant)
				{
					*Determinant = zero;
				}

				if (heap_mem)
				{
					delete[] heap_mem;
				}
				return false;
			}

			pivoted[col] = 1;

			if (row != col)
			{
				odd = !odd;
				for (int i = 0; i < nDim; ++i)
				{
					T t = matInvM(row, i);
					matInvM(row, i) = matInvM(col, i);
					matInvM(col, i) = t;
				}
			}

			rowIndex[i0] = row;
			colIndex[i0] = col;

			T diagonal = matInvM(col, col);
			if (Determinant)
			{
				*Determinant *= diagonal;
			}
			T inv = one / diagonal;
			matInvM(col, col) = one;
			for (i2 = 0; i2 < nDim; ++i2)
			{
				matInvM(col, i2) *= inv;
			}

			for (i1 = 0; i1 < nDim; ++i1)
			{
				if (i1 == col)
				{
					continue;
				}
				
				T save = matInvM(i1, col);
				matInvM(i1, col) = zero;
				for (i2 = 0; i2 < nDim; ++i2)
				{
					matInvM(i1, i2) -= matInvM(col, i2) * save;
				}
			}
		}

		if (InvM)
		{
			for (i1 = nDim - 1; i1 >= 0; --i1)
			{
				if (rowIndex[i1] == colIndex[i1])
				{
					continue;
				}
				
				for (i2 = 0; i2 < nDim; ++i2)
				{
					T t = matInvM(i2, rowIndex[i1]);
					matInvM(i2, rowIndex[i1]) = matInvM(i2, colIndex[i1]);
					matInvM(i2, colIndex[i1]) = t;
				}
			}
		}

		if (odd && Determinant)
		{
			*Determinant = -*Determinant;
		}

		if (heap_mem)
		{
			delete[] heap_mem;
		}

		return true;
	}
};

}	// namespace LinearAlgebra
}	// namespace Maths