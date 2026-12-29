#pragma once

// A = QR where Q is an orthogonal matrix and R is an upper triangular matrix

// https://en.wikipedia.org/wiki/QR_decomposition

#include <cmath>
#include <string.h>
#include <vector>
#include "gemm.inl"

namespace Maths
{
namespace LinearAlgebra
{

template <typename T>
class QRDecomposition
{
public:
	bool operator()(const T* A, int nRows, int nCols, T* Q, T* R) const
	{
		if (nRows <= 0 || nCols <= 0 || A == nullptr || Q == nullptr || R == nullptr)
		{
			return false;
		}

		qr_householder_reflections(A, Q, R, nRows, nCols);
		return true;
	}

private:
	// https://en.wikipedia.org/wiki/Householder_transformation
	static void qr_householder_reflections(const T* a, T* q, T* r, int m, int n)
	{
		std::vector<T> work((size_t)m + (size_t)n);
		T* v = work.data();
		T* tau = v + m;

		memset(q, 0, sizeof(T) * (size_t)m * (size_t)m);
		for (int i = 0; i < m; ++i)
		{
			q[(size_t)i * (size_t)m + (size_t)i] = (T)1;
		}

		if (r != a)
		{
			memcpy(r, a, sizeof(T) * (size_t)m * (size_t)n);
		}

		const int k_max = m < n ? m : n;
		for (int i = 0; i < k_max; ++i)
		{
			const int len = m - i;
			for (int j = 0; j < len; ++j)
			{
				v[j] = r[(size_t)(j + i) * (size_t)n + (size_t)i];
			}
			T norm = compute_norm(v, len);
			if (norm <= (T)1e-30)
			{
				continue;
			}

			v[0] += (v[0] >= (T)0) ? norm : -norm;
			norm = compute_norm(v, len);
			if (norm <= (T)1e-30)
			{
				continue;
			}

			for (int j = 0; j < len; ++j)
			{
				v[j] /= norm;
			}

			// Apply Householder reflection to R: R[i:m, i:n] -= 2 * v * (v^T * R[i:m, i:n])
			for (int col = i; col < n; ++col)
			{
				tau[col] = (T)0;
			}
			for (int j = 0; j < len; ++j)
			{
				const T vj = v[j];
				const T* r_row = r + (size_t)(i + j) * (size_t)n;
				for (int col = i; col < n; ++col)
				{
					tau[col] += vj * r_row[col];
				}
			}
			for (int j = 0; j < len; ++j)
			{
				const T scale = (T)2 * v[j];
				T* r_row = r + (size_t)(i + j) * (size_t)n;
				for (int col = i; col < n; ++col)
				{
					r_row[col] -= scale * tau[col];
				}
			}

			// Apply Householder reflection to Q: Q[0:m, i:m] -= 2 * (Q[0:m, i:m] * v) * v^T
			for (int row = 0; row < m; ++row)
			{
				T* q_row = q + (size_t)row * (size_t)m;
				T dot = (T)0;
				for (int j = 0; j < len; ++j)
				{
					dot += q_row[i + j] * v[j];
				}
				const T scale = (T)2 * dot;
				for (int j = 0; j < len; ++j)
				{
					q_row[i + j] -= scale * v[j];
				}
			}
		}

		for (int i = 0; i < k_max; ++i)
		{
			if (r[(size_t)i * (size_t)n + (size_t)i] >= (T)0)
			{
				continue;
			}

			for (int j = 0; j < n; ++j)
			{
				r[(size_t)i * (size_t)n + (size_t)j] = -r[(size_t)i * (size_t)n + (size_t)j];
			}
			for (int j = 0; j < m; ++j)
			{
				q[(size_t)j * (size_t)m + (size_t)i] = -q[(size_t)j * (size_t)m + (size_t)i];
			}
		}
	}

	static void qr_gram_schmidt(const T* a, T* q, T* r, int m, int n)
	{
	}

	static void qr_givens_rotations(const T* a, T* q, T* r, int m, int n)
	{
	}

	static T compute_norm(T* v, int k)
	{
		T sum = (T)0;
		for (int i = 0; i < k; i++) {
			sum += v[i] * v[i];
		}
		return sqrt(sum);
	}
};

}	// namespace LinearAlgebra
}	// namespace Maths