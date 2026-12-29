#pragma once

#include <cmath>
#include <vector>
#include "../Maths/Maths.h"
#include "../LinearSystem/SparseMatrix.h"

class SparseConjugateGradientSolver
{
public:
	SparseConjugateGradientSolver()
		: r(nullptr)
		, d(nullptr)
		, q(nullptr)
		, temp(nullptr)
		, m_Size(0)
		, m_MaxIterations(100)
		, m_Epsilon(0.0001f)
		, m_SparseA(nullptr)
	{
	}

	SparseConjugateGradientSolver(const SparseConjugateGradientSolver&) = delete;
	SparseConjugateGradientSolver& operator=(const SparseConjugateGradientSolver&) = delete;

	~SparseConjugateGradientSolver()
	{
		Release();
	}

	void Release()
	{
		if (m_SparseA)
		{
			delete m_SparseA;
			m_SparseA = nullptr;
		}
		if (r)
		{
			delete[] r;
			r = nullptr;
		}
		if (d)
		{
			delete[] d;
			d = nullptr;
		}
		if (q)
		{
			delete[] q;
			q = nullptr;
		}
		if (temp)
		{
			delete[] temp;
			temp = nullptr;
		}
		m_Size = 0;
	}

	void InitSparseSolverCompressed3x3(const float* A, int n)
	{
		Release();
		if (A == nullptr || n <= 0)
		{
			return;
		}
		m_Size = n * 3;
		m_SparseA = new Maths::LinearAlgebra::SparseMatrix(A, n, n);

		r = new float[m_Size];
		d = new float[m_Size];
		q = new float[m_Size];
		temp = new float[m_Size];
	}

	void SolveSparseCompressed3x3(float* x, const float* b)
	{
		if (m_SparseA == nullptr || m_Size <= 0 || x == nullptr || b == nullptr)
		{
			return;
		}
		for (int i = 0; i < m_Size; ++i)
		{
			r[i] = 0.0f;
			d[i] = 0.0f;
			q[i] = 0.0f;
		}

		m_SparseA->MulXCompressed3x3(x, temp);

		for (int i = 0; i < m_Size; ++i)
		{
			r[i] = b[i] - temp[i];
			d[i] = r[i];
		}

		int it = 0;
		float deltaNew = Dot(r, r, m_Size);
		const float delta0 = deltaNew;

		while (it < m_MaxIterations && deltaNew > m_Epsilon * m_Epsilon * delta0)
		{
			it++;

			m_SparseA->MulXCompressed3x3(d, q);

			const float dq = Dot(d, q, m_Size);
			if (!std::isfinite(dq) || fabsf(dq) <= 1.0e-20f)
			{
				break;
			}
			const float alpha = deltaNew / dq;

			for (int i = 0; i < m_Size; ++i)
			{
				x[i] = x[i] + alpha * d[i];
			}

			if (it % 50 == 0)
			{
				m_SparseA->MulXCompressed3x3(x, temp);
				for (int i = 0; i < m_Size; ++i)
				{
					r[i] = b[i] - temp[i];
				}
			}
			else
			{
				for (int i = 0; i < m_Size; ++i)
				{
					r[i] = r[i] - alpha * q[i];
				}
			}

			const float deltaOld = deltaNew;
			deltaNew = Dot(r, r, m_Size);
			if (!std::isfinite(deltaNew) || fabsf(deltaOld) <= 1.0e-30f)
			{
				break;
			}
			const float beta = deltaNew / deltaOld;

			for (int i = 0; i < m_Size; ++i)
			{
				d[i] = r[i] + beta * d[i];
			}
		}
	}

	static float Dot(const float* a, const float* b, int n)
	{
		float dp = 0.0f;
		for (int i = 0; i < n; ++i)
		{
			dp += a[i] * b[i];
		}
		return dp;
	}

private:
	float* r;
	float* d;
	float* q;
	float* temp;
	int m_Size;
	int m_MaxIterations;
	float m_Epsilon;
	Maths::LinearAlgebra::SparseMatrix* m_SparseA;
};

