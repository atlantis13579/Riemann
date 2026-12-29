#pragma once

#include <algorithm>
#include <utility>
#include <vector>
#include "../LinearSystem/DenseMatrix.h"

namespace Maths
{
namespace Optimization
{

template<typename T>
class PrincipalComponentAnalysis
{
public:
	void Fit(const Maths::LinearAlgebra::TDenseMatrix<T>& Data)
	{
		const int Dim = Data.GetRows();
		const int n = Data.GetCols();
		if (Dim <= 0 || n <= 0)
		{
			return;
		}
		means.SetSize(Dim);

		for (int i = 0; i < Dim; ++i)
		{
			const T* p = Data[i];
			T sum = (T)0;
			for (int j = 0; j < n; ++j)
			{
				sum += p[j];
			}
			means[i] = sum / (T)n;
		}

		covariance.SetSize(Dim, Dim);
		for (int i = 0; i < Dim; ++i)
		{
			for (int j = i; j < Dim; ++j)
			{
				const T* pi = Data[i];
				const T* pj = Data[j];
				T sum = (T)0;
				for (int k = 0; k < n; ++k)
				{
					sum += (pi[k] - means[i]) * (pj[k] - means[j]);
				}
				covariance(i, j) = sum / (T)n;
			}
		}

		for (int i = 0; i < Dim; ++i)
		{
			for (int j = 0; j < i; ++j)
			{
				covariance(i, j) = covariance(j, i);
			}
		}

		Maths::LinearAlgebra::TDenseVector<T> rawEigens;
		Maths::LinearAlgebra::TDenseMatrix<T> rawVectors;
		covariance.EigenDecompose(rawEigens, rawVectors);

		std::vector<std::pair<T, int>> order((size_t)Dim);
		for (int i = 0; i < Dim; ++i)
		{
			order[(size_t)i] = std::pair<T, int>(rawEigens[i], i);
		}
		std::sort(order.begin(), order.end(), [](const std::pair<T, int>& a, const std::pair<T, int>& b)
		{
			return a.first > b.first;
		});

		eigens.SetSize(Dim);
		componentsMatrix.SetSize(Dim, Dim);
		for (int col = 0; col < Dim; ++col)
		{
			const int srcCol = order[(size_t)col].second;
			eigens[col] = order[(size_t)col].first;
			for (int row = 0; row < Dim; ++row)
			{
				componentsMatrix(row, col) = rawVectors(row, srcCol);
			}
		}
	}

	void TopKComponents(int k)
	{
		const int count = eigens.GetSize();
		const int keep = std::max(0, std::min(k, count));
		for (int i = keep; i < count; ++i)
		{
			eigens[i] = (T)0;
			componentsMatrix.SetColZero(i);
		}
	}

	void Transform(Maths::LinearAlgebra::TDenseMatrix<T>& src)
	{
		const int Dim = src.GetRows();
		const int n = src.GetCols();
		if (Dim != means.GetSize() || componentsMatrix.GetRows() != Dim)
		{
			return;
		}
		Maths::LinearAlgebra::TDenseMatrix<T> centered(Dim, n);
		for (int i = 0; i < Dim; ++i)
		{
			for (int j = 0; j < n; ++j)
			{
				centered(i, j) = src(i, j) - means[i];
			}
		}
		src = componentsMatrix.Transpose() * centered;
	}

	void Transform(Maths::LinearAlgebra::TDenseVector<T>& src)
	{
		const int Dim = src.GetSize();
		if (Dim != means.GetSize() || componentsMatrix.GetRows() != Dim)
		{
			return;
		}
		Maths::LinearAlgebra::TDenseVector<T> centered(Dim);
		for (int i = 0; i < Dim; ++i)
		{
			centered[i] = src[i] - means[i];
		}
		src = componentsMatrix.Transpose() * centered;
	}

public:
	Maths::LinearAlgebra::TDenseVector<T> means;
	Maths::LinearAlgebra::TDenseMatrix<T> covariance;
	Maths::LinearAlgebra::TDenseVector<T> eigens;
	Maths::LinearAlgebra::TDenseMatrix<T> componentsMatrix;
};


template<typename T>
class PrincipalComponentAnalysisRowWise
{
public:
	void Fit(const Maths::LinearAlgebra::TDenseMatrix<T>& Data)
	{
		const int Dim = Data.GetCols();
		const int n = Data.GetRows();
		if (Dim <= 0 || n <= 0)
		{
			return;
		}
		means.SetSize(Dim);
		means.LoadZero();
		for (int i = 0; i < n; ++i)
		{
			for (int j = 0; j < Dim; ++j)
			{
				means[j] += Data[i][j];
			}
		}
		means /= (T)n;

		covariance.SetSize(Dim, Dim);
		for (int i = 0; i < Dim; ++i)
		{
			for (int j = i; j < Dim; ++j)
			{
				T sum = (T)0;
				for (int k = 0; k < n; ++k)
				{
					sum += (Data[k][i] - means[i]) * (Data[k][j] - means[j]);
				}
				covariance(i, j) = sum / (T)n;
			}
		}

		for (int i = 0; i < Dim; ++i)
		{
			for (int j = 0; j < i; ++j)
			{
				covariance(i, j) = covariance(j, i);
			}
		}

		Maths::LinearAlgebra::TDenseVector<T> rawEigens;
		Maths::LinearAlgebra::TDenseMatrix<T> rawVectors;
		covariance.EigenDecompose(rawEigens, rawVectors);

		std::vector<std::pair<T, int>> order((size_t)Dim);
		for (int i = 0; i < Dim; ++i)
		{
			order[(size_t)i] = std::pair<T, int>(rawEigens[i], i);
		}
		std::sort(order.begin(), order.end(), [](const std::pair<T, int>& a, const std::pair<T, int>& b)
		{
			return a.first > b.first;
		});

		eigens.SetSize(Dim);
		componentsMatrix.SetSize(Dim, Dim);
		for (int col = 0; col < Dim; ++col)
		{
			const int srcCol = order[(size_t)col].second;
			eigens[col] = order[(size_t)col].first;
			for (int row = 0; row < Dim; ++row)
			{
				componentsMatrix(row, col) = rawVectors(row, srcCol);
			}
		}
	}

	void TopKComponents(int k)
	{
		const int count = eigens.GetSize();
		const int keep = std::max(0, std::min(k, count));
		for (int i = keep; i < count; ++i)
		{
			eigens[i] = (T)0;
			componentsMatrix.SetColZero(i);
		}
	}

	void Transform(Maths::LinearAlgebra::TDenseMatrix<T>& src)
	{
		const int n = src.GetRows();
		const int Dim = src.GetCols();
		if (Dim != means.GetSize() || componentsMatrix.GetRows() != Dim)
		{
			return;
		}
		Maths::LinearAlgebra::TDenseMatrix<T> centered(n, Dim);
		for (int i = 0; i < n; ++i)
		{
			for (int j = 0; j < Dim; ++j)
			{
				centered(i, j) = src(i, j) - means[j];
			}
		}
		src = centered * componentsMatrix;
	}

	void Transform(Maths::LinearAlgebra::TDenseVector<T>& src)
	{
		const int Dim = src.GetSize();
		if (Dim != means.GetSize() || componentsMatrix.GetRows() != Dim)
		{
			return;
		}
		Maths::LinearAlgebra::TDenseVector<T> centered(Dim);
		for (int i = 0; i < Dim; ++i)
		{
			centered[i] = src[i] - means[i];
		}
		src = componentsMatrix.Transpose() * centered;
	}

public:
	Maths::LinearAlgebra::TDenseVector<T> means;
	Maths::LinearAlgebra::TDenseMatrix<T> covariance;
	Maths::LinearAlgebra::TDenseVector<T> eigens;
	Maths::LinearAlgebra::TDenseMatrix<T> componentsMatrix;
};

}	// namespace Optimization
}	// namespace Maths