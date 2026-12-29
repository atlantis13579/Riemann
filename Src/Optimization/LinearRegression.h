#pragma once

#include <algorithm>
#include <cstdint>

// #define USE_PSEUDO_INVERSE
#ifdef USE_PSEUDO_INVERSE
#include "../LinearSystem/MoorePenrosePseudoInverse.h"
#else
#include "../LinearSystem/GaussianElimination.h"
#endif // USE_PSEUDO_INVERSE

namespace Maths
{
namespace Optimization
{

enum class LR_solver : uint8_t
{
	Auto,
	GradientDescent,
	BatchGradientDescent,
	StochasticGradientDescent,
	NormalEquation,
};

struct LRParam
{
	LR_solver	solver = LR_solver::Auto;
	double 		learningRate = 0.1;
	int 		maxIterations = 100;
	int			batchSize = 128;
	int			epochs = 10;
	double		convergeMSE = 0.01;
};

template <typename T>
class LRModel
{
public:
	LRModel(int Dim)
	{
		dim = std::max(0, Dim);
		intercept = (T)0;
		coef = new T[2 * (dim + 1)];
		for (int i = 0; i < 2 * (dim + 1); ++i)
		{
			coef[i] = (T)0;
		}
		gradient = coef + dim + 1;
	}

	LRModel(const LRModel& other)
	{
		dim = other.dim;
		intercept = other.intercept;
		coef = new T[2 * (dim + 1)];
		for (int i = 0; i < 2 * (dim + 1); ++i)
		{
			coef[i] = other.coef[i];
		}
		gradient = coef + dim + 1;
	}

	LRModel& operator=(const LRModel& other)
	{
		if (this != &other)
		{
			T* newBuf = new T[2 * (other.dim + 1)];
			for (int i = 0; i < 2 * (other.dim + 1); ++i)
			{
				newBuf[i] = other.coef[i];
			}
			delete[] coef;
			dim = other.dim;
			intercept = other.intercept;
			coef = newBuf;
			gradient = coef + dim + 1;
		}
		return *this;
	}

	~LRModel()
	{
		if (coef)
		{
			delete[] coef;
		}
	}

	bool Fit(const T *X, const T * Y, int N, const LRParam &param)
	{
		LR_solver solver = param.solver;
		if (solver == LR_solver::Auto)
		{
			if (dim <= 8 && N <= 1024)
				solver = LR_solver::NormalEquation;
			else if (N <= 128)
				solver = LR_solver::BatchGradientDescent;
			else if (N <= 10000)
				solver = LR_solver::GradientDescent;
			else
				solver = LR_solver::StochasticGradientDescent;
		}
		
		bool succ = false;
		switch (solver) {
		case LR_solver::GradientDescent:
			succ = GradientDescent(X, Y, N, param);
			break;
		case LR_solver::BatchGradientDescent:
			succ = BatchGradientDescent(X, Y, N, param);
			break;
		case LR_solver::StochasticGradientDescent:
			succ = StochasticGradientDescent(X, Y, N, param);
			break;
		case LR_solver::NormalEquation:
			succ = NormalEquation(X, Y, N);
			break;
		default:
			break;
		}
		
		intercept = coef[dim];
		return succ;
	}

	T Eval(const T* X) const
	{
		return EvalLR(coef, dim, X);
	}

private:
	static inline T EvalLR(T* coef, int dim, const T* X)
	{
		T sum = coef[dim];
		for (int i = 0; i < dim; ++i)
		{
			sum += X[i] * coef[i];
		}
		return sum;
	}
	
	void InitCoef()
	{
		for (int i = 0; i <= dim; ++i)
		{
			coef[i] = (T)0;
		}
	}
	
	bool GradientDescent(const T* X, const T* Y, const int N, const LRParam &param)
	{
		InitCoef();

		T learningRate = (T)param.learningRate;
		for (int j = 0; j < N; ++j)
		{
			const T* pX = X + dim * j;
			const T error = EvalLR(coef, dim, pX) - Y[j];
			for (int i = 0; i < dim; ++i)
			{
				coef[i] -= learningRate * error * pX[i];
			}
			coef[dim] -= learningRate * error;
		}
		
		return true;
	}

	bool BatchGradientDescent(const T* X, const T* Y, const int N, const LRParam &param)
	{
		InitCoef();

		int it = 0;
		while (it++ < param.maxIterations)
		{
			for (int i = 0; i <= dim; ++i)
			{
				gradient[i] = 0.0f;
			}

			T mse = (T)0;
			for (int j = 0; j < N; ++j)
			{
				const T* pX = X + dim * j;
				const T error = EvalLR(coef, dim, pX) - Y[j];
				for (int i = 0; i < dim; ++i)
				{
					gradient[i] += error * pX[i];
				}
				gradient[dim] += error;
				mse += error * error;
			}

			mse /= N;
			if (mse < (T)param.convergeMSE)
			{
				break;
			}
			
			T learningRate = (T)param.learningRate;
			for (int i = 0; i <= dim; ++i)
			{
				coef[i] -= learningRate * gradient[i] / N;
			}
		}
		
		return true;
	}
	
	bool StochasticGradientDescent(const T* X, const T* Y, const int N, const LRParam& param)
	{
		if (N <= 0 || param.batchSize <= 0 || param.epochs <= 0)
		{
			return false;
		}
		InitCoef();

		int it = 0;
		int k = 0;
		const int batch = std::min(N, std::max(1, param.batchSize));
		const int totalSteps = std::max(1, (param.epochs * N + batch - 1) / batch);
		while (it++ < totalSteps)
		{
			for (int i = 0; i <= dim; ++i)
			{
				gradient[i] = (T)0;
			}

			for (int j = 0; j < batch; ++j)
			{
				const T* pX = X + dim * k;
				const T error = EvalLR(coef, dim, pX) - Y[k];
				for (int i = 0; i < dim; ++i)
				{
					gradient[i] += error * pX[i];
				}
				gradient[dim] += error;
				k = (k + 1) % N;
			}

			const T learningRate = (T)param.learningRate;
			for (int i = 0; i <= dim; ++i)
			{
				coef[i] -= learningRate * gradient[i] / (T)batch;
			}
		}

		return true;
	}

	// coef = (X^T * X)^(-1) * (X^T * Y)
	bool NormalEquation(const T* pX, const T* pY, const int N)
	{
		if (N <= 0)
		{
			return false;
		}
		const T one = (T)1;
		const int m = dim + 1;
		T* XTX = new T[2 * m * m + m];
		T* invXTX = XTX + m * m;
		T* XTY = invXTX + m * m;

		for (int i = 0; i < m; ++i)
		{
			T rhsSum = (T)0;
			for (int k = 0; k < N; ++k)
			{
				const T xi = (i < dim) ? pX[k * dim + i] : one;
				rhsSum += xi * pY[k];
			}
			XTY[i] = rhsSum;

			for (int j = i; j < m; ++j)
			{
				T sum = (T)0;
				for (int k = 0; k < N; ++k)
				{
					const T xi = (i < dim) ? pX[k * dim + i] : one;
					const T xj = (j < dim) ? pX[k * dim + j] : one;
					sum += xi * xj;
				}
				XTX[i * m + j] = sum;
			}
		}
		for (int i = 0; i < m; ++i)
		{
			for (int j = 0; j < i; ++j)
			{
				XTX[i * m + j] = XTX[j * m + i];
			}
		}

		#ifdef USE_PSEUDO_INVERSE
		const bool succ = Maths::LinearAlgebra::MoorePenrosePseudoInverse<T>()(XTX, m, invXTX);
		#else
		const bool succ = Maths::LinearAlgebra::GaussianElimination<T>()(XTX, m, invXTX, nullptr);
		#endif

		if (!succ)
		{
			delete[] XTX;
			return false;
		}

		for (int i = 0; i < m; ++i)
		{
			T sum = (T)0;
			for (int k = 0; k < m; ++k)
			{
				sum += invXTX[i * m + k] * XTY[k];
			}
			coef[i] = sum;
		}

		delete[] XTX;

		return true;
	}

public:
	T* coef;
	T intercept;
	T* gradient;
	int dim;
};

}	// namespace Optimization
}	// namespace Maths