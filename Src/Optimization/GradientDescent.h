#pragma once

namespace Maths
{
namespace Optimization
{

template<typename gdfloatval_t>
class GradientDescentEvalFunction
{
public:
	virtual ~GradientDescentEvalFunction() {}
	virtual gdfloatval_t Evaluate(const gdfloatval_t* X, gdfloatval_t* Gradient) const = 0;
};

struct GDParam
{
	int		maxIterations = 128;
	double	learningRate = 0.1;
	double	convergeEps = 0.00001;
};

template<typename gdfloatval_t>
class GradientDescentMinimizer
{
public:
	GradientDescentMinimizer()
	{
		status = 0;
		iterations = 0;
	}

	gdfloatval_t Minimize(GradientDescentEvalFunction<gdfloatval_t>* func, int Dim, const GDParam& param)
	{
		if (func == nullptr || Dim <= 0)
		{
			return (gdfloatval_t)0;
		}
		gdfloatval_t* X = new gdfloatval_t[Dim];
		for (int i = 0; i < Dim; ++i)
		{
			X[i] = (gdfloatval_t)0;
		}
		const gdfloatval_t min_Y = Minimize(func, X, Dim, param);
		delete[] X;
		return min_Y;
	}

	gdfloatval_t Minimize(GradientDescentEvalFunction<gdfloatval_t>* func, gdfloatval_t* X, int Dim, const GDParam& param)
	{
		if (func == nullptr || X == nullptr || Dim <= 0)
		{
			return (gdfloatval_t)0;
		}
		gdfloatval_t* gradient = new gdfloatval_t[Dim];
		gdfloatval_t prev_Y = (gdfloatval_t)0;

		const gdfloatval_t learningRate = (gdfloatval_t)param.learningRate;
		const gdfloatval_t eps = (gdfloatval_t)param.convergeEps;

		iterations = 0;
		while (iterations++ < param.maxIterations)
		{
			const gdfloatval_t Y = func->Evaluate(X, gradient);
			for (int i = 0; i < Dim; ++i)
			{
				X[i] -= learningRate * gradient[i];
			}

			const gdfloatval_t diff = Y < prev_Y ? prev_Y - Y : Y - prev_Y;
			prev_Y = Y;
			if (iterations > 1 && diff < eps)
			{
				break;
			}
		}
		const gdfloatval_t min_Y = func->Evaluate(X, gradient);
		delete[] gradient;
		return min_Y;
	}

public:
	int status;
	int iterations;
};

}	// namespace Optimization
}	// namespace Maths