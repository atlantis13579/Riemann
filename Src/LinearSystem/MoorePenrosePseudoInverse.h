#pragma once

// Compute the Moore-Penrose Pseudo Inverse of a Matrix
// pinvM = (M^T * M)^(-1) * M^T
// the pinvM has the property that : M * pinvM * M == M,

// https://en.wikipedia.org/wiki/Pseudoinversa_de_Moore-Penrose
// https://www.mathworks.com/help/matlab/ref/pinv.html

#include <string.h>
#include "DenseVector.h"
#include "DenseMatrix.h"
#include "SingularValueDecomposition.h"

namespace Maths
{
namespace LinearAlgebra
{

template<typename T>
class MoorePenrosePseudoInverse
{
public:
	bool operator()(const T* M, int nDim, T* pinvM) const
	{
		return (*this)(M, nDim, nDim, pinvM);
	}

	bool operator()(const T* M, int nRows, int nCols, T* pinvM) const
	{
		if (M == nullptr || pinvM == nullptr || nRows <= 0 || nCols <= 0)
		{
			return false;
		}
		if (nRows < nCols)
		{
			TDenseMatrix<T> MT(nCols, nRows);
			for (int i = 0; i < nRows; ++i)
			{
				for (int j = 0; j < nCols; ++j)
				{
					MT(j, i) = M[(size_t)i * (size_t)nCols + (size_t)j];
				}
			}
			TDenseMatrix<T> pinvMT(nRows, nCols);
			if (!(*this)(MT.GetData(), nCols, nRows, pinvMT.GetData()))
			{
				return false;
			}
			for (int i = 0; i < nRows; ++i)
			{
				for (int j = 0; j < nCols; ++j)
				{
					pinvM[(size_t)j * (size_t)nRows + (size_t)i] = pinvMT(i, j);
				}
			}
			return true;
		}

		TDenseVector<T> S(nCols);
		TDenseMatrix<T> InvS(nCols, nCols), U(nRows, nCols), V(nCols, nCols);
		if (!SingularValueDecomposition<T>()(M, nRows, nCols, U.GetData(), S.GetData(), V.GetData()))
		{
			return false;
		}
		U.TransposeInPlace();

		const T pinvTolerance = (T)1e-6;
		for (int i = 0; i < nCols; ++i)
		{
			S[i] = S[i] > pinvTolerance ? (T)1 / S[i] : (T)0;
		}
		InvS.LoadDiagonal(S);

		TDenseMatrix<T> P = V * InvS * U;
		memcpy(pinvM, P.GetData(), sizeof(T) * (size_t)nCols * (size_t)nRows);
		return true;
	}
};

}	// namespace LinearAlgebra
}	// namespace Maths