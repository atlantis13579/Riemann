#pragma once

#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

namespace Maths
{
namespace LinearAlgebra
{

template<typename T>
class TDenseVector
{
public:
	explicit TDenseVector() : mSize(0), pData(nullptr)
	{
	}

	explicit TDenseVector(int nSize)
		: mSize(nSize > 0 ? nSize : 0)
		, mData(nSize > 0 ? nSize : 0)
	{
		pData = mData.empty() ? nullptr : mData.data();
	}

	explicit TDenseVector(int nSize, T Val)
		: mSize(nSize > 0 ? nSize : 0)
		, mData(nSize > 0 ? nSize : 0, Val)
	{
		pData = mData.empty() ? nullptr : mData.data();
	}

	TDenseVector(const TDenseVector<T>& v) : mSize(v.mSize)
	{
		if (!v.mData.empty())
		{
			mData = v.mData;
		}
		else if (v.pData != nullptr && v.mSize > 0)
		{
			mData.assign(v.pData, v.pData + v.mSize);
		}
		pData = mData.empty() ? nullptr : mData.data();
	}

	TDenseVector(TDenseVector<T>&& v) : mSize(v.mSize)
	{
		mData = std::move(v.mData);
		pData = !mData.empty() ? mData.data() : v.pData;
		v.mSize = 0;
		v.pData = nullptr;
	}

	explicit TDenseVector(T* p, int nSize) : mSize(nSize > 0 ? nSize : 0)
	{
		pData = p;
	}
	
	void SetSize(int nSize)
	{
		mSize = nSize > 0 ? nSize : 0;
		mData.resize(mSize);
		pData = mData.empty() ? nullptr : mData.data();
	}

	inline int		GetSize() const
	{
		return mSize;
	}

	inline T*		GetData()
	{
		return pData;
	}

	inline const T*	GetData() const
	{
		return pData;
	}

	inline int		GetDataSize() const
	{
		return mSize * sizeof(T);
	}

	bool			HoldsMemory() const
	{
		return mData.size() > 0 || pData == nullptr;
	}

	void			Assign(const TDenseVector<T>& rhs)
	{
		if (!HoldsMemory())
		{
			if (mSize > 0 && pData != nullptr && rhs.GetData() != nullptr && rhs.GetSize() >= mSize)
			{
				memcpy(pData, rhs.GetData(), (size_t)mSize * sizeof(T));
			}
		}
		else
		{
			SetSize(rhs.GetSize());
			if (mSize > 0 && pData != nullptr && rhs.GetData() != nullptr)
			{
				memcpy(pData, rhs.GetData(), (size_t)mSize * sizeof(T));
			}
		}
	}

	inline const T& operator[](int i) const
	{
		return pData[i];
	}

	inline T&		operator[](int i)
	{
		return pData[i];
	}

	TDenseVector<T>& operator=(const TDenseVector<T>& v)
	{
		if (this != &v)
		{
			mSize = v.mSize;
			if (!v.mData.empty())
			{
				mData = v.mData;
			}
			else if (v.pData != nullptr && v.mSize > 0)
			{
				mData.assign(v.pData, v.pData + v.mSize);
			}
			else
			{
				mData.clear();
			}
			pData = mData.empty() ? nullptr : mData.data();
		}
		return *this;
	}

	TDenseVector<T>& operator=(TDenseVector<T>&& v)
	{
		if (this != &v)
		{
			mSize = v.mSize;
			mData = std::move(v.mData);
			pData = !mData.empty() ? mData.data() : v.pData;
			v.mSize = 0;
			v.pData = nullptr;
		}
		return *this;
	}

	TDenseVector<T> operator+(const TDenseVector<T>& v) const
	{
		if (GetSize() != v.GetSize())
		{
			return TDenseVector<T>();
		}

		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] += v.pData[i];
		}
		return std::move(Ret);
	}

	TDenseVector<T> operator-(const TDenseVector<T>& v) const
	{
		if (GetSize() != v.GetSize())
		{
			return TDenseVector<T>();
		}

		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] -= v.pData[i];
		}
		return std::move(Ret);
	}

	TDenseVector<T> operator*(const TDenseVector<T>& v) const
	{
		if (GetSize() != v.GetSize())
		{
			return TDenseVector<T>();
		}

		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] *= v.pData[i];
		}
		return std::move(Ret);
	}

	TDenseVector<T> operator+(T k) const
	{
		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] += k;
		}
		return std::move(Ret);
	}

	TDenseVector<T> operator-(T k) const
	{
		return operator+(-k);
	}

	TDenseVector<T> operator*(T k) const
	{
		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] *= k;
		}
		return std::move(Ret);
	}

	TDenseVector<T> operator/(T k) const
	{
		return operator*((T)1 / k);
	}

	TDenseVector<T> operator-() const
	{
		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] = -Ret[i];
		}
		return std::move(Ret);
	}

	void	 operator+= (const TDenseVector<T>& v)
	{
		if (GetSize() != v.GetSize())
		{
			return;
		}

		for (int i = 0; i < GetSize(); ++i)
		{
			pData[i] += v.pData[i];
		}
	}

	void	 operator-= (const TDenseVector<T>& v)
	{
		if (GetSize() != v.GetSize())
		{
			return;
		}

		for (int i = 0; i < GetSize(); ++i)
		{
			pData[i] -= v.pData[i];
		}
	}

	void	 operator*= (const TDenseVector<T>& v)
	{
		if (GetSize() != v.GetSize())
		{
			return;
		}

		for (int i = 0; i < GetSize(); ++i)
		{
			pData[i] *= v.pData[i];
		}
	}

	void	 operator/= (const TDenseVector<T>& v)
	{
		if (GetSize() != v.GetSize())
		{
			return;
		}

		for (int i = 0; i < GetSize(); ++i)
		{
			pData[i] /= v.pData[i];
		}
	}

	void	 operator+= (T k)
	{
		for (int i = 0; i < GetSize(); ++i)
		{
			pData[i] += k;
		}
	}

	void	 operator-= (T k)
	{
		operator+=(-k);
	}

	void	 operator*= (T k)
	{
		for (int i = 0; i < GetSize(); ++i)
		{
			pData[i] *= k;
		}
	}

	void	 operator/= (T k)
	{
		operator*= ((T)1 / k);
	}

	bool	operator>(T val) const
	{
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] > val))
				return false;
		}
		return true;
	}

	bool	operator>=(T val) const
	{
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] >= val))
				return false;
		}
		return true;
	}

	bool	operator<(T val) const
	{
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] < val))
				return false;
		}
		return true;
	}

	bool	operator<=(T val) const
	{
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] <= val))
				return false;
		}
		return true;
	}

	bool	operator>(const TDenseVector<T>& rhs) const
	{
		if (GetSize() != rhs.GetSize())
			return false;
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] > rhs.pData[i]))
				return false;
		}
		return true;
	}

	bool	operator>=(const TDenseVector<T>& rhs) const
	{
		if (GetSize() != rhs.GetSize())
			return false;
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] >= rhs.pData[i]))
				return false;
		}
		return true;
	}

	bool	operator<(const TDenseVector<T>& rhs) const
	{
		if (GetSize() != rhs.GetSize())
			return false;
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] < rhs.pData[i]))
				return false;
		}
		return true;
	}

	bool	operator<=(const TDenseVector<T>& rhs) const
	{
		if (GetSize() != rhs.GetSize())
			return false;
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] <= rhs.pData[i]))
				return false;
		}
		return true;
	}

	bool	operator==(const TDenseVector<T>& rhs) const
	{
		if (GetSize() != rhs.GetSize())
			return false;
		for (int i = 0; i < GetSize(); ++i)
		{
			if (!(pData[i] == rhs.pData[i]))
				return false;
		}
		return true;
	}

	bool	operator!=(const TDenseVector<T>& rhs) const
	{
		return !(*this == rhs);
	}
	
	TDenseVector<T> Inverse() const
	{
		TDenseVector<T> Ret(*this);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] = (T)1 / Ret[i];
		}
		return std::move(Ret);
	}

	bool		FuzzyEqual(const TDenseVector<T>& rhs, const T Eps = (T)1e-6f) const
	{
		if (GetSize() != rhs.GetSize())
			return false;
		for (int i = 0; i < GetSize(); ++i)
		{
			if (std::abs(pData[i] - rhs.pData[i]) > Eps)
				return false;
		}
		return true;
	}

	T			Dot(const TDenseVector<T>& v) const
	{
		if (GetSize() != v.GetSize())
		{
			return (T)0;
		}

		T dp = (T)0;
		for (int i = 0; i < mSize; ++i)
		{
			dp += pData[i] * v.pData[i];
		}
		return dp;
	}

	TDenseVector<T> Min(const TDenseVector<T>& v) const
	{
		if (GetSize() != v.GetSize())
		{
			return TDenseVector<T>();
		}
		TDenseVector<T> Ret(mSize);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] = std::min(pData[i], v.pData[i]);
		}
		return Ret;
	}

	TDenseVector<T> Max(const TDenseVector<T>& v) const
	{
		if (GetSize() != v.GetSize())
		{
			return TDenseVector<T>();
		}
		TDenseVector<T> Ret(mSize);
		for (int i = 0; i < GetSize(); ++i)
		{
			Ret[i] = std::max(pData[i], v.pData[i]);
		}
		return Ret;
	}

	static TDenseVector<T> Lerp(const TDenseVector<T>& start, const TDenseVector<T>& end, float t)
	{
		if (start.mSize != end.mSize)
		{
			return TDenseVector<T>();
		}
		TDenseVector<T> Ret(start.mSize);
		for (int i = 0; i < start.mSize; ++i)
		{
			Ret[i] = start[i] * (1.0f - t) + end[i] * t;
		}
		return Ret;
	}

	T			L1Norm() const
	{
		T sum = (T)0;
		for (int i = 0; i < mSize; ++i)
		{
			sum += std::abs(pData[i]);
		}
		return sum;
	}

	T			L2Norm() const
	{
		T sum = (T)0;
		for (int i = 0; i < mSize; ++i)
		{
			sum += pData[i] * pData[i];
		}
		return std::sqrt(sum);
	}

	T			LpNorm(int p) const
	{
		T sum = (T)0;
		for (int i = 0; i < mSize; ++i)
		{
			sum += std::pow(std::abs(pData[i]), p);
		}
		return std::pow(sum, (T)1 / p);
	}

	T			LInfinityNorm() const
	{
		if (mSize <= 0 || pData == nullptr)
		{
			return (T)0;
		}
		T maxVal = std::abs(pData[0]);
		for (int i = 1; i < mSize; ++i)
		{
			maxVal = std::max(maxVal, std::abs(pData[i]));
		}
		return maxVal;
	}

	void		LoadZero()
	{
		if (pData != nullptr && mSize > 0)
		{
			memset(pData, 0, sizeof(T) * (size_t)mSize);
		}
	}

	bool		IsZero(T Eps) const
	{
		T dp = (T)0;
		for (int i = 0; i < mSize; ++i)
		{
			dp += pData[i] * pData[i];
		}
		return dp < Eps;
	}

private:
	int				mSize;
	std::vector<T>	mData;
	T* 				pData;
};

template <typename T>
inline TDenseVector<T> operator* (T s, const TDenseVector<T>& v)
{
	return v * s;
}

using DenseVector = TDenseVector<float>;

}	// namespace LinearAlgebra
}	// namespace Maths
