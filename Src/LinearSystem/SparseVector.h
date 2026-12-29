#pragma once

#include <string.h>
#include <vector>
#include "../Maths/Maths.h"
#include "DenseVector.h"

namespace Maths
{
namespace LinearAlgebra
{

template<typename T>
class TSparseVector
{
public:
	TSparseVector(const T *A, int m)
	{
		m_Size = m;
		m_NumEntries = 0;
		for (int i = 0; i < m; i++)
		{
			if (!Maths::FuzzyZero(A[i]))
			{
				++m_NumEntries;
			}
		}

		m_Entries = nullptr;
		m_Indices = nullptr;

		if (m_NumEntries > 0)
		{
			m_Entries = new T[m_NumEntries];
			m_Indices = new int[m_NumEntries];

			memset(m_Entries, 0, sizeof(m_Entries[0])*m_NumEntries);
			memset(m_Indices, 0, sizeof(m_Indices[0])*m_NumEntries);

			int k = 0;
			for (int i = 0; i < m; i++)
			{
				if (!Maths::FuzzyZero(A[i]))
				{
					m_Entries[k] = A[i];
					m_Indices[k] = i;
					k++;
				}
			}
		}
	}

	TSparseVector(const TSparseVector& rhs)
		: m_Entries(nullptr)
		, m_Indices(nullptr)
		, m_NumEntries(rhs.m_NumEntries)
		, m_Size(rhs.m_Size)
	{
		if (m_NumEntries > 0)
		{
			m_Entries = new T[m_NumEntries];
			m_Indices = new int[m_NumEntries];
			for (int i = 0; i < m_NumEntries; ++i)
			{
				m_Entries[i] = rhs.m_Entries[i];
				m_Indices[i] = rhs.m_Indices[i];
			}
		}
	}

	TSparseVector& operator=(const TSparseVector& rhs)
	{
		if (this != &rhs)
		{
			delete[] m_Entries;
			delete[] m_Indices;
			m_Entries = nullptr;
			m_Indices = nullptr;
			m_NumEntries = rhs.m_NumEntries;
			m_Size = rhs.m_Size;
			if (m_NumEntries > 0)
			{
				m_Entries = new T[m_NumEntries];
				m_Indices = new int[m_NumEntries];
				for (int i = 0; i < m_NumEntries; ++i)
				{
					m_Entries[i] = rhs.m_Entries[i];
					m_Indices[i] = rhs.m_Indices[i];
				}
			}
		}
		return *this;
	}

	TSparseVector(TSparseVector&& rhs)
		: m_Entries(rhs.m_Entries)
		, m_Indices(rhs.m_Indices)
		, m_NumEntries(rhs.m_NumEntries)
		, m_Size(rhs.m_Size)
	{
		rhs.m_Entries = nullptr;
		rhs.m_Indices = nullptr;
		rhs.m_NumEntries = 0;
		rhs.m_Size = 0;
	}

	TSparseVector& operator=(TSparseVector&& rhs)
	{
		if (this != &rhs)
		{
			delete[] m_Entries;
			delete[] m_Indices;
			m_Entries = rhs.m_Entries;
			m_Indices = rhs.m_Indices;
			m_NumEntries = rhs.m_NumEntries;
			m_Size = rhs.m_Size;
			rhs.m_Entries = nullptr;
			rhs.m_Indices = nullptr;
			rhs.m_NumEntries = 0;
			rhs.m_Size = 0;
		}
		return *this;
	}

	~TSparseVector()
	{
		if (m_Entries)
		{
			delete[]m_Entries;
			m_Entries = nullptr;
		}
		if (m_Indices)
		{
			delete[]m_Indices;
			m_Indices = nullptr;
		}
	}
	
	TDenseVector<T>	ToDense() const
	{
		TDenseVector<T> R(m_Size);
		R.LoadZero();
		for (int k = 0; k < m_NumEntries; ++k)
		{
			int i = m_Indices[k];
			R[i] = m_Entries[k];
		}
		return std::move(R);
	}

private:
	T 	*m_Entries;
	int *m_Indices;
	int m_NumEntries;
	int m_Size;
};

using SparseVector = TSparseVector<float>;

}	// namespace LinearAlgebra
}	// namespace Maths