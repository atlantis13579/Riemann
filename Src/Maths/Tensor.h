#pragma once

#include <memory.h>
#include <type_traits>

namespace Maths
{
	template <class T>
	struct Rank
	{
		static constexpr int value = 0;
	};

	template <class T, int Dim>
	struct Rank<T[Dim]>
	{
		static constexpr int value = 1 + Rank<T>::value;
	};

	template <typename DataType, int Rank>
	class Tensor
	{
	public:
		template<typename... IndexTypes>
		Tensor<DataType, Rank>(IndexTypes ...Dims)
		{
			static_assert(sizeof...(Dims) == Rank, "tensor size is not right");

			pData = nullptr;
			HoldMemory = false;
			_InitTensor(Dims...);

			Size = 1;
			for (int i = 0; i < Rank; ++i)
			{
				Size *= Dimensions[i];
				if (i == 0)
					SubDimensions[Rank - 1] = 1;
				else
					SubDimensions[Rank - i - 1] = SubDimensions[Rank - i] * Dimensions[Rank - i];
			}
			if (Size > 0)
			{
				pData = new DataType[Size];
				HoldMemory = true;
			}
		}

		Tensor<DataType, Rank>()
		{
			pData = nullptr;
			HoldMemory = false;
			Size = 0;
			for (int i = 0; i < Rank; ++i)
			{
				Dimensions[i] = 0;
				SubDimensions[i] = 0;
			}
		}

		Tensor<DataType, Rank>(const Tensor<DataType, Rank>& rhs)
		{
			_CopyFrom(rhs);
		}

		Tensor<DataType, Rank>(Tensor<DataType, Rank>&& rhs)
		{
			_MoveFrom(rhs);
		}

		~Tensor<DataType, Rank>()
		{
			_Release();
		}

		void 	Load(const DataType* p)
		{
			if (pData == nullptr || p == nullptr || Size <= 0)
			{
				return;
			}
			_CopyElements(p, std::is_trivially_copyable<DataType>());
		}

		void	LoadZero()
		{
			if (pData == nullptr || Size <= 0)
			{
				return;
			}
			_ZeroElements(std::is_trivially_copyable<DataType>());
		}

		inline constexpr int GetRank() const
		{
			return Rank;
		}

		inline int GetDimension(int Index) const
		{
			return Dimensions[Index];
		}

		inline bool SameDimension(const Tensor<DataType, Rank>& rhs)
		{
			for (int i = 0; i < Rank; ++i)
			{
				if (Dimensions[i] != rhs.Dimensions[i])
				{
					return false;
				}
			}
			return true;
		}

		int     GetSize() const
		{
			return Size;
		}

		inline Tensor<DataType, Rank>& operator=(const Tensor<DataType, Rank>& rhs)
		{
			if (this != &rhs)
			{
				_Release();
				_CopyFrom(rhs);
			}
			return *this;
		}

		inline Tensor<DataType, Rank>& operator=(Tensor<DataType, Rank>&& rhs)
		{
			if (this != &rhs)
			{
				_Release();
				_MoveFrom(rhs);
			}
			return *this;
		}

		template<typename... IndexTypes>
		inline DataType operator()(int Index, IndexTypes ...Indices) const
		{
			static_assert(sizeof...(Indices) + 1 == Rank, "indices size is not right");
			return _At(Index * SubDimensions[0], Indices...);
		}

		template<typename... IndexTypes>
		inline DataType& operator()(int Index, IndexTypes ...Indices)
		{
			static_assert(sizeof...(Indices) + 1 == Rank, "indices size is not right");
			return _At(Index * SubDimensions[0], Indices...);
		}

		template<typename DT, int nRank>
		struct SubTensor
		{
			static Tensor<DT, nRank - 1> View(const Tensor<DT, nRank>& rhs, int Index)
			{
				Tensor<DT, nRank - 1> tensor;
				if (rhs.pData == nullptr || rhs.Dimensions[0] <= 0)
				{
					return tensor;
				}
				tensor.Size = rhs.Size / rhs.Dimensions[0];
				for (int i = 0; i < nRank - 1; ++i)
				{
					tensor.Dimensions[i] = rhs.Dimensions[i + 1];
					tensor.SubDimensions[i] = rhs.SubDimensions[i + 1];
				}
				tensor.HoldMemory = false;
				tensor.pData = rhs.pData + Index * rhs.SubDimensions[0];
				return tensor;
			}
		};

		template<typename DT>
		struct SubTensor<DT, 1>
		{
			static DT View(const Tensor<DT, Rank>& rhs, int Index)
			{
				return rhs.pData[Index];
			}
		};

		typename std::conditional<Rank == 1, DataType, Tensor<DataType, Rank - 1>>::type operator[](int Index) const
		{
			return SubTensor<DataType, Rank>::View(*this, Index);
		}

	protected:
		void	_CopyElements(const DataType* p, std::true_type)
		{
			memcpy(pData, p, sizeof(DataType) * Size);
		}

		void	_CopyElements(const DataType* p, std::false_type)
		{
			for (int i = 0; i < Size; ++i)
			{
				pData[i] = p[i];
			}
		}

		void	_ZeroElements(std::true_type)
		{
			memset(pData, 0, sizeof(DataType) * Size);
		}

		void	_ZeroElements(std::false_type)
		{
			for (int i = 0; i < Size; ++i)
			{
				pData[i] = DataType();
			}
		}

		void	_Release()
		{
			if (pData && HoldMemory)
			{
				delete[]pData;
			}
			pData = nullptr;
			HoldMemory = false;
		}

		void	_CopyFrom(const Tensor<DataType, Rank>& rhs)
		{
			Size = rhs.Size;
			for (int i = 0; i < Rank; ++i)
			{
				Dimensions[i] = rhs.Dimensions[i];
				SubDimensions[i] = rhs.SubDimensions[i];
			}
			if (rhs.HoldMemory && rhs.pData)
			{
				pData = new DataType[Size];
				HoldMemory = true;
				Load(rhs.pData);
			}
			else
			{
				pData = rhs.pData;
				HoldMemory = false;
			}
		}

		void	_MoveFrom(Tensor<DataType, Rank>& rhs)
		{
			Size = rhs.Size;
			for (int i = 0; i < Rank; ++i)
			{
				Dimensions[i] = rhs.Dimensions[i];
				SubDimensions[i] = rhs.SubDimensions[i];
			}
			pData = rhs.pData;
			HoldMemory = rhs.HoldMemory;
			rhs.pData = nullptr;
			rhs.HoldMemory = false;
			rhs.Size = 0;
		}

		template<typename... IndexTypes>
		void    _InitTensor(int Dim, IndexTypes ...OtherDims)
		{
			static_assert(sizeof...(OtherDims) + 1 <= Rank, "tensor size is not right");
			Dimensions[Rank - sizeof...(OtherDims) - 1] = Dim;
			_InitTensor(OtherDims...);
		}

		void    _InitTensor()
		{
		}

		template<typename... IndexTypes>
		DataType   _At(int Base, int Index, IndexTypes ...OtherIndices) const
		{
			static_assert(sizeof...(OtherIndices) + 1 <= Rank, "indices size is not right");
			return _At(Base + SubDimensions[Rank - sizeof...(OtherIndices) - 1] * Index, OtherIndices...);
		}

		DataType   _At(int Base) const
		{
			return pData[Base];
		}

		template<typename... IndexTypes>
		DataType& _At(int Base, int Index, IndexTypes ...OtherIndices)
		{
			static_assert(sizeof...(OtherIndices) + 1 <= Rank, "indices size is not right");
			return _At(Base + SubDimensions[Rank - sizeof...(OtherIndices) - 1] * Index, OtherIndices...);
		}

		DataType& _At(int Base)
		{
			return pData[Base];
		}

	public:
		int             Size;
		int             Dimensions[Rank];
		int             SubDimensions[Rank];
		bool            HoldMemory;
		DataType*		pData;
	};
}
