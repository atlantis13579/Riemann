#pragma once

#include <algorithm>
#include <vector>

namespace Riemann
{
	template<class T>
	class DynamicArray : public std::vector<T>
	{
	public:
		DynamicArray()
		{
		}

		explicit DynamicArray(int i) : std::vector<T>(i)
		{
		}

		DynamicArray(int i, const T& default_val) : std::vector<T>(i, default_val)
		{
		}

		DynamicArray(const std::initializer_list<T> &list) : std::vector<T>(list)
		{
		}

		~DynamicArray()
		{
		}

		inline void insert_at(int idx, const T& v, bool preserve_order = true)
		{
			if (idx < 0 || (size_t)idx > this->size())
			{
				return;
			}
			T val = v;
			if (preserve_order)
			{
				this->insert(this->begin() + idx, val);
			}
			else
			{
				const size_t old_size = this->size();
				this->resize(old_size + 1);
				T* p = this->data();
				if ((size_t)idx < old_size)
				{
					p[old_size] = p[idx];
				}
				p[idx] = val;
			}
		}

		inline void remove_at(int idx, bool preserve_order = true)
		{
			if (idx < 0 || (size_t)idx >= this->size())
			{
				return;
			}
			if (preserve_order)
			{
				this->erase(this->begin() + idx);
			}
			else
			{
				T* p = this->data();
				if ((size_t)idx + 1 < this->size())
				{
					p[idx] = p[this->size() - 1];
				}
				this->resize(this->size() - 1);
			}
		}

		template<typename Pred>
		inline size_t remove_if(Pred p)
		{
			size_t old_size = this->size();
			auto it = std::remove_if(this->begin(), this->end(), p);
			this->resize(it - this->begin());
			return old_size - this->size();
		}

		inline void append(const DynamicArray<T>& rhs)
		{
			if (&rhs == this)
			{
				const size_t count = this->size();
				this->reserve(count * 2);
				for (size_t i = 0; i < count; ++i)
				{
					this->push_back((*this)[i]);
				}
				return;
			}
			this->insert(this->end(), rhs.begin(), rhs.end());
		}
	};
}
