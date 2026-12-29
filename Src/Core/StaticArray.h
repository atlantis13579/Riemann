#pragma once

#include <assert.h>

namespace Riemann
{
	template<class T, int Capacity>
	class StaticArray
	{
	public:
		StaticArray()
		{
			m_size = 0;
		}

		~StaticArray()
		{
		}

		inline T& operator[](int i)
		{
			return m_data[i];
		}

		inline const T& operator[](int i) const
		{
			return m_data[i];
		}

		inline T* data()
		{
			return m_data;
		}

		inline const T* data() const
		{
			return m_data;
		}

		inline int* GetSizeData()
		{
			return &m_size;
		}

		inline T* add()
		{
			if (m_size >= Capacity)
			{
				return nullptr;
			}
			return &m_data[m_size++];
		}

		inline bool add(const T& v)
		{
			if (m_size < Capacity)
			{
				m_data[m_size++] = v;
				return true;
			}
			return false;
		}

		template<typename ... Ts>
		inline bool emplace(const Ts &... args)
		{
			if (m_size < Capacity)
			{
				m_data[m_size++] = T(args ...);
				return true;
			}
			return false;
		}

		inline bool insert_at(int idx, const T& v, bool preserve_order = true)
		{
			if (m_size >= Capacity || idx < 0 || idx > m_size)
			{
				return false;
			}

			T val = v;
			if (preserve_order)
			{
				for (int i = m_size; i > idx; --i)
				{
					m_data[i] = m_data[i - 1];
				}
				m_data[idx] = val;
			}
			else
			{
				if (idx < m_size)
				{
					m_data[m_size] = m_data[idx];
				}
				m_data[idx] = val;
			}

			m_size++;
			return true;
		}

		inline bool remove_at(int idx, bool preserve_order = true)
		{
			if (idx < 0 || idx >= m_size)
			{
				return false;
			}
			if (preserve_order)
			{
				for (int i = idx; i < m_size - 1; ++i)
				{
					m_data[i] = m_data[i + 1];
				}
			}
			else
			{
				m_data[idx] = m_data[m_size - 1];
			}

			m_size--;
			return true;
		}

		inline void clear()
		{
			m_size = 0;
		}

		inline void resize(int s)
		{
			if (s < 0)
			{
				m_size = 0;
				return;
			}
			m_size = s < Capacity ? s : Capacity;
		}

		inline int size() const
		{
			return m_size;
		}

		bool empty() const
		{
			return m_size  == 0;
		}

		static inline int capacity()
		{
			return Capacity;
		}

		class Iterator
		{
		public:
			inline const T& operator*() const
			{
				return m_owner->m_data[m_index];
			}

			inline const Iterator& operator++()
			{
				m_index++;
				return *this;
			}

			inline bool operator != (const Iterator& rhs) const
			{
				return m_index != rhs.m_index;
			}

		private:
			friend class StaticArray;

			Iterator(const StaticArray* _owner, const int _index) : m_owner(_owner), m_index(_index)
			{
			}

		public:
			const StaticArray*	m_owner{ nullptr };
			int					m_index{ 0 };
		};

		Iterator begin()
		{
			return Iterator(this, 0);
		}

		Iterator end()
		{
			return Iterator(this, m_size);
		}


	private:
		int		m_size;
		T		m_data[Capacity];
	};
}
