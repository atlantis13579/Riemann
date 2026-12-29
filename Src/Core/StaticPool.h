#pragma once

#include "Lock.h"

namespace Riemann
{
	template<typename T, int Capacity>
	class StaticPool
	{
	public:
		StaticPool() : m_size(0) {}

		T* get()
		{
			if (m_size >= Capacity)
			{
				return nullptr;
			}
			return &m_data[m_size++];
		}

		int size() const
		{
			return m_size;
		}

		bool empty() const
		{
			return m_size == 0;
		}

	private:
		T	m_data[Capacity];
		int	m_size;
	};

	template<typename T, int Capacity>
	class ThreadSafeStaticPool
	{
	public:
		ThreadSafeStaticPool() : m_size(0) {}

		T* get()
		{
			T* p = nullptr;
			m_lock.lock();
			if (m_size < Capacity)
			{
				p = &m_data[m_size++];
			}
			m_lock.unlock();
			return p;
		}

		int size() const
		{
			m_lock.lock();
			const int current_size = m_size;
			m_lock.unlock();
			return current_size;
		}

		bool empty() const
		{
			m_lock.lock();
			const bool is_empty = (m_size == 0);
			m_lock.unlock();
			return is_empty;
		}

	private:
		T					m_data[Capacity];
		int					m_size;
		mutable SpinLock	m_lock;
	};
}