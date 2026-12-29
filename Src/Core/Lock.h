#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

#if (defined(_MSC_VER) && (defined(_M_IX86) || defined(_M_X64))) || defined(__i386__) || defined(__x86_64__)
#include <immintrin.h>
#endif

namespace Riemann
{
	inline void CpuRelax()
	{
#if (defined(_MSC_VER) && (defined(_M_IX86) || defined(_M_X64))) || defined(__i386__) || defined(__x86_64__)
		_mm_pause();
#else
		std::this_thread::yield();
#endif
	}

	class SpinLock
	{
	public:
		SpinLock() : locked(false)
		{
		}

		void lock()
		{
			for (;;)
			{
				if (!locked.exchange(true, std::memory_order_acquire))
				{
					return;
				}
				while (locked.load(std::memory_order_relaxed))
				{
					CpuRelax();
				}
			}
		}

		void unlock()
		{
			locked.store(false, std::memory_order_release);
		}

	private:
		std::atomic<bool> locked;
	};

	class Semaphore
	{
	public:
		inline			Semaphore()
		{
			value = 0;
		}

		inline void		Signal(int v)
		{
			if (v <= 0)
			{
				return;
			}
			std::unique_lock<std::mutex> ulock(lock);
			value += v;
			cv.notify_all();
		}

		inline void		Wait(int v)
		{
			if (v <= 0)
			{
				return;
			}
			std::unique_lock<std::mutex> ulock(lock);
			while (value < v)
			{
				cv.wait(ulock);
			}
			value -= v;
		}

		std::mutex				lock;
		std::condition_variable	cv;
		int						value;
	};

}
