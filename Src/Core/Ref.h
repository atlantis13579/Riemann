#pragma once

#include <atomic>
#include "Base.h"

namespace Riemann
{
	template <class T>
	class RefCount
	{
	public:
		enum
		{
			HOLDS_MEMORY = 0x01,
		};

		RefCount() {}
		RefCount(const RefCount& rhs) {}
		~RefCount()
		{
			int value = mRefCount.load(std::memory_order_relaxed);
			ASSERT(value == 0);
		}

		inline RefCount& operator=(const RefCount&)
		{
			return *this;
		}

		void SetHoldsMemory(bool val)
		{
			if (val)
			{
				mFlags |= HOLDS_MEMORY;
			}
			else
			{
				mFlags &= ~HOLDS_MEMORY;
			}
		}

		inline int	GetRefcount() const
		{
			return mRefCount.load(std::memory_order_relaxed);
		}

		inline void	AddRefcount()
		{
			mRefCount.fetch_add(1, std::memory_order_relaxed);
		}

		inline void	DecRefcount()
		{
			if (mRefCount.fetch_sub(1, std::memory_order_release) == 1)
			{
				atomic_thread_fence(std::memory_order_acquire);
				if (mFlags & HOLDS_MEMORY)
				{
					delete static_cast<const T*>(this);
				}
			}
		}

	protected:
		unsigned char				mFlags = HOLDS_MEMORY;
		mutable std::atomic<int>	mRefCount{0};
	};

	template <class T>
	class Ref
	{
	public:
		Ref() : m_ptr(nullptr)
		{
		}

		Ref(T* p) : m_ptr(p)
		{
			AddRefcount();
		}

		Ref(const Ref<T>& r) : m_ptr(r.m_ptr)
		{
			AddRefcount();
		}

		Ref(Ref<T>&& r) : m_ptr(r.m_ptr)
		{
			r.m_ptr = nullptr;
		}

		~Ref()
		{
			DecRefcount();
		}

		inline Ref<T>& operator=(T* p)
		{
			if (p != nullptr)
			{
				p->AddRefcount();
			}
			T* old = m_ptr;
			m_ptr = p;
			if (old != nullptr)
			{
				old->DecRefcount();
			}
			return *this;
		}

		inline Ref<T>& operator=(const Ref<T>& r)
		{
			T* next = r.m_ptr;
			if (next != nullptr)
			{
				next->AddRefcount();
			}
			T* old = m_ptr;
			m_ptr = next;
			if (old != nullptr)
			{
				old->DecRefcount();
			}
			return *this;
		}

		inline Ref<T>& operator=(Ref<T>&& r)
		{
			if (this != &r)
			{
				T* old = m_ptr;
				m_ptr = r.m_ptr;
				r.m_ptr = nullptr;
				if (old != nullptr)
				{
					old->DecRefcount();
				}
			}
			return *this;
		}

		inline				operator T* () const { return m_ptr; }
		inline T*			operator -> () const { return m_ptr; }
		inline T&			operator * () const { return *m_ptr; }
		inline T*			get() const { return m_ptr; }

		inline bool			operator == (const T* r) const { return m_ptr == r; }
		inline bool			operator == (const Ref<T>& r) const { return m_ptr == r.m_ptr; }
		inline bool			operator != (const T* r) const { return m_ptr != r; }
		inline bool			operator != (const Ref<T>& r) const { return m_ptr != r.m_ptr; }

	private:
		template <class> friend class ConstRef;

		inline void AddRefcount()
		{
			if (m_ptr != nullptr)
			{
				m_ptr->AddRefcount();
			}
		}

		inline void DecRefcount()
		{
			if (m_ptr != nullptr)
			{
				m_ptr->DecRefcount();
			}
		}

		T* m_ptr;
	};

	template <class T>
	class ConstRef
	{
	public:
		ConstRef() : m_ptr(nullptr)
		{
		}

		ConstRef(const T* r) : m_ptr(r)
		{
			AddRefcount();
		}

		ConstRef(const ConstRef<T>& r) : m_ptr(r.m_ptr)
		{
			AddRefcount();
		}

		ConstRef(ConstRef<T>&& r) : m_ptr(r.m_ptr)
		{
			r.m_ptr = nullptr;
		}

		ConstRef(const Ref<T>& r) : m_ptr(r.m_ptr)
		{
			AddRefcount();
		}

		ConstRef(Ref<T>&& r) : m_ptr(r.m_ptr)
		{
			r.m_ptr = nullptr;
		}

		~ConstRef()
		{
			DecRefcount();
		}

		inline ConstRef<T>& operator=(const T* r)
		{
			if (r != nullptr)
			{
				const_cast<T*>(r)->AddRefcount();
			}
			const T* old = m_ptr;
			m_ptr = r;
			if (old != nullptr)
			{
				const_cast<T*>(old)->DecRefcount();
			}
			return *this;
		}

		inline ConstRef<T>& operator=(const ConstRef<T>& r)
		{
			const T* next = r.m_ptr;
			if (next != nullptr)
			{
				const_cast<T*>(next)->AddRefcount();
			}
			const T* old = m_ptr;
			m_ptr = next;
			if (old != nullptr)
			{
				const_cast<T*>(old)->DecRefcount();
			}
			return *this;
		}

		inline ConstRef<T>& operator=(ConstRef<T>&& r)
		{
			if (this != &r)
			{
				const T* old = m_ptr;
				m_ptr = r.m_ptr;
				r.m_ptr = nullptr;
				if (old != nullptr)
				{
					const_cast<T*>(old)->DecRefcount();
				}
			}
			return *this;
		}

		inline ConstRef<T>& operator=(const Ref<T>& r)
		{
			const T* next = r.m_ptr;
			if (next != nullptr)
			{
				const_cast<T*>(next)->AddRefcount();
			}
			const T* old = m_ptr;
			m_ptr = next;
			if (old != nullptr)
			{
				const_cast<T*>(old)->DecRefcount();
			}
			return *this;
		}

		inline ConstRef<T>& operator=(Ref<T>&& r)
		{
			const T* old = m_ptr;
			m_ptr = r.m_ptr;
			r.m_ptr = nullptr;
			if (old != nullptr)
			{
				const_cast<T*>(old)->DecRefcount();
			}
			return *this;
		}

		inline				operator const T* () const { return m_ptr; }
		inline const T*		operator -> () const { return m_ptr; }
		inline const T&		operator * () const { return *m_ptr; }
		inline const T*		get() const { return m_ptr; }

		inline bool			operator == (const T* r) const { return m_ptr == r; }
		inline bool			operator == (const ConstRef<T>& r) const { return m_ptr == r.m_ptr; }
		inline bool			operator == (const Ref<T>& r) const { return m_ptr == r.m_ptr; }
		inline bool			operator != (const T* r) const { return m_ptr != r; }
		inline bool			operator != (const ConstRef<T>& r) const { return m_ptr != r.m_ptr; }
		inline bool			operator != (const Ref<T>& r) const { return m_ptr != r.m_ptr; }

	private:
		inline void AddRefcount()
		{
			if (m_ptr != nullptr)
			{
				const_cast<T*>(m_ptr)->AddRefcount();
			}
		}

		inline void DecRefcount()
		{
			if (m_ptr != nullptr)
			{
				const_cast<T*>(m_ptr)->DecRefcount();
			}
		}

		const T* m_ptr;
	};
}
