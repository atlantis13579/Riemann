#pragma once

#include <vector>

namespace Riemann
{
	template<class T>
	class BatchList
	{
	public:
		struct OneBatch
		{
			std::vector<T>	stores;
			int				current;

			bool			full() const
			{
				return current >= (int)stores.size();
			}
		};

		BatchList()
			: m_allBatchs()
			, m_freeList(nullptr)
			, m_allocCount(0)
			, m_currBatch(-1)
			, m_batchSize(1)
		{
		}

		void	init(int nBatchs, int BatchSize)
		{
			m_allocCount = 0;
			m_freeList = nullptr;
			m_batchSize = BatchSize > 0 ? BatchSize : 1;
			int validBatchs = nBatchs > 0 ? nBatchs : 0;
			m_allBatchs.clear();
			m_allBatchs.resize(validBatchs);
			for (int i = 0; i < validBatchs; ++i)
			{
				m_allBatchs[i].current = 0;
				m_allBatchs[i].stores.resize(m_batchSize);
			}
			m_currBatch = validBatchs > 0 ? 0 : -1;
		}

		int		size() const
		{
			return m_allocCount;
		}

		bool	empty() const
		{
			return m_allocCount == 0;
		}

		T* allocate()
		{
			if (m_batchSize <= 0)
			{
				m_batchSize = 1;
			}
			m_allocCount++;

			if (m_freeList)
			{
				T* p = m_freeList;
				m_freeList = m_freeList->next;
				return p;
			}

			OneBatch* Batch = (m_allBatchs.empty() || m_currBatch < 0) ? nullptr : &m_allBatchs[m_currBatch];
			while (Batch != nullptr && Batch->full() && m_currBatch < (int)m_allBatchs.size() - 1)
			{
				m_currBatch++;
				Batch = &m_allBatchs[m_currBatch];
			}
			if (Batch == nullptr || Batch->full())
			{
				m_allBatchs.resize(m_allBatchs.size() + 1);
				m_currBatch = (int)m_allBatchs.size() - 1;
				Batch = &m_allBatchs[m_currBatch];
				Batch->stores.resize(m_batchSize);
				Batch->current = 0;
			}
			T* p = &Batch->stores[Batch->current++];
			return p;
		}

		T* allocate_batch()
		{
			if (m_batchSize <= 0)
			{
				m_batchSize = 1;
			}
			m_allocCount += m_batchSize;

			OneBatch* Batch = (m_allBatchs.empty() || m_currBatch < 0) ? nullptr : &m_allBatchs[m_currBatch];
			while (Batch != nullptr && Batch->current > 0 && m_currBatch < (int)m_allBatchs.size() - 1)
			{
				m_currBatch++;
				Batch = &m_allBatchs[m_currBatch];
			}
			if (Batch == nullptr || Batch->current > 0)
			{
				m_allBatchs.resize(m_allBatchs.size() + 1);
				m_currBatch = (int)m_allBatchs.size() - 1;
				Batch = &m_allBatchs[m_currBatch];
				Batch->stores.resize(m_batchSize);
				Batch->current = 0;
			}
			Batch->current = m_batchSize;
			return &Batch->stores[0];
		}

		void	free(T* p)
		{
			if (p)
			{
				m_allocCount--;

				p->next = m_freeList;
				m_freeList = p;
			}
		}

		void	clear()
		{
			for (size_t i = 0; i < m_allBatchs.size(); ++i)
			{
				m_allBatchs[i].current = 0;
			}
			m_allocCount = 0;
			m_currBatch = m_allBatchs.empty() ? -1 : 0;
			m_freeList = nullptr;
		}

	private:
		std::vector<OneBatch>	m_allBatchs;
		T* m_freeList;
		int						m_allocCount;
		int						m_currBatch;
		int						m_batchSize;
	};
}