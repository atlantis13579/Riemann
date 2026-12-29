#include "RigidSweepDevice.h"
#include "../Core/GPUCompute.h"

namespace Riemann
{
	namespace
	{
		__global__ void SweepRows(const float4* bounds, uint32_t* rows, uint32_t* pairs,
			uint32_t count, uint32_t first, uint32_t rowCount, bool emit)
		{
			const uint32_t index = blockIdx.x * blockDim.x + threadIdx.x;
			if (index >= rowCount)
			{
				return;
			}
			const uint32_t row = first + index;
			const float4 lo = bounds[2 * row], hi = bounds[2 * row + 1];
			const bool rowMoving = lo.w > 0.5f;
			const uint32_t offset = emit ? rows[index] : 0;
			uint32_t found = 0;
			for (uint32_t other = row + 1; other < count; ++other)
			{
				const float4 b = bounds[2 * other];
				if (b.x > hi.x)
				{
					break;
				}
				if (!rowMoving && b.w <= 0.5f)
				{
					continue;
				}
				const float4 t = bounds[2 * other + 1];
				if (b.y <= hi.y && b.z <= hi.z && t.y >= lo.y && t.z >= lo.z)
				{
					if (emit)
					{
						pairs[offset + found] = other;
					}
					++found;
				}
			}
			if (!emit)
			{
				rows[index] = found;
			}
		}

		class CUDASweep final : public RigidSweepDevice
		{
		public:
			void Count(const float* bounds, uint32_t rowCount, uint32_t* counts) override
			{
				RigidCUDA::DeviceScope scope(m_Work.Device);
				m_Count = rowCount;
				m_Work.Upload(0, bounds, size_t(rowCount) * 2u * sizeof(float4));
				m_Work.Reserve(1, size_t(rowCount) * sizeof(uint32_t));
				Dispatch(0, rowCount, false);
				m_Work.Download(1, counts, size_t(rowCount) * sizeof(uint32_t));
			}
			void Emit(uint32_t first, uint32_t rowCount, const uint32_t* offsets,
				uint32_t pairCount, uint32_t* indices) override
			{
				RigidCUDA::DeviceScope scope(m_Work.Device);
				m_Work.Upload(1, offsets, size_t(rowCount) * sizeof(uint32_t));
				m_Work.Reserve(2, size_t(pairCount) * sizeof(uint32_t));
				Dispatch(first, rowCount, true);
				m_Work.Download(2, indices, size_t(pairCount) * sizeof(uint32_t));
			}
		private:
			void Dispatch(uint32_t first, uint32_t rows, bool emit)
			{
				SweepRows<<<(rows + 255) / 256, 256, 0, m_Work.Stream>>>(m_Work.Data<float4>(0),
					m_Work.Data<uint32_t>(1), m_Work.Data<uint32_t>(2), m_Count, first, rows, emit);
				RigidCUDA::Check(cudaGetLastError());
			}
			RigidCUDA::Workspace m_Work;
			uint32_t m_Count = 0;
		};
	}

	std::unique_ptr<RigidSweepDevice> CreateCUDARigidSweep()
	{
		int count = 0;
		if (cudaGetDeviceCount(&count) != cudaSuccess || count == 0)
		{
			cudaGetLastError();
			return nullptr;
		}
		return std::make_unique<CUDASweep>();
	}
}
