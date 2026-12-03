#pragma once

#include <cuda_runtime.h>
#include <array>
#include <cstddef>
#include <stdexcept>

namespace Riemann
{
	namespace RigidCUDA
	{
		inline void Check(cudaError_t status)
		{
			if (status != cudaSuccess)
			{
				throw std::runtime_error(cudaGetErrorString(status));
			}
		}

		// Independent worlds may use different devices on the same host thread.
		class DeviceScope
		{
		public:
			explicit DeviceScope(int device)
			{
				Check(cudaGetDevice(&m_Previous));
				m_Changed = m_Previous != device;
				if (m_Changed)
				{
					Check(cudaSetDevice(device));
				}
			}
			~DeviceScope()
			{
				if (m_Changed)
				{
					cudaSetDevice(m_Previous);
				}
			}
		private:
			int m_Previous = 0;
			bool m_Changed = false;
		};

		class Workspace
		{
		public:
			Workspace()
			{
				Check(cudaGetDevice(&Device));
				Check(cudaStreamCreateWithFlags(&Stream, cudaStreamNonBlocking));
			}
			Workspace(const Workspace&) = delete;
			Workspace& operator=(const Workspace&) = delete;
			~Workspace()
			{
				int previous = Device;
				cudaGetDevice(&previous);
				if (cudaSetDevice(Device) == cudaSuccess)
				{
					cudaStreamSynchronize(Stream);
					for (void* ptr : m_Buffers)
					{
						cudaFree(ptr);
					}
					cudaStreamDestroy(Stream);
				}
				if (previous != Device)
				{
					cudaSetDevice(previous);
				}
			}

			void Reserve(size_t slot, size_t bytes)
			{
				if (bytes > m_Capacity[slot])
				{
					void* allocation = nullptr;
					Check(cudaMalloc(&allocation, bytes));
					cudaFree(m_Buffers[slot]);
					m_Buffers[slot] = allocation;
					m_Capacity[slot] = bytes;
				}
			}
			void Upload(size_t slot, const void* source, size_t bytes)
			{
				Reserve(slot, bytes);
				Check(cudaMemcpyAsync(m_Buffers[slot], source, bytes, cudaMemcpyHostToDevice, Stream));
			}
			void Download(size_t slot, void* output, size_t bytes)
			{
				Check(cudaMemcpyAsync(output, m_Buffers[slot], bytes, cudaMemcpyDeviceToHost, Stream));
				Check(cudaStreamSynchronize(Stream));
			}
			template<class T> T* Data(size_t slot) { return static_cast<T*>(m_Buffers[slot]); }
			cudaStream_t Stream = nullptr;
			int Device = 0;

		private:
			std::array<void*, 3> m_Buffers{};
			std::array<size_t, 3> m_Capacity{};
		};
	}
}
