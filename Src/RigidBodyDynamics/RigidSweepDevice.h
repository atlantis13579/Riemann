#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <utility>

namespace Riemann
{
	namespace DX11Compute { class DX11Device; }

	// Bounds are interleaved float4 (min.xyz, movingFlag) and (max.xyz, 0) in increasing minimum-X order.
	class RigidSweepDevice
	{
	public:
		virtual ~RigidSweepDevice() = default;
		virtual void Count(const float* bounds, uint32_t rowCount, uint32_t* counts) = 0;
		virtual void Emit(uint32_t first, uint32_t rowCount, const uint32_t* offsets,
			uint32_t pairCount, uint32_t* indices) = 0;
		virtual DX11Compute::DX11Device* GetDirectComputeDevice() { return nullptr; }
	};

	std::unique_ptr<RigidSweepDevice> CreateCUDARigidSweep();
	std::unique_ptr<RigidSweepDevice> CreateMetalRigidSweep();

	template<class Device, class Constants>
	class ShaderRigidSweep : public RigidSweepDevice
	{
	public:
		explicit ShaderRigidSweep(const char* source) : m_Sweep(m_Device.CreateProgram(source, "Sweep")) {}

		void Count(const float* bounds, uint32_t rowCount, uint32_t* counts) override
		{
			const size_t boundsBytes = size_t(rowCount) * 8u * sizeof(float);
			const size_t rowBytes = size_t(rowCount) * sizeof(uint32_t);
			Reserve(0, boundsBytes);
			Reserve(1, rowBytes);
			Reserve(2, sizeof(uint32_t));
			m_Device.Upload(m_Buffers[0], bounds, boundsBytes);
			m_Count = rowCount;
			Dispatch(0, rowCount, false);
			m_Device.Download({{m_Buffers[1], counts, rowBytes}});
		}

		void Emit(uint32_t first, uint32_t rowCount, const uint32_t* offsets,
			uint32_t pairCount, uint32_t* indices) override
		{
			const size_t bytes = size_t(pairCount) * sizeof(uint32_t);
			Reserve(2, bytes);
			m_Device.Upload(m_Buffers[1], offsets, size_t(rowCount) * sizeof(uint32_t));
			Dispatch(first, rowCount, true);
			m_Device.Download({{m_Buffers[2], indices, bytes}});
		}

	protected:
		Device m_Device;
	private:
		using Buffer = decltype(std::declval<Device&>().CreateBuffer(0));
		using Program = decltype(std::declval<Device&>().CreateProgram("", ""));
		Program m_Sweep;
		std::array<Buffer, 8> m_Buffers{};
		uint32_t m_Count = 0;

		void Reserve(size_t slot, size_t bytes)
		{
			if (!m_Buffers[slot] || m_Buffers[slot]->Size < bytes)
			{
				const size_t kMaxBufferBytes = 128u * 1024u * 1024u;
				const size_t current = m_Buffers[slot] ? m_Buffers[slot]->Size : 0u;
				const size_t grown = std::max(bytes, current + current / 2u);
				const size_t aligned = (grown + 3u) & ~size_t(3u);
				const size_t capacity = bytes <= kMaxBufferBytes ? std::min(aligned, kMaxBufferBytes) : bytes;
				m_Buffers[slot] = m_Device.CreateBuffer(capacity);
			}
		}
		void Dispatch(uint32_t first, uint32_t rowCount, bool emit)
		{
			Constants constants;
			constants.Integer(0, static_cast<int>(m_Count));
			constants.Integer(1, static_cast<int>(first));
			constants.Integer(2, static_cast<int>(first + rowCount));
			constants.Integer(3, emit);
			m_Device.Dispatch(m_Sweep, m_Buffers, constants, static_cast<int>(rowCount));
		}
	};
}
