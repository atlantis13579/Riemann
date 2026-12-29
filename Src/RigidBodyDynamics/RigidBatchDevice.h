#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <utility>

namespace Riemann
{
	enum class RigidBatchKernel : uint32_t { Velocity, Pose, Contacts, Constraints };

	class RigidBatchDevice
	{
	public:
		virtual ~RigidBatchDevice() = default;
		virtual void UploadShapes(const void* shapes, size_t bytes) = 0;
		virtual void Execute(RigidBatchKernel kernel, uint32_t count, float dt, const void* input,
			size_t inputBytes, void* output, size_t outputBytes) = 0;
	};

	std::unique_ptr<RigidBatchDevice> CreateCUDARigidBatches();
	std::unique_ptr<RigidBatchDevice> CreateMetalRigidBatches();

	template<class Device, class Constants>
	class ShaderRigidBatches final : public RigidBatchDevice
	{
	public:
		ShaderRigidBatches(Device* shared, const char* motion, const char* contacts, const char* constraints)
			: m_Owned(shared ? nullptr : std::make_unique<Device>()), m_Device(shared ? *shared : *m_Owned),
			  m_Programs{m_Device.CreateProgram(motion, "IntegrateVelocity"), m_Device.CreateProgram(motion, "IntegratePose"),
				m_Device.CreateProgram(contacts, "PrimitiveContacts"), m_Device.CreateProgram(constraints, "SolveConstraints")} {}

		void UploadShapes(const void* shapes, size_t bytes) override
		{
			Reserve(2, bytes);
			m_Device.Upload(m_Buffers[2], shapes, bytes);
		}
		void Execute(RigidBatchKernel kernel, uint32_t count, float dt, const void* input, size_t inputBytes,
			void* output, size_t outputBytes) override
		{
			Reserve(0, inputBytes);
			Reserve(1, outputBytes);
			m_Device.Upload(m_Buffers[0], input, inputBytes);
			Constants params;
			params.Integer(0, static_cast<int>(count));
			params.Float(1, dt);
			const int groupSize = kernel == RigidBatchKernel::Contacts || kernel == RigidBatchKernel::Constraints ? 64 : 256;
			m_Device.Dispatch(m_Programs[static_cast<size_t>(kernel)], m_Buffers, params, static_cast<int>(count), groupSize);
			m_Device.Download({{m_Buffers[1], output, outputBytes}});
		}
	private:
		using Buffer = decltype(std::declval<Device&>().CreateBuffer(0));
		using Program = decltype(std::declval<Device&>().CreateProgram("", ""));
		std::unique_ptr<Device> m_Owned;
		Device& m_Device;
		std::array<Program, 4> m_Programs;
		std::array<Buffer, 8> m_Buffers{};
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
	};
}
