#include "RigidBatchDevice.h"
#include "RigidConstraintBatch.h"
#include "../Compute/RigidCUDAWorkspace.cuh"
#include "../Continuum/MPMMath.h"

namespace Riemann
{
	namespace
	{
		using float3 = MPM::Vector;
		struct float4
		{
			float x, y, z, w;
			__device__ float4(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
		};
		using uint = uint32_t;
		__device__ float3 operator-(float3 v) { return {-v.x, -v.y, -v.z}; }
		__device__ float3 operator*(float s, float3 v) { return v * s; }
		__device__ float3 operator*(float3 a, float3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
		__device__ float3& operator-=(float3& a, float3 b)
		{
			a = a - b;
			return a;
		}
		__device__ float dot(float3 a, float3 b) { return a.Dot(b); }
		__device__ float3 cross(float3 a, float3 b) { return a.Cross(b); }
		__device__ float length(float3 v) { return v.Length(); }
		__device__ float3 normalize(float3 v) { return v / v.Length(); }
		__device__ float abs(float s) { return fabsf(s); }
		__device__ float3 abs(float3 v) { return {fabsf(v.x), fabsf(v.y), fabsf(v.z)}; }
		__device__ float clamp(float v, float lo, float hi) { return MPM::Clamp(v, lo, hi); }
		__device__ float3 clamp(float3 v, float3 lo, float3 hi)
		{
			return {clamp(v.x, lo.x, hi.x), clamp(v.y, lo.y, hi.y), clamp(v.z, lo.z, hi.z)};
		}
		__device__ float saturate(float v) { return clamp(v, 0, 1); }
		enum : uint { Round, Box, Plane };
		struct Shape { float3 center; float radius; float3 size; uint kind; float4 q; };
		struct Patch { float3 normal, origin; uint count; float* output; };
		__device__ void StoreWitness(const Patch& p, float3 a, float distance)
		{
			float* out = p.output + 4 + 4 * p.count;
			out[0] = a.x;
			out[1] = a.y;
			out[2] = a.z;
			out[3] = distance;
		}

#define RIGID_FUNCTION(...) __device__ inline __VA_ARGS__
#define RIGID_OUT(type) type&
#define RIGID_REF(type) type&
#define RIGID_OUT_ARRAY(type, name, n) type (&name)[n]
#define RIGID_REF_ARRAY(type, name, n) type (&name)[n]
#include "RigidContactFeatures.inl"
#define RIGID_INPUT const float*
#define RIGID_OUTPUT float*
#define RIGID_BITS(value) __float_as_uint(value)
#include "RigidMotionFeatures.inl"
#define RIGID_READ(data, index) (data)[index]
#define RIGID_UINT(data, index) __float_as_uint((data)[index])
#define RIGID_WRITE(data, index, value) (data)[index] = (value)
#include "RigidConstraintFeatures.inl"
#undef RIGID_WRITE
#undef RIGID_UINT
#undef RIGID_READ
#undef RIGID_BITS
#undef RIGID_OUTPUT
#undef RIGID_INPUT
#undef RIGID_REF_ARRAY
#undef RIGID_OUT_ARRAY
#undef RIGID_REF
#undef RIGID_OUT
#undef RIGID_FUNCTION

		__global__ void IntegrateVelocity(const float* input, float* output, uint count, float dt)
		{
			const uint i = blockIdx.x * blockDim.x + threadIdx.x;
			if (i < count)
			{
				VelocityRow(input + 28 * i, output + 6 * i, dt);
			}
		}
		__global__ void IntegratePose(const float* input, float* output, uint count, float dt)
		{
			const uint i = blockIdx.x * blockDim.x + threadIdx.x;
			if (i < count)
			{
				PoseRow(input + 15 * i, output + 7 * i, dt);
			}
		}
		__device__ Shape ReadShape(const float* data)
		{
			return {Read3(data), data[3], Read3(data + 4), __float_as_uint(data[7]), Read4(data + 8)};
		}
		__global__ void PrimitiveContacts(const uint* pairs, const float* shapes, float* outputs, uint count)
		{
			const uint i = blockIdx.x * blockDim.x + threadIdx.x;
			if (i < count)
			{
				const uint* pair = pairs + 3 * i;
				float* output = outputs + 36 * i;
				Patch patch{};
				patch.output = output;
				FindContacts(ReadShape(shapes + 12 * pair[0]), ReadShape(shapes + 12 * pair[1]),
					__uint_as_float(pair[2]), patch);
				Write3(output, patch.normal);
				output[3] = __uint_as_float(patch.count);
			}
		}
		__global__ void SolveConstraints(const float* input, float* output, uint count)
		{
			const uint i = blockIdx.x * blockDim.x + threadIdx.x;
			if (i < count)
			{
				SolveConstraintPair(input + 178 * i, output + 20 * i);
			}
		}

		class CUDARigidBatches final : public RigidBatchDevice
		{
		public:
			void UploadShapes(const void* shapes, size_t bytes) override
			{
				RigidCUDA::DeviceScope scope(m_Work.Device);
				m_Work.Upload(2, shapes, bytes);
			}
			void Execute(RigidBatchKernel kernel, uint32_t count, float dt, const void* input, size_t inputBytes,
				void* output, size_t outputBytes) override
			{
				RigidCUDA::DeviceScope scope(m_Work.Device);
				m_Work.Upload(0, input, inputBytes);
				m_Work.Reserve(1, outputBytes);
				const uint blocks = (count + 255) / 256;
				switch (kernel)
				{
				case RigidBatchKernel::Velocity:
					IntegrateVelocity<<<blocks, 256, 0, m_Work.Stream>>>(m_Work.Data<float>(0), m_Work.Data<float>(1), count, dt);
					break;
				case RigidBatchKernel::Pose:
					IntegratePose<<<blocks, 256, 0, m_Work.Stream>>>(m_Work.Data<float>(0), m_Work.Data<float>(1), count, dt);
					break;
				case RigidBatchKernel::Contacts:
					PrimitiveContacts<<<(count + 63) / 64, 64, 0, m_Work.Stream>>>(m_Work.Data<uint>(0),
						m_Work.Data<float>(2), m_Work.Data<float>(1), count);
					break;
				case RigidBatchKernel::Constraints:
					SolveConstraints<<<(count + 63) / 64, 64, 0, m_Work.Stream>>>(m_Work.Data<float>(0),
						m_Work.Data<float>(1), count);
					break;
				}
				RigidCUDA::Check(cudaGetLastError());
				m_Work.Download(1, output, outputBytes);
			}
		private:
			RigidCUDA::Workspace m_Work;
		};
	}

	std::unique_ptr<RigidBatchDevice> CreateCUDARigidBatches()
	{
		return std::make_unique<CUDARigidBatches>();
	}
}
