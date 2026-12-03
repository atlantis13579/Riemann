#include "RigidBatchDevice.h"
#include "../Compute/MetalCompute.h"

namespace Riemann
{
	namespace
	{
		const char RigidKernels[] = R"msl(
			#include <metal_stdlib>
			using namespace metal;
			enum : uint { Round, Box, Plane };
			struct Shape { float3 center; float radius; float3 size; uint kind; float4 q; };
			struct Patch { float3 normal, origin; uint count; device float* output; };

			void StoreWitness(thread const Patch& p, float3 a, float distance)
			{
				device float* out = p.output + 4 + 4 * p.count;
				out[0] = a.x;
				out[1] = a.y;
				out[2] = a.z;
				out[3] = distance;
			}

			#define RIGID_OUT(type) thread type&
			#define RIGID_REF(type) thread type&
			#define RIGID_OUT_ARRAY(type, name, n) thread type* name
			#define RIGID_REF_ARRAY(type, name, n) thread type* name
			#define RIGID_INPUT const device float*
			#define RIGID_OUTPUT device float*
			#define RIGID_BITS(value) as_type<uint>(value)
			#define RIGID_READ(data, index) (data)[index]
			#define RIGID_UINT(data, index) as_type<uint>((data)[index])
			#define RIGID_WRITE(data, index, value) (data)[index] = (value)
		)msl"
#define RIGID_FUNCTION(...) #__VA_ARGS__ "\n"
#include "RigidContactFeatures.inl"
#include "RigidMotionFeatures.inl"
#include "RigidConstraintFeatures.inl"
#undef RIGID_FUNCTION
		R"msl(
			struct Params { uint count; float dt; };
			kernel void IntegrateVelocity(device const float* input [[buffer(0)]], device float* output [[buffer(1)]],
				constant Params& params [[buffer(8)]], uint i [[thread_position_in_grid]])
			{
				if (i < params.count)
				{
					VelocityRow(input + 28 * i, output + 6 * i, params.dt);
				}
			}
			kernel void IntegratePose(device const float* input [[buffer(0)]], device float* output [[buffer(1)]],
				constant Params& params [[buffer(8)]], uint i [[thread_position_in_grid]])
			{
				if (i < params.count)
				{
					PoseRow(input + 15 * i, output + 7 * i, params.dt);
				}
			}
			Shape ReadShape(device const float* data)
			{
				return {Read3(data), data[3], Read3(data + 4), as_type<uint>(data[7]), Read4(data + 8)};
			}
			kernel void PrimitiveContacts(device const uint* pairs [[buffer(0)]], device float* outputs [[buffer(1)]],
				device const float* shapes [[buffer(2)]], constant Params& params [[buffer(8)]], uint i [[thread_position_in_grid]])
			{
				if (i < params.count)
				{
					device const uint* pair = pairs + 3 * i;
					device float* output = outputs + 36 * i;
					Patch patch = {};
					patch.output = output;
					FindContacts(ReadShape(shapes + 12 * pair[0]), ReadShape(shapes + 12 * pair[1]), as_type<float>(pair[2]), patch);
					Write3(output, patch.normal);
					output[3] = as_type<float>(patch.count);
				}
			}
			kernel void SolveConstraints(device const float* input [[buffer(0)]], device float* output [[buffer(1)]],
				constant Params& params [[buffer(8)]], uint i [[thread_position_in_grid]])
			{
				if (i < params.count)
				{
					SolveConstraintPair(input + 178 * i, output + 20 * i);
				}
			}
		)msl";
	}

	std::unique_ptr<RigidBatchDevice> CreateMetalRigidBatches()
	{
		return std::make_unique<ShaderRigidBatches<MetalCompute::MetalDevice, MetalCompute::Constants>>(
			nullptr, RigidKernels, RigidKernels, RigidKernels);
	}
}
