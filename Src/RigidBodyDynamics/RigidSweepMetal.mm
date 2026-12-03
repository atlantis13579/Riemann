#include "RigidSweepDevice.h"
#include "../Compute/MetalCompute.h"

namespace Riemann
{
	namespace
	{
		const char SweepKernel[] = R"metal(
			#include <metal_stdlib>
			using namespace metal;

			kernel void Sweep(device const packed_float3* bounds [[buffer(0)]], device uint* rows [[buffer(1)]],
				device uint* pairs [[buffer(2)]], constant uint4& params [[buffer(8)]],
				uint index [[thread_position_in_grid]])
			{
				uint row = params.y + index;
				if (row >= params.z)
				{
					return;
				}
				float3 lo = bounds[2 * row], hi = bounds[2 * row + 1];
				bool emit = params.w != 0;
				uint offset = emit ? rows[index] : 0;
				uint found = 0;
				for (uint other = row + 1; other < params.x; ++other)
				{
					float3 b = bounds[2 * other], t = bounds[2 * other + 1];
					if (b.x > hi.x)
					{
						break;
					}
					if (all(b.yz <= hi.yz) && all(t.yz >= lo.yz))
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
		)metal";
	}

	std::unique_ptr<RigidSweepDevice> CreateMetalRigidSweep()
	{
		if (!MetalCompute::QueryBackendInfo().Available)
		{
			return nullptr;
		}
		return std::make_unique<ShaderRigidSweep<MetalCompute::MetalDevice, MetalCompute::Constants>>(SweepKernel);
	}
}
