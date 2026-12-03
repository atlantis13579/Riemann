#pragma once

namespace Riemann
{
	constexpr char RigidConstraintKernel[] = R"HLSL(
		RWByteAddressBuffer Input : register(u0);
		RWByteAddressBuffer Output : register(u1);
		cbuffer Params : register(b0) { uint Count; };
		#define RIGID_INPUT uint
		#define RIGID_OUTPUT uint
		#define RIGID_READ(data, index) asfloat(Input.Load((data) + 4 * (index)))
		#define RIGID_UINT(data, index) Input.Load((data) + 4 * (index))
		#define RIGID_WRITE(data, index, value) Output.Store((data) + 4 * (index), asuint(value))
	)HLSL"
#define RIGID_FUNCTION(...) #__VA_ARGS__ "\n"
#include "RigidConstraintFeatures.inl"
#undef RIGID_FUNCTION
	R"HLSL(
		[numthreads(64, 1, 1)]
		void SolveConstraints(uint3 id : SV_DispatchThreadID)
		{
			if (id.x < Count)
			{
				SolveConstraintPair(712 * id.x, 80 * id.x);
			}
		}
	)HLSL";
}
