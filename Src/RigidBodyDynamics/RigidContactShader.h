#pragma once

namespace Riemann
{
	constexpr char RigidContactKernel[] = R"HLSL(
		RWByteAddressBuffer Pairs : register(u0);
		RWByteAddressBuffer Patches : register(u1);
		RWByteAddressBuffer Shapes : register(u2);
		cbuffer Params : register(b0) { uint Count; };

		static const uint Round = 0, Box = 1, Plane = 2;
		struct Shape { float3 center; float radius; float3 size; uint kind; float4 q; };
		struct Patch { float3 normal, origin; uint count, row; };

		Shape ReadShape(uint index)
		{
			uint address = 48 * index;
			Shape s;
			s.center = asfloat(Shapes.Load3(address));
			s.radius = asfloat(Shapes.Load(address + 12));
			s.size = asfloat(Shapes.Load3(address + 16));
			s.kind = Shapes.Load(address + 28);
			s.q = asfloat(Shapes.Load4(address + 32));
			return s;
		}
		void StoreWitness(Patch p, float3 worldA, float distance)
		{
			Patches.Store4(p.row + 16 + 16 * p.count, asuint(float4(worldA, distance)));
		}
		#define RIGID_OUT(type) out type
		#define RIGID_REF(type) inout type
		#define RIGID_OUT_ARRAY(type, name, n) out type name[n]
		#define RIGID_REF_ARRAY(type, name, n) inout type name[n]
	)HLSL"
#define RIGID_FUNCTION(...) #__VA_ARGS__ "\n"
#include "RigidContactFeatures.inl"
#undef RIGID_FUNCTION
	R"HLSL(
		[numthreads(64,1,1)]
		void PrimitiveContacts(uint3 id : SV_DispatchThreadID)
		{
			if (id.x >= Count)
			{
				return;
			}
			uint3 query = Pairs.Load3(12*id.x);
			Shape a = ReadShape(query.x), b = ReadShape(query.y);
			float limit = asfloat(query.z);
			Patch p = (Patch)0;
			p.row = 144 * id.x;
			FindContacts(a, b, limit, p);
			Patches.Store3(p.row,asuint(p.normal));
			Patches.Store(p.row+12,p.count);
		}
	)HLSL";
}
