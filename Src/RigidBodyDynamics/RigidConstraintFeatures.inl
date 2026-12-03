// Scalar velocity rows cover contact normals, tangential friction, and joint axes.
RIGID_FUNCTION(
float3 ConstraintRead3(RIGID_INPUT data, uint index)
{
	return float3(RIGID_READ(data, index), RIGID_READ(data, index + 1), RIGID_READ(data, index + 2));
})
RIGID_FUNCTION(
float3 ConstraintInertia(RIGID_INPUT data, uint body, float3 axis)
{
	uint base = body + 7;
	return float3(dot(ConstraintRead3(data, base), axis),
		dot(ConstraintRead3(data, base + 3), axis), dot(ConstraintRead3(data, base + 6), axis));
})
RIGID_FUNCTION(
void ConstraintWrite3(RIGID_OUTPUT data, uint index, float3 value)
{
	RIGID_WRITE(data, index, value.x);
	RIGID_WRITE(data, index + 1, value.y);
	RIGID_WRITE(data, index + 2, value.z);
})
RIGID_FUNCTION(
void SolveConstraintPair(RIGID_INPUT data, RIGID_OUTPUT output)
{
	float3 va = ConstraintRead3(data, 0);
	float3 wa = ConstraintRead3(data, 4);
	float3 vb = ConstraintRead3(data, 16);
	float3 wb = ConstraintRead3(data, 20);
	uint count = RIGID_UINT(data, 176);
	uint iterations = RIGID_UINT(data, 177);
	float impulses[8];
	for (uint row = 0; row < count; ++row)
	{
		uint base = 32 + 18 * row;
		float3 la = ConstraintRead3(data, base);
		float3 aa = ConstraintRead3(data, base + 3);
		float3 lb = ConstraintRead3(data, base + 6);
		float3 ab = ConstraintRead3(data, base + 9);
		float impulse = RIGID_READ(data, base + 15);
		impulses[row] = impulse;
		va = va + la * (RIGID_READ(data, 3) * impulse);
		wa = wa + ConstraintInertia(data, 0, aa) * impulse;
		vb = vb + lb * (RIGID_READ(data, 19) * impulse);
		wb = wb + ConstraintInertia(data, 16, ab) * impulse;
	}
	for (uint iteration = 0; iteration < iterations; ++iteration)
	{
		for (uint row = 0; row < count; ++row)
		{
			uint base = 32 + 18 * row;
			float3 la = ConstraintRead3(data, base);
			float3 aa = ConstraintRead3(data, base + 3);
			float3 lb = ConstraintRead3(data, base + 6);
			float3 ab = ConstraintRead3(data, base + 9);
			float3 ia = ConstraintInertia(data, 0, aa);
			float3 ib = ConstraintInertia(data, 16, ab);
			float denominator = RIGID_READ(data, 3) * dot(la, la) + dot(aa, ia)
				+ RIGID_READ(data, 19) * dot(lb, lb) + dot(ab, ib);
			if (denominator <= 1.0e-12f)
			{
				continue;
			}
			float lower = RIGID_READ(data, base + 13);
			float upper = RIGID_READ(data, base + 14);
			int reference = int(RIGID_UINT(data, base + 17));
			if (reference >= 0 && reference < int(row))
			{
				float limit = RIGID_READ(data, base + 16) * max(impulses[reference], 0.0f);
				lower = -limit;
				upper = limit;
			}
			float relative = dot(la, va) + dot(aa, wa) + dot(lb, vb) + dot(ab, wb);
			float next = clamp(impulses[row] - (relative + RIGID_READ(data, base + 12)) / denominator, lower, upper);
			float delta = next - impulses[row];
			impulses[row] = next;
			va = va + la * (RIGID_READ(data, 3) * delta);
			wa = wa + ia * delta;
			vb = vb + lb * (RIGID_READ(data, 19) * delta);
			wb = wb + ib * delta;
		}
	}
	ConstraintWrite3(output, 0, va);
	ConstraintWrite3(output, 3, wa);
	ConstraintWrite3(output, 6, vb);
	ConstraintWrite3(output, 9, wb);
	for (uint row = 0; row < 8; ++row)
	{
		RIGID_WRITE(output, 12 + row, row < count ? impulses[row] : 0.0f);
	}
})
