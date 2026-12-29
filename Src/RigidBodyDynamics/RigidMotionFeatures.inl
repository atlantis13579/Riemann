// Rigid motion records use tightly packed scalar words on every device.
RIGID_FUNCTION(
float3 Read3(RIGID_INPUT data)
{
	return float3(data[0], data[1], data[2]);
})
RIGID_FUNCTION(
float4 Read4(RIGID_INPUT data)
{
	return float4(data[0], data[1], data[2], data[3]);
})
RIGID_FUNCTION(
void Write3(RIGID_OUTPUT data, float3 v)
{
	data[0] = v.x;
	data[1] = v.y;
	data[2] = v.z;
})
RIGID_FUNCTION(
void Write4(RIGID_OUTPUT data, float4 v)
{
	data[0] = v.x;
	data[1] = v.y;
	data[2] = v.z;
	data[3] = v.w;
})
RIGID_FUNCTION(
float RigidDampingScale(float damping, float dt)
{
	float clamped = clamp(damping, 0.0f, 1.0f);
	if (dt <= 0.0f || clamped >= 1.0f)
	{
		return 1.0f;
	}
	if (clamped <= 0.0f)
	{
		return 0.0f;
	}
	return pow(clamped, dt);
})
RIGID_FUNCTION(
float3 RigidGyroscopicStep(float4 q, float3 invR0, float3 invR1, float3 invR2, float3 worldW, float dt)
{
	float scale = max(abs(invR0.x), max(abs(invR1.y), abs(invR2.z)));
	if (dt <= 0.0f || dot(worldW, worldW) <= 1.0e-12f || scale <= 1.0e-20f)
	{
		return worldW;
	}
	float invScale = 1.0f / scale;
	float3 r0 = invR0 * invScale;
	float3 r1 = invR1 * invScale;
	float3 r2 = invR2 * invScale;
	if (abs(r0.y) <= 1.0e-6f && abs(r0.z) <= 1.0e-6f
		&& abs(r1.x) <= 1.0e-6f && abs(r1.z) <= 1.0e-6f
		&& abs(r2.x) <= 1.0e-6f && abs(r2.y) <= 1.0e-6f
		&& abs(r0.x - r1.y) <= 1.0e-6f && abs(r1.y - r2.z) <= 1.0e-6f)
	{
		return worldW;
	}
	float detInv = dot(r0, cross(r1, r2));
	if (abs(detInv) <= 1.0e-6f)
	{
		return worldW;
	}
	float invDet = 1.0f / detInv;
	float3 c0 = cross(r1, r2) * invDet;
	float3 c1 = cross(r2, r0) * invDet;
	float3 c2 = cross(r0, r1) * invDet;
	float3 localW = Rotate(float4(-q.x, -q.y, -q.z, q.w), worldW);
	float3 L0 = c0 * localW.x + c1 * localW.y + c2 * localW.z;
	float3 initCross = cross(localW, L0) * dt;
	if (dot(initCross, initCross) <= 1.0e-20f)
	{
		return worldW;
	}
	float halfDt = 0.5f * dt;
	float3 w = localW;
	for (int iter = 0; iter < 4; ++iter)
	{
		float3 L = c0 * w.x + c1 * w.y + c2 * w.z;
		float3 Lsum = L + L0;
		float3 residual = (L - L0) + cross(w, Lsum) * halfDt;
		float resSq = dot(residual, residual);
		if (resSq <= 1.0e-20f)
		{
			break;
		}
		float3 j0 = c0 + (cross(w, c0) - float3(0.0f, Lsum.z, -Lsum.y)) * halfDt;
		float3 j1 = c1 + (cross(w, c1) - float3(-Lsum.z, 0.0f, Lsum.x)) * halfDt;
		float3 j2 = c2 + (cross(w, c2) - float3(Lsum.y, -Lsum.x, 0.0f)) * halfDt;
		float detJ = dot(j0, cross(j1, j2));
		if (abs(detJ) <= 1.0e-6f)
		{
			break;
		}
		float3 rhs = -residual;
		float invDetJ = 1.0f / detJ;
		float3 deltaW = float3(
			dot(rhs, cross(j1, j2)) * invDetJ,
			dot(j0, cross(rhs, j2)) * invDetJ,
			dot(j0, cross(j1, rhs)) * invDetJ);
		float3 candidateW = w + deltaW;
		float3 candidateL = c0 * candidateW.x + c1 * candidateW.y + c2 * candidateW.z;
		float3 candidateRes = (candidateL - L0) + cross(candidateW, candidateL + L0) * halfDt;
		if (dot(candidateRes, candidateRes) > resSq && iter > 0)
		{
			break;
		}
		w = candidateW;
	}
	return Rotate(q, w);
})
RIGID_FUNCTION(
void VelocityRow(RIGID_INPUT data, RIGID_OUTPUT output, float dt)
{
	float4 q = Read4(data + 15);
	float3 invR0 = Read3(data + 19);
	float3 invR1 = Read3(data + 22);
	float3 invR2 = Read3(data + 25);
	float3 torque = Rotate(float4(-q.x, -q.y, -q.z, q.w), Read3(data + 12));
	float3 inertiaTorque = float3(dot(invR0, torque), dot(invR1, torque), dot(invR2, torque));
	float linScale = RigidDampingScale(data[7], dt);
	float angScale = RigidDampingScale(data[11], dt);
	Write3(output, (Read3(data) + data[3] * Read3(data + 8) * dt) * linScale);
	float3 dampedW = (Read3(data + 4) + Rotate(q, inertiaTorque) * dt) * angScale;
	Write3(output + 3, RigidGyroscopicStep(q, invR0, invR1, invR2, dampedW, dt));
})
RIGID_FUNCTION(
void PoseRow(RIGID_INPUT data, RIGID_OUTPUT output, float dt)
{
	dt *= data[3];
	float4 q = Read4(data + 4);
	float3 axis = Read3(data + 12);
	float speed = length(axis);
	if (speed > 1.0e-8f && dt > 0)
	{
		float3 xyz = float3(q.x, q.y, q.z);
		float scalar = 1;
		if (RIGID_BITS(data[11]) != 0)
		{
			float angle = 0.5f * speed * dt;
			axis = normalize(axis / speed) * sin(angle);
			scalar = cos(angle);
		}
		else
		{
			axis = axis * (0.5f * dt);
		}
		float3 next = cross(axis, xyz) + axis * q.w + scalar * xyz;
		float w = scalar * q.w - dot(axis, xyz);
		float inverseLength = 1 / sqrt(dot(next, next) + w * w);
		q = float4(next.x * inverseLength, next.y * inverseLength, next.z * inverseLength, w * inverseLength);
	}
	Write3(output, Read3(data) + Read3(data + 8) * dt);
	Write4(output + 3, q);
})
