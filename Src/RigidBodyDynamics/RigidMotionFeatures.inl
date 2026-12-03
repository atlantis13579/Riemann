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
void VelocityRow(RIGID_INPUT data, RIGID_OUTPUT output, float dt)
{
	float4 q = Read4(data + 15);
	float3 torque = Rotate(float4(-q.x, -q.y, -q.z, q.w), Read3(data + 12));
	float3 inertiaTorque = float3(dot(Read3(data + 19), torque), dot(Read3(data + 22), torque),
		dot(Read3(data + 25), torque));
	Write3(output, (Read3(data) + data[3] * Read3(data + 8) * dt) * (1 - (1 - data[7]) * dt));
	Write3(output + 3, (Read3(data + 4) + Rotate(q, inertiaTorque) * dt) * (1 - (1 - data[11]) * dt));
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
