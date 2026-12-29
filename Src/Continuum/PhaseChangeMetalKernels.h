// Native Metal phase-change kernels.
R"SHADER(

#include <metal_stdlib>
using namespace metal;
float ReadFloat(device uint *b, uint i)
{
    return as_type<float>(b[i]);
}
uint ReadUInt(device uint *b, uint i)
{
    return b[i];
}
void WriteFloat(device uint *b, uint i, float v)
{
    b[i] = as_type<uint>(v);
}
void WriteUInt(device uint *b, uint i, uint v)
{
    b[i] = v;
}
uint Exchange(device uint *b, uint i, uint v)
{
    return atomic_exchange_explicit((device atomic_uint *)(b + i), v, memory_order_relaxed);
}
float PF(constant uint4 *data, uint i)
{
    return as_type<float>(data[i / 4][i % 4]);
}
int PI(constant uint4 *data, uint i)
{
    return (int)data[i / 4][i % 4];
}
struct MMatrix
{
    float3 R0;
    float3 R1;
    float3 R2;
};
MMatrix MMake(float3 A, float3 B, float3 C)
{
    MMatrix M;
    M.R0 = A;
    M.R1 = B;
    M.R2 = C;
    return M;
}
MMatrix MZero()
{
    return MMake(float3(0, 0, 0), float3(0, 0, 0), float3(0, 0, 0));
}
MMatrix MIdentity()
{
    return MMake(float3(1, 0, 0), float3(0, 1, 0), float3(0, 0, 1));
}
float3 MColumn(MMatrix M, int C)
{
    return float3(M.R0[C], M.R1[C], M.R2[C]);
}
float3 VSet(float3 V, int C, float X)
{
    if (C == 0)
    {
        V.x = X;
    }
    else if (C == 1)
    {
        V.y = X;
    }
    else
    {
        V.z = X;
    }
    return V;
}
MMatrix MSetColumn(MMatrix M, int C, float3 V)
{
    M.R0 = VSet(M.R0, C, V.x);
    M.R1 = VSet(M.R1, C, V.y);
    M.R2 = VSet(M.R2, C, V.z);
    return M;
}
MMatrix MAdd(MMatrix A, MMatrix B)
{
    return MMake(A.R0 + B.R0, A.R1 + B.R1, A.R2 + B.R2);
}
MMatrix MSub(MMatrix A, MMatrix B)
{
    return MMake(A.R0 - B.R0, A.R1 - B.R1, A.R2 - B.R2);
}
MMatrix MScale(MMatrix A, float S)
{
    return MMake(A.R0 * S, A.R1 * S, A.R2 * S);
}
MMatrix MTranspose(MMatrix A)
{
    return MMake(MColumn(A, 0), MColumn(A, 1), MColumn(A, 2));
}
float3 MApply(MMatrix A, float3 V)
{
    return float3(dot(A.R0, V), dot(A.R1, V), dot(A.R2, V));
}
MMatrix MMultiply(MMatrix A, MMatrix B)
{
    MMatrix T = MTranspose(B);
    return MMake(MApply(T, A.R0), MApply(T, A.R1), MApply(T, A.R2));
}
float MDet(MMatrix A)
{
    return dot(A.R0, cross(A.R1, A.R2));
}
MMatrix MOuter(float3 A, float3 B)
{
    return MMake(A.x * B, A.y * B, A.z * B);
}
MMatrix MDiagonal(float3 V)
{
    return MMake(float3(V.x, 0, 0), float3(0, V.y, 0), float3(0, 0, V.z));
}
float3 Read3(device uint *B, uint I)
{
    return float3(ReadFloat(B, I), ReadFloat(B, I + 1), ReadFloat(B, I + 2));
}
void Write3(device uint *B, uint I, float3 V)
{
    WriteFloat(B, I, V.x);
    WriteFloat(B, I + 1, V.y);
    WriteFloat(B, I + 2, V.z);
}
MMatrix ReadMatrix(device uint *B, uint I)
{
    return MMake(Read3(B, I), Read3(B, I + 3), Read3(B, I + 6));
}
void WriteMatrix(device uint *B, uint I, MMatrix M)
{
    Write3(B, I, M.R0);
    Write3(B, I + 3, M.R1);
    Write3(B, I + 6, M.R2);
}
struct MSVD
{
    MMatrix U;
    MMatrix V;
    float3 Stretch;
};
MSVD MDecompose(MMatrix F)
{
    MMatrix V = MIdentity();
    for (int Sweep = 0; Sweep < 6; ++Sweep)
    {
        for (int P = 0; P < 2; ++P)
        {
            for (int Q = P + 1; Q < 3; ++Q)
            {
                float3 A = MColumn(F, P), B = MColumn(F, Q);
                float AA = dot(A, A), BB = dot(B, B), AB = dot(A, B);
                if (abs(AB) <= 1.e-7 * sqrt(AA * BB) || abs(AB) < 1.e-20)
                {
                    continue;
                }
                float Tau = (BB - AA) / (2 * AB), T = (Tau >= 0 ? 1.0 : -1.0) / (abs(Tau) + sqrt(1 + Tau * Tau));
                float C = 1 / sqrt(1 + T * T), S = C * T;
                F = MSetColumn(F, P, A * C - B * S);
                F = MSetColumn(F, Q, A * S + B * C);
                float3 VP = MColumn(V, P), VQ = MColumn(V, Q);
                V = MSetColumn(V, P, VP * C - VQ * S);
                V = MSetColumn(V, Q, VP * S + VQ * C);
            }
        }
    }
    MSVD Result;
    Result.V = V;
    Result.Stretch =
        max(float3(length(MColumn(F, 0)), length(MColumn(F, 1)), length(MColumn(F, 2))), float3(1.e-6, 1.e-6, 1.e-6));
    for (int SP = 0; SP < 2; ++SP)
    {
        for (int SQ = SP + 1; SQ < 3; ++SQ)
        {
            if (Result.Stretch[SP] < Result.Stretch[SQ])
            {
                float Temp = Result.Stretch[SP];
                Result.Stretch = VSet(Result.Stretch, SP, Result.Stretch[SQ]);
                Result.Stretch = VSet(Result.Stretch, SQ, Temp);
                float3 A = MColumn(F, SP), B = MColumn(Result.V, SP);
                F = MSetColumn(F, SP, MColumn(F, SQ));
                F = MSetColumn(F, SQ, A);
                Result.V = MSetColumn(Result.V, SP, MColumn(Result.V, SQ));
                Result.V = MSetColumn(Result.V, SQ, B);
            }
        }
    }
    float3 U0 = MColumn(F, 0) / Result.Stretch.x;
    if (length(U0) < 0.5)
    {
        U0 = float3(1, 0, 0);
    }
    float3 U1 = MColumn(F, 1) - U0 * dot(U0, MColumn(F, 1));
    if (length(U1) < 1.e-6)
    {
        U1 = cross(U0, abs(U0.x) < 0.8 ? float3(1, 0, 0) : float3(0, 1, 0));
    }
    U1 /= max(length(U1), 1.e-6);
    float3 U2 = cross(U0, U1) * (MDet(Result.V) < 0 ? -1.0 : 1.0);
    if (dot(MColumn(F, 2), U2) < 0.0)
    {
        Result.Stretch.z = -Result.Stretch.z;
    }
    Result.U = MTranspose(MMake(U0, U1, U2));
    return Result;
}

float Weight(int i, float f)
{
    return i == 0 ? 0.5 * (1.5 - f) * (1.5 - f) : i == 1 ? 0.75 - (f - 1) * (f - 1) : 0.5 * (f - 0.5) * (f - 0.5);
}
float Liquid(float h, float melting, float latent)
{
    return clamp((h - melting) / latent, 0.0, 1.0);
}
float Temperature(float h, float melting, float latent)
{
    return h - latent * Liquid(h, melting, latent);
}

kernel void PhaseClear(device uint *b0 [[buffer(0)]], device uint *b1 [[buffer(1)]], device uint *b2 [[buffer(2)]],
                       device uint *b3 [[buffer(3)]], device uint *b4 [[buffer(4)]],
                       constant uint4 *constants [[buffer(8)]], uint3 tid [[thread_position_in_grid]])
{
    uint id = tid.x;
    if (id < (uint)(PI(constants, 1) * PI(constants, 2) * PI(constants, 3)))
    {
        WriteUInt(b2, id, 0xffffffffu);
    }
}

kernel void PhasePrepare(device uint *b0 [[buffer(0)]], device uint *b1 [[buffer(1)]], device uint *b2 [[buffer(2)]],
                         device uint *b3 [[buffer(3)]], device uint *b4 [[buffer(4)]],
                         constant uint4 *constants [[buffer(8)]], uint3 tid [[thread_position_in_grid]])
{
    float dx = PF(constants, 12), inverse = 1.0 / dx;
    uint id = tid.x;
    if (id >= (uint)PI(constants, 0))
    {
        return;
    }
    uint p = id * 25;
    float3 position = Read3(b0, p);
    MMatrix f = ReadMatrix(b0, p + 6), c = ReadMatrix(b0, p + 15);
    float solid = 1 - Liquid(ReadFloat(b0, p + 24), PF(constants, 10), PF(constants, 11));
    MMatrix b = MMultiply(f, MTranspose(f));
    float mean = (b.R0.x + b.R1.y + b.R2.z) / 3;
    MMatrix stress = MAdd(
        MAdd(MScale(MSub(b, MScale(MIdentity(), mean)), 220 * solid * solid), MScale(MIdentity(), 350 * (MDet(f) - 1))),
        MScale(MAdd(c, MTranspose(c)), 0.022));
    WriteMatrix(b4, id * 9, MSub(c, MScale(stress, 4 * PF(constants, 7) * inverse * inverse)));
    float3 q = (position - float3(PF(constants, 4), PF(constants, 5), PF(constants, 6))) * inverse;
    int x = (int)floor(q.x - 0.5), y = (int)floor(q.y - 0.5), z = (int)floor(q.z - 0.5);
    WriteUInt(b3, id, Exchange(b2, x + PI(constants, 1) * (y + PI(constants, 2) * z), id));
}

kernel void PhaseOrder(device uint *b0 [[buffer(0)]], device uint *b1 [[buffer(1)]], device uint *b2 [[buffer(2)]],
                       device uint *b3 [[buffer(3)]], device uint *b4 [[buffer(4)]],
                       constant uint4 *constants [[buffer(8)]], uint3 tid [[thread_position_in_grid]])
{
    uint cell = tid.x;
    if (cell >= (uint)(PI(constants, 1) * PI(constants, 2) * PI(constants, 3)))
    {
        return;
    }
    uint head = ReadUInt(b2, cell);
    const uint end = 0xffffffffu;
    if (head == end)
    {
        return;
    }
    // Atomic insertion can interleave warps. Order the list before floating-point grid reductions.
    uint varying = 0;
    bool descending = true;
    uint previous = head;
    for (uint p = ReadUInt(b3, head); p != end; p = ReadUInt(b3, p))
    {
        varying |= p ^ head;
        descending = descending && previous > p;
        previous = p;
    }
    if (descending)
    {
        return;
    }
    // Stable radix partitions visit only the bits that differ within this cell.
    while (varying != 0)
    {
        uint bit = varying & (0u - varying);
        varying ^= bit;
        uint first[2] = {end, end};
        uint last[2] = {end, end};
        uint p = head;
        while (p != end)
        {
            uint following = ReadUInt(b3, p);
            uint digit = (p & bit) == 0 ? 0u : 1u;
            if (last[digit] == end)
            {
                first[digit] = p;
            }
            else
            {
                WriteUInt(b3, last[digit], p);
            }
            last[digit] = p;
            p = following;
        }
        WriteUInt(b3, last[1], first[0]);
        WriteUInt(b3, last[0], end);
        head = first[1];
    }
    WriteUInt(b2, cell, head);
}

kernel void PhaseGrid(device uint *b0 [[buffer(0)]], device uint *b1 [[buffer(1)]], device uint *b2 [[buffer(2)]],
                      device uint *b3 [[buffer(3)]], device uint *b4 [[buffer(4)]],
                      constant uint4 *constants [[buffer(8)]], uint3 tid [[thread_position_in_grid]])
{
    float dx = PF(constants, 12), inverse = 1.0 / dx;
    int id = (int)tid.x;
    int width = PI(constants, 1), height = PI(constants, 2), depth = PI(constants, 3);
    if (id >= width * height * depth)
    {
        return;
    }
    int x = id % width, y = (id / width) % height, z = id / (width * height);
    float mass = 0, enthalpy = 0;
    float3 velocity = float3(0, 0, 0);
    float3 origin = float3(PF(constants, 4), PF(constants, 5), PF(constants, 6));
    for (int bz = max(0, z - 2); bz <= z; ++bz)
    {
        for (int by = max(0, y - 2); by <= y; ++by)
        {
            for (int bx = max(0, x - 2); bx <= x; ++bx)
            {
                for (uint index = ReadUInt(b2, bx + width * (by + height * bz)); index != 0xffffffffu;
                     index = ReadUInt(b3, index))
                {
                    uint p = index * 25;
                    float3 q = (Read3(b0, p) - origin) * inverse;
                    float3 f = q - float3(bx, by, bz);
                    float w = Weight(x - bx, f.x) * Weight(y - by, f.y) * Weight(z - bz, f.z);
                    if (w > 0)
                    {
                        float3 offset = (float3(x, y, z) - q) * dx;
                        mass += w;
                        enthalpy += w * ReadFloat(b0, p + 24);
                        velocity += (Read3(b0, p + 3) + MApply(ReadMatrix(b4, index * 9), offset)) * w;
                    }
                }
            }
        }
    }
    if (mass > 0)
    {
        velocity /= mass;
        enthalpy /= mass;
    }
    Write3(b1, id * 6, velocity);
    WriteFloat(b1, id * 6 + 3, mass);
    WriteFloat(b1, id * 6 + 4, enthalpy);
    WriteFloat(b1, id * 6 + 5, 0);
}

kernel void PhaseHeat(device uint *b0 [[buffer(0)]], device uint *b1 [[buffer(1)]], device uint *b2 [[buffer(2)]],
                      device uint *b3 [[buffer(3)]], device uint *b4 [[buffer(4)]],
                      constant uint4 *constants [[buffer(8)]], uint3 tid [[thread_position_in_grid]])
{
    float dx = PF(constants, 12), inverse = 1.0 / dx;
    int id = (int)tid.x;
    int width = PI(constants, 1), height = PI(constants, 2), depth = PI(constants, 3);
    if (id >= width * height * depth)
    {
        return;
    }
    float mass = ReadFloat(b1, id * 6 + 3);
    if (mass <= 0)
    {
        return;
    }
    int x = id % width, y = (id / width) % height, z = id / (width * height);
    float dt = PF(constants, 7), melting = PF(constants, 10), latent = PF(constants, 11);
    float t = Temperature(ReadFloat(b1, id * 6 + 4), melting, latent);
    float heat = 0;
    // Each thread reads immutable mass/enthalpy and owns its heat output.
    int neighbors[6] = {x > 0 ? id - 1 : id,
                        x + 1 < width ? id + 1 : id,
                        y > 0 ? id - width : id,
                        y + 1 < height ? id + width : id,
                        z > 0 ? id - width * height : id,
                        z + 1 < depth ? id + width * height : id};
    for (int a = 0; a < 6; ++a)
    {
        int other = neighbors[a] * 6;
        float otherMass = ReadFloat(b1, other + 3);
        if (otherMass > 0)
        {
            heat += dt * 1.8 * (0.08 * inverse) * (0.08 * inverse) * min(mass, otherMass) * (Temperature(ReadFloat(b1, other + 4), melting, latent) - t);
        }
    }
    float h = max(0.0, PF(constants, 5) + y * dx - PF(constants, 8));
    if (PI(constants, 9) == 1)
    {
        heat += dt * mass * 0.78 * exp(-h / 0.48) * (1.65 - t);
    }
    else if (PI(constants, 9) == 2)
    {
        heat -= dt * mass * (1.1 + 1.8 * exp(-h / 0.15)) * (t - 0.12);
    }
    float3 v = Read3(b1, id * 6);
    v.y -= 9.81 * dt;
    if (h <= 0.6 * dx)
    {
        v.y = max(0.0, v.y);
        v.x *= exp(-dt * 18);
        v.z *= exp(-dt * 18);
    }
    Write3(b1, id * 6, v);
    WriteFloat(b1, id * 6 + 5, heat);
}

kernel void PhaseParticles(device uint *b0 [[buffer(0)]], device uint *b1 [[buffer(1)]], device uint *b2 [[buffer(2)]],
                           device uint *b3 [[buffer(3)]], device uint *b4 [[buffer(4)]],
                           constant uint4 *constants [[buffer(8)]], uint3 tid [[thread_position_in_grid]])
{
    float dx = PF(constants, 12), inverse = 1.0 / dx;
    uint id = tid.x;
    if (id >= (uint)PI(constants, 0))
    {
        return;
    }
    uint p = id * 25;
    float3 position = Read3(b0, p);
    float3 origin = float3(PF(constants, 4), PF(constants, 5), PF(constants, 6));
    float3 q = (position - origin) * inverse;
    int x = (int)floor(q.x - 0.5), y = (int)floor(q.y - 0.5), z = (int)floor(q.z - 0.5);
    float3 f = q - float3(x, y, z);
    float3 v = float3(0, 0, 0);
    MMatrix c = MZero();
    float dh = 0, minHeat = 3.402823466e+38, maxHeat = -3.402823466e+38;
    for (int k = 0; k < 3; ++k)
    {
        for (int j = 0; j < 3; ++j)
        {
            for (int i = 0; i < 3; ++i)
            {
                int n = (x + i + PI(constants, 1) * (y + j + PI(constants, 2) * (z + k))) * 6;
                float mass = ReadFloat(b1, n + 3);
                if (mass > 0)
                {
                    float w = Weight(i, f.x) * Weight(j, f.y) * Weight(k, f.z);
                    float3 offset = (float3(i, j, k) - f) * dx;
                    float3 velocity = Read3(b1, n);
                    v += velocity * w;
                    c = MAdd(c, MScale(MOuter(velocity, offset), 4 * inverse * inverse * w));
                    float delta = ReadFloat(b1, n + 5) / mass;
                    dh += w * delta;
                    if (w > 0)
                    {
                        minHeat = min(minHeat, ReadFloat(b1, n + 4) + delta);
                        maxHeat = max(maxHeat, ReadFloat(b1, n + 4) + delta);
                    }
                }
            }
        }
    }
    float prevEnthalpy = ReadFloat(b0, p + 24);
    float loHeat = minHeat <= maxHeat ? min(prevEnthalpy, minHeat) : 0.0;
    float hiHeat = minHeat <= maxHeat ? max(prevEnthalpy, maxHeat) : 4.0;
    float enthalpy = clamp(prevEnthalpy + dh, max(0.0, loHeat), hiHeat);
    float dt = PF(constants, 7);
    MMatrix deformation = MMultiply(MAdd(MIdentity(), MScale(c, dt)), ReadMatrix(b0, p + 6));
    float liquid = Liquid(enthalpy, PF(constants, 10), PF(constants, 11));
    if (liquid > 0)
    {
        float dilation = pow(max(0.05, MDet(deformation)), 1.0 / 3.0);
        float relax = 1 - exp(-90 * liquid * dt);
        MSVD svd = MDecompose(deformation);
        float3 positiveStretch = max(float3(0.05, 0.05, 0.05), svd.Stretch);
        float3 stretch = positiveStretch * (1 - relax) + float3(dilation, dilation, dilation) * relax;
        float correction = dilation / pow(max(1.0e-6, stretch.x * stretch.y * stretch.z), 1.0 / 3.0);
        deformation = MMultiply(MMultiply(svd.U, MDiagonal(stretch * correction)), MTranspose(svd.V));
    }
    position += v * dt;
    float ground = PF(constants, 8) + 0.25 * dx;
    if (position.y <= ground)
    {
        position.y = ground;
        v.y = max(0.0, v.y);
    }
    for (int a = 0; a < 3; ++a)
    {
        float lo = origin[a] + 1.5 * dx, hi = origin[a] + (PI(constants, 1 + a) - 2.5) * dx;
        float bounded = clamp(position[a], lo, hi);
        if (bounded != position[a])
        {
            position = VSet(position, a, bounded);
            v = VSet(v, a, 0);
        }
    }
    Write3(b0, p, position);
    Write3(b0, p + 3, v);
    WriteMatrix(b0, p + 6, deformation);
    WriteMatrix(b0, p + 15, c);
    WriteFloat(b0, p + 24, enthalpy);
}
)SHADER"
