// Native Metal Shading Language (MSL) kernels for GPU FLIP + 4-Level Geometric Multigrid fluid simulation.
R"MSL(
#include <metal_stdlib>
using namespace metal;

constant uint CELL_AIR = 0u;
constant uint CELL_FLUID = 1u;
constant uint CELL_SOLID = 2u;
constant float FIXED_W = 65536.0f;
constant float FIXED_V = 4096.0f;

inline int GI(constant uint4* C, uint idx)
{
    return (int)C[idx >> 2][idx & 3];
}

inline uint GU(constant uint4* C, uint idx)
{
    return C[idx >> 2][idx & 3];
}

inline float GF(constant uint4* C, uint idx)
{
    return as_type<float>(C[idx >> 2][idx & 3]);
}

inline float LoadF(device uint* buf, uint idx)
{
    return as_type<float>(buf[idx]);
}

inline void StoreF(device uint* buf, uint idx, float v)
{
    buf[idx] = as_type<uint>(v);
}

inline float4 Load4F(device uint* buf, uint wordOff)
{
    return float4(
        as_type<float>(buf[wordOff + 0u]),
        as_type<float>(buf[wordOff + 1u]),
        as_type<float>(buf[wordOff + 2u]),
        as_type<float>(buf[wordOff + 3u]));
}

inline uint4 Load4U(device uint* buf, uint wordOff)
{
    return uint4(buf[wordOff + 0u], buf[wordOff + 1u], buf[wordOff + 2u], buf[wordOff + 3u]);
}

inline void Store4F(device uint* buf, uint wordOff, float4 v)
{
    buf[wordOff + 0u] = as_type<uint>(v.x);
    buf[wordOff + 1u] = as_type<uint>(v.y);
    buf[wordOff + 2u] = as_type<uint>(v.z);
    buf[wordOff + 3u] = as_type<uint>(v.w);
}

inline void Store4U(device uint* buf, uint wordOff, uint4 v)
{
    buf[wordOff + 0u] = v.x;
    buf[wordOff + 1u] = v.y;
    buf[wordOff + 2u] = v.z;
    buf[wordOff + 3u] = v.w;
}

inline void Store3F(device uint* buf, uint wordOff, float3 v)
{
    buf[wordOff + 0u] = as_type<uint>(v.x);
    buf[wordOff + 1u] = as_type<uint>(v.y);
    buf[wordOff + 2u] = as_type<uint>(v.z);
}

inline void AtomicAddI(device uint* buf, uint idx, int val)
{
    atomic_fetch_add_explicit((device atomic_int*)(buf + idx), val, memory_order_relaxed);
}

inline uint CellIdx(int x, int y, int z, int nx, int ny)
{
    return (uint)(x + nx * (y + ny * z));
}

inline uint UIdx(int x, int y, int z, int nx, int ny)
{
    return (uint)(x + (nx + 1) * (y + ny * z));
}

inline uint VIdx(int x, int y, int z, int nx, int ny, uint vOff)
{
    return vOff + (uint)(x + nx * (y + (ny + 1) * z));
}

inline uint WIdx(int x, int y, int z, int nx, int ny, uint wOff)
{
    return wOff + (uint)(x + nx * (y + ny * z));
}

inline float3 RotateByQuat(float4 q, float3 v)
{
    float3 t = 2.0f * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

inline float3 RotateByQuatConj(float4 q, float3 v)
{
    return RotateByQuat(float4(-q.xyz, q.w), v);
}

inline float EvalObstacle(device uint* obsBuf, int obsIdx, float3 p, thread float3& outNormal, thread float3& outVel)
{
    uint base = (uint)obsIdx * 24u;
    uint4 w0 = Load4U(obsBuf, base + 0u);
    float4 w1 = Load4F(obsBuf, base + 4u);
    float4 w2 = Load4F(obsBuf, base + 8u);
    float4 w3 = Load4F(obsBuf, base + 12u);
    float4 w4 = Load4F(obsBuf, base + 16u);
    float4 w5 = Load4F(obsBuf, base + 20u);
    int type = as_type<int>(w0.x);
    float radius = as_type<float>(w0.y);
    float3 rel = p - w1.xyz;
    outVel = w4.xyz + cross(w5.xyz, rel);
    if (type == 1)
    {
        float dist = length(rel);
        outNormal = dist > 1e-6f ? (rel / dist) : float3(0.0f, 1.0f, 0.0f);
        return dist - radius;
    }
    float3 lp = RotateByQuatConj(w2, rel);
    float3 q = abs(lp) - w3.xyz;
    float3 outside = max(q, float3(0.0f));
    float outDist = length(outside);
    float inDist = min(max(q.x, max(q.y, q.z)), 0.0f);
    float3 ln = float3(0.0f, 1.0f, 0.0f);
    if (outDist > 1e-6f)
    {
        ln = float3(lp.x >= 0.0f ? outside.x : -outside.x,
                    lp.y >= 0.0f ? outside.y : -outside.y,
                    lp.z >= 0.0f ? outside.z : -outside.z) / outDist;
    }
    else if (q.x >= q.y && q.x >= q.z)
    {
        ln = float3(lp.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
    }
    else if (q.y >= q.z)
    {
        ln = float3(0.0f, lp.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
    }
    else
    {
        ln = float3(0.0f, 0.0f, lp.z >= 0.0f ? 1.0f : -1.0f);
    }
    outNormal = RotateByQuat(w2, ln);
    return outDist + inDist;
}

inline float SampleU(device uint* faces, float3 p, float3 bmin, float3 invCell, int nx, int ny, int nz)
{
    float fx = clamp((p.x - bmin.x) * invCell.x, 0.0f, (float)nx - 1e-4f);
    float fy = clamp((p.y - bmin.y) * invCell.y - 0.5f, 0.0f, (float)(ny - 1) - 1e-4f);
    float fz = clamp((p.z - bmin.z) * invCell.z - 0.5f, 0.0f, (float)(nz - 1) - 1e-4f);
    int x0 = (int)floor(fx);
    int y0 = (int)floor(fy);
    int z0 = (int)floor(fz);
    int x1 = min(x0 + 1, nx);
    int y1 = min(y0 + 1, ny - 1);
    int z1 = min(z0 + 1, nz - 1);
    float tx = fx - (float)x0;
    float ty = fy - (float)y0;
    float tz = fz - (float)z0;
    float c00 = mix(LoadF(faces, UIdx(x0, y0, z0, nx, ny)), LoadF(faces, UIdx(x1, y0, z0, nx, ny)), tx);
    float c10 = mix(LoadF(faces, UIdx(x0, y1, z0, nx, ny)), LoadF(faces, UIdx(x1, y1, z0, nx, ny)), tx);
    float c01 = mix(LoadF(faces, UIdx(x0, y0, z1, nx, ny)), LoadF(faces, UIdx(x1, y0, z1, nx, ny)), tx);
    float c11 = mix(LoadF(faces, UIdx(x0, y1, z1, nx, ny)), LoadF(faces, UIdx(x1, y1, z1, nx, ny)), tx);
    return mix(mix(c00, c10, ty), mix(c01, c11, ty), tz);
}

inline float SampleV(device uint* faces, float3 p, float3 bmin, float3 invCell, int nx, int ny, int nz, uint vOff)
{
    float fx = clamp((p.x - bmin.x) * invCell.x - 0.5f, 0.0f, (float)(nx - 1) - 1e-4f);
    float fy = clamp((p.y - bmin.y) * invCell.y, 0.0f, (float)ny - 1e-4f);
    float fz = clamp((p.z - bmin.z) * invCell.z - 0.5f, 0.0f, (float)(nz - 1) - 1e-4f);
    int x0 = (int)floor(fx);
    int y0 = (int)floor(fy);
    int z0 = (int)floor(fz);
    int x1 = min(x0 + 1, nx - 1);
    int y1 = min(y0 + 1, ny);
    int z1 = min(z0 + 1, nz - 1);
    float tx = fx - (float)x0;
    float ty = fy - (float)y0;
    float tz = fz - (float)z0;
    float c00 = mix(LoadF(faces, VIdx(x0, y0, z0, nx, ny, vOff)), LoadF(faces, VIdx(x1, y0, z0, nx, ny, vOff)), tx);
    float c10 = mix(LoadF(faces, VIdx(x0, y1, z0, nx, ny, vOff)), LoadF(faces, VIdx(x1, y1, z0, nx, ny, vOff)), tx);
    float c01 = mix(LoadF(faces, VIdx(x0, y0, z1, nx, ny, vOff)), LoadF(faces, VIdx(x1, y0, z1, nx, ny, vOff)), tx);
    float c11 = mix(LoadF(faces, VIdx(x0, y1, z1, nx, ny, vOff)), LoadF(faces, VIdx(x1, y1, z1, nx, ny, vOff)), tx);
    return mix(mix(c00, c10, ty), mix(c01, c11, ty), tz);
}

inline float SampleW(device uint* faces, float3 p, float3 bmin, float3 invCell, int nx, int ny, int nz, uint wOff)
{
    float fx = clamp((p.x - bmin.x) * invCell.x - 0.5f, 0.0f, (float)(nx - 1) - 1e-4f);
    float fy = clamp((p.y - bmin.y) * invCell.y - 0.5f, 0.0f, (float)(ny - 1) - 1e-4f);
    float fz = clamp((p.z - bmin.z) * invCell.z, 0.0f, (float)nz - 1e-4f);
    int x0 = (int)floor(fx);
    int y0 = (int)floor(fy);
    int z0 = (int)floor(fz);
    int x1 = min(x0 + 1, nx - 1);
    int y1 = min(y0 + 1, ny - 1);
    int z1 = min(z0 + 1, nz);
    float tx = fx - (float)x0;
    float ty = fy - (float)y0;
    float tz = fz - (float)z0;
    float c00 = mix(LoadF(faces, WIdx(x0, y0, z0, nx, ny, wOff)), LoadF(faces, WIdx(x1, y0, z0, nx, ny, wOff)), tx);
    float c10 = mix(LoadF(faces, WIdx(x0, y1, z0, nx, ny, wOff)), LoadF(faces, WIdx(x1, y1, z0, nx, ny, wOff)), tx);
    float c01 = mix(LoadF(faces, WIdx(x0, y0, z1, nx, ny, wOff)), LoadF(faces, WIdx(x1, y0, z1, nx, ny, wOff)), tx);
    float c11 = mix(LoadF(faces, WIdx(x0, y1, z1, nx, ny, wOff)), LoadF(faces, WIdx(x1, y1, z1, nx, ny, wOff)), tx);
    return mix(mix(c00, c10, ty), mix(c01, c11, ty), tz);
}

inline float SampleCellF(device uint* field, float3 p, float3 bmin, float3 invCell, int nx, int ny, int nz)
{
    float fx = clamp((p.x - bmin.x) * invCell.x - 0.5f, 0.0f, (float)(nx - 1) - 1e-4f);
    float fy = clamp((p.y - bmin.y) * invCell.y - 0.5f, 0.0f, (float)(ny - 1) - 1e-4f);
    float fz = clamp((p.z - bmin.z) * invCell.z - 0.5f, 0.0f, (float)(nz - 1) - 1e-4f);
    int x0 = (int)floor(fx);
    int y0 = (int)floor(fy);
    int z0 = (int)floor(fz);
    int x1 = min(x0 + 1, nx - 1);
    int y1 = min(y0 + 1, ny - 1);
    int z1 = min(z0 + 1, nz - 1);
    float tx = fx - (float)x0;
    float ty = fy - (float)y0;
    float tz = fz - (float)z0;
    float c00 = mix(LoadF(field, CellIdx(x0, y0, z0, nx, ny)), LoadF(field, CellIdx(x1, y0, z0, nx, ny)), tx);
    float c10 = mix(LoadF(field, CellIdx(x0, y1, z0, nx, ny)), LoadF(field, CellIdx(x1, y1, z0, nx, ny)), tx);
    float c01 = mix(LoadF(field, CellIdx(x0, y0, z1, nx, ny)), LoadF(field, CellIdx(x1, y0, z1, nx, ny)), tx);
    float c11 = mix(LoadF(field, CellIdx(x0, y1, z1, nx, ny)), LoadF(field, CellIdx(x1, y1, z1, nx, ny)), tx);
    return mix(mix(c00, c10, ty), mix(c01, c11, ty), tz);
}

kernel void FlipClearBuffer(
    device uint* B0 [[buffer(0)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint count = GU(C, 0);
    if (tid.x < count)
    {
        B0[tid.x] = 0u;
    }
}

kernel void FlipApplyImpulses(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint count = GU(C, 0);
    if (tid.x >= count)
    {
        return;
    }
    uint base = tid.x * 8u;
    float4 p0 = Load4F(B0, base);
    float4 p1 = Load4F(B0, base + 4u);
    float3 angVel = float3(GF(C, 4), GF(C, 5), GF(C, 6));
    float3 pivot = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    if (dot(angVel, angVel) > 1e-8f)
    {
        p1.xyz += -cross(angVel, p0.xyz - pivot) * 0.65f;
    }
    int impCount = GI(C, 1);
    for (int i = 0; i < impCount; ++i)
    {
        uint ib = (uint)i * 8u;
        float4 impPos = Load4F(B1, ib);
        float4 impVel = Load4F(B1, ib + 4u);
        float3 diff = p0.xyz - impPos.xyz;
        float distSq = dot(diff, diff);
        float radSq = impPos.w * impPos.w;
        if (distSq < radSq)
        {
            float w = 1.0f - sqrt(distSq) / impPos.w;
            float sw = w * w * (3.0f - 2.0f * w);
            p1.xyz += impVel.xyz * sw;
            float impSpeedSq = dot(impVel.xyz, impVel.xyz);
            if (sw > 0.25f && impSpeedSq > 6.25f)
            {
                float foamKick = min(0.75f, (sqrt(impSpeedSq) - 2.5f) * 0.20f);
                p0.w = min(1.0f, p0.w + sw * foamKick);
            }
        }
    }
    Store4F(B0, base, p0);
    Store4F(B0, base + 4u, p1);
}

kernel void FlipP2G(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint count = GU(C, 0);
    if (tid.x >= count)
    {
        return;
    }
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    float3 bmin = float3(GF(C, 4), GF(C, 5), GF(C, 6));
    float3 invCell = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    uint vOff = GU(C, 12);
    uint wOff = GU(C, 13);

    uint base = tid.x * 8u;
    float4 p0 = Load4F(B0, base);
    float4 p1 = Load4F(B0, base + 4u);
    float3 g = (p0.xyz - bmin) * invCell;
    int cx = clamp((int)floor(g.x), 0, nx - 1);
    int cy = clamp((int)floor(g.y), 0, ny - 1);
    int cz = clamp((int)floor(g.z), 0, nz - 1);
    B4[CellIdx(cx, cy, cz, nx, ny)] = CELL_FLUID;

    // Cell density fixed-point scatter
    {
        float fx = clamp(g.x - 0.5f, 0.0f, (float)(nx - 1) - 1e-4f);
        float fy = clamp(g.y - 0.5f, 0.0f, (float)(ny - 1) - 1e-4f);
        float fz = clamp(g.z - 0.5f, 0.0f, (float)(nz - 1) - 1e-4f);
        int x0 = (int)floor(fx);
        int y0 = (int)floor(fy);
        int z0 = (int)floor(fz);
        int x1 = min(x0 + 1, nx - 1);
        int y1 = min(y0 + 1, ny - 1);
        int z1 = min(z0 + 1, nz - 1);
        float tx = fx - (float)x0;
        float ty = fy - (float)y0;
        float tz = fz - (float)z0;
        for (int dz = 0; dz <= 1; ++dz)
        {
            int zz = dz == 0 ? z0 : z1;
            float wz = dz == 0 ? (1.0f - tz) : tz;
            for (int dy = 0; dy <= 1; ++dy)
            {
                int yy = dy == 0 ? y0 : y1;
                float wyz = wz * (dy == 0 ? (1.0f - ty) : ty);
                int q0 = (int)round(wyz * (1.0f - tx) * FIXED_W);
                int q1 = (int)round(wyz * tx * FIXED_W);
                AtomicAddI(B3, CellIdx(x0, yy, zz, nx, ny), q0);
                AtomicAddI(B3, CellIdx(x1, yy, zz, nx, ny), q1);
            }
        }
    }

    // U scatter
    {
        float fx = clamp(g.x, 0.0f, (float)nx - 1e-4f);
        float fy = clamp(g.y - 0.5f, 0.0f, (float)(ny - 1) - 1e-4f);
        float fz = clamp(g.z - 0.5f, 0.0f, (float)(nz - 1) - 1e-4f);
        int x0 = (int)floor(fx);
        int y0 = (int)floor(fy);
        int z0 = (int)floor(fz);
        int x1 = min(x0 + 1, nx);
        int y1 = min(y0 + 1, ny - 1);
        int z1 = min(z0 + 1, nz - 1);
        float tx = fx - (float)x0;
        float ty = fy - (float)y0;
        float tz = fz - (float)z0;
        for (int dz = 0; dz <= 1; ++dz)
        {
            int zz = dz == 0 ? z0 : z1;
            float wz = dz == 0 ? (1.0f - tz) : tz;
            for (int dy = 0; dy <= 1; ++dy)
            {
                int yy = dy == 0 ? y0 : y1;
                float wyz = wz * (dy == 0 ? (1.0f - ty) : ty);
                float w0 = wyz * (1.0f - tx);
                float w1 = wyz * tx;
                uint i0 = UIdx(x0, yy, zz, nx, ny);
                uint i1 = UIdx(x1, yy, zz, nx, ny);
                AtomicAddI(B1, i0, (int)round(p1.x * w0 * FIXED_V));
                AtomicAddI(B2, i0, (int)round(w0 * FIXED_W));
                AtomicAddI(B1, i1, (int)round(p1.x * w1 * FIXED_V));
                AtomicAddI(B2, i1, (int)round(w1 * FIXED_W));
            }
        }
    }

    // V scatter
    {
        float fx = clamp(g.x - 0.5f, 0.0f, (float)(nx - 1) - 1e-4f);
        float fy = clamp(g.y, 0.0f, (float)ny - 1e-4f);
        float fz = clamp(g.z - 0.5f, 0.0f, (float)(nz - 1) - 1e-4f);
        int x0 = (int)floor(fx);
        int y0 = (int)floor(fy);
        int z0 = (int)floor(fz);
        int x1 = min(x0 + 1, nx - 1);
        int y1 = min(y0 + 1, ny);
        int z1 = min(z0 + 1, nz - 1);
        float tx = fx - (float)x0;
        float ty = fy - (float)y0;
        float tz = fz - (float)z0;
        for (int dz = 0; dz <= 1; ++dz)
        {
            int zz = dz == 0 ? z0 : z1;
            float wz = dz == 0 ? (1.0f - tz) : tz;
            for (int dy = 0; dy <= 1; ++dy)
            {
                int yy = dy == 0 ? y0 : y1;
                float wyz = wz * (dy == 0 ? (1.0f - ty) : ty);
                float w0 = wyz * (1.0f - tx);
                float w1 = wyz * tx;
                uint i0 = VIdx(x0, yy, zz, nx, ny, vOff);
                uint i1 = VIdx(x1, yy, zz, nx, ny, vOff);
                AtomicAddI(B1, i0, (int)round(p1.y * w0 * FIXED_V));
                AtomicAddI(B2, i0, (int)round(w0 * FIXED_W));
                AtomicAddI(B1, i1, (int)round(p1.y * w1 * FIXED_V));
                AtomicAddI(B2, i1, (int)round(w1 * FIXED_W));
            }
        }
    }

    // W scatter
    {
        float fx = clamp(g.x - 0.5f, 0.0f, (float)(nx - 1) - 1e-4f);
        float fy = clamp(g.y - 0.5f, 0.0f, (float)(ny - 1) - 1e-4f);
        float fz = clamp(g.z, 0.0f, (float)nz - 1e-4f);
        int x0 = (int)floor(fx);
        int y0 = (int)floor(fy);
        int z0 = (int)floor(fz);
        int x1 = min(x0 + 1, nx - 1);
        int y1 = min(y0 + 1, ny - 1);
        int z1 = min(z0 + 1, nz);
        float tx = fx - (float)x0;
        float ty = fy - (float)y0;
        float tz = fz - (float)z0;
        for (int dz = 0; dz <= 1; ++dz)
        {
            int zz = dz == 0 ? z0 : z1;
            float wz = dz == 0 ? (1.0f - tz) : tz;
            for (int dy = 0; dy <= 1; ++dy)
            {
                int yy = dy == 0 ? y0 : y1;
                float wyz = wz * (dy == 0 ? (1.0f - ty) : ty);
                float w0 = wyz * (1.0f - tx);
                float w1 = wyz * tx;
                uint i0 = WIdx(x0, yy, zz, nx, ny, wOff);
                uint i1 = WIdx(x1, yy, zz, nx, ny, wOff);
                AtomicAddI(B1, i0, (int)round(p1.z * w0 * FIXED_V));
                AtomicAddI(B2, i0, (int)round(w0 * FIXED_W));
                AtomicAddI(B1, i1, (int)round(p1.z * w1 * FIXED_V));
                AtomicAddI(B2, i1, (int)round(w1 * FIXED_W));
            }
        }
    }
}
)MSL",
R"MSL(
kernel void FlipFinalizeDensityAndSolids(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    uint count = (uint)(nx * ny * nz);
    if (tid.x >= count)
    {
        return;
    }
    int rawD = as_type<int>(B0[tid.x]);
    StoreF(B0, tid.x, (float)rawD / FIXED_W);

    int obsCount = GI(C, 0);
    if (obsCount <= 0)
    {
        return;
    }
    float3 bmin = float3(GF(C, 4), GF(C, 5), GF(C, 6));
    float3 cell = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    int x = (int)(tid.x % (uint)nx);
    int y = (int)((tid.x / (uint)nx) % (uint)ny);
    int z = (int)(tid.x / (uint)(nx * ny));
    float3 pos = bmin + float3((float)x + 0.5f, (float)y + 0.5f, (float)z + 0.5f) * cell;
    for (int i = 0; i < obsCount; ++i)
    {
        float3 n, sv;
        if (EvalObstacle(B2, i, pos, n, sv) < 0.0f)
        {
            B1[tid.x] = CELL_SOLID;
            return;
        }
    }
}

kernel void FlipNormalizeForces(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    device uint* B5 [[buffer(5)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint totalFaces = GU(C, 0);
    if (tid.x >= totalFaces)
    {
        return;
    }
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    float3 bmin = float3(GF(C, 4), GF(C, 5), GF(C, 6));
    float3 cell = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    uint vOff = GU(C, 12);
    uint wOff = GU(C, 13);
    int obsCount = GI(C, 14);
    float3 gravDt = float3(GF(C, 16), GF(C, 17), GF(C, 18));
    int openTop = GI(C, 19);

    int rawMom = as_type<int>(B0[tid.x]);
    int rawW = as_type<int>(B2[tid.x]);
    float vel = 0.0f;
    uint valid = 0u;
    if (rawW > 0)
    {
        vel = ((float)rawMom / FIXED_V) / ((float)rawW / FIXED_W);
        valid = 1u;
    }
    StoreF(B1, tid.x, vel);

    if (tid.x < vOff)
    {
        uint id = tid.x;
        int x = (int)(id % (uint)(nx + 1));
        int y = (int)((id / (uint)(nx + 1)) % (uint)ny);
        int z = (int)(id / (uint)((nx + 1) * ny));
        if (x == 0 || x == nx)
        {
            StoreF(B0, tid.x, 0.0f);
            B3[tid.x] = 1u;
            return;
        }
        uint lt = B4[CellIdx(x - 1, y, z, nx, ny)];
        uint rt = B4[CellIdx(x, y, z, nx, ny)];
        if (lt == CELL_SOLID || rt == CELL_SOLID)
        {
            if (lt != CELL_FLUID && rt != CELL_FLUID)
            {
                StoreF(B0, tid.x, 0.0f);
                B3[tid.x] = 0u;
                return;
            }
            float3 fp = bmin + float3((float)x * cell.x, ((float)y + 0.5f) * cell.y, ((float)z + 0.5f) * cell.z);
            float best = 1e9f;
            float su = 0.0f;
            for (int i = 0; i < obsCount; ++i)
            {
                float3 n, sv;
                float d = EvalObstacle(B5, i, fp, n, sv);
                if (d < best)
                {
                    best = d;
                    su = sv.x;
                }
            }
            float freeU = valid != 0u ? (vel + gravDt.x) : su;
            StoreF(B0, tid.x, lt == CELL_SOLID ? max(freeU, su) : min(freeU, su));
            B3[tid.x] = 1u;
            return;
        }
        StoreF(B0, tid.x, valid != 0u ? (vel + gravDt.x) : 0.0f);
        B3[tid.x] = valid;
    }
    else if (tid.x < wOff)
    {
        uint id = tid.x - vOff;
        int x = (int)(id % (uint)nx);
        int y = (int)((id / (uint)nx) % (uint)(ny + 1));
        int z = (int)(id / (uint)(nx * (ny + 1)));
        if (y == 0 || (openTop == 0 && y == ny))
        {
            StoreF(B0, tid.x, 0.0f);
            B3[tid.x] = 1u;
            return;
        }
        if (y == ny)
        {
            StoreF(B0, tid.x, valid != 0u ? (vel + gravDt.y) : 0.0f);
            B3[tid.x] = valid;
            return;
        }
        uint bt = B4[CellIdx(x, y - 1, z, nx, ny)];
        uint tt = B4[CellIdx(x, y, z, nx, ny)];
        if (bt == CELL_SOLID || tt == CELL_SOLID)
        {
            if (bt != CELL_FLUID && tt != CELL_FLUID)
            {
                StoreF(B0, tid.x, 0.0f);
                B3[tid.x] = 0u;
                return;
            }
            float3 fp = bmin + float3(((float)x + 0.5f) * cell.x, (float)y * cell.y, ((float)z + 0.5f) * cell.z);
            float best = 1e9f;
            float svY = 0.0f;
            for (int i = 0; i < obsCount; ++i)
            {
                float3 n, sv;
                float d = EvalObstacle(B5, i, fp, n, sv);
                if (d < best)
                {
                    best = d;
                    svY = sv.y;
                }
            }
            float freeV = valid != 0u ? (vel + gravDt.y) : svY;
            StoreF(B0, tid.x, bt == CELL_SOLID ? max(freeV, svY) : min(freeV, svY));
            B3[tid.x] = 1u;
            return;
        }
        StoreF(B0, tid.x, valid != 0u ? (vel + gravDt.y) : 0.0f);
        B3[tid.x] = valid;
    }
    else
    {
        uint id = tid.x - wOff;
        int x = (int)(id % (uint)nx);
        int y = (int)((id / (uint)nx) % (uint)ny);
        int z = (int)(id / (uint)(nx * ny));
        if (z == 0 || z == nz)
        {
            StoreF(B0, tid.x, 0.0f);
            B3[tid.x] = 1u;
            return;
        }
        uint bt = B4[CellIdx(x, y, z - 1, nx, ny)];
        uint ft = B4[CellIdx(x, y, z, nx, ny)];
        if (bt == CELL_SOLID || ft == CELL_SOLID)
        {
            if (bt != CELL_FLUID && ft != CELL_FLUID)
            {
                StoreF(B0, tid.x, 0.0f);
                B3[tid.x] = 0u;
                return;
            }
            float3 fp = bmin + float3(((float)x + 0.5f) * cell.x, ((float)y + 0.5f) * cell.y, (float)z * cell.z);
            float best = 1e9f;
            float swZ = 0.0f;
            for (int i = 0; i < obsCount; ++i)
            {
                float3 n, sv;
                float d = EvalObstacle(B5, i, fp, n, sv);
                if (d < best)
                {
                    best = d;
                    swZ = sv.z;
                }
            }
            float freeW = valid != 0u ? (vel + gravDt.z) : swZ;
            StoreF(B0, tid.x, bt == CELL_SOLID ? max(freeW, swZ) : min(freeW, swZ));
            B3[tid.x] = 1u;
            return;
        }
        StoreF(B0, tid.x, valid != 0u ? (vel + gravDt.z) : 0.0f);
        B3[tid.x] = valid;
    }
}

kernel void FlipDivergence(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    if (tid.x >= (uint)(nx * ny * nz))
    {
        return;
    }
    StoreF(B4, tid.x, 0.0f);
    if (B2[tid.x] != CELL_FLUID)
    {
        StoreF(B3, tid.x, 0.0f);
        return;
    }
    uint vOff = GU(C, 12);
    uint wOff = GU(C, 13);
    float3 invCell = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    float invTarget = GF(C, 14);
    float stiffInvDt = GF(C, 15);
    int x = (int)(tid.x % (uint)nx);
    int y = (int)((tid.x / (uint)nx) % (uint)ny);
    int z = (int)(tid.x / (uint)(nx * ny));
    float div = (LoadF(B0, UIdx(x + 1, y, z, nx, ny)) - LoadF(B0, UIdx(x, y, z, nx, ny))) * invCell.x
              + (LoadF(B0, VIdx(x, y + 1, z, nx, ny, vOff)) - LoadF(B0, VIdx(x, y, z, nx, ny, vOff))) * invCell.y
              + (LoadF(B0, WIdx(x, y, z + 1, nx, ny, wOff)) - LoadF(B0, WIdx(x, y, z, nx, ny, wOff))) * invCell.z;
    if (stiffInvDt > 0.0f)
    {
        float dNorm = LoadF(B1, tid.x) * invTarget;
        uint slice = (uint)(nx * ny);
        bool air = (x > 0 && B2[tid.x - 1u] == CELL_AIR)
                || (x + 1 < nx && B2[tid.x + 1u] == CELL_AIR)
                || (y > 0 && B2[tid.x - (uint)nx] == CELL_AIR)
                || (y + 1 < ny && B2[tid.x + (uint)nx] == CELL_AIR)
                || (z > 0 && B2[tid.x - slice] == CELL_AIR)
                || (z + 1 < nz && B2[tid.x + slice] == CELL_AIR);
        float err = air ? clamp(dNorm - 1.05f, 0.0f, 0.45f) : clamp(dNorm - 1.0f, -0.25f, 0.55f);
        div -= err * stiffInvDt;
    }
    StoreF(B3, tid.x, -div);
}

kernel void FlipCoarsenType(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int fx = GI(C, 0);
    int fy = GI(C, 1);
    int cx = GI(C, 2);
    int cy = GI(C, 3);
    int cz = GI(C, 4);
    if (tid.x >= (uint)(cx * cy * cz))
    {
        return;
    }
    int x = (int)(tid.x % (uint)cx);
    int y = (int)((tid.x / (uint)cx) % (uint)cy);
    int z = (int)(tid.x / (uint)(cx * cy));
    bool hasAir = false;
    bool hasFluid = false;
    for (int dz = 0; dz < 2; ++dz)
    {
        for (int dy = 0; dy < 2; ++dy)
        {
            for (int dx = 0; dx < 2; ++dx)
            {
                uint t = B0[CellIdx(x * 2 + dx, y * 2 + dy, z * 2 + dz, fx, fy)];
                if (t == CELL_AIR)
                {
                    hasAir = true;
                }
                else if (t == CELL_FLUID)
                {
                    hasFluid = true;
                }
            }
        }
    }
    B1[tid.x] = hasAir ? CELL_AIR : (hasFluid ? CELL_FLUID : CELL_SOLID);
}

kernel void FlipSmoothRB(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int nx = GI(C, 0);
    int ny = GI(C, 1);
    int nz = GI(C, 2);
    if (tid.x >= (uint)(nx * ny * nz))
    {
        return;
    }
    if (B0[tid.x] != CELL_FLUID)
    {
        return;
    }
    uint slice = (uint)(nx * ny);
    int x = (int)(tid.x % (uint)nx);
    int y = (int)((tid.x / (uint)nx) % (uint)ny);
    int z = (int)(tid.x / slice);
    if (((x + y + z) & 1) != GI(C, 7))
    {
        return;
    }
    float wx = GF(C, 3);
    float wy = GF(C, 4);
    float wz = GF(C, 5);
    int openTop = GI(C, 6);
    float diag = 0.0f;
    float sum = 0.0f;
    if (x > 0)
    {
        uint t = B0[tid.x - 1u];
        if (t != CELL_SOLID)
        {
            diag += wx;
            if (t == CELL_FLUID)
            {
                sum += wx * LoadF(B2, tid.x - 1u);
            }
        }
    }
    if (x + 1 < nx)
    {
        uint t = B0[tid.x + 1u];
        if (t != CELL_SOLID)
        {
            diag += wx;
            if (t == CELL_FLUID)
            {
                sum += wx * LoadF(B2, tid.x + 1u);
            }
        }
    }
    if (y > 0)
    {
        uint t = B0[tid.x - (uint)nx];
        if (t != CELL_SOLID)
        {
            diag += wy;
            if (t == CELL_FLUID)
            {
                sum += wy * LoadF(B2, tid.x - (uint)nx);
            }
        }
    }
    if (y + 1 < ny)
    {
        uint t = B0[tid.x + (uint)nx];
        if (t != CELL_SOLID)
        {
            diag += wy;
            if (t == CELL_FLUID)
            {
                sum += wy * LoadF(B2, tid.x + (uint)nx);
            }
        }
    }
    else if (openTop != 0)
    {
        diag += wy;
    }
    if (z > 0)
    {
        uint t = B0[tid.x - slice];
        if (t != CELL_SOLID)
        {
            diag += wz;
            if (t == CELL_FLUID)
            {
                sum += wz * LoadF(B2, tid.x - slice);
            }
        }
    }
    if (z + 1 < nz)
    {
        uint t = B0[tid.x + slice];
        if (t != CELL_SOLID)
        {
            diag += wz;
            if (t == CELL_FLUID)
            {
                sum += wz * LoadF(B2, tid.x + slice);
            }
        }
    }
    if (diag > 1e-12f)
    {
        StoreF(B2, tid.x, (LoadF(B1, tid.x) + sum) / diag);
    }
}

kernel void FlipRestrict(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    device uint* B5 [[buffer(5)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int fx = GI(C, 0);
    int fy = GI(C, 1);
    int fz = GI(C, 2);
    int cx = GI(C, 3);
    int cy = GI(C, 4);
    int cz = GI(C, 5);
    if (tid.x >= (uint)(cx * cy * cz))
    {
        return;
    }
    StoreF(B5, tid.x, 0.0f);
    if (B3[tid.x] != CELL_FLUID)
    {
        StoreF(B4, tid.x, 0.0f);
        return;
    }
    float wx = GF(C, 6);
    float wy = GF(C, 7);
    float wz = GF(C, 8);
    int openTop = GI(C, 9);
    int x = (int)(tid.x % (uint)cx);
    int y = (int)((tid.x / (uint)cx) % (uint)cy);
    int z = (int)(tid.x / (uint)(cx * cy));
    uint fSlice = (uint)(fx * fy);
    float sumRes = 0.0f;
    for (int dz = 0; dz < 2; ++dz)
    {
        for (int dy = 0; dy < 2; ++dy)
        {
            for (int dx = 0; dx < 2; ++dx)
            {
                int fxc = x * 2 + dx;
                int fyc = y * 2 + dy;
                int fzc = z * 2 + dz;
                uint fid = CellIdx(fxc, fyc, fzc, fx, fy);
                if (B0[fid] != CELL_FLUID)
                {
                    continue;
                }
                float diag = 0.0f;
                float sum = 0.0f;
                if (fxc > 0)
                {
                    uint t = B0[fid - 1u];
                    if (t != CELL_SOLID)
                    {
                        diag += wx;
                        if (t == CELL_FLUID)
                        {
                            sum += wx * LoadF(B2, fid - 1u);
                        }
                    }
                }
                if (fxc + 1 < fx)
                {
                    uint t = B0[fid + 1u];
                    if (t != CELL_SOLID)
                    {
                        diag += wx;
                        if (t == CELL_FLUID)
                        {
                            sum += wx * LoadF(B2, fid + 1u);
                        }
                    }
                }
                if (fyc > 0)
                {
                    uint t = B0[fid - (uint)fx];
                    if (t != CELL_SOLID)
                    {
                        diag += wy;
                        if (t == CELL_FLUID)
                        {
                            sum += wy * LoadF(B2, fid - (uint)fx);
                        }
                    }
                }
                if (fyc + 1 < fy)
                {
                    uint t = B0[fid + (uint)fx];
                    if (t != CELL_SOLID)
                    {
                        diag += wy;
                        if (t == CELL_FLUID)
                        {
                            sum += wy * LoadF(B2, fid + (uint)fx);
                        }
                    }
                }
                else if (openTop != 0)
                {
                    diag += wy;
                }
                if (fzc > 0)
                {
                    uint t = B0[fid - fSlice];
                    if (t != CELL_SOLID)
                    {
                        diag += wz;
                        if (t == CELL_FLUID)
                        {
                            sum += wz * LoadF(B2, fid - fSlice);
                        }
                    }
                }
                if (fzc + 1 < fz)
                {
                    uint t = B0[fid + fSlice];
                    if (t != CELL_SOLID)
                    {
                        diag += wz;
                        if (t == CELL_FLUID)
                        {
                            sum += wz * LoadF(B2, fid + fSlice);
                        }
                    }
                }
                sumRes += LoadF(B1, fid) - (diag * LoadF(B2, fid) - sum);
            }
        }
    }
    StoreF(B4, tid.x, sumRes * 0.125f);
}

kernel void FlipProlongate(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int fx = GI(C, 0);
    int fy = GI(C, 1);
    int fz = GI(C, 2);
    int cx = GI(C, 3);
    int cy = GI(C, 4);
    if (tid.x >= (uint)(fx * fy * fz))
    {
        return;
    }
    if (B0[tid.x] != CELL_FLUID)
    {
        return;
    }
    int x = (int)(tid.x % (uint)fx);
    int y = (int)((tid.x / (uint)fx) % (uint)fy);
    int z = (int)(tid.x / (uint)(fx * fy));
    uint cid = CellIdx(x >> 1, y >> 1, z >> 1, cx, cy);
    if (B2[cid] == CELL_FLUID)
    {
        StoreF(B1, tid.x, LoadF(B1, tid.x) + LoadF(B3, cid));
    }
}
)MSL",
R"MSL(
kernel void FlipProject(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint totalFaces = GU(C, 0);
    if (tid.x >= totalFaces)
    {
        return;
    }
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    float3 invCell = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    uint vOff = GU(C, 12);
    uint wOff = GU(C, 13);
    int openTop = GI(C, 19);
    if (tid.x < vOff)
    {
        uint id = tid.x;
        int x = (int)(id % (uint)(nx + 1));
        int y = (int)((id / (uint)(nx + 1)) % (uint)ny);
        int z = (int)(id / (uint)((nx + 1) * ny));
        if (x == 0 || x == nx)
        {
            B1[tid.x] = 1u;
            return;
        }
        uint l = CellIdx(x - 1, y, z, nx, ny);
        uint r = CellIdx(x, y, z, nx, ny);
        uint lt = B3[l];
        uint rt = B3[r];
        if (lt == CELL_SOLID || rt == CELL_SOLID)
        {
            B1[tid.x] = (lt == CELL_FLUID || rt == CELL_FLUID) ? 1u : 0u;
            return;
        }
        if (lt == CELL_FLUID || rt == CELL_FLUID)
        {
            float pl = lt == CELL_FLUID ? LoadF(B2, l) : 0.0f;
            float pr = rt == CELL_FLUID ? LoadF(B2, r) : 0.0f;
            StoreF(B0, tid.x, LoadF(B0, tid.x) - (pr - pl) * invCell.x);
            B1[tid.x] = 1u;
        }
        else
        {
            B1[tid.x] = 0u;
        }
    }
    else if (tid.x < wOff)
    {
        uint id = tid.x - vOff;
        int x = (int)(id % (uint)nx);
        int y = (int)((id / (uint)nx) % (uint)(ny + 1));
        int z = (int)(id / (uint)(nx * (ny + 1)));
        if (y == 0 || (openTop == 0 && y == ny))
        {
            B1[tid.x] = 1u;
            return;
        }
        if (y == ny)
        {
            uint b = CellIdx(x, ny - 1, z, nx, ny);
            if (B3[b] == CELL_FLUID)
            {
                StoreF(B0, tid.x, LoadF(B0, tid.x) + LoadF(B2, b) * invCell.y);
                B1[tid.x] = 1u;
            }
            return;
        }
        uint b = CellIdx(x, y - 1, z, nx, ny);
        uint t = CellIdx(x, y, z, nx, ny);
        uint bt = B3[b];
        uint tt = B3[t];
        if (bt == CELL_SOLID || tt == CELL_SOLID)
        {
            B1[tid.x] = (bt == CELL_FLUID || tt == CELL_FLUID) ? 1u : 0u;
            return;
        }
        if (bt == CELL_FLUID || tt == CELL_FLUID)
        {
            float pb = bt == CELL_FLUID ? LoadF(B2, b) : 0.0f;
            float pt = tt == CELL_FLUID ? LoadF(B2, t) : 0.0f;
            StoreF(B0, tid.x, LoadF(B0, tid.x) - (pt - pb) * invCell.y);
            B1[tid.x] = 1u;
        }
        else
        {
            B1[tid.x] = 0u;
        }
    }
    else
    {
        uint id = tid.x - wOff;
        int x = (int)(id % (uint)nx);
        int y = (int)((id / (uint)nx) % (uint)ny);
        int z = (int)(id / (uint)(nx * ny));
        if (z == 0 || z == nz)
        {
            B1[tid.x] = 1u;
            return;
        }
        uint b = CellIdx(x, y, z - 1, nx, ny);
        uint f = CellIdx(x, y, z, nx, ny);
        uint bt = B3[b];
        uint ft = B3[f];
        if (bt == CELL_SOLID || ft == CELL_SOLID)
        {
            B1[tid.x] = (bt == CELL_FLUID || ft == CELL_FLUID) ? 1u : 0u;
            return;
        }
        if (bt == CELL_FLUID || ft == CELL_FLUID)
        {
            float pb = bt == CELL_FLUID ? LoadF(B2, b) : 0.0f;
            float pf = ft == CELL_FLUID ? LoadF(B2, f) : 0.0f;
            StoreF(B0, tid.x, LoadF(B0, tid.x) - (pf - pb) * invCell.z);
            B1[tid.x] = 1u;
        }
        else
        {
            B1[tid.x] = 0u;
        }
    }
}

kernel void FlipExtrapolate(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint totalFaces = GU(C, 0);
    if (tid.x >= totalFaces)
    {
        return;
    }
    if (B1[tid.x] != 0u)
    {
        B2[tid.x] = B0[tid.x];
        B3[tid.x] = 1u;
        return;
    }
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    uint vOff = GU(C, 12);
    uint wOff = GU(C, 13);
    uint baseOff = 0u;
    int dx = nx + 1;
    int dy = ny;
    int dz = nz;
    if (tid.x >= wOff)
    {
        baseOff = wOff;
        dx = nx;
        dy = ny;
        dz = nz + 1;
    }
    else if (tid.x >= vOff)
    {
        baseOff = vOff;
        dx = nx;
        dy = ny + 1;
        dz = nz;
    }
    uint id = tid.x - baseOff;
    uint slice = (uint)(dx * dy);
    int x = (int)(id % (uint)dx);
    int y = (int)((id / (uint)dx) % (uint)dy);
    int z = (int)(id / slice);
    float sum = 0.0f;
    int nbr = 0;
    if (x > 0 && B1[tid.x - 1u] != 0u)
    {
        sum += LoadF(B0, tid.x - 1u);
        ++nbr;
    }
    if (x + 1 < dx && B1[tid.x + 1u] != 0u)
    {
        sum += LoadF(B0, tid.x + 1u);
        ++nbr;
    }
    if (y > 0 && B1[tid.x - (uint)dx] != 0u)
    {
        sum += LoadF(B0, tid.x - (uint)dx);
        ++nbr;
    }
    if (y + 1 < dy && B1[tid.x + (uint)dx] != 0u)
    {
        sum += LoadF(B0, tid.x + (uint)dx);
        ++nbr;
    }
    if (z > 0 && B1[tid.x - slice] != 0u)
    {
        sum += LoadF(B0, tid.x - slice);
        ++nbr;
    }
    if (z + 1 < dz && B1[tid.x + slice] != 0u)
    {
        sum += LoadF(B0, tid.x + slice);
        ++nbr;
    }
    if (nbr > 0)
    {
        StoreF(B2, tid.x, sum / (float)nbr);
        B3[tid.x] = 1u;
    }
    else
    {
        StoreF(B2, tid.x, 0.0f);
        B3[tid.x] = 0u;
    }
}

kernel void FlipG2PAdvect(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    device uint* B5 [[buffer(5)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint count = GU(C, 0);
    if (tid.x >= count)
    {
        return;
    }
    int nx = GI(C, 1);
    int ny = GI(C, 2);
    int nz = GI(C, 3);
    float3 bmin = float3(GF(C, 4), GF(C, 5), GF(C, 6));
    float3 bmax = float3(GF(C, 20), GF(C, 21), GF(C, 22));
    float3 invCell = float3(GF(C, 8), GF(C, 9), GF(C, 10));
    uint vOff = GU(C, 12);
    uint wOff = GU(C, 13);
    int obsCount = GI(C, 14);
    int writeRender = GI(C, 15);
    float3 grav = float3(GF(C, 16), GF(C, 17), GF(C, 18));
    float dt = GF(C, 19);
    float flipRatio = GF(C, 23);
    float invTarget = GF(C, 24);
    float foamDecay = GF(C, 25);
    float wallMargin = GF(C, 26);
    float obsMargin = GF(C, 27);
    float restitution = GF(C, 28);
    float tangKeep = GF(C, 29);
    float wallFilmDrag = GF(C, 30);
    float viscDamp = GF(C, 31);
    int openTop = GI(C, 32);

    uint base = tid.x * 8u;
    float4 p0 = Load4F(B0, base);
    float4 p1 = Load4F(B0, base + 4u);
    float3 pos = p0.xyz;
    float3 vel = p1.xyz;

    float3 newG = float3(
        SampleU(B2, pos, bmin, invCell, nx, ny, nz),
        SampleV(B2, pos, bmin, invCell, nx, ny, nz, vOff),
        SampleW(B2, pos, bmin, invCell, nx, ny, nz, wOff));
    float3 oldG = float3(
        SampleU(B3, pos, bmin, invCell, nx, ny, nz),
        SampleV(B3, pos, bmin, invCell, nx, ny, nz, vOff),
        SampleW(B3, pos, bmin, invCell, nx, ny, nz, wOff));
    float dRatio = SampleCellF(B4, pos, bmin, invCell, nx, ny, nz) * invTarget;

    bool airborne = dRatio < 0.14f;
    float3 nextVel = airborne ? (vel + grav * dt) : mix(newG, vel + (newG - oldG), flipRatio);
    if (!airborne && viscDamp < 1.0f)
    {
        nextVel = newG + (nextVel - newG) * viscDamp;
    }
    float speedSq = dot(nextVel, nextVel);
    if (speedSq > 784.0f)
    {
        nextVel *= (28.0f / sqrt(speedSq));
        speedSq = 784.0f;
    }
    float speed = sqrt(speedSq);
    float surfW = saturate((0.74f - dRatio) * 2.2f);
    float velDiff = length(nextVel - newG);
    float genFoam = surfW * saturate((speed - 2.45f) * 0.36f)
                  + clamp((velDiff - 1.35f) * 0.45f, 0.0f, 0.85f) * (0.30f + 0.70f * surfW);
    if (airborne && speed > 1.2f)
    {
        genFoam = max(genFoam, 0.72f);
    }
    float foam = saturate(max(p0.w * foamDecay, genFoam));

    float3 advVel = nextVel;
    if (!airborne)
    {
        float3 midPos = pos + newG * (0.5f * dt);
        float3 midVel = float3(
            SampleU(B2, midPos, bmin, invCell, nx, ny, nz),
            SampleV(B2, midPos, bmin, invCell, nx, ny, nz, vOff),
            SampleW(B2, midPos, bmin, invCell, nx, ny, nz, wOff));
        advVel = midVel * 0.70f + nextVel * 0.30f;
    }
    pos += advVel * dt;

    for (int i = 0; i < obsCount; ++i)
    {
        float3 n, sv;
        float sdf = EvalObstacle(B5, i, pos, n, sv);
        if (sdf < obsMargin)
        {
            pos += n * (obsMargin - sdf);
            float relVn = dot(nextVel - sv, n);
            if (relVn < 0.0f)
            {
                nextVel -= n * ((1.0f + restitution) * relVn);
                if (-relVn > 2.4f)
                {
                    foam = min(1.0f, foam + clamp((-relVn - 2.4f) * 0.22f, 0.0f, 0.65f));
                }
            }
        }
    }

    float3 minB = bmin + wallMargin;
    float3 maxB = bmax - wallMargin;
    bool touchedSide = false;
    if (pos.x < minB.x)
    {
        pos.x = minB.x;
        if (nextVel.x < 0.0f)
        {
            nextVel.x *= -restitution;
        }
        nextVel.yz *= tangKeep;
        touchedSide = true;
    }
    else if (pos.x > maxB.x)
    {
        pos.x = maxB.x;
        if (nextVel.x > 0.0f)
        {
            nextVel.x *= -restitution;
        }
        nextVel.yz *= tangKeep;
        touchedSide = true;
    }
    if (pos.y < minB.y)
    {
        pos.y = minB.y;
        if (nextVel.y < 0.0f)
        {
            nextVel.y *= -restitution;
        }
        nextVel.xz *= tangKeep;
    }
    else if (openTop == 0 && pos.y > maxB.y)
    {
        pos.y = maxB.y;
        if (nextVel.y > 0.0f)
        {
            nextVel.y *= -restitution;
        }
        nextVel.xz *= tangKeep;
    }
    if (pos.z < minB.z)
    {
        pos.z = minB.z;
        if (nextVel.z < 0.0f)
        {
            nextVel.z *= -restitution;
        }
        nextVel.xy *= tangKeep;
        touchedSide = true;
    }
    else if (pos.z > maxB.z)
    {
        pos.z = maxB.z;
        if (nextVel.z > 0.0f)
        {
            nextVel.z *= -restitution;
        }
        nextVel.xy *= tangKeep;
        touchedSide = true;
    }
    if (touchedSide && dRatio < 0.22f)
    {
        nextVel.y *= wallFilmDrag;
    }

    Store4F(B0, base, float4(pos, foam));
    Store4F(B0, base + 4u, float4(nextVel, dRatio));
    if (writeRender != 0)
    {
        uint foamBits = (uint)clamp(foam * 65535.0f, 0.0f, 65535.0f);
        uint densBits = (uint)clamp(dRatio * 0.5f * 65535.0f, 0.0f, 65535.0f);
        uint packed = (foamBits & 0xffffu) | ((densBits & 0xffffu) << 16u);
        Store4U(B1, tid.x * 4u, uint4(as_type<uint>(pos.x), as_type<uint>(pos.y), as_type<uint>(pos.z), packed));
    }
}

kernel void FlipInitCouplingFill(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    uint count = GU(C, 0);
    if (tid.x >= count)
    {
        return;
    }
    float invTarget = GF(C, 1);
    uint t = B1[tid.x];
    if (t == CELL_FLUID)
    {
        StoreF(B2, tid.x, saturate((LoadF(B0, tid.x) * invTarget - 0.30f) / 0.65f));
        B3[tid.x] = 1u;
    }
    else if (t == CELL_AIR)
    {
        StoreF(B2, tid.x, 0.0f);
        B3[tid.x] = 1u;
    }
    else
    {
        StoreF(B2, tid.x, 0.0f);
        B3[tid.x] = 0u;
    }
}

kernel void FlipFloodSolidFill(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int nx = GI(C, 0);
    int ny = GI(C, 1);
    int nz = GI(C, 2);
    if (tid.x >= (uint)(nx * ny * nz))
    {
        return;
    }
    if (B0[tid.x] != CELL_SOLID)
    {
        B3[tid.x] = B1[tid.x];
        B4[tid.x] = 1u;
        return;
    }
    uint slice = (uint)(nx * ny);
    int x = (int)(tid.x % (uint)nx);
    int y = (int)((tid.x / (uint)nx) % (uint)ny);
    int z = (int)(tid.x / slice);
    float sum = 0.0f;
    int nbr = 0;
    if (x > 0 && B2[tid.x - 1u] != 0u)
    {
        sum += LoadF(B1, tid.x - 1u);
        ++nbr;
    }
    if (x + 1 < nx && B2[tid.x + 1u] != 0u)
    {
        sum += LoadF(B1, tid.x + 1u);
        ++nbr;
    }
    if (z > 0 && B2[tid.x - slice] != 0u)
    {
        sum += LoadF(B1, tid.x - slice);
        ++nbr;
    }
    if (z + 1 < nz && B2[tid.x + slice] != 0u)
    {
        sum += LoadF(B1, tid.x + slice);
        ++nbr;
    }
    if (nbr == 0)
    {
        if (y + 1 < ny && B2[tid.x + (uint)nx] != 0u)
        {
            sum += LoadF(B1, tid.x + (uint)nx);
            ++nbr;
        }
        else if (y > 0 && B2[tid.x - (uint)nx] != 0u)
        {
            sum += LoadF(B1, tid.x - (uint)nx);
            ++nbr;
        }
    }
    if (nbr > 0)
    {
        StoreF(B3, tid.x, sum / (float)nbr);
        B4[tid.x] = 1u;
    }
    else
    {
        StoreF(B3, tid.x, 0.0f);
        B4[tid.x] = 0u;
    }
}

kernel void FlipDownsampleCoupling(
    device uint* B0 [[buffer(0)]],
    device uint* B1 [[buffer(1)]],
    device uint* B2 [[buffer(2)]],
    device uint* B3 [[buffer(3)]],
    device uint* B4 [[buffer(4)]],
    constant uint4* C [[buffer(8)]],
    uint3 tid [[thread_position_in_grid]])
{
    int nx = GI(C, 0);
    int ny = GI(C, 1);
    int nz = GI(C, 2);
    int cx = GI(C, 3);
    int cy = GI(C, 4);
    int cz = GI(C, 5);
    if (tid.x >= (uint)(cx * cy * cz))
    {
        return;
    }
    uint vOff = GU(C, 6);
    uint wOff = GU(C, 7);
    float restDensity = GF(C, 9);
    int x = (int)(tid.x % (uint)cx);
    int y = (int)((tid.x / (uint)cx) % (uint)cy);
    int z = (int)(tid.x / (uint)(cx * cy));
    float sumD = 0.0f;
    float3 sumV = float3(0.0f, 0.0f, 0.0f);
    float velWeight = 0.0f;
    int samples = 0;
    for (int dz = 0; dz < 2; ++dz)
    {
        int fz = min(z * 2 + dz, nz - 1);
        for (int dy = 0; dy < 2; ++dy)
        {
            int fy = min(y * 2 + dy, ny - 1);
            for (int dx = 0; dx < 2; ++dx)
            {
                int fx = min(x * 2 + dx, nx - 1);
                uint cid = CellIdx(fx, fy, fz, nx, ny);
                float fill = saturate(LoadF(B0, cid));
                sumD += fill * restDensity;
                float vw = B4[cid] == CELL_SOLID ? 0.2f : 1.0f;
                sumV.x += vw * 0.5f * (LoadF(B1, UIdx(fx, fy, fz, nx, ny)) + LoadF(B1, UIdx(fx + 1, fy, fz, nx, ny)));
                sumV.y += vw * 0.5f * (LoadF(B1, VIdx(fx, fy, fz, nx, ny, vOff)) + LoadF(B1, VIdx(fx, fy + 1, fz, nx, ny, vOff)));
                sumV.z += vw * 0.5f * (LoadF(B1, WIdx(fx, fy, fz, nx, ny, wOff)) + LoadF(B1, WIdx(fx, fy, fz + 1, nx, ny, wOff)));
                velWeight += vw;
                ++samples;
            }
        }
    }
    float invS = samples > 0 ? (1.0f / (float)samples) : 0.0f;
    float invV = velWeight > 1e-6f ? (1.0f / velWeight) : 0.0f;
    StoreF(B2, tid.x, sumD * invS);
    float3 avgV = sumV * invV;
    Store3F(B3, tid.x * 3u, avgV);
}
)MSL"
