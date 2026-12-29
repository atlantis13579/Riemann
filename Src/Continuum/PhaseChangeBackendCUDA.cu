#include "PhaseChangeGPUBackend.h"
#include <cuda_runtime.h>
#include <stdexcept>

namespace Riemann
{
    namespace
    {
        using MPM::Matrix;
        using MPM::Vector;
        struct Node
        {
            Vector Velocity;
            float Mass, Enthalpy, Heat;
        };
        void Check(cudaError_t result)
        {
            if (result != cudaSuccess)
            {
                throw std::runtime_error(cudaGetErrorString(result));
            }
        }
        class DeviceScope
        {
            int m_Previous = -1;

          public:
            explicit DeviceScope(int device)
            {
                Check(cudaGetDevice(&m_Previous));
                Check(cudaSetDevice(device));
            }
            ~DeviceScope()
            {
                cudaSetDevice(m_Previous);
            }
        };
        int SelectDevice()
        {
            int count = 0;
            if (cudaGetDeviceCount(&count) != cudaSuccess)
            {
                return -1;
            }
            for (int i = 0; i < count; ++i)
            {
                cudaDeviceProp properties{};
                if (cudaGetDeviceProperties(&properties, i) == cudaSuccess && properties.major >= 7)
                {
                    return i;
                }
            }
            return -1;
        }
        template <class T> struct Buffer
        {
            T *Data = nullptr;
            size_t Capacity = 0;
            ~Buffer()
            {
                cudaFree(Data);
            }
            void Reserve(size_t count)
            {
                if (count > Capacity)
                {
                    T *next = nullptr;
                    Check(cudaMalloc(reinterpret_cast<void **>(&next), count * sizeof(T)));
                    cudaFree(Data);
                    Data = next;
                    Capacity = count;
                }
            }
        };
        __global__ void Prepare(const PhaseChangeParticle *particles, Matrix *momentum, int *heads, int *next,
                                int count, PhaseChangeGPUSettings s)
        {
            const float dx = s.CellSize, inverse = 1.0f / dx;
            const int id = blockIdx.x * blockDim.x + threadIdx.x;
            if (id >= count)
            {
                return;
            }
            const PhaseChangeParticle &p = particles[id];
            const float solid = 1 - s.Material.LiquidFraction(p.Enthalpy);
            const Matrix identity = Matrix::Identity();
            const Matrix b = p.Deformation * p.Deformation.Transpose();
            const float mean = (b(0, 0) + b(1, 1) + b(2, 2)) / 3;
            const Matrix stress = (b - identity * mean) * (220 * solid * solid) +
                                  identity * (350 * (p.Deformation.Determinant() - 1)) +
                                  (p.Affine + p.Affine.Transpose()) * 0.022f;
            momentum[id] = p.Affine - stress * (4 * s.Dt * inverse * inverse);
            const Vector q = (p.Position - s.Origin) * inverse;
            const int x = static_cast<int>(floorf(q.x - 0.5f));
            const int y = static_cast<int>(floorf(q.y - 0.5f));
            const int z = static_cast<int>(floorf(q.z - 0.5f));
            next[id] = atomicExch(heads + x + s.Width * (y + s.Height * z), id);
        }
        __global__ void Order(int *heads, int *next, int cells)
        {
            const int id = blockIdx.x * blockDim.x + threadIdx.x;
            if (id >= cells || heads[id] < 0)
            {
                return;
            }
            unsigned int head = heads[id], varying = 0, previous = head;
            bool descending = true;
            const unsigned int end = 0xffffffffu;
            for (unsigned int p = next[head]; p != end; p = next[p])
            {
                varying |= p ^ head;
                descending = descending && previous > p;
                previous = p;
            }
            if (descending)
            {
                return;
            }
            while (varying != 0)
            {
                const unsigned int bit = varying & (0u - varying);
                varying ^= bit;
                unsigned int first[2] = {end, end}, last[2] = {end, end};
                unsigned int p = head;
                while (p != end)
                {
                    const unsigned int following = next[p], digit = (p & bit) == 0 ? 0 : 1;
                    if (last[digit] == end)
                    {
                        first[digit] = p;
                    }
                    else
                    {
                        next[last[digit]] = p;
                    }
                    last[digit] = p;
                    p = following;
                }
                next[last[1]] = first[0];
                next[last[0]] = -1;
                head = first[1];
            }
            heads[id] = head;
        }
        __global__ void ToGrid(const PhaseChangeParticle *particles, const Matrix *momentum, const int *heads,
                               const int *next, Node *grid, PhaseChangeGPUSettings s)
        {
            const float dx = s.CellSize, inverse = 1.0f / dx;
            const int id = blockIdx.x * blockDim.x + threadIdx.x;
            if (id >= s.Width * s.Height * s.Depth)
            {
                return;
            }
            const int x = id % s.Width, y = (id / s.Width) % s.Height, z = id / (s.Width * s.Height);
            Node n{};
            for (int bz = max(0, z - 2); bz <= z; ++bz)
            {
                for (int by = max(0, y - 2); by <= y; ++by)
                {
                    for (int bx = max(0, x - 2); bx <= x; ++bx)
                    {
                        for (int index = heads[bx + s.Width * (by + s.Height * bz)]; index >= 0; index = next[index])
                        {
                            const PhaseChangeParticle &p = particles[index];
                            const Vector q = (p.Position - s.Origin) * inverse;
                            const Vector f = q - Vector(bx, by, bz);
                            const float w =
                                MPM::Weight(x - bx, f.x) * MPM::Weight(y - by, f.y) * MPM::Weight(z - bz, f.z);
                            if (w > 0)
                            {
                                n.Mass += w;
                                n.Enthalpy += w * p.Enthalpy;
                                n.Velocity += (p.Velocity + momentum[index] * ((Vector(x, y, z) - q) * dx)) * w;
                            }
                        }
                    }
                }
            }
            if (n.Mass > 0)
            {
                n.Velocity = n.Velocity / n.Mass;
                n.Enthalpy /= n.Mass;
            }
            grid[id] = n;
        }
        __global__ void Heat(Node *grid, PhaseChangeGPUSettings s)
        {
            const float dx = s.CellSize, inverse = 1.0f / dx;
            const int id = blockIdx.x * blockDim.x + threadIdx.x;
            if (id >= s.Width * s.Height * s.Depth || grid[id].Mass <= 0)
            {
                return;
            }
            Node &n = grid[id];
            const int x = id % s.Width, y = (id / s.Width) % s.Height, z = id / (s.Width * s.Height);
            const int slice = s.Width * s.Height;
            const int neighbors[] = {x > 0 ? id - 1 : id,       x + 1 < s.Width ? id + 1 : id,
                                     y > 0 ? id - s.Width : id, y + 1 < s.Height ? id + s.Width : id,
                                     z > 0 ? id - slice : id,   z + 1 < s.Depth ? id + slice : id};
            const float t = s.Material.Temperature(n.Enthalpy);
            float heat = 0;
            for (int a = 0; a < 6; ++a)
            {
                const Node &other = grid[neighbors[a]];
                if (other.Mass > 0)
                {
                    heat += s.Dt * 1.8f * (0.08f * inverse) * (0.08f * inverse) * fminf(n.Mass, other.Mass) * (s.Material.Temperature(other.Enthalpy) - t);
                }
            }
            const float height = fmaxf(0.0f, s.Origin.y + y * dx - s.Ground);
            if (s.Phase == PhaseChangePhase::Heating)
            {
                heat += s.Dt * n.Mass * 0.78f * expf(-height / 0.48f) * (1.65f - t);
            }
            else if (s.Phase == PhaseChangePhase::Cooling)
            {
                heat -= s.Dt * n.Mass * (1.1f + 1.8f * expf(-height / 0.15f)) * (t - 0.12f);
            }
            n.Heat = heat;
            n.Velocity.y -= 9.81f * s.Dt;
            if (height <= 0.6f * dx)
            {
                n.Velocity.y = fmaxf(0.0f, n.Velocity.y);
                n.Velocity.x *= expf(-s.Dt * 18);
                n.Velocity.z *= expf(-s.Dt * 18);
            }
        }
        __global__ void ToParticles(PhaseChangeParticle *particles, const Node *grid, int count,
                                    PhaseChangeGPUSettings s)
        {
            const float dx = s.CellSize, inverse = 1.0f / dx;
            const int id = blockIdx.x * blockDim.x + threadIdx.x;
            if (id >= count)
            {
                return;
            }
            PhaseChangeParticle &p = particles[id];
            const Vector q = (p.Position - s.Origin) * inverse;
            const int x = static_cast<int>(floorf(q.x - 0.5f));
            const int y = static_cast<int>(floorf(q.y - 0.5f));
            const int z = static_cast<int>(floorf(q.z - 0.5f));
            const Vector f = q - Vector(x, y, z);
            Vector v;
            Matrix c;
            float dh = 0, minHeat = 3.402823466e+38f, maxHeat = -3.402823466e+38f;
            for (int k = 0; k < 3; ++k)
            {
                for (int j = 0; j < 3; ++j)
                {
                    for (int i = 0; i < 3; ++i)
                    {
                        const Node &n = grid[x + i + s.Width * (y + j + s.Height * (z + k))];
                        if (n.Mass > 0)
                        {
                            const float w = MPM::Weight(i, f.x) * MPM::Weight(j, f.y) * MPM::Weight(k, f.z);
                            const Vector offset = (Vector(i, j, k) - f) * dx;
                            v += n.Velocity * w;
                            c = c + MPM::Outer(n.Velocity, offset) * (4 * inverse * inverse * w);
                            const float delta = n.Heat / n.Mass;
                            dh += w * delta;
                            if (w > 0)
                            {
                                minHeat = fminf(minHeat, n.Enthalpy + delta);
                                maxHeat = fmaxf(maxHeat, n.Enthalpy + delta);
                            }
                        }
                    }
                }
            }
            const float loHeat = minHeat <= maxHeat ? fminf(p.Enthalpy, minHeat) : 0.0f;
            const float hiHeat = minHeat <= maxHeat ? fmaxf(p.Enthalpy, maxHeat) : 4.0f;
            p.Enthalpy = MPM::Clamp(p.Enthalpy + dh, fmaxf(0.0f, loHeat), hiHeat);
            p.Velocity = v;
            p.Affine = c;
            p.Deformation = (Matrix::Identity() + c * s.Dt) * p.Deformation;
            const float liquid = s.Material.LiquidFraction(p.Enthalpy);
            if (liquid > 0)
            {
                const float dilation = cbrtf(fmaxf(0.05f, p.Deformation.Determinant()));
                const float relax = 1 - expf(-90 * liquid * s.Dt);
                const MPM::SVD svd = MPM::Decompose(p.Deformation);
                const Vector positiveStretch(
                    fmaxf(0.05f, svd.Stretch.x),
                    fmaxf(0.05f, svd.Stretch.y),
                    fmaxf(0.05f, svd.Stretch.z));
                const Vector stretch = positiveStretch * (1 - relax) + Vector(dilation, dilation, dilation) * relax;
                const float correction = dilation / cbrtf(fmaxf(1.0e-6f, stretch.x * stretch.y * stretch.z));
                p.Deformation = svd.U * MPM::Diagonal(stretch * correction) * svd.V.Transpose();
            }
            p.Position += v * s.Dt;
            const float floor = s.Ground + 0.25f * dx;
            if (p.Position.y <= floor)
            {
                p.Position.y = floor;
                p.Velocity.y = fmaxf(0.0f, p.Velocity.y);
            }
            const int size[] = {s.Width, s.Height, s.Depth};
            for (int a = 0; a < 3; ++a)
            {
                const float bounded =
                    MPM::Clamp(p.Position[a], s.Origin[a] + 1.5f * dx, s.Origin[a] + (size[a] - 2.5f) * dx);
                if (bounded != p.Position[a])
                {
                    p.Position[a] = bounded;
                    p.Velocity[a] = 0;
                }
            }
        }
        class CUDAPhaseChange final : public PhaseChangeGPUBackend
        {
            int m_Device = -1;
            cudaStream_t m_Stream = nullptr;
            Buffer<PhaseChangeParticle> m_Particles;
            Buffer<Node> m_Grid;
            Buffer<int> m_Heads, m_Next;
            Buffer<Matrix> m_Momentum;
            std::vector<PhaseChangeParticle> m_Readback;

          public:
            ~CUDAPhaseChange() override
            {
                int previous = -1;
                cudaGetDevice(&previous);
                if (m_Device >= 0)
                {
                    cudaSetDevice(m_Device);
                }
                if (m_Stream)
                {
                    cudaStreamSynchronize(m_Stream);
                    cudaStreamDestroy(m_Stream);
                }
                cudaFree(m_Particles.Data);
                cudaFree(m_Grid.Data);
                cudaFree(m_Heads.Data);
                cudaFree(m_Next.Data);
                cudaFree(m_Momentum.Data);
                m_Particles.Data = nullptr;
                m_Grid.Data = nullptr;
                m_Heads.Data = nullptr;
                m_Next.Data = nullptr;
                m_Momentum.Data = nullptr;
                if (previous >= 0)
                {
                    cudaSetDevice(previous);
                }
            }
            bool Step(const PhaseChangeGPUSettings &s, std::vector<PhaseChangeParticle> &particles,
                      std::string &error) override
            {
                try
                {
                    if (particles.empty())
                    {
                        error.clear();
                        return true;
                    }
                    ValidatePhaseChangeParticles(particles, s);
                    if (m_Device < 0)
                    {
                        m_Device = SelectDevice();
                    }
                    if (m_Device < 0)
                    {
                        throw std::runtime_error("Phase-change CUDA device unavailable");
                    }
                    DeviceScope device(m_Device);
                    if (!m_Stream)
                    {
                        Check(cudaStreamCreateWithFlags(&m_Stream, cudaStreamNonBlocking));
                    }
                    const int count = static_cast<int>(particles.size()), cells = s.Width * s.Height * s.Depth;
                    m_Particles.Reserve(count);
                    m_Grid.Reserve(cells);
                    m_Heads.Reserve(cells);
                    m_Next.Reserve(count);
                    m_Momentum.Reserve(count);
                    m_Readback.resize(count);
                    Check(cudaMemcpyAsync(m_Particles.Data, particles.data(), count * sizeof(PhaseChangeParticle),
                                          cudaMemcpyHostToDevice, m_Stream));
                    const int substeps = s.Substeps > 1 ? s.Substeps : 1;
                    for (int sub = 0; sub < substeps; ++sub)
                    {
                        Check(cudaMemsetAsync(m_Heads.Data, 0xff, cells * sizeof(int), m_Stream));
                        Prepare<<<(count + 255) / 256, 256, 0, m_Stream>>>(m_Particles.Data, m_Momentum.Data, m_Heads.Data,
                                                                           m_Next.Data, count, s);
                        Check(cudaGetLastError());
                        Order<<<(cells + 255) / 256, 256, 0, m_Stream>>>(m_Heads.Data, m_Next.Data, cells);
                        Check(cudaGetLastError());
                        ToGrid<<<(cells + 255) / 256, 256, 0, m_Stream>>>(m_Particles.Data, m_Momentum.Data, m_Heads.Data,
                                                                          m_Next.Data, m_Grid.Data, s);
                        Check(cudaGetLastError());
                        Heat<<<(cells + 255) / 256, 256, 0, m_Stream>>>(m_Grid.Data, s);
                        Check(cudaGetLastError());
                        ToParticles<<<(count + 255) / 256, 256, 0, m_Stream>>>(m_Particles.Data, m_Grid.Data, count, s);
                        Check(cudaGetLastError());
                    }
                    Check(cudaMemcpyAsync(m_Readback.data(), m_Particles.Data, count * sizeof(PhaseChangeParticle),
                                          cudaMemcpyDeviceToHost, m_Stream));
                    Check(cudaStreamSynchronize(m_Stream));
                    ValidatePhaseChangeParticles(m_Readback, s);
                    particles.swap(m_Readback);
                    error.clear();
                    return true;
                }
                catch (const std::exception &e)
                {
                    if (m_Stream)
                    {
                        int previous = -1;
                        cudaGetDevice(&previous);
                        cudaSetDevice(m_Device);
                        cudaStreamSynchronize(m_Stream);
                        if (previous >= 0)
                        {
                            cudaSetDevice(previous);
                        }
                    }
                    error = e.what();
                    return false;
                }
            }
        };
    } // namespace
    bool IsPhaseChangeCUDAAvailable()
    {
        return SelectDevice() >= 0;
    }
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeCUDA()
    {
        return std::make_unique<CUDAPhaseChange>();
    }
} // namespace Riemann
