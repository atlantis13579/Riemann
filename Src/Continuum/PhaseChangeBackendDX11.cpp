#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
#include "../Core/GPUCompute.h"
#include "PhaseChangeGPUBackend.h"
#include <cstddef>
#include <stdexcept>

namespace Riemann
{
    namespace
    {
        using namespace DX11Compute;
        const char *Kernels =
#include "PhaseChangeDX11Kernels.h"
            ;
        class ComputePhaseChange final : public PhaseChangeGPUBackend
        {
            std::unique_ptr<DX11Device> m_Device;
            SharedBuffer m_Particles, m_Grid, m_Heads, m_Next, m_Momentum;
            SharedProgram m_Clear, m_Prepare, m_Order, m_GridStep, m_Heat, m_ParticleStep;
            std::vector<PhaseChangeParticle> m_Readback;

          public:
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
                    if (!m_Device)
                    {
                        m_Device = CreateDX11Device();
                        if (!m_Device)
                        {
                            throw std::runtime_error("Phase-change Compute device unavailable");
                        }
                        m_Clear = m_Device->CreateProgram(Kernels, "PhaseClear");
                        m_Prepare = m_Device->CreateProgram(Kernels, "PhasePrepare");
                        m_Order = m_Device->CreateProgram(Kernels, "PhaseOrder");
                        m_GridStep = m_Device->CreateProgram(Kernels, "PhaseGrid");
                        m_Heat = m_Device->CreateProgram(Kernels, "PhaseHeat");
                        m_ParticleStep = m_Device->CreateProgram(Kernels, "PhaseParticles");
                    }
                    const int count = static_cast<int>(particles.size());
                    const int cells = s.Width * s.Height * s.Depth;
                    const size_t bytes = particles.size() * sizeof(PhaseChangeParticle);
                    static_assert(sizeof(PhaseChangeParticle) == 25 * sizeof(float),
                                  "Phase-change particle layout mismatch");
                    static_assert(offsetof(PhaseChangeParticle, Enthalpy) == 24 * sizeof(float),
                                  "Phase-change enthalpy offset mismatch");
                    ReserveDX11Buffer(*m_Device, m_Particles, bytes);
                    ReserveDX11Buffer(*m_Device, m_Grid, cells * 6 * sizeof(float));
                    ReserveDX11Buffer(*m_Device, m_Heads, cells * sizeof(int));
                    ReserveDX11Buffer(*m_Device, m_Next, count * sizeof(int));
                    ReserveDX11Buffer(*m_Device, m_Momentum, count * 9 * sizeof(float));
                    Constants p;
                    p.Integer(0, count);
                    p.Integer(1, s.Width);
                    p.Integer(2, s.Height);
                    p.Integer(3, s.Depth);
                    for (int a = 0; a < 3; ++a)
                    {
                        p.Float(4 + a, s.Origin[a]);
                    }
                    p.Float(7, s.Dt);
                    p.Float(8, s.Ground);
                    p.Integer(9, static_cast<int>(s.Phase));
                    p.Float(10, s.Material.MeltingPoint);
                    p.Float(11, s.Material.LatentHeat);
                    p.Float(12, s.CellSize);
                    m_Readback.resize(particles.size());
                    m_Device->Upload(m_Particles, particles.data(), bytes);
                    const Bindings b{m_Particles, m_Grid, m_Heads, m_Next, m_Momentum};
                    const int substeps = s.Substeps > 1 ? s.Substeps : 1;
                    for (int sub = 0; sub < substeps; ++sub)
                    {
                        m_Device->Dispatch(m_Clear, b, p, cells);
                        m_Device->Dispatch(m_Prepare, b, p, count);
                        m_Device->Dispatch(m_Order, b, p, cells);
                        m_Device->Dispatch(m_GridStep, b, p, cells);
                        m_Device->Dispatch(m_Heat, b, p, cells);
                        m_Device->Dispatch(m_ParticleStep, b, p, count);
                    }
                    m_Device->Download({{m_Particles, m_Readback.data(), bytes}});
                    ValidatePhaseChangeParticles(m_Readback, s);
                    particles.swap(m_Readback);
                    error.clear();
                    return true;
                }
                catch (const std::exception &e)
                {
                    if (m_Device)
                    {
                        m_Device->Finish();
                    }
                    error = e.what();
                    // A partially initialized pipeline must be rebuilt on the next attempt.
                    m_Particles.reset();
                    m_Grid.reset();
                    m_Heads.reset();
                    m_Next.reset();
                    m_Momentum.reset();
                    m_Device.reset();
                    return false;
                }
            }
        };
    } // namespace
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeCompute()
    {
        return std::make_unique<ComputePhaseChange>();
    }
} // namespace Riemann
#endif
