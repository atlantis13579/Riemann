#include "PhaseChangeGPUBackend.h"
#include "../Core/GPUCompute.h"
#include <stdexcept>

namespace Riemann
{
#if !defined(RIEMANN_ENABLE_CUDA)
    bool IsPhaseChangeCUDAAvailable()
    {
        return false;
    }
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeCUDA()
    {
        return {};
    }
#endif
#if !defined(_WIN32) || !defined(RIEMANN_ENABLE_COMPUTE_SHADER)
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeCompute()
    {
        return {};
    }
#endif
#if !defined(RIEMANN_ENABLE_METAL)
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeMetal()
    {
        return {};
    }
#endif
    bool PhaseChangeMPM::IsBackendAvailable(PhaseChangeBackend backend)
    {
        switch (backend)
        {
        case PhaseChangeBackend::CPU:
            return true;
        case PhaseChangeBackend::CUDA:
            return IsPhaseChangeCUDAAvailable();
        case PhaseChangeBackend::ComputeShader:
            return IsDirectComputeAvailable();
        case PhaseChangeBackend::Metal:
            return IsMetalComputeAvailable();
        default:
            return false;
        }
    }
    bool PhaseChangeMPM::SetBackend(PhaseChangeBackend backend)
    {
        if (!IsBackendAvailable(backend))
        {
            m_BackendError = "Requested phase-change backend is unavailable";
            return false;
        }
        std::unique_ptr<PhaseChangeGPUBackend> gpu;
        switch (backend)
        {
        case PhaseChangeBackend::CUDA:
            gpu = CreatePhaseChangeCUDA();
            break;
        case PhaseChangeBackend::ComputeShader:
            gpu = CreatePhaseChangeCompute();
            break;
        case PhaseChangeBackend::Metal:
            gpu = CreatePhaseChangeMetal();
            break;
        default:
            break;
        }
        m_GPU = std::move(gpu);
        m_Backend = backend;
        m_BackendError.clear();
        return true;
    }
    void ValidatePhaseChangeParticles(const std::vector<PhaseChangeParticle> &particles,
                                      const PhaseChangeGPUSettings &settings)
    {
        const int size[] = {settings.Width, settings.Height, settings.Depth};
        for (const PhaseChangeParticle &p : particles)
        {
            if (!std::isfinite(p.Enthalpy))
            {
                throw std::runtime_error("Phase-change GPU produced invalid enthalpy");
            }
            for (int a = 0; a < 3; ++a)
            {
                const float q = (p.Position[a] - settings.Origin[a]) / settings.CellSize;
                if (!std::isfinite(q) || q < 0.5f || q >= size[a] - 1.5f || !std::isfinite(p.Velocity[a]))
                {
                    throw std::runtime_error("Phase-change GPU produced invalid particle motion");
                }
            }
            for (int i = 0; i < 9; ++i)
            {
                if (!std::isfinite(p.Deformation.Data[i]) || !std::isfinite(p.Affine.Data[i]))
                {
                    throw std::runtime_error("Phase-change GPU produced invalid deformation");
                }
            }
        }
    }
} // namespace Riemann
