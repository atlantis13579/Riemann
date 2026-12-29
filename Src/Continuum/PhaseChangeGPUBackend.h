#pragma once

#include "PhaseChangeMPM.h"

namespace Riemann
{
    struct PhaseChangeGPUSettings
    {
        MPM::Vector Origin;
        int Width = 0, Height = 0, Depth = 0;
        int Substeps = 1;
        float Ground = 0, Dt = 0;
        float CellSize = 0.08f;
        PhaseChangePhase Phase = PhaseChangePhase::Heating;
        PhaseChangeMaterial Material;
    };
    class PhaseChangeGPUBackend
    {
      public:
        virtual ~PhaseChangeGPUBackend() {}
        // Commit only after all kernels and readback validation succeed.
        virtual bool Step(const PhaseChangeGPUSettings &settings, std::vector<PhaseChangeParticle> &particles,
                          std::string &error) = 0;
    };
    bool IsPhaseChangeCUDAAvailable();
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeCUDA();
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeCompute();
    std::unique_ptr<PhaseChangeGPUBackend> CreatePhaseChangeMetal();
    void ValidatePhaseChangeParticles(const std::vector<PhaseChangeParticle> &particles,
                                      const PhaseChangeGPUSettings &settings);
} // namespace Riemann
