#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
#include "SandGPUBackend.h"
#include "../Compute/DX11Compute.h"

#include <cmath>
#include <stdexcept>

namespace Riemann
{
    namespace
    {
        using namespace DX11Compute;
        const char *SandKernels =
#include "SandDX11Kernels.h"
            ;
        class DX11Sand final : public SandGPUBackend
        {
            std::unique_ptr<DX11Device> m_Device;
            SharedBuffer m_Height, m_Next, m_Flux, m_Limits, m_Moisture, m_NextMoisture, m_WaterFlux;
            SharedProgram m_Transport, m_Gather;
            std::vector<float> m_Readback;

          public:
            bool Relax(std::vector<float> &Heights, const std::vector<float> &Limits, std::vector<float> &Moisture,
                       int Resolution, float Slope, float Rate, float Seepage, int Iterations, std::string &Error) override
            {
                try
                {
                    if (!m_Device)
                    {
                        m_Device = CreateDX11Device();
                        if (!m_Device)
                            throw std::runtime_error("Sand compute support was not built");
                        m_Transport = m_Device->CreateProgram(SandKernels, "SandFlux");
                        m_Gather = m_Device->CreateProgram(SandKernels, "SandGather");
                    }
                    const int Count = Resolution * Resolution;
                    const size_t Bytes = Count * sizeof(float);
                    ReserveDX11Buffer(*m_Device, m_Height, Bytes);
                    ReserveDX11Buffer(*m_Device, m_Next, Bytes);
                    ReserveDX11Buffer(*m_Device, m_Limits, Bytes);
                    ReserveDX11Buffer(*m_Device, m_Flux, Bytes * 8);
                    ReserveDX11Buffer(*m_Device, m_Moisture, Bytes);
                    ReserveDX11Buffer(*m_Device, m_NextMoisture, Bytes);
                    ReserveDX11Buffer(*m_Device, m_WaterFlux, Bytes * 8);
                    m_Device->Upload(m_Height, Heights.data(), Bytes);
                    m_Device->Upload(m_Limits, Limits.data(), Bytes);
                    m_Device->Upload(m_Moisture, Moisture.data(), Bytes);
                    Constants P;
                    P.Integer(0, Resolution);
                    P.Float(1, Slope);
                    P.Float(2, Rate);
                    P.Float(3, Seepage);
                    for (int I = 0; I < Iterations; ++I)
                    {
                        const Bindings B{m_Height, m_Flux, m_Limits, m_Next,
                            m_Moisture, m_WaterFlux, m_NextMoisture};
                        m_Device->Dispatch(m_Transport, B, P, Count);
                        m_Device->Dispatch(m_Gather, B, P, Count);
                        m_Height.swap(m_Next);
                        m_Moisture.swap(m_NextMoisture);
                    }
                    m_Readback.resize(Count);
                    m_Device->Download({{m_Height, m_Readback.data(), Bytes}});
                    for (float H : m_Readback)
                        if (!std::isfinite(H) || H < 0)
                            throw std::runtime_error("Compute sand produced invalid heights");
                    std::vector<float> waterReadback(Count);
                    m_Device->Download({{m_Moisture, waterReadback.data(), Bytes}});
                    for (float Water : waterReadback)
                    {
                        if (!std::isfinite(Water) || Water < -1.e-5f || Water > 1.00001f)
                        {
                            throw std::runtime_error("Compute sand produced invalid moisture");
                        }
                    }
                    Heights.swap(m_Readback);
                    Moisture.swap(waterReadback);
                    Error.clear();
                    return true;
                }
                catch (const std::exception &E)
                {
                    if (m_Device)
                        m_Device->Finish();
                    Error = E.what();
                    return false;
                }
            }
        };
    } // namespace
    std::unique_ptr<SandGPUBackend> CreateSandDX11()
    {
        return std::make_unique<DX11Sand>();
    }
} // namespace Riemann
#endif
