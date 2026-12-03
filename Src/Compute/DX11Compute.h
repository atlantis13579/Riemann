#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <mutex>
#include <stdexcept>
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <d3d11.h>
#include <d3d11sdklayers.h>
#include <d3dcompiler.h>
#include <dxgi.h>
#if defined(_MSC_VER)
#pragma comment(lib, "dxgi.lib")
#endif
#include <wrl/client.h>

namespace Riemann
{
    namespace DX11Compute
    {
        using Microsoft::WRL::ComPtr;
        inline void Check(HRESULT result, const char *operation)
        {
            if (FAILED(result))
                throw std::runtime_error(std::string(operation) + " failed (HRESULT " +
                                         std::to_string(static_cast<unsigned long>(result)) + ")");
        }
        struct Buffer
        {
            std::size_t Size = 0;
            ComPtr<ID3D11Buffer> Resource, Staging;
            ComPtr<ID3D11UnorderedAccessView> View;
        };
        struct Program
        {
            ComPtr<ID3D11ComputeShader> Shader;
        };

        using SharedBuffer = std::shared_ptr<Buffer>;
        using SharedProgram = std::shared_ptr<Program>;
        using Bindings = std::array<SharedBuffer, 8>;
        struct Constants
        {
            std::array<std::uint32_t, 64> Words{};
            void Integer(std::size_t I, int V)
            {
                Words[I] = static_cast<std::uint32_t>(V);
            }
            void Float(std::size_t I, float V)
            {
                std::memcpy(&Words[I], &V, sizeof(V));
            }
        };
        struct Readback
        {
            SharedBuffer Source;
            void *Destination;
            std::size_t Bytes;
        };
        struct BackendInfo
        {
            bool Available = false;
            std::string API, DeviceName, Message;
        };
        inline const BackendInfo& QueryBackendInfo()
        {
            static const BackendInfo Info = []
            {
                BackendInfo Result;
                Result.API = "DX11";
                ComPtr<IDXGIFactory1> Factory;
                if (FAILED(CreateDXGIFactory1(IID_PPV_ARGS(&Factory))))
                {
                    Result.Message = "DXGI adapter enumeration failed";
                    return Result;
                }
                for (UINT Index = 0; ; ++Index)
                {
                    ComPtr<IDXGIAdapter1> Adapter;
                    if (Factory->EnumAdapters1(Index, &Adapter) != S_OK)
                        break;
                    DXGI_ADAPTER_DESC1 Desc{};
                    if (FAILED(Adapter->GetDesc1(&Desc)) || (Desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE))
                        continue;
                    char Name[384]{};
                    WideCharToMultiByte(CP_UTF8, 0, Desc.Description, -1, Name, sizeof(Name), nullptr, nullptr);
                    Result.DeviceName = Name;
                    Result.Available = true;
                    Result.Message = "DirectCompute built; hardware adapter detected";
                    return Result;
                }
                Result.Message = "No hardware graphics adapter detected";
                return Result;
            }();
            return Info;
        }
        class DX11Device final
        {
            ComPtr<ID3D11Device> Handle;
            ComPtr<ID3D11DeviceContext> Context;
            ComPtr<ID3D11Buffer> ParameterBuffer;
            ComPtr<ID3D11InfoQueue> Validation;
            BackendInfo Info;
            void CheckValidation()
            {
                if (!Validation)
                    return;
                const UINT64 count = Validation->GetNumStoredMessagesAllowedByRetrievalFilter();
                for (UINT64 i = 0; i < count; ++i)
                {
                    SIZE_T bytes = 0;
                    Check(Validation->GetMessage(i, nullptr, &bytes), "Compute validation message size");
                    std::vector<unsigned char> storage(bytes);
                    D3D11_MESSAGE *message = reinterpret_cast<D3D11_MESSAGE *>(storage.data());
                    Check(Validation->GetMessage(i, message, &bytes), "Compute validation message");
                    if (message->Severity <= D3D11_MESSAGE_SEVERITY_WARNING)
                        throw std::runtime_error(std::string("DX11 validation: ") + message->pDescription);
                }
                Validation->ClearStoredMessages();
            }

          public:
            DX11Device()
            {
                const D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
                UINT flags = 0;
#if defined(_DEBUG)
                flags |= D3D11_CREATE_DEVICE_DEBUG;
#endif
                HRESULT result = D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, flags, &level, 1,
                                                   D3D11_SDK_VERSION, &Handle, nullptr, &Context);
                // Graphics Tools is optional even in a Debug build.
                if (result == DXGI_ERROR_SDK_COMPONENT_MISSING)
                    result = D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, &level, 1,
                                               D3D11_SDK_VERSION, &Handle, nullptr, &Context);
                Check(result, "DX11 compute device creation");
                ComPtr<IDXGIDevice> dxgiDevice;
                ComPtr<IDXGIAdapter> adapter;
                Check(Handle.As(&dxgiDevice), "DXGI device query");
                Check(dxgiDevice->GetAdapter(&adapter), "DXGI adapter query");
                DXGI_ADAPTER_DESC description{};
                Check(adapter->GetDesc(&description), "DXGI adapter description");
                char name[512]{};
                WideCharToMultiByte(CP_UTF8, 0, description.Description, -1, name, sizeof(name), nullptr, nullptr);
                Info.Available = true;
                Info.API = "DX11";
                Info.DeviceName = name;
                Info.Message = "Direct3D 11 Shader Model 5 compute available";
                if (SUCCEEDED(Handle.As(&Validation)))
                    Info.Message += " (debug layer enabled)";
                D3D11_BUFFER_DESC desc{};
                desc.ByteWidth = sizeof(Constants);
                desc.Usage = D3D11_USAGE_DYNAMIC;
                desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
                desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                Check(Handle->CreateBuffer(&desc, nullptr, &ParameterBuffer), "Compute constant buffer creation");
            }
            SharedBuffer CreateBuffer(std::size_t bytes)
            {
                if (!bytes || bytes > 128u * 1024u * 1024u || bytes % 4)
                    throw std::runtime_error("Compute buffer exceeds supported capacity");
                std::shared_ptr<Riemann::DX11Compute::Buffer> buffer = std::make_shared<Buffer>();
                buffer->Size = bytes;
                D3D11_BUFFER_DESC desc{};
                desc.ByteWidth = static_cast<UINT>(bytes);
                desc.Usage = D3D11_USAGE_DEFAULT;
                desc.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
                desc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
                Check(Handle->CreateBuffer(&desc, nullptr, &buffer->Resource), "Compute buffer creation");
                D3D11_UNORDERED_ACCESS_VIEW_DESC view{};
                view.Format = DXGI_FORMAT_R32_TYPELESS;
                view.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
                view.Buffer.NumElements = desc.ByteWidth / 4;
                view.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
                Check(Handle->CreateUnorderedAccessView(buffer->Resource.Get(), &view, &buffer->View),
                      "Compute UAV creation");
                return buffer;
            }
            SharedProgram CreateProgram(const char *source, const char *entry)
            {
                // Bytecode is device independent; copying a simulation must not recompile all kernels.
                static std::mutex mutex;
                static std::map<std::string, ComPtr<ID3DBlob>> cache;
                std::lock_guard<std::mutex> lock(mutex);
                const std::string key = std::string(entry) + source;
                ComPtr<ID3DBlob> &bytecode = cache[key];
                if (!bytecode)
                {
                    const std::string fullSource = std::string(source);
                    ComPtr<ID3DBlob> errors;
                    const HRESULT result = D3DCompile(
                        fullSource.data(), fullSource.size(), "DX11Compute", nullptr, nullptr, entry, "cs_5_0",
                        D3DCOMPILE_OPTIMIZATION_LEVEL3 | D3DCOMPILE_IEEE_STRICTNESS, 0, &bytecode, &errors);
                    if (FAILED(result))
                        throw std::runtime_error(
                            std::string("Compute shader ") + entry + ": " +
                            (errors ? static_cast<const char *>(errors->GetBufferPointer()) : "compilation failed"));
                }
                std::shared_ptr<Riemann::DX11Compute::Program> program = std::make_shared<Program>();
                Check(Handle->CreateComputeShader(bytecode->GetBufferPointer(), bytecode->GetBufferSize(), nullptr,
                                                  &program->Shader),
                      "Compute shader creation");
                return program;
            }
            void Upload(const SharedBuffer &buffer, const void *data, std::size_t bytes)
            {
                if (!buffer || bytes > buffer->Size)
                    throw std::runtime_error("Compute upload exceeds buffer size");
                D3D11_BOX box{0, 0, 0, static_cast<UINT>(bytes), 1, 1};
                Context->UpdateSubresource(static_cast<Buffer &>(*buffer).Resource.Get(), 0, &box, data, 0, 0);
            }
            void Dispatch(const SharedProgram &program, const Bindings &buffers, const Constants &constants,
                          int threads, int groupSize = 256)
            {
                if (threads <= 0 || groupSize <= 0 || groupSize > 1024 || threads > 65535 * groupSize)
                    throw std::runtime_error("Compute dispatch exceeds capacity");
                D3D11_MAPPED_SUBRESOURCE mapped{};
                Check(Context->Map(ParameterBuffer.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped),
                      "Compute parameter upload");
                std::memcpy(mapped.pData, &constants, sizeof(constants));
                Context->Unmap(ParameterBuffer.Get(), 0);
                ID3D11UnorderedAccessView *views[8]{};
                for (std::size_t i = 0; i < buffers.size(); ++i)
                    if (buffers[i])
                        views[i] = static_cast<Buffer &>(*buffers[i]).View.Get();
                Context->CSSetShader(static_cast<Program &>(*program).Shader.Get(), nullptr, 0);
                Context->CSSetConstantBuffers(0, 1, ParameterBuffer.GetAddressOf());
                Context->CSSetUnorderedAccessViews(0, 8, views, nullptr);
                Context->Dispatch(static_cast<UINT>((threads + groupSize - 1) / groupSize), 1, 1);
            }
            void Download(const std::vector<Readback> &requests)
            {
                ID3D11UnorderedAccessView *empty[8]{};
                Context->CSSetUnorderedAccessViews(0, 8, empty, nullptr);
                for (const Riemann::DX11Compute::Readback &request : requests)
                {
                    if (!request.Source || request.Bytes > request.Source->Size)
                        throw std::runtime_error("Compute download exceeds buffer size");
                    Riemann::DX11Compute::Buffer &buffer = static_cast<Buffer &>(*request.Source);
                    if (!buffer.Staging)
                    {
                        D3D11_BUFFER_DESC desc{};
                        desc.ByteWidth = static_cast<UINT>(buffer.Size);
                        desc.Usage = D3D11_USAGE_STAGING;
                        desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                        Check(Handle->CreateBuffer(&desc, nullptr, &buffer.Staging), "Compute readback creation");
                    }
                    Context->CopyResource(buffer.Staging.Get(), buffer.Resource.Get());
                }
                for (const Riemann::DX11Compute::Readback &request : requests)
                {
                    Riemann::DX11Compute::Buffer &buffer = static_cast<Buffer &>(*request.Source);
                    D3D11_MAPPED_SUBRESOURCE mapped{};
                    Check(Context->Map(buffer.Staging.Get(), 0, D3D11_MAP_READ, 0, &mapped), "Compute readback");
                    std::memcpy(request.Destination, mapped.pData, request.Bytes);
                    Context->Unmap(buffer.Staging.Get(), 0);
                }
                Check(Handle->GetDeviceRemovedReason(), "Compute device");
                CheckValidation();
            }
            void Finish()
            {
                Context->ClearState();
                Context->Flush();
            }
            BackendInfo GetInfo() const
            {
                return Info;
            }
        };
        inline std::unique_ptr<DX11Device> CreateDX11Device()
        {
            return std::make_unique<DX11Device>();
        }
        inline void ReserveDX11Buffer(DX11Device &Compute, SharedBuffer &Resource, std::size_t Bytes)
        {
            if (!Resource || Resource->Size < Bytes)
                Resource = Compute.CreateBuffer(Bytes);
        }
    } // namespace DX11Compute
} // namespace Riemann
