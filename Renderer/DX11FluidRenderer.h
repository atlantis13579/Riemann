#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <string>
#include <wrl/client.h>

#include "FluidRenderData.h"
#include "RiemannRenderer.h"

namespace Riemann
{
	// GPU Screen-Space Fluid Renderer (SSFR) for DX11:
	// 1. Studio backdrop pass
	// 2. Instanced billboard sphere-impostor linear eye-depth splat (tested against opaque SceneDepth)
	// 3. Additive optical thickness splat (analytically normalized to physical meters)
	// 4. Separable Narrow-Range depth filter (Truong & Yuksel 2018) for smooth, silhouette-sharp surfaces
	// 5. Separable optical thickness smooth pass
	// 6. Physically-based refraction, Beer-Lambert absorption, subsurface crest scattering,
	//    Schlick Fresnel reflections, GGX specular, and edge meniscus.
	class DX11FluidRenderer
	{
	public:
		bool Initialize(ID3D11Device* Device, const wchar_t* ShaderFile)
		{
			if (Device == nullptr || ShaderFile == nullptr)
			{
				return false;
			}
			if (!CompileVertexShader(Device, ShaderFile, "FullscreenVS", m_FullscreenVS)
				|| !CompileVertexShader(Device, ShaderFile, "ParticleVS", m_ParticleVS)
				|| !CompilePixelShader(Device, ShaderFile, "BackdropPS", m_BackdropPS)
				|| !CompilePixelShader(Device, ShaderFile, "ParticleDepthPS", m_DepthPS)
				|| !CompilePixelShader(Device, ShaderFile, "ParticleThickFoamPS", m_ThickFoamPS)
				|| !CompilePixelShader(Device, ShaderFile, "NarrowRangeDepthPS", m_NarrowRangePS)
				|| !CompilePixelShader(Device, ShaderFile, "BlurThickFoamPS", m_BlurThickPS)
				|| !CompilePixelShader(Device, ShaderFile, "FluidCompositePS", m_CompositePS))
			{
				return false;
			}

			D3D11_BUFFER_DESC CbDesc = {};
			CbDesc.ByteWidth = sizeof(FluidCB);
			CbDesc.Usage = D3D11_USAGE_DEFAULT;
			CbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
			if (FAILED(Device->CreateBuffer(&CbDesc, nullptr, &m_Constants)))
			{
				return false;
			}

			D3D11_SAMPLER_DESC LinearDesc = {};
			LinearDesc.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
			LinearDesc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
			LinearDesc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
			LinearDesc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
			LinearDesc.MaxLOD = D3D11_FLOAT32_MAX;
			if (FAILED(Device->CreateSamplerState(&LinearDesc, &m_LinearSampler)))
			{
				return false;
			}

			D3D11_RASTERIZER_DESC RasterDesc = {};
			RasterDesc.FillMode = D3D11_FILL_SOLID;
			RasterDesc.CullMode = D3D11_CULL_NONE;
			RasterDesc.DepthClipEnable = TRUE;
			if (FAILED(Device->CreateRasterizerState(&RasterDesc, &m_RasterState)))
			{
				return false;
			}

			D3D11_DEPTH_STENCIL_DESC DepthWriteDesc = {};
			DepthWriteDesc.DepthEnable = TRUE;
			DepthWriteDesc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
			DepthWriteDesc.DepthFunc = D3D11_COMPARISON_LESS;
			if (FAILED(Device->CreateDepthStencilState(&DepthWriteDesc, &m_DepthWriteState)))
			{
				return false;
			}

			D3D11_DEPTH_STENCIL_DESC DepthOffDesc = {};
			DepthOffDesc.DepthEnable = FALSE;
			DepthOffDesc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
			DepthOffDesc.DepthFunc = D3D11_COMPARISON_ALWAYS;
			if (FAILED(Device->CreateDepthStencilState(&DepthOffDesc, &m_DepthOffState)))
			{
				return false;
			}

			D3D11_BLEND_DESC AddDesc = {};
			AddDesc.RenderTarget[0].BlendEnable = TRUE;
			AddDesc.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
			AddDesc.RenderTarget[0].DestBlend = D3D11_BLEND_ONE;
			AddDesc.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
			AddDesc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
			AddDesc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ONE;
			AddDesc.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
			AddDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
			if (FAILED(Device->CreateBlendState(&AddDesc, &m_AdditiveBlend)))
			{
				return false;
			}

			D3D11_BLEND_DESC AlphaDesc = {};
			AlphaDesc.RenderTarget[0].BlendEnable = TRUE;
			AlphaDesc.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
			AlphaDesc.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
			AlphaDesc.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
			AlphaDesc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
			AlphaDesc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
			AlphaDesc.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
			AlphaDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
			if (FAILED(Device->CreateBlendState(&AlphaDesc, &m_AlphaBlend)))
			{
				return false;
			}

			m_Initialized = true;
			return true;
		}

		bool IsActive() const
		{
			return m_Initialized && m_Active && m_ParticleCount > 0;
		}

		void Clear()
		{
			m_Active = false;
			m_ParticleCount = 0;
		}

		bool Update(ID3D11Device* Device, ID3D11DeviceContext* Context, const FluidRenderDesc& Desc)
		{
			if (!m_Initialized || Device == nullptr || Context == nullptr)
			{
				return false;
			}
			m_Desc.ContainerTransform = Desc.ContainerTransform;
			m_Desc.BoundsMin = Desc.BoundsMin;
			m_Desc.BoundsMax = Desc.BoundsMax;
			m_Desc.ParticleRadius = Desc.ParticleRadius;
			m_Desc.ParticleSpacing = Desc.ParticleSpacing;
			m_Desc.Time = Desc.Time;
			m_Desc.AbsorptionColor = Desc.AbsorptionColor;
			m_Desc.AbsorptionScale = Desc.AbsorptionScale;
			m_Desc.RefractionStrength = Desc.RefractionStrength;
			m_Desc.FoamIntensity = Desc.FoamIntensity;
			m_Desc.CausticsIntensity = Desc.CausticsIntensity;
			m_Desc.Enabled = Desc.Enabled;
			m_Active = Desc.Enabled;
			m_ParticleCount = (uint32_t)Desc.Particles.size();
			if (!m_Active || m_ParticleCount == 0)
			{
				return true;
			}

			if (m_ParticleCount > m_ParticleCapacity)
			{
				const uint32_t NewCapacity = std::max(m_ParticleCount, m_ParticleCapacity + m_ParticleCapacity / 2 + 1024u);
				D3D11_BUFFER_DESC BufDesc = {};
				BufDesc.ByteWidth = NewCapacity * sizeof(FluidParticleRenderPoint);
				BufDesc.Usage = D3D11_USAGE_DYNAMIC;
				BufDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
				BufDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
				BufDesc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
				BufDesc.StructureByteStride = sizeof(FluidParticleRenderPoint);

				Microsoft::WRL::ComPtr<ID3D11Buffer> NewBuf;
				Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> NewSRV;
				if (FAILED(Device->CreateBuffer(&BufDesc, nullptr, &NewBuf)))
				{
					return false;
				}
				D3D11_SHADER_RESOURCE_VIEW_DESC SrvDesc = {};
				SrvDesc.Format = DXGI_FORMAT_UNKNOWN;
				SrvDesc.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
				SrvDesc.Buffer.FirstElement = 0;
				SrvDesc.Buffer.NumElements = NewCapacity;
				if (FAILED(Device->CreateShaderResourceView(NewBuf.Get(), &SrvDesc, &NewSRV)))
				{
					return false;
				}
				m_ParticleBuffer = NewBuf;
				m_ParticleSRV = NewSRV;
				m_ParticleCapacity = NewCapacity;
			}

			D3D11_MAPPED_SUBRESOURCE Mapped = {};
			if (FAILED(Context->Map(m_ParticleBuffer.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &Mapped)))
			{
				return false;
			}
			std::memcpy(Mapped.pData, Desc.Particles.data(),
				(size_t)m_ParticleCount * sizeof(FluidParticleRenderPoint));
			Context->Unmap(m_ParticleBuffer.Get(), 0);
			return true;
		}

		void RenderBackdrop(ID3D11DeviceContext* Context, ID3D11RenderTargetView* BackBufferRTV,
			const CameraDesc& Camera, const DirectionalLightDesc& Light,
			const Matrix4& View, const Matrix4& Projection,
			const Matrix4& LightView, const Matrix4& LightProjection,
			UINT Width, UINT Height)
		{
			if (!IsActive() || Width == 0 || Height == 0)
			{
				return;
			}
			FluidCB CB = BuildConstants(Camera, Light, View, Projection, LightView, LightProjection, Width, Height, 0.0f);
			Context->UpdateSubresource(m_Constants.Get(), 0, nullptr, &CB, 0, 0);

			const float BlendFactor[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
			ID3D11Buffer* CbPtr = m_Constants.Get();
			Context->OMSetRenderTargets(1, &BackBufferRTV, nullptr);
			Context->OMSetBlendState(nullptr, BlendFactor, 0xffffffffu);
			Context->OMSetDepthStencilState(m_DepthOffState.Get(), 0);
			Context->RSSetState(m_RasterState.Get());
			Context->IASetInputLayout(nullptr);
			Context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
			Context->VSSetShader(m_FullscreenVS.Get(), nullptr, 0);
			Context->PSSetShader(m_BackdropPS.Get(), nullptr, 0);
			Context->PSSetConstantBuffers(0, 1, &CbPtr);
			Context->Draw(3, 0);
		}

		void RenderFluid(ID3D11Device* Device, ID3D11DeviceContext* Context,
			ID3D11RenderTargetView* BackBufferRTV, ID3D11ShaderResourceView* SceneDepthSRV,
			ID3D11ShaderResourceView* ShadowSRV, ID3D11SamplerState* ShadowSampler,
			const CameraDesc& Camera, const DirectionalLightDesc& Light,
			const Matrix4& View, const Matrix4& Projection,
			const Matrix4& LightView, const Matrix4& LightProjection,
			UINT Width, UINT Height)
		{
			if (!IsActive() || Device == nullptr || Context == nullptr
				|| BackBufferRTV == nullptr || SceneDepthSRV == nullptr || Width == 0 || Height == 0)
			{
				return;
			}
			if (!EnsureRenderTargets(Device, Width, Height))
			{
				return;
			}

			// Snapshot opaque scene color from the back buffer for screen-space refraction
			Microsoft::WRL::ComPtr<ID3D11Resource> BackBufferRes;
			BackBufferRTV->GetResource(&BackBufferRes);
			if (BackBufferRes)
			{
				Context->CopyResource(m_SceneColorTex.Get(), BackBufferRes.Get());
			}

			D3D11_VIEWPORT Viewport = {};
			Viewport.Width = (FLOAT)Width;
			Viewport.Height = (FLOAT)Height;
			Viewport.MinDepth = 0.0f;
			Viewport.MaxDepth = 1.0f;
			Context->RSSetViewports(1, &Viewport);
			Context->RSSetState(m_RasterState.Get());
			Context->IASetInputLayout(nullptr);
			Context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

			FluidCB CB = BuildConstants(Camera, Light, View, Projection, LightView, LightProjection, Width, Height, 0.0f);
			Context->UpdateSubresource(m_Constants.Get(), 0, nullptr, &CB, 0, 0);
			ID3D11Buffer* CbPtr = m_Constants.Get();
			Context->VSSetConstantBuffers(0, 1, &CbPtr);
			Context->PSSetConstantBuffers(0, 1, &CbPtr);
			ID3D11SamplerState* Samplers[2] = { m_LinearSampler.Get(), ShadowSampler };
			Context->PSSetSamplers(0, 2, Samplers);

			const float BlendFactor[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
			ID3D11ShaderResourceView* NullSRVs[6] = {};
			Context->PSSetShaderResources(0, 6, NullSRVs);

			// Pass 1: Particle Linear Eye Depth Splat
			const float ClearDepthVal[4] = { 1.0e6f, 1.0e6f, 1.0e6f, 1.0e6f };
			Context->ClearRenderTargetView(m_FluidDepthRTV.Get(), ClearDepthVal);
			Context->ClearDepthStencilView(m_FluidHWDSV.Get(), D3D11_CLEAR_DEPTH, 1.0f, 0);
			ID3D11RenderTargetView* DepthRTV = m_FluidDepthRTV.Get();
			Context->OMSetRenderTargets(1, &DepthRTV, m_FluidHWDSV.Get());
			Context->OMSetBlendState(nullptr, BlendFactor, 0xffffffffu);
			Context->OMSetDepthStencilState(m_DepthWriteState.Get(), 0);
			Context->VSSetShader(m_ParticleVS.Get(), nullptr, 0);
			Context->PSSetShader(m_DepthPS.Get(), nullptr, 0);
			ID3D11ShaderResourceView* ParticleSRV = m_ParticleSRV.Get();
			Context->VSSetShaderResources(0, 1, &ParticleSRV);
			Context->PSSetShaderResources(1, 1, &SceneDepthSRV);
			Context->DrawInstanced(6, m_ParticleCount, 0, 0);

			// Pass 2: Additive Optical Thickness Splat
			const float ClearZero[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
			Context->ClearRenderTargetView(m_ThickFoamRTV.Get(), ClearZero);
			ID3D11RenderTargetView* ThickRTV = m_ThickFoamRTV.Get();
			Context->OMSetRenderTargets(1, &ThickRTV, nullptr);
			Context->OMSetBlendState(m_AdditiveBlend.Get(), BlendFactor, 0xffffffffu);
			Context->OMSetDepthStencilState(m_DepthOffState.Get(), 0);
			Context->PSSetShader(m_ThickFoamPS.Get(), nullptr, 0);
			ID3D11ShaderResourceView* FluidSurfaceDepthSRV = m_FluidDepthSRV.Get();
			Context->PSSetShaderResources(3, 1, &FluidSurfaceDepthSRV);
			Context->DrawInstanced(6, m_ParticleCount, 0, 0);

			ID3D11ShaderResourceView* NullVS = nullptr;
			Context->VSSetShaderResources(0, 1, &NullVS);
			Context->PSSetShaderResources(0, 6, NullSRVs);

			// Pass 3: Separable Narrow-Range Depth Filter (4 H+V iterations)
			Context->OMSetBlendState(nullptr, BlendFactor, 0xffffffffu);
			Context->OMSetDepthStencilState(m_DepthOffState.Get(), 0);
			Context->VSSetShader(m_FullscreenVS.Get(), nullptr, 0);
			Context->PSSetShader(m_NarrowRangePS.Get(), nullptr, 0);
			for (int Iter = 0; Iter < 4; ++Iter)
			{
				// Horizontal: FluidDepth -> FluidDepthPing
				CB.RenderParams.w = 0.0f;
				Context->UpdateSubresource(m_Constants.Get(), 0, nullptr, &CB, 0, 0);
				ID3D11RenderTargetView* PingRTV = m_FluidDepthPingRTV.Get();
				Context->OMSetRenderTargets(1, &PingRTV, nullptr);
				ID3D11ShaderResourceView* DepthIn = m_FluidDepthSRV.Get();
				Context->PSSetShaderResources(3, 1, &DepthIn);
				Context->Draw(3, 0);
				Context->PSSetShaderResources(3, 1, &NullVS);

				// Vertical: FluidDepthPing -> FluidDepth
				CB.RenderParams.w = 1.0f;
				Context->UpdateSubresource(m_Constants.Get(), 0, nullptr, &CB, 0, 0);
				Context->OMSetRenderTargets(1, &DepthRTV, nullptr);
				ID3D11ShaderResourceView* PingIn = m_FluidDepthPingSRV.Get();
				Context->PSSetShaderResources(3, 1, &PingIn);
				Context->Draw(3, 0);
				Context->PSSetShaderResources(3, 1, &NullVS);
			}

			// Pass 4: Separable Smooth on Optical Thickness
			Context->PSSetShader(m_BlurThickPS.Get(), nullptr, 0);
			{
				CB.RenderParams.w = 0.0f;
				Context->UpdateSubresource(m_Constants.Get(), 0, nullptr, &CB, 0, 0);
				ID3D11RenderTargetView* ThickPingRTV = m_ThickFoamPingRTV.Get();
				Context->OMSetRenderTargets(1, &ThickPingRTV, nullptr);
				ID3D11ShaderResourceView* ThickIn = m_ThickFoamSRV.Get();
				Context->PSSetShaderResources(4, 1, &ThickIn);
				Context->Draw(3, 0);
				Context->PSSetShaderResources(4, 1, &NullVS);

				CB.RenderParams.w = 1.0f;
				Context->UpdateSubresource(m_Constants.Get(), 0, nullptr, &CB, 0, 0);
				Context->OMSetRenderTargets(1, &ThickRTV, nullptr);
				ID3D11ShaderResourceView* ThickPingIn = m_ThickFoamPingSRV.Get();
				Context->PSSetShaderResources(4, 1, &ThickPingIn);
				Context->Draw(3, 0);
				Context->PSSetShaderResources(4, 1, &NullVS);
			}

			// Pass 5: Final Physically-Based Water Composite
			Context->OMSetRenderTargets(1, &BackBufferRTV, nullptr);
			Context->OMSetBlendState(m_AlphaBlend.Get(), BlendFactor, 0xffffffffu);
			Context->OMSetDepthStencilState(m_DepthOffState.Get(), 0);
			Context->PSSetShader(m_CompositePS.Get(), nullptr, 0);
			ID3D11ShaderResourceView* CompSRVs[5] = {
				SceneDepthSRV,
				m_SceneColorSRV.Get(),
				m_FluidDepthSRV.Get(),
				m_ThickFoamSRV.Get(),
				ShadowSRV
			};
			Context->PSSetShaderResources(1, 5, CompSRVs);
			Context->Draw(3, 0);

			Context->PSSetShaderResources(0, 6, NullSRVs);
			Context->OMSetBlendState(nullptr, BlendFactor, 0xffffffffu);
		}

		void ReleaseScreenResources()
		{
			m_SceneColorTex.Reset();
			m_SceneColorSRV.Reset();
			m_FluidDepthTex.Reset();
			m_FluidDepthRTV.Reset();
			m_FluidDepthSRV.Reset();
			m_FluidDepthPingTex.Reset();
			m_FluidDepthPingRTV.Reset();
			m_FluidDepthPingSRV.Reset();
			m_FluidHWDepthTex.Reset();
			m_FluidHWDSV.Reset();
			m_ThickFoamTex.Reset();
			m_ThickFoamRTV.Reset();
			m_ThickFoamSRV.Reset();
			m_ThickFoamPingTex.Reset();
			m_ThickFoamPingRTV.Reset();
			m_ThickFoamPingSRV.Reset();
			m_Width = 0;
			m_Height = 0;
		}

	private:
		struct FluidCB
		{
			Matrix4 ContainerWorld;
			Matrix4 InvContainerWorld;
			Matrix4 View;
			Matrix4 InvView;
			Matrix4 Projection;
			Matrix4 LightView;
			Matrix4 LightProjection;
			Vector4 CameraEyeNear;
			Vector4 CameraForwardFar;
			Vector4 ProjScaleViewport;
			Vector4 LightDirAmbient;
			Vector4 LightColorTime;
			Vector4 BoundsMinRadius;
			Vector4 BoundsMaxVolNorm;
			Vector4 AbsorptionParams;
			Vector4 RenderParams;
			Vector4 FilterParams;
		};

		static bool CompileVertexShader(ID3D11Device* Device, const wchar_t* ShaderFile,
			const char* Entry, Microsoft::WRL::ComPtr<ID3D11VertexShader>& OutVS)
		{
			Microsoft::WRL::ComPtr<ID3DBlob> Code;
			Microsoft::WRL::ComPtr<ID3DBlob> Errors;
			if (FAILED(D3DCompileFromFile(ShaderFile, nullptr, nullptr, Entry, "vs_5_0",
				D3DCOMPILE_ENABLE_STRICTNESS, 0, &Code, &Errors)))
			{
				if (Errors)
				{
					OutputDebugStringA(reinterpret_cast<const char*>(Errors->GetBufferPointer()));
				}
				return false;
			}
			return SUCCEEDED(Device->CreateVertexShader(Code->GetBufferPointer(),
				Code->GetBufferSize(), nullptr, &OutVS));
		}

		static bool CompilePixelShader(ID3D11Device* Device, const wchar_t* ShaderFile,
			const char* Entry, Microsoft::WRL::ComPtr<ID3D11PixelShader>& OutPS)
		{
			Microsoft::WRL::ComPtr<ID3DBlob> Code;
			Microsoft::WRL::ComPtr<ID3DBlob> Errors;
			if (FAILED(D3DCompileFromFile(ShaderFile, nullptr, nullptr, Entry, "ps_5_0",
				D3DCOMPILE_ENABLE_STRICTNESS, 0, &Code, &Errors)))
			{
				if (Errors)
				{
					OutputDebugStringA(reinterpret_cast<const char*>(Errors->GetBufferPointer()));
				}
				return false;
			}
			return SUCCEEDED(Device->CreatePixelShader(Code->GetBufferPointer(),
				Code->GetBufferSize(), nullptr, &OutPS));
		}

		static Vector3 SafeUnit(const Vector3& V, const Vector3& Fallback)
		{
			const float LenSq = V.SquareLength();
			return LenSq > 1.0e-8f ? (V / std::sqrt(LenSq)) : Fallback;
		}

		FluidCB BuildConstants(const CameraDesc& Camera, const DirectionalLightDesc& Light,
			const Matrix4& View, const Matrix4& Projection,
			const Matrix4& LightView, const Matrix4& LightProjection,
			UINT Width, UINT Height, float FilterDir) const
		{
			const Vector3 Forward = SafeUnit(Camera.At - Camera.Eye, Vector3::UnitZ());
			const Vector3 Right = SafeUnit(Camera.Up.Cross(Forward), Vector3::UnitX());
			const Vector3 Up = Forward.Cross(Right);
			Matrix4 InvView(
				Right.x, Up.x, Forward.x, Camera.Eye.x,
				Right.y, Up.y, Forward.y, Camera.Eye.y,
				Right.z, Up.z, Forward.z, Camera.Eye.z,
				0.0f, 0.0f, 0.0f, 1.0f);

			const float Aspect = Height > 0 ? ((float)Width / (float)Height) : 1.0f;
			const float YScale = 1.0f / std::tan(Camera.FovY * 0.5f);
			const float XScale = YScale / Aspect;

			const float R = std::max(0.02f, m_Desc.ParticleRadius);
			const float S = std::max(0.01f, m_Desc.ParticleSpacing);
			const float SphereVol = (4.0f / 3.0f) * 3.14159265f * R * R * R;
			const float VolNorm = (S * S * S) / std::max(SphereVol, 1.0e-6f);

			FluidCB CB;
			CB.ContainerWorld = Transform3::Compose(m_Desc.ContainerTransform.pos, m_Desc.ContainerTransform.quat);
			CB.InvContainerWorld = Transform3::ComposeInv(m_Desc.ContainerTransform.pos, m_Desc.ContainerTransform.quat);
			CB.View = View;
			CB.InvView = InvView;
			CB.Projection = Projection;
			CB.LightView = LightView;
			CB.LightProjection = LightProjection;
			CB.CameraEyeNear = Vector4(Camera.Eye.x, Camera.Eye.y, Camera.Eye.z, Camera.NearPlane);
			CB.CameraForwardFar = Vector4(Forward.x, Forward.y, Forward.z, Camera.FarPlane);
			CB.ProjScaleViewport = Vector4(XScale, YScale, (float)Width, (float)Height);
			const Vector3 LDir = SafeUnit(Light.Direction, Vector3(-0.4f, -0.9f, 0.1f));
			CB.LightDirAmbient = Vector4(LDir.x, LDir.y, LDir.z, Light.Ambient);
			CB.LightColorTime = Vector4(Light.Color.x, Light.Color.y, Light.Color.z, m_Desc.Time);
			CB.BoundsMinRadius = Vector4(m_Desc.BoundsMin.x, m_Desc.BoundsMin.y, m_Desc.BoundsMin.z, R);
			CB.BoundsMaxVolNorm = Vector4(m_Desc.BoundsMax.x, m_Desc.BoundsMax.y, m_Desc.BoundsMax.z, VolNorm);
			CB.AbsorptionParams = Vector4(m_Desc.AbsorptionColor.x, m_Desc.AbsorptionColor.y,
				m_Desc.AbsorptionColor.z, m_Desc.AbsorptionScale);
			CB.RenderParams = Vector4(m_Desc.RefractionStrength, m_Desc.FoamIntensity,
				m_Desc.CausticsIntensity, FilterDir);
			CB.FilterParams = Vector4(R * 2.25f, 3.0f, 2.0f, 0.0f);
			return CB;
		}

		bool EnsureRenderTargets(ID3D11Device* Device, UINT Width, UINT Height)
		{
			if (m_Width == Width && m_Height == Height && m_SceneColorTex && m_FluidDepthTex)
			{
				return true;
			}
			ReleaseScreenResources();

			D3D11_TEXTURE2D_DESC SceneDesc = {};
			SceneDesc.Width = Width;
			SceneDesc.Height = Height;
			SceneDesc.MipLevels = 1;
			SceneDesc.ArraySize = 1;
			SceneDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
			SceneDesc.SampleDesc.Count = 1;
			SceneDesc.Usage = D3D11_USAGE_DEFAULT;
			SceneDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
			if (FAILED(Device->CreateTexture2D(&SceneDesc, nullptr, &m_SceneColorTex))
				|| FAILED(Device->CreateShaderResourceView(m_SceneColorTex.Get(), nullptr, &m_SceneColorSRV)))
			{
				return false;
			}

			D3D11_TEXTURE2D_DESC R32Desc = SceneDesc;
			R32Desc.Format = DXGI_FORMAT_R32_FLOAT;
			R32Desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
			if (FAILED(Device->CreateTexture2D(&R32Desc, nullptr, &m_FluidDepthTex))
				|| FAILED(Device->CreateRenderTargetView(m_FluidDepthTex.Get(), nullptr, &m_FluidDepthRTV))
				|| FAILED(Device->CreateShaderResourceView(m_FluidDepthTex.Get(), nullptr, &m_FluidDepthSRV))
				|| FAILED(Device->CreateTexture2D(&R32Desc, nullptr, &m_FluidDepthPingTex))
				|| FAILED(Device->CreateRenderTargetView(m_FluidDepthPingTex.Get(), nullptr, &m_FluidDepthPingRTV))
				|| FAILED(Device->CreateShaderResourceView(m_FluidDepthPingTex.Get(), nullptr, &m_FluidDepthPingSRV)))
			{
				return false;
			}

			D3D11_TEXTURE2D_DESC D32Desc = SceneDesc;
			D32Desc.Format = DXGI_FORMAT_D32_FLOAT;
			D32Desc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
			if (FAILED(Device->CreateTexture2D(&D32Desc, nullptr, &m_FluidHWDepthTex))
				|| FAILED(Device->CreateDepthStencilView(m_FluidHWDepthTex.Get(), nullptr, &m_FluidHWDSV)))
			{
				return false;
			}

			D3D11_TEXTURE2D_DESC RG16Desc = SceneDesc;
			RG16Desc.Format = DXGI_FORMAT_R16G16_FLOAT;
			RG16Desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
			if (FAILED(Device->CreateTexture2D(&RG16Desc, nullptr, &m_ThickFoamTex))
				|| FAILED(Device->CreateRenderTargetView(m_ThickFoamTex.Get(), nullptr, &m_ThickFoamRTV))
				|| FAILED(Device->CreateShaderResourceView(m_ThickFoamTex.Get(), nullptr, &m_ThickFoamSRV))
				|| FAILED(Device->CreateTexture2D(&RG16Desc, nullptr, &m_ThickFoamPingTex))
				|| FAILED(Device->CreateRenderTargetView(m_ThickFoamPingTex.Get(), nullptr, &m_ThickFoamPingRTV))
				|| FAILED(Device->CreateShaderResourceView(m_ThickFoamPingTex.Get(), nullptr, &m_ThickFoamPingSRV)))
			{
				return false;
			}

			m_Width = Width;
			m_Height = Height;
			return true;
		}

		bool m_Initialized = false;
		bool m_Active = false;
		UINT m_Width = 0;
		UINT m_Height = 0;
		uint32_t m_ParticleCount = 0;
		uint32_t m_ParticleCapacity = 0;
		FluidRenderDesc m_Desc;

		Microsoft::WRL::ComPtr<ID3D11VertexShader> m_FullscreenVS;
		Microsoft::WRL::ComPtr<ID3D11VertexShader> m_ParticleVS;
		Microsoft::WRL::ComPtr<ID3D11PixelShader> m_BackdropPS;
		Microsoft::WRL::ComPtr<ID3D11PixelShader> m_DepthPS;
		Microsoft::WRL::ComPtr<ID3D11PixelShader> m_ThickFoamPS;
		Microsoft::WRL::ComPtr<ID3D11PixelShader> m_NarrowRangePS;
		Microsoft::WRL::ComPtr<ID3D11PixelShader> m_BlurThickPS;
		Microsoft::WRL::ComPtr<ID3D11PixelShader> m_CompositePS;

		Microsoft::WRL::ComPtr<ID3D11Buffer> m_Constants;
		Microsoft::WRL::ComPtr<ID3D11Buffer> m_ParticleBuffer;
		Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_ParticleSRV;
		Microsoft::WRL::ComPtr<ID3D11SamplerState> m_LinearSampler;
		Microsoft::WRL::ComPtr<ID3D11RasterizerState> m_RasterState;
		Microsoft::WRL::ComPtr<ID3D11DepthStencilState> m_DepthWriteState;
		Microsoft::WRL::ComPtr<ID3D11DepthStencilState> m_DepthOffState;
		Microsoft::WRL::ComPtr<ID3D11BlendState> m_AdditiveBlend;
		Microsoft::WRL::ComPtr<ID3D11BlendState> m_AlphaBlend;

		Microsoft::WRL::ComPtr<ID3D11Texture2D> m_SceneColorTex;
		Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_SceneColorSRV;
		Microsoft::WRL::ComPtr<ID3D11Texture2D> m_FluidDepthTex;
		Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_FluidDepthRTV;
		Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_FluidDepthSRV;
		Microsoft::WRL::ComPtr<ID3D11Texture2D> m_FluidDepthPingTex;
		Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_FluidDepthPingRTV;
		Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_FluidDepthPingSRV;
		Microsoft::WRL::ComPtr<ID3D11Texture2D> m_FluidHWDepthTex;
		Microsoft::WRL::ComPtr<ID3D11DepthStencilView> m_FluidHWDSV;
		Microsoft::WRL::ComPtr<ID3D11Texture2D> m_ThickFoamTex;
		Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_ThickFoamRTV;
		Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_ThickFoamSRV;
		Microsoft::WRL::ComPtr<ID3D11Texture2D> m_ThickFoamPingTex;
		Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_ThickFoamPingRTV;
		Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_ThickFoamPingSRV;
	};
}
