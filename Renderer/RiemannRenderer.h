#pragma once

#include <stdint.h>
#include <string>
#include <vector>

#include "../Src/Maths/Transform.h"
#include "../Src/Maths/Vector3.h"
#include "../Src/Maths/Vector4.h"
#include "DensityVolume.h"
#include "FluidRenderData.h"

#if defined(_WIN32) && !defined(RIEMANN_RENDERER_STATIC)
#  ifdef RIEMANN_RENDERER_EXPORT
#    define RIEMANN_RENDERER_API __declspec(dllexport)
#  else
#    define RIEMANN_RENDERER_API __declspec(dllimport)
#  endif
#else
#  define RIEMANN_RENDERER_API
#endif

struct Vertex1
{
	Vertex1() {}
	Vertex1(const Vector3& p, const Vector3& n)
		: Pos(p)
		, Normal(n)
	{
	}

	Vector3 Pos;
	Vector3 Normal;
	float Moisture = 0;
};

namespace Riemann
{
	enum class RenderPrimitiveTopology : uint8_t
	{
		Triangles,
		Lines,
	};

	enum class RenderFillMode : uint8_t
	{
		RendererDefault,
		Solid,
		Wireframe,
	};

	enum class RenderMode : uint8_t
	{
		Solid,
		Wireframe,
		SolidWireframe,
	};

	enum class RenderBlendMode : uint8_t
	{
		Alpha,
		Additive,
	};

	struct RenderMeshDesc
	{
		std::string Id;
		std::vector<Vertex1> Vertices;
		std::vector<uint32_t> Indices;
		// Optional line-list indices used instead of triangle edges in wireframe passes.
		std::vector<uint32_t> WireframeIndices;
		Transform WorldTransform;
		Vector4 Color = Vector4(0.72f, 0.76f, 0.82f, 1.0f);
		RenderPrimitiveTopology Topology = RenderPrimitiveTopology::Triangles;
		RenderFillMode FillMode = RenderFillMode::RendererDefault;
		RenderBlendMode BlendMode = RenderBlendMode::Alpha;
		bool CastShadow = true;
		bool Unlit = false;
		// Negative selects the standard material; [0,1] blends sand and snow.
		float SnowFraction = -1.0f;
		// Renders using physically-based Fresnel glass shading with back/front wall splitting.
		bool GlassMaterial = false;
	};

	struct RenderTransformUpdate
	{
		std::string Id;
		Transform WorldTransform;
	};

	struct CameraDesc
	{
		Vector3 Eye = Vector3(0.0f, 0.0f, 5.0f);
		Vector3 At = Vector3::Zero();
		Vector3 Up = Vector3::UnitY();
		Vector4 BackgroundColor = Vector4(0.015f, 0.018f, 0.024f, 1.0f);
		float FovY = 1.57079632679f;
		float NearPlane = 0.05f;
		float FarPlane = 1000.0f;
	};

	struct DirectionalLightDesc
	{
		Vector3 Direction = Vector3(-0.4f, -1.0f, 0.35f);
		Vector3 Color = Vector3(1.0f, 0.96f, 0.86f);
		Vector3 ShadowCenter = Vector3::Zero();
		float Ambient = 0.22f;
		float ShadowDistance = 60.0f;
		float ShadowSize = 80.0f;
		bool ShadowsEnabled = true;
	};

	struct RendererCreateInfo
	{
		// Windows: HWND. macOS: NSView*, NSWindow*, or CAMetalLayer*.
		void* NativeWindow = nullptr;
		std::string ShaderPath;
		int Width = 1024;
		int Height = 768;
		// Device pixels per UI point. Retina hosts render the drawable at
		// Width x Height device pixels while the Dear-ImGui layer keeps working
		// in logical points, so the UI stays legible without being upscaled.
		float UiScale = 1.0f;
	};

	struct ImguiInputState
	{
		int MouseX = 0;
		int MouseY = 0;
		unsigned char MouseButtons = 0;
		int MouseWheel = 0;
	};

	typedef void (*ImguiDrawCallback)(int width, int height, void* userData);

	class RIEMANN_RENDERER_API Renderer
	{
	public:
		Renderer() {}
		virtual ~Renderer() {}

		virtual void Render() = 0;
		// Render and read back RGBA8 pixels for deterministic offline visual checks.
		virtual bool CaptureFrame(std::vector<uint32_t>* pixels, uint32_t* width, uint32_t* height)
		{ (void)pixels; (void)width; (void)height; return false; }
		virtual void SetCamera(const CameraDesc& camera) = 0;
		virtual void SetLight(const DirectionalLightDesc& light) = 0;
		virtual bool SupportsDensityVolume() const { return false; }
		virtual bool UpdateDensityVolume(const DensityVolumeDesc& volume) { (void)volume; return false; }
		virtual void ClearDensityVolume() {}
		virtual bool SupportsFluidParticles() const { return false; }
		virtual bool UpdateFluidParticles(const FluidRenderDesc& fluid) { (void)fluid; return false; }
		virtual void ClearFluidParticles() {}
		// Empty vertex and index arrays create a hidden dynamic mesh slot.
		virtual bool AddMesh(const RenderMeshDesc& mesh) = 0;
		virtual bool UpdateTransform(const RenderTransformUpdate& transform) = 0;
		// UpdateVertices preserves the existing vertex count and index topology.
		virtual bool UpdateVertices(const char* id, const Vertex1* vertices, int vertexCount) = 0;
		// Both counts may be zero to hide a dynamic mesh while retaining its slot.
		virtual bool UpdateMeshGeometry(const char* id, const Vertex1* vertices, int vertexCount,
			const uint32_t* indices, int indexCount) = 0;
		virtual bool SetMeshOutline(const char* id, bool enabled, const Vector4& color, float thickness) { (void)id; (void)enabled; (void)color; (void)thickness; return false; }
		virtual bool DeleteMesh(const char* id) = 0;
		virtual bool Reset() = 0;

		virtual void SetRenderMode(RenderMode mode) = 0;
		void SetFillMode(bool wireframe) { SetRenderMode(wireframe ? RenderMode::Wireframe : RenderMode::Solid); }
		virtual void SetDepthMode() = 0;

		virtual void SetImguiDrawCallback(ImguiDrawCallback callback, void* userData) { (void)callback; (void)userData; }
		virtual void UpdateImguiInput(const ImguiInputState& input) { (void)input; }

		static Renderer* CreatePlatformRenderer(const RendererCreateInfo& createInfo);
		static Renderer* CreateDX11Renderer(void* hWnd, const char* shaderPath);
		static Renderer* CreateMetalRenderer(const RendererCreateInfo& createInfo);
		static Renderer* CreateNullRenderer();
	};
}
