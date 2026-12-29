#include "../Renderer/AerodynamicsVolume.h"
#include "MeshRenderer.h"

#include <stdint.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>

#include "../Src/Collision/GeometryObject.h"
#include "../Src/CollisionPrimitive/AxisAlignedBox3.h"
#include "../Src/CollisionPrimitive/Capsule3.h"
#include "../Src/CollisionPrimitive/ConvexMesh.h"
#include "../Src/CollisionPrimitive/Cylinder3.h"
#include "../Src/CollisionPrimitive/HeightField3.h"
#include "../Src/CollisionPrimitive/Plane3.h"
#include "../Src/CollisionPrimitive/Sphere3.h"
#include "../Src/CollisionPrimitive/StaticMesh.h"
#include "../Src/CollisionPrimitive/DistanceFieldShape.h"
#include "../Src/Fluid/AerodynamicsSimulation.h"
#include "../Src/Fluid/FluidSimulation.h"
#include "../Src/Fluid/MarchingCubes.h"
#include "../Src/RigidBodyDynamics/RigidBody.h"
#include "../Src/Modules/Vehicle/VehicleDeformation.h"

namespace Riemann
{
	namespace
	{
		void AppendIndices(const std::vector<uint16_t>& src, std::vector<uint32_t>* dst)
		{
			dst->reserve(src.size());
			for (uint16_t index : src)
			{
				dst->push_back(static_cast<uint32_t>(index));
			}
		}

		void BuildTriangleWireframeIndices(const std::vector<uint32_t>& triangleIndices,
			std::vector<uint32_t>* wireframeIndices)
		{
			if (wireframeIndices == nullptr)
			{
				return;
			}

			wireframeIndices->clear();
			if (triangleIndices.size() % 3 != 0)
			{
				return;
			}

			std::unordered_set<uint64_t> uniqueEdges;
			uniqueEdges.reserve(triangleIndices.size());
			struct AppendEdgeCallable
			{
				std::unordered_set<uint64_t>& uniqueEdges;
				std::vector<uint32_t> * wireframeIndices;

				void operator()(uint32_t first, uint32_t second) const
				{
					if (first == second)
					{
						return;
					}

					const uint32_t minimum = std::min(first, second);
					const uint32_t maximum = std::max(first, second);
					const uint64_t edgeKey = (static_cast<uint64_t>(minimum) << 32) | maximum;
					if (uniqueEdges.insert(edgeKey).second)
					{
						wireframeIndices->push_back(first);
						wireframeIndices->push_back(second);
					}
				}
			};
			AppendEdgeCallable appendEdge{uniqueEdges, wireframeIndices};

			for (size_t index = 0; index < triangleIndices.size(); index += 3)
			{
				const uint32_t first = triangleIndices[index];
				const uint32_t second = triangleIndices[index + 1];
				const uint32_t third = triangleIndices[index + 2];
				appendEdge(first, second);
				appendEdge(second, third);
				appendEdge(third, first);
			}
		}

		RenderMeshDesc MakeMeshDesc(
			const std::string& id,
			const Transform& transform,
			const std::vector<Vertex1>& vertices,
			const std::vector<uint32_t>& indices,
			const Vector4& color,
			RenderPrimitiveTopology topology,
			bool castShadow)
		{
			RenderMeshDesc mesh;
			mesh.Id = id;
			mesh.WorldTransform = transform;
			mesh.Vertices = vertices;
			mesh.Indices = indices;
			mesh.Color = color;
			mesh.Topology = topology;
			mesh.CastShadow = castShadow && color.w >= 0.999f;
			return mesh;
		}

		Transform GetGeometryWorldTransform(Geometry* geometry)
		{
			if (geometry == nullptr)
			{
				return Transform::Identity();
			}

			RigidBody* body = geometry->GetParent<RigidBody>();
			return body ? body->GetGeometryTransform(geometry) : *geometry->GetTransform();
		}

		void BuildPlaneMesh(Geometry* geometry, const std::string& id, const Vector4& color, std::vector<RenderMeshDesc>* meshes)
		{
			Plane3* shape = geometry->GetShapeObj<Plane3>();
			if (shape == nullptr)
			{
				return;
			}

			std::vector<Vector3> positions;
			std::vector<uint16_t> indices16;
			std::vector<Vector3> normals;
			shape->GetMesh(positions, indices16, normals);

			std::vector<Vertex1> vertices;
			vertices.reserve(positions.size());
			for (size_t i = 0; i < positions.size(); ++i)
			{
				const Vector3 normal = i < normals.size() ? normals[i] : Vector3::UnitY();
				vertices.push_back(Vertex1(positions[i], normal));
			}

			std::vector<uint32_t> indices;
			AppendIndices(indices16, &indices);
			RenderMeshDesc mesh = MakeMeshDesc(id, GetGeometryWorldTransform(geometry), vertices, indices,
				color, RenderPrimitiveTopology::Triangles, true);
			BuildTriangleWireframeIndices(indices, &mesh.WireframeIndices);
			meshes->push_back(std::move(mesh));
		}

		template <class TShape>
		void BuildGeometryMeshImpl(Geometry* geometry, const std::string& id, const Vector4& color, std::vector<RenderMeshDesc>* meshes)
		{
			TShape* shape = geometry->GetShapeObj<TShape>();
			if (shape == nullptr)
			{
				return;
			}

			std::vector<Vector3> positions;
			std::vector<uint16_t> indices16;
			std::vector<Vector3> normals;
			shape->GetMesh(positions, indices16, normals);

			std::vector<Vertex1> vertices;
			vertices.reserve(positions.size());
			for (size_t i = 0; i < positions.size(); ++i)
			{
				const Vector3 normal = i < normals.size() ? normals[i] : Vector3::UnitY();
				vertices.push_back(Vertex1(positions[i], normal));
			}

			std::vector<uint32_t> indices;
			AppendIndices(indices16, &indices);
			RenderMeshDesc mesh = MakeMeshDesc(id, GetGeometryWorldTransform(geometry), vertices, indices,
				color, RenderPrimitiveTopology::Triangles, true);
			BuildTriangleWireframeIndices(indices, &mesh.WireframeIndices);
			meshes->push_back(std::move(mesh));
		}

		void BuildBoxMesh(Geometry* geometry, const std::string& id, const Vector4& color,
			std::vector<RenderMeshDesc>* meshes)
		{
			AxisAlignedBox3* shape = geometry->GetShapeObj<AxisAlignedBox3>();
			if (shape == nullptr)
			{
				return;
			}

			BuildGeometryMeshImpl<AxisAlignedBox3>(geometry, id, color, meshes);
			RenderMeshDesc& mesh = meshes->back();
			std::vector<Vector3> wirePositions;
			std::vector<uint16_t> wireIndices;
			shape->GetWireframe(wirePositions, wireIndices);
			mesh.WireframeIndices.clear();
			mesh.WireframeIndices.reserve(wireIndices.size());
			for (uint16_t wireIndex : wireIndices)
			{
				const Vector3& wirePosition = wirePositions[wireIndex];
				uint32_t meshIndex = static_cast<uint32_t>(mesh.Vertices.size());
				for (uint32_t index = 0; index < mesh.Vertices.size(); ++index)
				{
					if ((mesh.Vertices[index].Pos - wirePosition).SquareLength() <= 1.0e-12f)
					{
						meshIndex = index;
						break;
					}
				}
				if (meshIndex == mesh.Vertices.size())
				{
					mesh.WireframeIndices.clear();
					return;
				}
				mesh.WireframeIndices.push_back(meshIndex);
			}
		}

		void AppendAabbWireMesh(const AxisAlignedBox3& aabb, const Transform& transform, const std::string& id, const Vector4& color, std::vector<RenderMeshDesc>* meshes)
		{
			std::vector<Vector3> positions;
			std::vector<uint16_t> indices16;
			AxisAlignedBox3 wireBox = aabb;
			wireBox.GetWireframe(positions, indices16);

			std::vector<Vertex1> vertices;
			vertices.reserve(positions.size());
			for (const Vector3& position : positions)
			{
				vertices.push_back(Vertex1(position, Vector3::UnitY()));
			}

			std::vector<uint32_t> indices;
			AppendIndices(indices16, &indices);
			meshes->push_back(MakeMeshDesc(id, transform, vertices, indices, color, RenderPrimitiveTopology::Lines, false));
		}

		void AppendStaticMeshIndices(StaticMesh* mesh, std::vector<uint32_t>* indices)
		{
			const uint32_t indexCount = mesh->GetTriangleCount() * 3;
			indices->reserve(indexCount);
			if (mesh->Is16bitIndices())
			{
				const uint16_t* src = mesh->GetIndices16();
				for (uint32_t i = 0; i < indexCount; ++i)
				{
					indices->push_back(static_cast<uint32_t>(src[i]));
				}
			}
			else
			{
				const uint32_t* src = mesh->GetIndices32();
				for (uint32_t i = 0; i < indexCount; ++i)
				{
					indices->push_back(src[i]);
				}
			}
		}

		bool IsFiniteColor(const Vector4& color)
		{
			return std::isfinite(color.x) && std::isfinite(color.y)
				&& std::isfinite(color.z) && std::isfinite(color.w);
		}

		void InitializeSurfaceMeshDesc(const std::string& id, const Vector3& center,
			const Vector4& color, bool unlit, RenderBlendMode blendMode, RenderMeshDesc* mesh)
		{
			*mesh = RenderMeshDesc();
			mesh->Id = id;
			mesh->WorldTransform = Transform(center);
			mesh->Color = color;
			mesh->Topology = RenderPrimitiveTopology::Triangles;
			mesh->FillMode = RenderFillMode::Solid;
			mesh->BlendMode = blendMode;
			mesh->Unlit = unlit;
			mesh->CastShadow = false;
		}

		bool ExtractSurfaceMeshDesc(const MarchingCubesInput& input, const std::string& id,
			const Vector3& center, const Vector4& color, bool unlit,
			RenderBlendMode blendMode, RenderMeshDesc* mesh)
		{
			InitializeSurfaceMeshDesc(id, center, color, unlit, blendMode, mesh);
			FluidSurfaceMesh surface;
			if (!MarchingCubes::Extract(input, &surface))
			    return false;
			if (surface.Indices.empty())
			    return true;
			mesh->Vertices.reserve(surface.Positions.size());
			for (size_t index = 0; index < surface.Positions.size(); ++index)
			{
				mesh->Vertices.push_back(Vertex1(surface.Positions[index] - center,
					surface.Normals[index]));
			}
			mesh->Indices = std::move(surface.Indices);
			return true;
		}

		void SetGasGhostSamples(std::vector<float>* density, const Vector3i& resolution,
			float ambientDensity, float isoValue, bool highValuesInside)
		{
			const size_t NX = (size_t)resolution.x;
			const size_t NY = (size_t)resolution.y;
			struct IndexCallable
			{
				const size_t NX;
				const size_t NY;

				size_t operator()(int X, int Y, int Z) const
				{
					return (size_t)X + NX * ((size_t)Y + NY * (size_t)Z);
				}
			};
			IndexCallable Index{NX, NY};
			const float lowerOutside = std::nextafter(isoValue,
				-std::numeric_limits<float>::infinity());
			const float upperOutside = std::nextafter(isoValue,
				std::numeric_limits<float>::infinity());
			for (int Z = 0; Z < resolution.z; ++Z)
			for (int Y = 0; Y < resolution.y; ++Y)
			for (int X = 0; X < resolution.x; ++X)
			{
				if (X > 0 && X + 1 < resolution.x && Y > 0 && Y + 1 < resolution.y
					&& Z > 0 && Z + 1 < resolution.z)
				{
					continue;
				}
				const int interiorX = std::max(1, std::min(resolution.x - 2, X));
				const int interiorY = std::max(1, std::min(resolution.y - 2, Y));
				const int interiorZ = std::max(1, std::min(resolution.z - 2, Z));
				const float interiorDensity = (*density)[Index(interiorX, interiorY, interiorZ)];
				const bool inside = highValuesInside ? interiorDensity > isoValue
					: interiorDensity < isoValue;
				if (!inside)
				{
					(*density)[Index(X, Y, Z)] = ambientDensity;
					continue;
				}
				const float mirroredDensity = 2.0f * isoValue - interiorDensity;
				(*density)[Index(X, Y, Z)] = highValuesInside
					? std::min(mirroredDensity, lowerOutside)
					: std::max(mirroredDensity, upperOutside);
			}
		}
	}

	GasDensityVisualizationSettings::GasDensityVisualizationSettings()
		: RelativeThreshold(0.08f)
		, CompressedColor(1.0f, 0.23f, 0.04f, 0.20f)
		, RarefiedColor(0.03f, 0.42f, 1.0f, 0.16f)
	{
	}

	void BuildTriMeshMeshes(StaticMesh* mesh, const Transform& transform, const std::string& id, const Vector4& color, bool renderBounds, std::vector<RenderMeshDesc>* meshes)
	{
		if (mesh == nullptr || meshes == nullptr || mesh->GetVertexCount() == 0 || mesh->GetTriangleCount() == 0)
		{
			return;
		}

		mesh->CalculateWeightAverageNormals();

		std::vector<Vertex1> vertices;
		vertices.reserve(mesh->GetVertexCount());
		for (uint32_t i = 0; i < mesh->GetVertexCount(); ++i)
		{
			const Vector3 normal = i < mesh->mNormals.size() ? mesh->mNormals[i] : Vector3::UnitY();
			vertices.push_back(Vertex1(mesh->Vertices[i], normal));
		}

		std::vector<uint32_t> indices;
		AppendStaticMeshIndices(mesh, &indices);
		RenderMeshDesc renderMesh = MakeMeshDesc(id, transform, vertices, indices, color,
			RenderPrimitiveTopology::Triangles, true);
		BuildTriangleWireframeIndices(indices, &renderMesh.WireframeIndices);
		meshes->push_back(std::move(renderMesh));

		if (renderBounds)
		{
			AppendAabbWireMesh(AxisAlignedBox3(mesh->BoundingVolume.Min, mesh->BoundingVolume.Max), transform, id + ".bounds", Vector4(1.0f, 1.0f, 1.0f, 1.0f), meshes);
		}
	}

	void BuildAabbWireMesh(const Box3& aabb, const std::string& id, const Vector4& color, std::vector<RenderMeshDesc>* meshes)
	{
		if (meshes == nullptr)
		{
			return;
		}

		AppendAabbWireMesh(AxisAlignedBox3(aabb.Min, aabb.Max), Transform(), id, color, meshes);
	}

	namespace
	{
		void AppendSolidQuadCW(std::vector<Vertex1>* vertices, std::vector<uint32_t>* indices,
			const Vector3& a, const Vector3& b, const Vector3& c, const Vector3& d, const Vector3& normal)
		{
			const uint32_t base = static_cast<uint32_t>(vertices->size());
			vertices->push_back(Vertex1(a, normal));
			vertices->push_back(Vertex1(b, normal));
			vertices->push_back(Vertex1(c, normal));
			vertices->push_back(Vertex1(d, normal));
			indices->push_back(base + 0);
			indices->push_back(base + 1);
			indices->push_back(base + 2);
			indices->push_back(base + 0);
			indices->push_back(base + 2);
			indices->push_back(base + 3);
		}

		void AppendSolidBoxCW(std::vector<Vertex1>* vertices, std::vector<uint32_t>* indices,
			const Vector3& minP, const Vector3& maxP)
		{
			const Vector3 p000(minP.x, minP.y, minP.z);
			const Vector3 p100(maxP.x, minP.y, minP.z);
			const Vector3 p110(maxP.x, maxP.y, minP.z);
			const Vector3 p010(minP.x, maxP.y, minP.z);
			const Vector3 p001(minP.x, minP.y, maxP.z);
			const Vector3 p101(maxP.x, minP.y, maxP.z);
			const Vector3 p111(maxP.x, maxP.y, maxP.z);
			const Vector3 p011(minP.x, maxP.y, maxP.z);

			// Outward-facing CW winding for DX11 LH coordinate system
			AppendSolidQuadCW(vertices, indices, p000, p010, p110, p100, Vector3(0.0f, 0.0f, -1.0f));
			AppendSolidQuadCW(vertices, indices, p101, p111, p011, p001, Vector3(0.0f, 0.0f, 1.0f));
			AppendSolidQuadCW(vertices, indices, p001, p011, p010, p000, Vector3(-1.0f, 0.0f, 0.0f));
			AppendSolidQuadCW(vertices, indices, p100, p110, p111, p101, Vector3(1.0f, 0.0f, 0.0f));
			AppendSolidQuadCW(vertices, indices, p010, p011, p111, p110, Vector3(0.0f, 1.0f, 0.0f));
			AppendSolidQuadCW(vertices, indices, p001, p000, p100, p101, Vector3(0.0f, -1.0f, 0.0f));
		}
	}

	void BuildFluidTankMeshes(const Box3& bounds, const std::string& idPrefix, std::vector<RenderMeshDesc>* meshes)
	{
		if (meshes == nullptr)
		{
			return;
		}

		const Vector3 minP = bounds.Min;
		const Vector3 maxP = bounds.Max;

		// 1. Sleek crystal-glass edge bevel strips along all 12 tank edges
		{
			RenderMeshDesc frame;
			frame.Id = idPrefix + ".frame";
			frame.WorldTransform = Transform::Identity();
			frame.Color = Vector4(0.80f, 0.90f, 0.98f, 0.46f);
			frame.Topology = RenderPrimitiveTopology::Triangles;
			frame.FillMode = RenderFillMode::Solid;
			frame.BlendMode = RenderBlendMode::Alpha;
			frame.CastShadow = false;
			frame.GlassMaterial = false;
			const float t = 0.020f;
			const float ox = 0.04f;
			const float oy = 0.04f;
			const float oz = 0.04f;
			const Vector3 gMin(minP.x - ox, minP.y - oy, minP.z - oz);
			const Vector3 gMax(maxP.x + ox, maxP.y + oy, maxP.z + oz);
			// 4 vertical corner edges
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x - t, gMin.y, gMin.z - t), Vector3(gMin.x + t, gMax.y, gMin.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMax.x - t, gMin.y, gMin.z - t), Vector3(gMax.x + t, gMax.y, gMin.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x - t, gMin.y, gMax.z - t), Vector3(gMin.x + t, gMax.y, gMax.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMax.x - t, gMin.y, gMax.z - t), Vector3(gMax.x + t, gMax.y, gMax.z + t));
			// 4 bottom horizontal edges
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x, gMin.y - t, gMin.z - t), Vector3(gMax.x, gMin.y + t, gMin.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x, gMin.y - t, gMax.z - t), Vector3(gMax.x, gMin.y + t, gMax.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x - t, gMin.y - t, gMin.z), Vector3(gMin.x + t, gMin.y + t, gMax.z));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMax.x - t, gMin.y - t, gMin.z), Vector3(gMax.x + t, gMin.y + t, gMax.z));
			// 4 top horizontal edges
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x, gMax.y - t, gMin.z - t), Vector3(gMax.x, gMax.y + t, gMin.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x, gMax.y - t, gMax.z - t), Vector3(gMax.x, gMax.y + t, gMax.z + t));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMin.x - t, gMax.y - t, gMin.z), Vector3(gMin.x + t, gMax.y + t, gMax.z));
			AppendSolidBoxCW(&frame.Vertices, &frame.Indices, Vector3(gMax.x - t, gMax.y - t, gMin.z), Vector3(gMax.x + t, gMax.y + t, gMax.z));
			meshes->push_back(std::move(frame));
		}

		// 2. Full 6-sided crystal-clear optical glass enclosure (back panes drawn before water, front panes after)
		{
			RenderMeshDesc glass;
			glass.Id = idPrefix + ".glass";
			glass.WorldTransform = Transform::Identity();
			glass.Color = Vector4(0.78f, 0.86f, 0.94f, 0.020f);
			glass.Topology = RenderPrimitiveTopology::Triangles;
			glass.FillMode = RenderFillMode::Solid;
			glass.BlendMode = RenderBlendMode::Alpha;
			glass.CastShadow = false;
			glass.GlassMaterial = true;
			const Vector3 gMin(minP.x - 0.04f, minP.y - 0.04f, minP.z - 0.04f);
			const Vector3 gMax(maxP.x + 0.04f, maxP.y + 0.04f, maxP.z + 0.04f);
			const Vector3 p000(gMin.x, gMin.y, gMin.z);
			const Vector3 p100(gMax.x, gMin.y, gMin.z);
			const Vector3 p110(gMax.x, gMax.y, gMin.z);
			const Vector3 p010(gMin.x, gMax.y, gMin.z);
			const Vector3 p001(gMin.x, gMin.y, gMax.z);
			const Vector3 p101(gMax.x, gMin.y, gMax.z);
			const Vector3 p111(gMax.x, gMax.y, gMax.z);
			const Vector3 p011(gMin.x, gMax.y, gMax.z);
			AppendSolidQuadCW(&glass.Vertices, &glass.Indices, p000, p010, p110, p100, Vector3(0.0f, 0.0f, -1.0f));
			AppendSolidQuadCW(&glass.Vertices, &glass.Indices, p101, p111, p011, p001, Vector3(0.0f, 0.0f, 1.0f));
			AppendSolidQuadCW(&glass.Vertices, &glass.Indices, p001, p011, p010, p000, Vector3(-1.0f, 0.0f, 0.0f));
			AppendSolidQuadCW(&glass.Vertices, &glass.Indices, p100, p110, p111, p101, Vector3(1.0f, 0.0f, 0.0f));
			AppendSolidQuadCW(&glass.Vertices, &glass.Indices, p010, p011, p111, p110, Vector3(0.0f, 1.0f, 0.0f));
			AppendSolidQuadCW(&glass.Vertices, &glass.Indices, p001, p000, p100, p101, Vector3(0.0f, -1.0f, 0.0f));
			meshes->push_back(std::move(glass));
		}
	}

	bool BuildWaterSurfaceMesh(const FluidSimulation& simulation, const std::string& id,
		RenderMeshDesc* mesh, float isoDensityRatio, const Vector4& color)
	{
		if (mesh == nullptr || id.empty() || !simulation.IsInitialized()
			|| !std::isfinite(isoDensityRatio) || isoDensityRatio <= 0.0f)
		{
			return false;
		}
		std::vector<float> cellDensity;
		if (!simulation.BuildDensityField(&cellDensity))
		    return false;
		const FluidSimulationSettings& settings = simulation.GetSettings();
		const Vector3i paddedResolution(settings.Resolution.x + 2,
			settings.Resolution.y + 2, settings.Resolution.z + 2);
		const size_t NX = (size_t)paddedResolution.x;
		const size_t NY = (size_t)paddedResolution.y;
		const size_t NZ = (size_t)paddedResolution.z;
		if (NX > std::numeric_limits<size_t>::max() / NY
			|| NX * NY > std::numeric_limits<size_t>::max() / NZ)
		{
			return false;
		}
		std::vector<float> paddedDensity(NX * NY * NZ, 0.0f);
		struct PaddedIndexCallable
		{
			const size_t NX;
			const size_t NY;

			size_t operator()(int X, int Y, int Z) const
			{
				return (size_t)X + NX * ((size_t)Y + NY * (size_t)Z);
			}
		};
		PaddedIndexCallable PaddedIndex{NX, NY};
		for (int Z = 0; Z < settings.Resolution.z; ++Z)
		for (int Y = 0; Y < settings.Resolution.y; ++Y)
		for (int X = 0; X < settings.Resolution.x; ++X)
		{
			const size_t Source = (size_t)X + (size_t)settings.Resolution.x
				* ((size_t)Y + (size_t)settings.Resolution.y * (size_t)Z);
			paddedDensity[PaddedIndex(X + 1, Y + 1, Z + 1)] = cellDensity[Source];
		}

		MarchingCubesInput input;
		input.Origin = settings.BoundsMin - simulation.GetCellSize() * 0.5f;
		input.Spacing = simulation.GetCellSize();
		input.Resolution = paddedResolution;
		input.Values = paddedDensity.data();
		input.ValueCount = paddedDensity.size();
		input.IsoValue = settings.RestDensity * isoDensityRatio;
		input.HighValuesInside = true;
		const Vector3 surfaceCenter = settings.BoundsMin
			+ (settings.BoundsMax - settings.BoundsMin) * 0.5f;
		return ExtractSurfaceMeshDesc(input, id, surfaceCenter, color, false,
			RenderBlendMode::Alpha, mesh);
	}

	bool BuildGasDensityVolume(const AerodynamicsSimulation& simulation, DensityVolumeDesc* volume, float relativeThreshold)
	{
		return BuildAerodynamicsDensityVolume(simulation, volume, relativeThreshold);
	}

	// Renderers without a 3D texture pass integrate optically thin emission with
	// additive grid slices. Slice spacing follows the view ray through each voxel.
	static bool BuildFlameSlices(const AerodynamicsSimulation& Simulation, const std::string& Id,
		const Vector3& ToEye, std::vector<RenderMeshDesc>& Meshes)
	{
		DensityVolumeDesc Volume;
		if (!BuildAerodynamicsDensityVolume(Simulation, &Volume) || Volume.Incandescence.empty())
		{
			return false;
		}
		const Vector3 Cell = Simulation.GetCellSize();
		const Vector3 View = ToEye.SafeUnit();
		int Axis = 0;
		for (int A = 1; A < 3; ++A)
		{
			if (std::fabs(View[A]) / Cell[A] > std::fabs(View[Axis]) / Cell[Axis])
			{
				Axis = A;
			}
		}
		const float RayStep = Cell[Axis] / std::max(0.01f, std::fabs(View[Axis]));
		Vector3 U = Vector3::Zero(), V = Vector3::Zero(), Normal = Vector3::Zero();
		const int A = (Axis + 1) % 3, B = (Axis + 2) % 3;
		U[A] = 0.5f * Cell[A];
		V[B] = (View[Axis] >= 0.0f ? 0.5f : -0.5f) * Cell[B];
		Normal[Axis] = View[Axis] >= 0.0f ? 1.0f : -1.0f;
		const size_t First = Meshes.size();
		Meshes.resize(First + FlameSliceBands);
		for (int I = 0; I < FlameSliceBands; ++I)
		{
			RenderMeshDesc& Mesh = Meshes[First + I];
			Mesh.Id = Id + ".fire." + std::to_string(I);
			const float Level = (I + 0.5f) / FlameSliceBands;
			const float Heat = 4.0f * Level * Level;
			const float T = std::min(1.0f, 0.38f * Heat);
			Mesh.Color = Vector4(1.0f, 0.12f + 0.85f * T, 0.015f + 0.66f * T * T,
				std::min(0.98f, -std::expm1(-2.2f * Heat * RayStep)));
			Mesh.Unlit = true;
			Mesh.CastShadow = false;
			Mesh.BlendMode = RenderBlendMode::Additive;
			Mesh.FillMode = RenderFillMode::Solid;
			Mesh.WorldTransform = Transform::Identity();
		}
		for (size_t I = 0; I < Volume.Incandescence.size(); ++I)
		{
			const float Heat = Volume.Incandescence[I];
			if (Heat < 0.012f)
			{
				continue;
			}
			const int Band = std::min(FlameSliceBands - 1, static_cast<int>(std::sqrt(std::min(4.0f, Heat) * 0.25f) * FlameSliceBands));
			RenderMeshDesc& Mesh = Meshes[First + Band];
			const Vector3i& N = Volume.Resolution;
			const Vector3 P = Volume.BoundsMin + Vector3((I % N.x + 0.5f) * Cell.x,
				(I / N.x % N.y + 0.5f) * Cell.y, (I / (N.x * N.y) + 0.5f) * Cell.z);
			const uint32_t Base = static_cast<uint32_t>(Mesh.Vertices.size());
			for (const Vector3& Corner : {P - U - V, P + U - V, P + U + V, P - U + V})
			{
				Mesh.Vertices.emplace_back(Corner, Normal);
			}
			for (uint32_t Index : {0u, 1u, 2u, 0u, 2u, 3u})
			{
				Mesh.Indices.push_back(Base + Index);
			}
		}
		return true;
	}

	bool BuildGasDensityMeshes(const AerodynamicsSimulation& simulation, const std::string& idPrefix,
		std::vector<RenderMeshDesc>* meshes, const GasDensityVisualizationSettings& settings)
	{
		if (meshes == nullptr || idPrefix.empty() || !simulation.IsInitialized()
			|| !std::isfinite(settings.RelativeThreshold) || settings.RelativeThreshold <= 0.0f
			|| settings.RelativeThreshold >= 1.0f || !IsFiniteColor(settings.CompressedColor)
			|| !IsFiniteColor(settings.RarefiedColor) || settings.CompressedColor.w <= 0.0f
			|| settings.CompressedColor.w > 1.0f || settings.RarefiedColor.w <= 0.0f
			|| settings.RarefiedColor.w > 1.0f)
		{
			return false;
		}

		if (simulation.GetSettings().Combustion.Rate > 0.0f)
		{
			return BuildFlameSlices(simulation, idPrefix, settings.ToEye, *meshes);
		}

		std::vector<float> cellDensity;
		if (!simulation.BuildDensityField(&cellDensity))
		    return false;
		const AerodynamicsSimulationSettings& simulationSettings = simulation.GetSettings();
		const size_t expectedCellCount = (size_t)simulationSettings.Resolution.x
			* (size_t)simulationSettings.Resolution.y * (size_t)simulationSettings.Resolution.z;
		if (cellDensity.size() != expectedCellCount)
		    return false;
		float minimumDensity = std::numeric_limits<float>::max();
		float maximumDensity = 0.0f;
		for (float density : cellDensity)
		{
		    if (!std::isfinite(density) || density < 0.0f)
			return false;
		    minimumDensity = std::min(minimumDensity, density);
		    maximumDensity = std::max(maximumDensity, density);
		}

		const Vector3i paddedResolution(simulationSettings.Resolution.x + 2,
			simulationSettings.Resolution.y + 2, simulationSettings.Resolution.z + 2);
		const size_t NX = (size_t)paddedResolution.x;
		const size_t NY = (size_t)paddedResolution.y;
		const size_t NZ = (size_t)paddedResolution.z;
		if (NX > std::numeric_limits<size_t>::max() / NY
			|| NX * NY > std::numeric_limits<size_t>::max() / NZ)
		{
			return false;
		}
		std::vector<float> paddedDensity(NX * NY * NZ, simulationSettings.AmbientDensity);
		struct PaddedIndexCallable2
		{
			const size_t NX;
			const size_t NY;

			size_t operator()(int X, int Y, int Z) const
			{
				return (size_t)X + NX * ((size_t)Y + NY * (size_t)Z);
			}
		};
		PaddedIndexCallable2 PaddedIndex{NX, NY};
		for (int Z = 0; Z < simulationSettings.Resolution.z; ++Z)
		for (int Y = 0; Y < simulationSettings.Resolution.y; ++Y)
		for (int X = 0; X < simulationSettings.Resolution.x; ++X)
		{
			const size_t source = (size_t)X + (size_t)simulationSettings.Resolution.x
				* ((size_t)Y + (size_t)simulationSettings.Resolution.y * (size_t)Z);
			paddedDensity[PaddedIndex(X + 1, Y + 1, Z + 1)] = cellDensity[source];
		}

		MarchingCubesInput input;
		input.Origin = simulationSettings.BoundsMin - simulation.GetCellSize() * 0.5f;
		input.Spacing = simulation.GetCellSize();
		input.Resolution = paddedResolution;
		input.Values = paddedDensity.data();
		input.ValueCount = paddedDensity.size();
		const Vector3 center = simulationSettings.BoundsMin
			+ (simulationSettings.BoundsMax - simulationSettings.BoundsMin) * 0.5f;
		std::vector<RenderMeshDesc> result(2);

		const float compressedIso = simulationSettings.AmbientDensity
			* (1.0f + settings.RelativeThreshold);
		const float compressedOutside = std::nextafter(compressedIso,
			-std::numeric_limits<float>::infinity());
		for (int Z = 1; Z + 1 < paddedResolution.z; ++Z)
		for (int Y = 1; Y + 1 < paddedResolution.y; ++Y)
		for (int X = 1; X + 1 < paddedResolution.x; ++X)
		{
			float& density = paddedDensity[PaddedIndex(X, Y, Z)];
			if (density == compressedIso)
			    density = compressedOutside;
		}
		SetGasGhostSamples(&paddedDensity, paddedResolution, simulationSettings.AmbientDensity,
			compressedIso, true);
		input.IsoValue = compressedIso;
		input.HighValuesInside = true;
		if (maximumDensity > compressedIso)
		{
			if (!ExtractSurfaceMeshDesc(input, idPrefix + ".compressed", center,
				settings.CompressedColor, true, RenderBlendMode::Additive, &result[0]))
				return false;
		}
		else
		{
			InitializeSurfaceMeshDesc(idPrefix + ".compressed", center,
				settings.CompressedColor, true, RenderBlendMode::Additive, &result[0]);
		}

		const float rarefiedIso = simulationSettings.AmbientDensity
			* (1.0f - settings.RelativeThreshold);
		SetGasGhostSamples(&paddedDensity, paddedResolution, simulationSettings.AmbientDensity,
			rarefiedIso, false);
		input.IsoValue = rarefiedIso;
		input.HighValuesInside = false;
		if (minimumDensity < rarefiedIso)
		{
			if (!ExtractSurfaceMeshDesc(input, idPrefix + ".rarefied", center,
				settings.RarefiedColor, true, RenderBlendMode::Additive, &result[1]))
				return false;
		}
		else
		{
			InitializeSurfaceMeshDesc(idPrefix + ".rarefied", center,
				settings.RarefiedColor, true, RenderBlendMode::Additive, &result[1]);
		}

		*meshes = std::move(result);
		return true;
	}

	void BuildVehicleDetails(const VehicleDeformation& vehicle, Geometry* geometry, const std::string& id, std::vector<RenderMeshDesc>* meshes)
	{
		RenderMeshDesc detail;
		detail.WorldTransform = GetGeometryWorldTransform(geometry);
		struct TriangleCallable
		{
			RenderMeshDesc& detail;

			void operator()(Vector3 a, Vector3 b, Vector3 c, const Vector3& outward) const
			{
				Vector3 normal = (b - a).Cross(c - a).SafeUnit();
				if (normal.Dot(outward) < 0)
				{
				    std::swap(b, c);
				    normal = -normal;
				}
				for (const Vector3& p : { a, b, c })
				{
					detail.Indices.push_back((uint32_t)detail.Vertices.size());
					detail.Vertices.emplace_back(p, normal);
				}
			}
		};
		TriangleCallable Triangle{detail};
		if (const Riemann::Cylinder3* tire = geometry->GetShapeObj<Cylinder3>())
		{
			detail.Id = id + ".rim";
			detail.Color = Vector4(0.55f, 0.59f, 0.62f, 1);
			const int spokes = 5;
			for (float side : { -1.0f, 1.0f })
			{
				const Vector3 normal(0, side, 0), center = normal * (1.02f * tire->GetHalfHeight());
				struct RimPointCallable
				{
					const Vector3& center;
					const Riemann::Cylinder3 *& tire;

					Vector3 operator()(float angle, float radius) const
					{
						return center + Vector3(std::cos(angle), 0, std::sin(angle)) * (radius * tire->Radius);
					}
				};
				RimPointCallable RimPoint{center, tire};
				for (int spoke = 0; spoke < spokes; ++spoke)
				{
					const float angle = 6.2831853f * spoke / spokes;
					const Vector3 a = RimPoint(angle - 0.38f, 0.23f), b = RimPoint(angle + 0.38f, 0.23f);
					const Vector3 c = RimPoint(angle + 0.12f, 0.66f), d = RimPoint(angle - 0.12f, 0.66f);
					Triangle(a, b, c, normal); Triangle(a, c, d, normal);
					Triangle(center, a, b, normal);
					Triangle(center, b, RimPoint(angle + 6.2831853f / spokes - 0.38f, 0.23f), normal);
				}
			}
		}
		else if (geometry == vehicle.GetRenderGeometry() && vehicle.GetSettings().CabinHeight > 0)
		{
			detail.Id = id + ".glass";
			detail.Color = Vector4(0.10f, 0.22f, 0.29f, 1);
			const Vector3i cells = vehicle.GetSettings().Cells;
			struct NodeCallable
			{
				const VehicleDeformation& vehicle;
				const Vector3i& cells;

				Vector3 operator()(int x, int y, int z) const
				{
					return vehicle.GetCage().GetParticle(x + (cells.x + 1) * (y + (cells.y + 1) * z)).Position;
				}
			};
			NodeCallable Node{vehicle, cells};
			// Inset each pane on its supporting cage quad so pillars and seals
			// follow the same deformation as the surrounding sheet metal.
			struct PaneCallable
			{
				const VehicleDeformation& vehicle;
				TriangleCallable& Triangle;

				void operator()(Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 outward,
					float u0, float u1, float v0, float v1) const
				{
					const Vector3 lift = outward * (vehicle.GetSettings().HalfExtent.y * 0.015f);
					struct PointCallable
					{
						Vector3& a;
						Vector3& b;
						Vector3& d;
						Vector3& c;
						const Vector3& lift;

						Vector3 operator()(float u, float v) const
						{
							return Vector3::Lerp(Vector3::Lerp(a, b, u), Vector3::Lerp(d, c, u), v) + lift;
						}
					};
					PointCallable Point{a, b, d, c, lift};
					const Vector3 p = Point(u0, v0), q = Point(u1, v0), r = Point(u1, v1), s = Point(u0, v1);
					Triangle(p, q, r, outward); Triangle(p, r, s, outward);
				}
			};
			PaneCallable Pane{vehicle, Triangle};
			struct StationCallable
			{
				const Vector3i& cells;

				float operator()(int z) const
				{ return std::abs((2.0f * z + 1.0f) / cells.z - 1.0f); }
			};
			StationCallable Station{cells};
			struct WindscreenCallable
			{
				StationCallable& Station;

				bool operator()(int z) const
				{ return Station(z) > 0.38f && Station(z) < 0.70f; }
			};
			WindscreenCallable Windscreen{Station};
			for (int z = 0; z < cells.z; ++z)
			{
				if (Station(z) < 0.57f)
					for (int x : { 0, cells.x })
						Pane(Node(x, cells.y - 1, z), Node(x, cells.y, z), Node(x, cells.y, z + 1),
							Node(x, cells.y - 1, z + 1), Vector3(x ? 1.0f : -1.0f, 0, 0), 0.1f, 0.94f,
							Station(z - 1) >= 0.57f || z == cells.z / 2 ? 0.13f : 0,
							Station(z + 1) >= 0.57f || z + 1 == cells.z / 2 ? 0.87f : 1);
				if (Windscreen(z))
					for (int x = 0; x < cells.x; ++x)
						Pane(Node(x, cells.y, z), Node(x, cells.y, z + 1), Node(x + 1, cells.y, z + 1),
							Node(x + 1, cells.y, z), Vector3::UnitY(), Windscreen(z - 1) ? 0 : 0.1f,
							Windscreen(z + 1) ? 1 : 0.9f, x == 0 ? 0.12f : 0, x + 1 == cells.x ? 0.88f : 1);
			}
		}
		if (!detail.Indices.empty())
		{
			BuildTriangleWireframeIndices(detail.Indices, &detail.WireframeIndices);
			meshes->push_back(std::move(detail));
		}
	}

	void BuildGeometryMeshes(Geometry* geometry, const std::string& id, const Vector4& color, bool renderBounds, std::vector<RenderMeshDesc>* meshes)
	{
		if (geometry == nullptr || meshes == nullptr)
		{
			return;
		}

		if (geometry->GetShapeType() == PrimitiveType::DISTANCE_FIELD)
		{
			const Riemann::DistanceFieldShape* field = geometry->GetShapeObj<DistanceFieldShape>();
			const Riemann::StaticMesh& mesh = field->GetDisplayMesh();
			std::vector<Vertex1> vertices;
			std::vector<uint32_t> indices;
			for (uint32_t i = 0; i < mesh.NumVertices; ++i)
			{
				DistanceFieldSample sample;
				field->GetField().Sample(mesh.Vertices[i], sample);
				vertices.push_back(Vertex1(mesh.Vertices[i], sample.Gradient.SafeUnit()));
			}
			for (uint32_t i = 0; i < mesh.NumTriangles; ++i)
			{
				uint32_t a, b, c; mesh.GetVertIndices(i, a, b, c); indices.insert(indices.end(), { a, b, c });
			}
			RenderMeshDesc result = MakeMeshDesc(id, GetGeometryWorldTransform(geometry), vertices, indices, color, RenderPrimitiveTopology::Triangles, true);
			BuildTriangleWireframeIndices(indices, &result.WireframeIndices); meshes->push_back(std::move(result));
			if (renderBounds)
			    AppendAabbWireMesh(AxisAlignedBox3(geometry->GetShapeBounds().Min, geometry->GetShapeBounds().Max),
					       GetGeometryWorldTransform(geometry), id + ".bounds", Vector4(1), meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::TRIANGLE_MESH)
		{
			BuildTriMeshMeshes(geometry->GetShapeObj<StaticMesh>(), GetGeometryWorldTransform(geometry), id, color, renderBounds, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::CONVEX_MESH)
		{
			BuildGeometryMeshImpl<ConvexMesh>(geometry, id, color, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::BOX)
		{
			BuildBoxMesh(geometry, id, color, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::PLANE)
		{
			BuildPlaneMesh(geometry, id, color, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::SPHERE)
		{
			BuildGeometryMeshImpl<Sphere3>(geometry, id, color, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::CAPSULE)
		{
			BuildGeometryMeshImpl<Capsule3>(geometry, id, color, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::CYLINDER)
		{
			BuildGeometryMeshImpl<Cylinder3>(geometry, id, color, meshes);
		}
		else if (geometry->GetShapeType() == PrimitiveType::HEIGHTFIELD)
		{
			BuildGeometryMeshImpl<HeightField3>(geometry, id, color, meshes);
		}
	}
}
