#include "SceneWorld.h"
#include "../Src/Collision/GeometryObject.h"
#include "../Src/CollisionPrimitive/StaticMesh.h"
#include "../Src/Deformation/DeformableBody.h"
#include "../Src/RigidBodyDynamics/PhysicsWorld.h"
#include "../Src/RigidBodyDynamics/RigidBody.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace Riemann
{
	bool SceneWorld::CreateBunnyPress(const std::string& meshPath, std::string* errorMessage)
	{
		StaticMesh mesh;
		if (!mesh.LoadObj(meshPath.c_str()) || !mesh.NumVertices || !mesh.NumTriangles)
		{
			if (errorMessage)
			{
				*errorMessage = "Cannot load bunny press mesh: " + meshPath;
			}
			return false;
		}

		const Box3 bounds(mesh.Vertices, mesh.NumVertices);
		if (!(bounds.MaxDim() > 0))
		{
			if (errorMessage)
			{
				*errorMessage = "Bunny press mesh has empty bounds";
			}
			return false;
		}
		const float scale = 2.0f / bounds.MaxDim();
		const Vector3 origin(bounds.GetCenter().x, bounds.Min.y, bounds.GetCenter().z);
		TetrahedralAssetInput input;
		for (uint32_t i = 0; i < mesh.NumVertices; ++i)
		{
			input.RenderPositions.push_back((mesh.Vertices[i] - origin) * scale);
		}
		for (uint32_t i = 0; i < mesh.NumTriangles; ++i)
		{
			uint32_t a, b, c;
			mesh.GetVertIndices(i, a, b, c);
			input.RenderTriangles.emplace_back(a, b, c);
		}

		// Embed the original surface in an elastic cage so the plates can compress it.
		constexpr int nx = 5, ny = 4, nz = 3;
		constexpr int row = nx, layer = nx * ny;
		const Box3 surface(input.RenderPositions.data(), static_cast<int>(input.RenderPositions.size()));
		const Vector3 size = surface.Max - surface.Min;
		for (int z = 0; z < nz; ++z)
		{
			for (int y = 0; y < ny; ++y)
			{
				for (int x = 0; x < nx; ++x)
				{
					const int i = x + row * y + layer * z;
					input.Positions.push_back(surface.Min + Vector3(size.x * x / (nx - 1), size.y * y / (ny - 1), size.z * z / (nz - 1)));
					if (x + 1 == nx || y + 1 == ny || z + 1 == nz)
					{
						continue;
					}
					// Six tetrahedra share the body diagonal and agree on every cell face.
					const int strides[] = {1, row, layer};
					for (int axis = 0; axis < 3; ++axis)
					{
						for (int turn = 1; turn <= 2; ++turn)
						{
							const int a = i + strides[axis];
							const int b = a + strides[(axis + turn) % 3];
							input.Elements.push_back({{i, a, b, i + 1 + row + layer}, 0});
						}
					}
				}
			}
		}
		// Hold one interior node so unequal left and right surface contacts do not drift the bunny.
		input.PinnedVertices.push_back(2 + row + layer);
		input.Materials.front().YoungModulus = m_PressYoungModulus;
		input.Materials.front().PoissonRatio = 0.41;
		input.Materials.front().Density = 140;
		DeformableBodySettings settings;
		settings.Gravity = Vector3::Zero();
		settings.Damping = m_PressDamping;
		settings.Substeps = 2;
		settings.SolverIterations = 5;
		settings.Collision.RigidCollision = true;
		try
		{
			m_PressBunny = m_World->CreateDeformableBody(TetrahedralAsset::Prepare(input), settings);
		}
		catch (const std::exception& error)
		{
			if (errorMessage)
			{
				*errorMessage = meshPath + ": " + error.what();
			}
			return false;
		}
		SceneObjectInstance object;
		object.Id = "elastic_bunny";
		object.GeometryPtr = m_PressBunny->GetRenderGeometry();
		object.Color = Vector4(0.16f, 0.58f, 0.57f, 1);
		m_Objects.push_back(object);

		// Press the torso while leaving the upper silhouette free to bend and recover.
		const Vector3 plateHalfExtent(0.10f, 0.20f * size.y, 0.80f * size.z);
		const float plateHeight = plateHalfExtent.y;
		const float contactGap = settings.ParticleRadius + 0.04f;
		m_PressMaxTravel = size.x * 0.5f + contactGap;
		for (int side = 0; side < 2; ++side)
		{
			const float face = side == 0 ? surface.Min.x - contactGap : surface.Max.x + contactGap;
			const float centerX = face + (side == 0 ? -plateHalfExtent.x : plateHalfExtent.x);
			m_PressPlateCenters[side] = Vector3(centerX, plateHeight, surface.GetCenter().z);
			Geometry* plate = GeometryFactory::CreateOBB(m_PressPlateCenters[side], plateHalfExtent);
			RigidBodyParam parameters;
			parameters.rigidType = RigidType::Kinematic;
			m_PressPlates[side] = m_World->CreateRigidBody(plate, parameters)->CastKinematic();
			SceneObjectInstance plateObject;
			plateObject.Id = side == 0 ? "left_press_plate" : "right_press_plate";
			plateObject.GeometryPtr = plate;
			plateObject.Color = Vector4(0.58f, 0.36f, 0.82f, 1);
			m_Objects.push_back(plateObject);
			CreateBunnyPressModel(side, plateHalfExtent);
		}
		SyncRopeSurfaces();
		TouchRenderRevision();
		return true;
	}

	void SceneWorld::AddBunnyPressModelPart(int side, const char* name, Geometry* shape, const Vector4& color)
	{
		// Model parts never enter the physics world or change the original press contacts.
		shape->SetSimulationEnabled(false);
		shape->SetQueryEnabled(false);
		shape->SetPosition(m_PressPlateCenters[side] + shape->GetPosition());
		SceneObjectInstance object;
		object.Id = std::string(side == 0 ? "left_press_" : "right_press_") + name;
		object.GeometryPtr = shape;
		object.Color = color;
		m_Objects.push_back(object);
		m_PressModelParts.emplace_back(shape);
	}

	void SceneWorld::CreateBunnyPressModel(int side, const Vector3& plateHalfExtent)
	{
		// Turn demo 2's spring machine sideways; the original plate remains its moving mass.
		const float direction = side == 0 ? 1.0f : -1.0f;
		const float scale = plateHalfExtent.y / 1.4f;
		const float length = 3.1f * scale;
		const Vector3 rear(-direction * length, 0, 0);
		const Vector4 purple(0.58f, 0.36f, 0.82f, 1);
		const Vector4 baseColor(0.23f, 0.29f, 0.35f, 1);

		AddBunnyPressModelPart(side, "spring_base",
			GeometryFactory::CreateOBB(Vector3(rear.x * 0.5f, -plateHalfExtent.y + 0.1f * scale, 0),
				Vector3(length * 0.5f + 0.2f * scale, 0.1f * scale, plateHalfExtent.z)), baseColor);
		AddBunnyPressModelPart(side, "spring_top",
			GeometryFactory::CreateOBB(rear,
				Vector3(0.18f * scale, plateHalfExtent.y, plateHalfExtent.z)), purple);

		// Reuse demo 2's eight-turn coil; guides telescope without protruding past the press face.
		const char* names[] = {"spring", "spring_rail_front", "spring_rail_back"};
		for (int part = 0; part < 3; ++part)
		{
			const float z = part == 0 ? 0 : (part == 1 ? -1.0f : 1.0f) * plateHalfExtent.z * (1.2f / 1.4f);
			RopeSurfaceState spring;
			spring.SpringBodyB = m_PressPlates[side];
			spring.SpringAnchorA = m_PressPlateCenters[side] + rear + Vector3(direction * 0.18f * scale, 0, z);
			spring.SpringAnchorB = Vector3(-direction * plateHalfExtent.x, 0, z);
			spring.SpringRadius = part == 0 ? 0.38f * 2.0f * scale : 0;
			spring.Radius = (part == 0 ? 0.07f * 2.0f : 0.1f) * scale;
			spring.SpringTurns = part == 0 ? 8 : 0;
			spring.Surface.reset(GeometryFactory::CreateTriangleMesh());
			spring.Surface->SetSimulationEnabled(false);
			spring.Surface->SetQueryEnabled(false);
			SceneObjectInstance object;
			object.Id = std::string(side == 0 ? "left_press_" : "right_press_") + names[part];
			object.GeometryPtr = spring.Surface.get();
			object.Color = purple;
			m_Objects.push_back(object);
			m_RopeSurfaces.push_back(std::move(spring));
		}
	}

	bool SceneWorld::ApplyBunnyPressSettings(float youngModulus, float damping, float travel, float frequency)
	{
		if (!m_PressBunny || !std::isfinite(youngModulus) || !std::isfinite(damping)
			|| !std::isfinite(travel) || !std::isfinite(frequency) || youngModulus < 6000 || youngModulus > 46000
			|| damping < 0 || damping > 20 || travel < 0 || travel > 1
			|| frequency < 0 || frequency > 5)
		{
			return false;
		}
		TetrahedralMaterial material = m_PressBunny->GetMaterials().front();
		material.YoungModulus = youngModulus;
		if (youngModulus != m_PressYoungModulus)
		{
			m_PressBunny->SetMaterial(0, material);
		}
		if (damping != m_PressDamping)
		{
			m_PressBunny->SetDamping(damping);
		}
		m_PressYoungModulus = youngModulus;
		m_PressDamping = damping;
		m_PressTravel = travel;
		m_PressFrequency = frequency;
		return true;
	}

	void SceneWorld::UpdateBunnyPress(float dt)
	{
		if (!m_PressBunny)
		{
			return;
		}
		const std::vector<DeformableBody*>& bodies = m_World->GetDeformableBodies();
		if (std::find(bodies.begin(), bodies.end(), m_PressBunny) == bodies.end())
		{
			m_PressBunny = nullptr;
			return;
		}
		const float limit = m_PressTravel * m_PressMaxTravel;
		if (m_PressFrequency > 0)
		{
			m_PressPhase = std::fmod(m_PressPhase + 2.0f * m_PressFrequency * dt, 2.0f);
		}
		const float offset = limit * (m_PressPhase <= 1.0f ? m_PressPhase : 2.0f - m_PressPhase);
		for (int side = 0; side < 2; ++side)
		{
			const float direction = side == 0 ? 1.0f : -1.0f;
			m_PressPlates[side]->SetPosition(m_PressPlateCenters[side] + Vector3(direction * offset, 0, 0));
		}
	}
}
