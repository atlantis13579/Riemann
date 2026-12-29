#include "../RigidBodyDynamics/WorldState.h"
#include "PhaseChangeMPM.h"
#include "PhaseChangeGPUBackend.h"
#include "../CollisionPrimitive/StaticMesh.h"
#include "../Geometry/SignedDistanceField.h"
#include "../Fluid/MarchingCubes.h"
#include <algorithm>
#include <cmath>

namespace Riemann
{
	namespace
	{
		template<typename Visit>
		void Stencil(const MPM::Vector& p, const Vector3& origin, const Vector3i& size, float inverseSpacing, const Visit& visit)
		{
			const MPM::Vector q((p.x - origin.x) * inverseSpacing, (p.y - origin.y) * inverseSpacing, (p.z - origin.z) * inverseSpacing);
			const int x = static_cast<int>(std::floor(q.x - 0.5f));
			const int y = static_cast<int>(std::floor(q.y - 0.5f));
			const int z = static_cast<int>(std::floor(q.z - 0.5f));
			const MPM::Vector f(q.x - x, q.y - y, q.z - z);
			for (int k = 0; k < 3; ++k)
			{
				for (int j = 0; j < 3; ++j)
				{
					for (int i = 0; i < 3; ++i)
					{
						const int index = x + i + size.x * (y + j + size.y * (z + k));
						const float w = MPM::Weight(i, f.x) * MPM::Weight(j, f.y) * MPM::Weight(k, f.z);
						visit(index, w, MPM::Vector(i - f.x, j - f.y, k - f.z) / inverseSpacing);
					}
				}
			}
		}
	}

	bool PhaseChangeMPM::Initialize(const StaticMesh& mesh, float dropHeight, float ground, float cellSize)
	{
		if (!mesh.NumVertices || !mesh.NumTriangles || !std::isfinite(dropHeight) || dropHeight < 0 ||
			dropHeight > 5 || !std::isfinite(ground) || !std::isfinite(cellSize) || cellSize < 0.02f || cellSize > 0.16f)
		{
			return false;
		}
		const float Dx = cellSize, InvDx = 1.0f / Dx, Spacing = Dx * 0.625f;
		const Box3 bounds(mesh.Vertices, mesh.NumVertices);
		const float diameter = bounds.MaxDim();
		if (!(diameter > 0) || !std::isfinite(diameter))
		{
			return false;
		}
		const Vector3 bottom(bounds.GetCenter().x, bounds.Min.y, bounds.GetCenter().z);
		const float scale = 1.25f / diameter;
		std::vector<Vector3> vertices;
		vertices.reserve(mesh.NumVertices);
		for (uint32_t i = 0; i < mesh.NumVertices; ++i)
		{
			vertices.push_back((mesh.Vertices[i] - bottom) * scale + Vector3(0, ground + dropHeight, 0));
		}
		std::vector<uint32_t> indices(size_t(mesh.NumTriangles) * 3);
		for (uint32_t i = 0; i < mesh.NumTriangles; ++i)
		{
			mesh.GetVertIndices(i, indices[3 * i], indices[3 * i + 1], indices[3 * i + 2]);
		}
		SignedDistanceFieldBuildOptions options;
		options.VoxelSize = Spacing;
		options.PaddingCells = 1;
		SignedDistanceField3 field;
		if (!SignedDistanceField3::BuildFromTriangleSoup(vertices.data(), mesh.NumVertices, indices.data(), mesh.NumTriangles, field, options))
		{
			return false;
		}
		std::vector<Particle> particles;
		for (int z = 0; z <= field.GetCellsZ(); ++z)
		{
			for (int y = 0; y <= field.GetCellsY(); ++y)
			{
				for (int x = 0; x <= field.GetCellsX(); ++x)
				{
					if (field.At(x, y, z) < 0)
					{
						const Vector3 position = field.GridPointToWorld(x, y, z);
						Particle p;
						p.Position = {position.x, position.y, position.z};
						particles.push_back(p);
					}
				}
			}
		}
		if (particles.empty())
		{
			return false;
		}

		float minParticleY = particles.front().Position.y;
		float maxParticleY = particles.front().Position.y;
		for (const Particle& p : particles)
		{
			minParticleY = std::min(minParticleY, p.Position.y);
			maxParticleY = std::max(maxParticleY, p.Position.y);
		}
		const float postImpactTopY = ground + 0.4f * Spacing + (maxParticleY - minParticleY);

		m_Ground = ground;
		m_CellSize = cellSize;
		m_Origin = Vector3(-2.2f, ground - 2 * Dx, -2.2f);
		const Vector3 high(2.2f, postImpactTopY + 6 * Dx, 2.2f);
		for (int a = 0; a < 3; ++a)
		{
			m_Size[a] = static_cast<int>(std::ceil((high[a] - m_Origin[a]) * InvDx)) + 1;
		}
		m_Grid.assign(static_cast<size_t>(m_Size.x) * m_Size.y * m_Size.z, Node());
		m_Particles.swap(particles);
		m_ActiveNodes.clear();
		m_Phase = Phase::Falling;
		m_LiquidFraction = 0;
		m_RestTime = 0;
		m_BackendError.clear();
		return true;
	}

	void PhaseChangeMPM::CaptureState(PhysicsStateRecorder& state)
	{
		state.Save(m_Particles, m_Phase, m_LiquidFraction, m_RestTime, m_Origin, m_Size, m_Ground, m_Material,
			m_Backend, m_GPU, m_BackendError, m_CellSize);
		state.AfterRestore([this]()
		{
			// Particle-to-grid transfer starts each substep on an empty lattice.
			m_Grid.assign(static_cast<size_t>(m_Size.x) * m_Size.y * m_Size.z, Node());
			m_ActiveNodes.clear();
		});
	}

	void PhaseChangeMPM::Step(float dt)
	{
		if (!(dt > 0) || !std::isfinite(dt) || m_Particles.empty() || IsSettled())
		{
			return;
		}
		float remainingDt = dt;
		if (m_Phase == Phase::Falling)
		{
			remainingDt = AdvanceFall(remainingDt);
			if (remainingDt <= 0.0f)
			{
				return;
			}
		}
		const int steps = std::max(1, static_cast<int>(std::ceil(remainingDt / (0.0025f * std::min(1.0f, m_CellSize / 0.08f)))));
		const float stepDt = remainingDt / static_cast<float>(steps);
		if (m_GPU)
		{
			PhaseChangeGPUSettings settings;
			settings.Origin = {m_Origin.x, m_Origin.y, m_Origin.z};
			settings.Width = m_Size.x;
			settings.Height = m_Size.y;
			settings.Depth = m_Size.z;
			settings.Substeps = steps;
			settings.Ground = m_Ground;
			settings.Dt = stepDt;
			settings.CellSize = m_CellSize;
			settings.Phase = m_Phase;
			settings.Material = m_Material;
			if (m_GPU->Step(settings, m_Particles, m_BackendError))
			{
				float totalLiquid = 0.0f;
				float maxSpeedSquared = 0.0f;
				for (const Particle& p : m_Particles)
				{
					totalLiquid += m_Material.LiquidFraction(p.Enthalpy);
					maxSpeedSquared = std::max(maxSpeedSquared, p.Velocity.Dot(p.Velocity));
				}
				UpdatePhase(remainingDt, totalLiquid, maxSpeedSquared);
				return;
			}
			m_GPU.reset();
			m_Backend = PhaseChangeBackend::CPU;
		}
		for (int i = 0; i < steps && !IsSettled(); ++i)
		{
			Substep(stepDt);
		}
	}

	// The solid is in free fall until the first surface contact. An inelastic
	// impact removes its bulk normal momentum before the melting grid solve.
	float PhaseChangeMPM::AdvanceFall(float dt)
	{
		constexpr float gravity = 9.81f;
		const float Spacing = m_CellSize * 0.625f;
		const float floor = m_Ground + 0.4f * Spacing;
		float bottom = m_Particles.front().Position.y;
		for (const Particle& p : m_Particles)
		{
			bottom = std::min(bottom, p.Position.y);
		}
		const float gap = std::max(0.0f, bottom - floor);
		const float speed = -m_Particles.front().Velocity.y;
		const float travel = dt * (speed + 0.5f * gravity * dt);
		if (travel < gap)
		{
			for (Particle& p : m_Particles)
			{
				p.Position.y -= travel;
				p.Velocity.y = -(speed + gravity * dt);
			}
			return 0;
		}

		const float timeToHit = gap > 0 ? 2 * gap / (speed + std::sqrt(speed * speed + 2 * gravity * gap)) : 0;
		for (Particle& p : m_Particles)
		{
			p.Position.y -= gap;
			p.Velocity.y = 0;
			// The warm floor transfers heat to a thin layer of wax on contact.
			const float depth = std::max(0.0f, p.Position.y - floor);
			const float contactHeat = std::exp(-depth / 0.10f);
			p.Enthalpy += contactHeat * (m_Material.MeltingPoint + 0.55f * m_Material.LatentHeat - p.Enthalpy);
		}
		m_Phase = Phase::Heating;
		return std::max(0.0f, dt - timeToHit);
	}

	void PhaseChangeMPM::Substep(float dt)
	{
		const float Dx = m_CellSize, InvDx = 1.0f / Dx, Spacing = Dx * 0.625f;
		if (m_Phase == Phase::Falling)
		{
			dt = AdvanceFall(dt);
			if (dt == 0)
			{
				return;
			}
		}
		if (m_GPU)
		{
			PhaseChangeGPUSettings settings;
			settings.Origin = {m_Origin.x, m_Origin.y, m_Origin.z};
			settings.Width = m_Size.x;
			settings.Height = m_Size.y;
			settings.Depth = m_Size.z;
			settings.Ground = m_Ground;
			settings.Dt = dt;
			settings.CellSize = m_CellSize;
			settings.Phase = m_Phase;
			settings.Material = m_Material;
			if (m_GPU->Step(settings, m_Particles, m_BackendError))
			{
				float totalLiquid = 0, maxSpeedSquared = 0;
				for (const Particle& p : m_Particles)
				{
					totalLiquid += m_Material.LiquidFraction(p.Enthalpy);
					maxSpeedSquared = std::max(maxSpeedSquared, p.Velocity.Dot(p.Velocity));
				}
				UpdatePhase(dt, totalLiquid, maxSpeedSquared);
				return;
			}
			// Failed GPU work never commits particles, so retry this substep on the CPU.
			m_GPU.reset();
			m_Backend = PhaseChangeBackend::CPU;
		}
		using namespace MPM;
		const Matrix identity = Matrix::Identity();
		for (int index : m_ActiveNodes)
		{
			m_Grid[index] = Node();
		}
		m_ActiveNodes.clear();
		for (const Particle& p : m_Particles)
		{
			const float solid = 1 - m_Material.LiquidFraction(p.Enthalpy);
			const float j = p.Deformation.Determinant();
			const Matrix b = p.Deformation * p.Deformation.Transpose();
			const float mean = (b(0, 0) + b(1, 1) + b(2, 2)) / 3;
			const Matrix stress = (b - identity * mean) * (220 * solid * solid)
				+ identity * (350 * (j - 1)) + (p.Affine + p.Affine.Transpose()) * 0.022f;
			const Matrix momentum = p.Affine - stress * (4 * dt * InvDx * InvDx);
			Stencil(p.Position, m_Origin, m_Size, InvDx, [&](int index, float w, Vector offset)
			{
				if (w <= 0)
				{
					return;
				}
				Node& n = m_Grid[index];
				if (n.Mass == 0)
				{
					m_ActiveNodes.push_back(index);
				}
				n.Mass += w;
				n.Enthalpy += w * p.Enthalpy;
				n.Velocity += (p.Velocity + momentum * offset) * w;
			});
		}
		for (int index : m_ActiveNodes)
		{
			Node& n = m_Grid[index];
			n.Velocity = n.Velocity / n.Mass;
			n.Enthalpy /= n.Mass;
		}
		const int slice = m_Size.x * m_Size.y;
		for (int index : m_ActiveNodes)
		{
			Node& n = m_Grid[index];
			const float t = m_Material.Temperature(n.Enthalpy);
			const int x = index % m_Size.x;
			const int y = (index / m_Size.x) % m_Size.y;
			const int z = index / slice;
			const int neighbors[] = {x + 1 < m_Size.x ? index + 1 : index,
				y + 1 < m_Size.y ? index + m_Size.x : index, z + 1 < m_Size.z ? index + slice : index};
			for (int next : neighbors)
			{
				Node& other = m_Grid[next];
				if (other.Mass > 0)
				{
					const float flow = dt * 1.8f * (0.08f * InvDx) * (0.08f * InvDx) * std::min(n.Mass, other.Mass) * (m_Material.Temperature(other.Enthalpy) - t);
					n.Heat += flow;
					other.Heat -= flow;
				}
			}
			const float height = std::max(0.0f, m_Origin.y + y * Dx - m_Ground);
			if (m_Phase == Phase::Heating)
			{
				// A basal heat pulse softens the feet and belly first.
				n.Heat += dt * n.Mass * 0.78f * std::exp(-height / 0.48f) * (1.65f - t);
			}
			else if (m_Phase == Phase::Cooling)
			{
				const float rate = 1.1f + 1.8f * std::exp(-height / 0.15f);
				n.Heat -= dt * n.Mass * rate * (t - 0.12f);
			}
			n.Velocity.y -= 9.81f * dt;
			if (height <= 0.6f * Dx)
			{
				n.Velocity.y = std::max(0.0f, n.Velocity.y);
				const float friction = std::exp(-dt * 18);
				n.Velocity.x *= friction;
				n.Velocity.z *= friction;
			}
		}
		float totalLiquid = 0, maxSpeedSquared = 0;
		for (Particle& p : m_Particles)
		{
			Vector v;
			Matrix c;
			float dh = 0;
			float minHeat = std::numeric_limits<float>::max(), maxHeat = std::numeric_limits<float>::lowest();
			Stencil(p.Position, m_Origin, m_Size, InvDx, [&](int index, float w, Vector offset)
			{
				const Node& n = m_Grid[index];
				if (n.Mass > 0)
				{
					v += n.Velocity * w;
					c = c + Outer(n.Velocity, offset) * (4 * InvDx * InvDx * w);
					const float delta = n.Heat / n.Mass;
					dh += w * delta;
					if (w > 0)
					{
						minHeat = std::min(minHeat, n.Enthalpy + delta);
						maxHeat = std::max(maxHeat, n.Enthalpy + delta);
					}
				}
			});
			// Preserve sub-grid contact heating while preventing overshoot beyond the local stencil bounds.
			const float loHeat = minHeat <= maxHeat ? std::min(p.Enthalpy, minHeat) : 0.0f;
			const float hiHeat = minHeat <= maxHeat ? std::max(p.Enthalpy, maxHeat) : 4.0f;
			p.Enthalpy = Clamp(p.Enthalpy + dh, std::max(0.0f, loHeat), hiHeat);
			p.Velocity = v;
			p.Affine = c;
			p.Deformation = (identity + c * dt) * p.Deformation;
			const float liquid = m_Material.LiquidFraction(p.Enthalpy);
			totalLiquid += liquid;
			if (liquid > 0)
			{
				// Liquid transports volume while relaxing elastic shear. Newly frozen material
				// therefore takes its current shape as its unloaded reference.
				const float dilation = std::cbrt(std::max(0.05f, p.Deformation.Determinant()));
				const float relax = 1 - std::exp(-90 * liquid * dt);
				const SVD svd = Decompose(p.Deformation);
				const Vector positiveStretch(
					std::max(0.05f, svd.Stretch.x),
					std::max(0.05f, svd.Stretch.y),
					std::max(0.05f, svd.Stretch.z));
				const Vector stretch = positiveStretch * (1 - relax) + Vector(dilation, dilation, dilation) * relax;
				const float correction = dilation / std::cbrt(std::max(1.0e-6f, stretch.x * stretch.y * stretch.z));
				p.Deformation = svd.U * Diagonal(stretch * correction) * svd.V.Transpose();
			}
			p.Position += v * dt;
			const float floor = m_Ground + Spacing * 0.4f;
			if (p.Position.y <= floor)
			{
				p.Position.y = floor;
				p.Velocity.y = std::max(0.0f, p.Velocity.y);
			}
			for (int a = 0; a < 3; ++a)
			{
				const float lo = m_Origin[a] + 1.5f * Dx;
				const float hi = m_Origin[a] + (m_Size[a] - 2.5f) * Dx;
				const float bounded = Clamp(p.Position[a], lo, hi);
				if (bounded != p.Position[a])
				{
					p.Position[a] = bounded;
					p.Velocity[a] = 0;
				}
			}
			maxSpeedSquared = std::max(maxSpeedSquared, p.Velocity.Dot(p.Velocity));
		}
		UpdatePhase(dt, totalLiquid, maxSpeedSquared);
	}

	void PhaseChangeMPM::UpdatePhase(float dt, float totalLiquid, float maxSpeedSquared)
	{
		m_LiquidFraction = totalLiquid / static_cast<float>(m_Particles.size());
		if (m_Phase == Phase::Heating && m_LiquidFraction >= 0.70f)
		{
			m_Phase = Phase::Cooling;
		}
		else if (m_Phase == Phase::Cooling)
		{
			m_RestTime = totalLiquid == 0 && maxSpeedSquared < 0.0009f ? m_RestTime + dt : 0;
			if (m_RestTime > 0.35f)
			{
				m_Phase = Phase::Settled;
			}
		}
	}

	bool PhaseChangeMPM::BuildSurface(FluidSurfaceMesh& mesh) const
	{
		const float Spacing = m_CellSize * 0.625f;
		if (m_Particles.empty())
		{
			return false;
		}
		Box3 bounds = Box3::Empty();
		for (const Particle& p : m_Particles)
		{
			bounds.Encapsulate(Vector3(p.Position.x, p.Position.y, p.Position.z));
		}
		// Reconstruct on a finer, world-aligned grid so the ears survive the transfer.
		Vector3 origin;
		Vector3i size;
		for (int axis = 0; axis < 3; ++axis)
		{
			origin[axis] = (std::floor(bounds.Min[axis] / Spacing) - 2) * Spacing;
			size[axis] = static_cast<int>(std::ceil((bounds.Max[axis] - origin[axis]) / Spacing)) + 3;
		}
		std::vector<float> density(static_cast<size_t>(size.x) * size.y * size.z, 0);
		for (const Particle& p : m_Particles)
		{
			Stencil(p.Position, origin, size, 1 / Spacing, [&](int index, float weight, MPM::Vector)
			{
				density[index] += weight;
			});
		}
		MarchingCubesInput input;
		input.Origin = origin;
		input.Resolution = size;
		input.Spacing = Vector3(Spacing);
		input.Values = density.data();
		input.ValueCount = density.size();
		input.IsoValue = 0.42f;
		input.HighValuesInside = true;
		if (!MarchingCubes::Extract(input, &mesh))
		{
			return false;
		}
		for (Vector3& p : mesh.Positions)
		{
			p.y = std::max(p.y, m_Ground);
		}
		return true;
	}
}
