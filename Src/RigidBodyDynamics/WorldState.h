#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <memory>
#include <tuple>
#include <utility>
#include <vector>

namespace Riemann
{
	class Geometry;
	class PhysicsWorld;

	// Frame-boundary values are bound to their owners in this world. Copy all
	// saved storage before committing a restore so a checkpoint can be reused.
	class PhysicsStateRecorder
	{
	public:
		template<typename... T>
		void Save(T&... fields)
		{
			m_Apply.emplace_back([targets = std::tie(fields...), values = std::make_tuple(fields...)]() mutable
			{
				targets = std::move(values);
			});
		}

		// Store a value representation for components whose live storage owns pointers.
		template<typename T, typename Apply>
		void SaveValue(T value, Apply restore)
		{
			m_Apply.emplace_back([value = std::move(value), restore]() mutable
			{
				restore(std::move(value));
			});
		}

		// These lists own non-null, concrete elements without external references
		// to their addresses. Construct replacement ownership before swapping.
		template<typename T>
		void SaveObjects(std::vector<std::unique_ptr<T>>& objects)
		{
			std::vector<T> values;
			values.reserve(objects.size());
			for (const std::unique_ptr<T>& object : objects)
			{
				values.emplace_back(*object);
			}
			SaveValue(std::move(values), [&objects](std::vector<T> saved)
			{
				std::vector<std::unique_ptr<T>> restored;
				restored.reserve(saved.size());
				for (T& value : saved)
				{
					restored.emplace_back(std::make_unique<T>(std::move(value)));
				}
				objects.swap(restored);
			});
		}

		template<typename T>
		void RequireUnchanged(const T& field)
		{
			m_Checks.emplace_back([&field, saved = field]() { return field == saved; });
		}
		// Include an application-owned shape that can move to a rigid body between
		// frames. Enroll the same ownership slot even when the world holds its shape.
		// The slot must outlive attempts to restore this checkpoint.
		void SaveShapeOwner(std::unique_ptr<Geometry>& owner)
		{
			if (std::find(m_ShapeOwners.begin(), m_ShapeOwners.end(), &owner) == m_ShapeOwners.end())
			{
				m_ShapeOwners.push_back(&owner);
			}
		}
		void AfterRestore(std::function<void()> rebuild)
		{
			m_Rebuild.push_back(std::move(rebuild));
		}

	private:
		friend class PhysicsWorld;
		std::vector<std::unique_ptr<Geometry>*> m_ShapeOwners;
		std::vector<std::function<bool()>> m_Checks;
		std::vector<std::function<void()>> m_Apply;
		std::vector<std::function<void()>> m_Rebuild;
	};

	class PhysicsWorldState
	{
	public:
		uint64_t GetTick() const { return m_Tick; }

	private:
		friend class PhysicsWorld;
		std::weak_ptr<const uint8_t> m_Owner;
		uint64_t m_Tick = 0;
		PhysicsStateRecorder m_Records;
	};
}
