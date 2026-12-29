
#include <algorithm>
#include <assert.h>
#include <cmath>
#include <stdexcept>
#include "DynamicAABBTree.h"
#include "GeometryQuery.h"
#include "GeometryObject.h"

namespace Riemann
{
namespace
{
	inline float ComputeBoxSurfaceArea(const Box3& box)
	{
		const Vector3 d = (box.Max - box.Min).Max(Vector3::Zero());
		return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
	}

	template <typename T, int Capacity = 256>
	struct DynamicTreeStack
	{
		T Fixed[Capacity];
		std::vector<T> Overflow;
		int Count = 0;

		bool Empty() const
		{
			return Count == 0;
		}

		void Push(const T& Item)
		{
			if (Count < Capacity)
			{
				Fixed[Count] = Item;
			}
			else
			{
				Overflow.push_back(Item);
			}
			++Count;
		}

		T Pop()
		{
			--Count;
			if (Count < Capacity)
			{
				return Fixed[Count];
			}
			const T item = Overflow.back();
			Overflow.pop_back();
			return item;
		}
	};
}

DynamicAABBTree::DynamicAABBTree(float Padding) : m_Padding(Padding)
{
	if (!std::isfinite(Padding) || Padding < 0.0f)
	{
		throw std::invalid_argument("Invalid dynamic tree padding");
	}
	Clear();
}

DynamicAABBTree::~DynamicAABBTree()
{
}

void DynamicAABBTree::Clear()
{
	m_root = -1;

	m_nodeCapacity = 16;
	m_nodeCount = 0;
	m_nodes.clear();
	m_nodes.resize(m_nodeCapacity);
	memset(&m_nodes[0], 0, m_nodeCapacity * sizeof(Node));

	for (int i = 0; i < m_nodeCapacity - 1; ++i)
	{
		m_nodes[i].next = i + 1;
		m_nodes[i].height = -1;
	}
	m_nodes[m_nodeCapacity - 1].next = -1;
	m_nodes[m_nodeCapacity - 1].height = -1;
	m_freeList = 0;
}

static bool RayIntersectGeometry(const Ray3& Ray, void* userData, const RayCastOption* Option, RayCastResult* Result, void* Context)
{
	(void)Context;
	Geometry* Geom = static_cast<Geometry*>(userData);
	if (Geom == nullptr)
	{
		return false;
	}

	RayCastResult localResult;
	if (Option->Type != RayCastOption::RAYCAST_PENETRATE)
	{
		localResult.hitTimeMin = std::min(Option->MaxDist, Result->hitTimeMin);
	}
	else
	{
		localResult.hitTimeMin = Option->MaxDist;
	}

	const bool hit = Geom->RayCast(Ray.Origin, Ray.Dir, Option, &localResult);
	Result->AddTestCount(localResult.hitTestCount);
	if (hit)
	{
		const float hitTime = (localResult.hitTime < FLT_MAX) ? localResult.hitTime : localResult.hitTimeMin;
		if (hitTime > Option->MaxDist)
		{
			return false;
		}

		Result->hit = true;
		Result->hitTime = hitTime;
		if (Option->Type == RayCastOption::RAYCAST_PENETRATE)
		{
			Result->hitGeometries.push_back(Geom);
		}

		if (hitTime < Result->hitTimeMin)
		{
			Result->hitTimeMin = hitTime;
			Result->hitPoint = localResult.hitPoint;
			Result->hitNormal = localResult.hitNormal;
			Result->hitFaceIndex = localResult.hitFaceIndex;
			Result->hitHandle = localResult.hitHandle;
			Result->hitGeom = Geom;
		}
		return true;
	}
	return false;
}

bool DynamicAABBTree::RayCast(const Ray3& Ray, const RayCastOption* Option, RayCastResult *Result) const
{
	return RayCast(Ray, Option, Result, RayIntersectGeometry, nullptr);
}

bool DynamicAABBTree::RayCast(const Ray3& Ray, const RayCastOption* Option, RayCastResult *Result, DynamicRayCastCallback Callback, void* Context) const
{
	Result->Reset();
	
	if (m_root == -1)
	{
		return false;
	}

	float t1, t2;
	const Node* p = &m_nodes[m_root];
	if (p == nullptr || !Ray.IntersectAABB(p->aabb.Min, p->aabb.Max, &t1) || t1 > Option->MaxDist)
	{
		return false;
	}

	DynamicTreeStack<int, 256> stack;
	stack.Push(m_root);

	while (!stack.Empty())
	{
		p = &m_nodes[stack.Pop()];
		while (p)
		{
			if (p->IsLeaf())
			{
				if (Callback && Callback(Ray, p->userData, Option, Result, Context))
				{
					if (Option->Type == RayCastOption::RAYCAST_ANY)
					{
						Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
						return true;
					}
				}
				break;
			}

			assert(p->child1 != -1 && p->child2 != -1);
			const Node* child1 = &m_nodes[p->child1];
			const Node* child2 = &m_nodes[p->child2];

			Result->AddTestCount(2);

			bool hit1 = Ray.IntersectAABB(child1->aabb.Min, child1->aabb.Max, &t1);
			bool hit2 = Ray.IntersectAABB(child2->aabb.Min, child2->aabb.Max, &t2);

			if (Option->Type != RayCastOption::RAYCAST_PENETRATE)
			{
				hit1 = hit1 && t1 <= Result->hitTimeMin && t1 <= Option->MaxDist;
				hit2 = hit2 && t2 <= Result->hitTimeMin && t2 <= Option->MaxDist;
			}
			
			if (hit1 && hit2)
			{
				if (t1 < t2)
				{
					stack.Push(p->child2);
					p = child1;
				}
				else
				{
					stack.Push(p->child1);
					p = child2;
				}
				continue;
			}
			else if (hit1)
			{
				p = child1;
				continue;
			}
			else if (hit2)
			{
				p = child2;
				continue;
			}

			break;
		}

	}

	if (Result->hit || Result->hitGeometries.size() > 0)
	{
		Result->hitPoint = Ray.PointAt(Result->hitTimeMin);
		return true;
	}
	return false;
}

static bool OverlapGeometry(const Geometry *intersect_geometry, void* userData, const IntersectOption* Option, IntersectResult* Result, void* Context)
{
	(void)Context;
	Geometry *candidate = static_cast<Geometry*>(userData);

	if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, candidate->GetFilterData()))
	{
		return false;
	}
	
	Result->AddTestCount(1);
	
	bool overlap = intersect_geometry->Intersect(candidate);
	if (overlap)
	{
		Result->overlaps = true;
		if (Result->overlapGeoms.size() < Option->maxOverlaps)
		{
			Result->overlapGeoms.push_back(candidate);
		}

		if (Result->overlapGeoms.size() >= Option->maxOverlaps)
		{
			return true;
		}
	}
	return Result->overlaps;
}

bool DynamicAABBTree::Intersect(const Geometry *intersect_geometry, const IntersectOption* Option, IntersectResult *Result) const
{
	return Intersect(intersect_geometry, Option, Result, OverlapGeometry, nullptr);
}

bool DynamicAABBTree::Intersect(const Geometry *intersect_geometry, const IntersectOption* Option, IntersectResult *Result, DynamicIntersectCallback Callback, void* Context) const
{
	Result->overlaps = false;
	Result->overlapGeoms.clear();
	
	if (m_root == -1)
	{
		return false;
	}

	const Box3 &aabb = intersect_geometry->GetBounds();
	const Node* p = &m_nodes[m_root];
	if (p == nullptr || !aabb.Intersect(p->aabb.Min, p->aabb.Max))
	{
		return false;
	}

	DynamicTreeStack<int, 256> stack;
	stack.Push(m_root);

	while (!stack.Empty())
	{
		p = &m_nodes[stack.Pop()];
		while (p)
		{
			if (p->IsLeaf())
			{
				bool overlap = Callback && Callback(intersect_geometry, p->userData, Option, Result, Context);
				if (overlap)
				{
					if (Result->overlapGeoms.size() >= Option->maxOverlaps)
					{
						return true;
					}
				}
				break;
			}

			assert(p->child1 != -1 && p->child2 != -1);
			const Node* child1 = &m_nodes[p->child1];
			const Node* child2 = &m_nodes[p->child2];

			bool intersect1 = aabb.Intersect(child1->aabb.Min, child1->aabb.Max);
			bool intersect2 = aabb.Intersect(child2->aabb.Min, child2->aabb.Max);

			Result->AddTestCount(2);
			
			if (intersect1 && intersect2)
			{
				stack.Push(p->child2);
				p = child1;
				continue;
			}
			else if (intersect1)
			{
				p = child1;
				continue;
			}
			else if (intersect2)
			{
				p = child2;
				continue;
			}

			break;
		}

	}

	return Result->overlaps;
}

static bool SweepGeometry(const Geometry *sweep_geometry, const Vector3& Direction, void* userData, const SweepOption* Option, SweepResult* Result, void* Context)
{
	(void)Context;
	Geometry* canditate = static_cast<Geometry*>(userData);
	if (canditate == nullptr)
	{
		return false;
	}

	if (Option->Filter && !Option->Filter->IsCollidable(Option->FilterData, canditate->GetFilterData()))
	{
		return false;
	}

	float t = FLT_MAX;
	Vector3 position = Vector3::Zero();
	Vector3 normal = Vector3::Zero();
	bool hit = sweep_geometry->Sweep(Direction, canditate, &position, &normal, &t);
	if (hit && t <= Option->MaxDist)
	{
		Result->hit = true;
		Result->hitTime = t;
		if (Option->Type == SweepOption::SWEEP_PENETRATE)
		{
			Result->hitGeometries.push_back(canditate);
		}

		if (t < Result->hitTimeMin)
		{
			Result->hitTimeMin = t;
			Result->hitNormal = normal;
			Result->hitPosition = position;
			Result->hitGeom = canditate;
		}
		return true;
	}
	return false;
}

bool DynamicAABBTree::Sweep(const Geometry *sweep_geometry, const Vector3& Direction, const SweepOption* Option, SweepResult *Result) const
{
	return Sweep(sweep_geometry, Direction, Option, Result, SweepGeometry, nullptr);
}

bool DynamicAABBTree::Sweep(const Geometry *sweep_geometry, const Vector3& Direction, const SweepOption* Option, SweepResult *Result, DynamicSweepCallback Callback, void* Context) const
{
	Result->Reset();
	
	if (m_root == -1)
	{
		return false;
	}

	float t1, t2;
	const Node* p = &m_nodes[m_root];
	if (p == nullptr || !sweep_geometry->SweepTestFast(Direction, p->aabb.Min, p->aabb.Max, &t1))
	{
		return false;
	}
	if (Option->Type != SweepOption::SWEEP_PENETRATE && t1 > Option->MaxDist)
	{
		return false;
	}

	DynamicTreeStack<int, 256> stack;
	stack.Push(m_root);

	while (!stack.Empty())
	{
		p = &m_nodes[stack.Pop()];
		while (p)
		{
			if (p->IsLeaf())
			{
				if (Callback && Callback(sweep_geometry, Direction, p->userData, Option, Result, Context))
				{
					if (Option->Type == SweepOption::SWEEP_ANY)
					{
						return true;
					}
				}
				break;
			}

			assert(p->child1 != -1 && p->child2 != -1);
			const Node* child1 = &m_nodes[p->child1];
			const Node* child2 = &m_nodes[p->child2];

			Result->AddTestCount(2);

			bool hit1 = sweep_geometry->SweepTestFast(Direction, child1->aabb.Min, child1->aabb.Max, &t1);
			bool hit2 = sweep_geometry->SweepTestFast(Direction, child2->aabb.Min, child2->aabb.Max, &t2);

			if (Option->Type != SweepOption::SWEEP_PENETRATE)
			{
				hit1 = hit1 && t1 <= Result->hitTimeMin && t1 <= Option->MaxDist;
				hit2 = hit2 && t2 <= Result->hitTimeMin && t2 <= Option->MaxDist;
			}
			
			if (hit1 && hit2)
			{
				if (t1 < t2)
				{
					stack.Push(p->child2);
					p = child1;
				}
				else
				{
					stack.Push(p->child1);
					p = child2;
				}
				continue;
			}

			if (hit1)
			{
				p = child1;
				continue;
			}

			if (hit2)
			{
				p = child2;
				continue;
			}

			break;
		}

	}

	if (Result->hit || Result->hitGeometries.size() > 0)
	{
		return true;
	}
	return false;
}

bool DynamicAABBTree::Query(const Box3& aabb, std::vector<void*> *Result) const
{
	Result->clear();
	
	if (m_root == -1)
	{
		return false;
	}

	const Node* p = &m_nodes[m_root];
	if (p == nullptr || !aabb.Intersect(p->aabb.Min, p->aabb.Max))
	{
		return false;
	}

	DynamicTreeStack<int, 256> stack;
	stack.Push(m_root);

	while (!stack.Empty())
	{
		int Id = stack.Pop();
		p = &m_nodes[Id];
		while (p)
		{
			if (p->IsLeaf())
			{
				Result->push_back(p->userData);
				break;
			}

			assert(p->child1 != -1 && p->child2 != -1);
			const Node* child1 = &m_nodes[p->child1];
			const Node* child2 = &m_nodes[p->child2];

			bool intersect1 = aabb.Intersect(child1->aabb.Min, child1->aabb.Max);
			bool intersect2 = aabb.Intersect(child2->aabb.Min, child2->aabb.Max);

			if (intersect1 && intersect2)
			{
				stack.Push(p->child2);
				p = child1;
				continue;
			}
			
			if (intersect1)
			{
				p = child1;
				continue;
			}
			
			if (intersect2)
			{
				p = child2;
				continue;
			}

			break;
		}

	}

	return !Result->empty();
}

void DynamicAABBTree::CollectAABBs(std::vector<Box3>* aabbs) const
{
	if (aabbs == nullptr || m_root == -1)
	{
		return;
	}

	std::vector<int> stack;
	stack.reserve(static_cast<size_t>(m_nodeCount));
	stack.push_back(m_root);

	while (!stack.empty())
	{
		const int nodeId = stack.back();
		stack.pop_back();
		if (nodeId < 0 || nodeId >= m_nodeCapacity)
		{
			continue;
		}

		const Node& node = m_nodes[nodeId];
		if (node.height < 0)
		{
			continue;
		}

		aabbs->push_back(node.aabb);
		if (!node.IsLeaf())
		{
			stack.push_back(node.child1);
			stack.push_back(node.child2);
		}
	}
}

int DynamicAABBTree::Add(const Box3& aabb, void* userData)
{
	int nodeId = AllocNode();

	Vector3 thickness(m_Padding);
	m_nodes[nodeId].aabb.Min = aabb.Min - thickness;
	m_nodes[nodeId].aabb.Max = aabb.Max + thickness;
	m_nodes[nodeId].userData = userData;
	m_nodes[nodeId].height = 0;
	m_nodes[nodeId].moved = true;

	InsertLeaf(nodeId);

	return nodeId;
}

void DynamicAABBTree::Remove(int nodeId)
{
	assert(0 <= nodeId && nodeId < m_nodeCapacity);
	assert(m_nodes[nodeId].IsLeaf());

	RemoveLeaf(nodeId);
	FreeNode(nodeId);
}

bool DynamicAABBTree::Update(int nodeId, const Box3& aabb, const Vector3& displacement)
{
	assert(0 <= nodeId && nodeId < m_nodeCapacity);
	assert(m_nodes[nodeId].IsLeaf());

	Vector3 thickness(m_Padding);
	Box3 newAABB(aabb.Min - thickness, aabb.Max + thickness);

	// Predict AABB movement
	Vector3 dir = kAABBFattenScale * displacement;

	if (dir.x < 0.0f)
	{
		newAABB.Min.x += dir.x;
	}
	else
	{
		newAABB.Max.x += dir.x;
	}

	if (dir.y < 0.0f)
	{
		newAABB.Min.y += dir.y;
	}
	else
	{
		newAABB.Max.y += dir.y;
	}
	
	if (dir.z < 0.0f)
	{
		newAABB.Min.z += dir.z;
	}
	else
	{
		newAABB.Max.z += dir.z;
	}

	const Box3& treeAABB = m_nodes[nodeId].aabb;
	if (treeAABB.IsInside(aabb))
	{
		Box3 largeAABB(newAABB.Min - kAABBFattenScale * thickness, newAABB.Max + kAABBFattenScale * thickness);
		if (largeAABB.IsInside(treeAABB))
		{
			// The large AABB contains the object AABB, no tree update needed.
			return false;
		}
	}

	RemoveLeaf(nodeId);

	m_nodes[nodeId].aabb = newAABB;

	InsertLeaf(nodeId);

	m_nodes[nodeId].moved = true;

	return true;
}

bool DynamicAABBTree::Widen(int nodeId, const Box3& aabb)
{
	assert(0 <= nodeId && nodeId < m_nodeCapacity);
	assert(m_nodes[nodeId].IsLeaf());

	const Box3& treeAABB = m_nodes[nodeId].aabb;
	if (treeAABB.IsInside(aabb))
	{
		return false;
	}

	Vector3 thickness(m_Padding);
	Box3 newAABB(aabb.Min - thickness, aabb.Max + thickness);
	newAABB = Box3(treeAABB, newAABB);

	m_nodes[nodeId].aabb = newAABB;
	m_nodes[nodeId].moved = true;

	int parent = m_nodes[nodeId].parent;
	while (parent != -1)
	{
		const int child1 = m_nodes[parent].child1;
		const int child2 = m_nodes[parent].child2;
		const Box3 merged(m_nodes[child1].aabb, m_nodes[child2].aabb);
		if (m_nodes[parent].aabb == merged)
		{
			break;
		}

		m_nodes[parent].aabb = merged;
		parent = m_nodes[parent].parent;
	}

	return true;
}

int DynamicAABBTree::RebuildRecursive(int* leafIds, int count)
{
	assert(count > 0);
	if (count == 1)
	{
		const int leafId = leafIds[0];
		m_nodes[leafId].parent = -1;
		m_nodes[leafId].child1 = -1;
		m_nodes[leafId].child2 = -1;
		m_nodes[leafId].height = 0;
		return leafId;
	}

	if (count == 2)
	{
		const int leftId = leafIds[0];
		const int rightId = leafIds[1];
		const int parentIndex = AllocNode();

		m_nodes[leftId].parent = parentIndex;
		m_nodes[leftId].height = 0;
		m_nodes[rightId].parent = parentIndex;
		m_nodes[rightId].height = 0;

		Node& parent = m_nodes[parentIndex];
		parent.child1 = leftId;
		parent.child2 = rightId;
		parent.height = 1;
		parent.aabb = Box3(m_nodes[leftId].aabb, m_nodes[rightId].aabb);
		parent.parent = -1;
		return parentIndex;
	}

	Box3 centroidBounds = Box3::Empty();
	for (int i = 0; i < count; ++i)
	{
		centroidBounds.Encapsulate(m_nodes[leafIds[i]].aabb.GetCenter());
	}

	const Vector3 span = centroidBounds.Max - centroidBounds.Min;
	const int axis = span.LargestAxis();
	const int mid = count / 2;
	const std::vector<Node>& nodesRef = m_nodes;

	std::nth_element(
		leafIds,
		leafIds + mid,
		leafIds + count,
		[&nodesRef, axis](int lhs, int rhs)
		{
			const float cl = nodesRef[lhs].aabb.GetCenter()[axis];
			const float cr = nodesRef[rhs].aabb.GetCenter()[axis];
			if (cl != cr)
			{
				return cl < cr;
			}
			return lhs < rhs;
		});

	const int leftId = RebuildRecursive(leafIds, mid);
	const int rightId = RebuildRecursive(leafIds + mid, count - mid);
	const int parentIndex = AllocNode();

	m_nodes[leftId].parent = parentIndex;
	m_nodes[rightId].parent = parentIndex;

	Node& parent = m_nodes[parentIndex];
	parent.child1 = leftId;
	parent.child2 = rightId;
	parent.height = 1 + std::max(m_nodes[leftId].height, m_nodes[rightId].height);
	parent.aabb = Box3(m_nodes[leftId].aabb, m_nodes[rightId].aabb);
	parent.parent = -1;
	return parentIndex;
}

void DynamicAABBTree::Rebuild()
{
	if (m_nodeCount == 0 || m_root == -1)
	{
		m_root = -1;
		return;
	}

	std::vector<int> leaves;
	leaves.reserve(static_cast<size_t>(m_nodeCount));

	for (int i = 0; i < m_nodeCapacity; ++i)
	{
		if (m_nodes[i].height < 0)
		{
			continue;
		}

		if (m_nodes[i].IsLeaf())
		{
			m_nodes[i].parent = -1;
			m_nodes[i].height = 0;
			leaves.push_back(i);
		}
		else
		{
			FreeNode(i);
		}
	}

	if (leaves.empty())
	{
		m_root = -1;
		return;
	}

	m_root = RebuildRecursive(leaves.data(), static_cast<int>(leaves.size()));
	m_nodes[m_root].parent = -1;

	assert(Validate());
}

bool DynamicAABBTree::Validate() const
{
	if (!ValidateRecursive(m_root))
		return false;
	
	if (!ValidateAABBs(m_root))
		return false;

	int freeCount = 0;
	int freeIndex = m_freeList;
	while (freeIndex != -1)
	{
		if (!(0 <= freeIndex && freeIndex < m_nodeCapacity))
			return false;
		freeIndex = m_nodes[freeIndex].next;
		++freeCount;
	}

	if (GetHeight() != ComputeHeight())
		return false;
	if (m_nodeCount + freeCount != m_nodeCapacity)
		return false;
	return true;
}

int DynamicAABBTree::AllocNode()
{
	if (m_freeList == -1)
	{
		assert(m_nodeCount == m_nodeCapacity);

		m_nodeCapacity *= 2;
		m_nodes.resize(m_nodeCapacity);
		for (int i = m_nodeCount; i < m_nodeCapacity - 1; ++i)
		{
			m_nodes[i].next = i + 1;
			m_nodes[i].height = -1;
		}
		m_nodes[m_nodeCapacity-1].next = -1;
		m_nodes[m_nodeCapacity-1].height = -1;
		m_freeList = m_nodeCount;
	}

	int nodeId = m_freeList;
	m_freeList = m_nodes[nodeId].next;
	m_nodes[nodeId].parent = -1;
	m_nodes[nodeId].child1 = -1;
	m_nodes[nodeId].child2 = -1;
	m_nodes[nodeId].height = 0;
	m_nodes[nodeId].userData = nullptr;
	m_nodes[nodeId].moved = false;
	++m_nodeCount;
	return nodeId;
}

void DynamicAABBTree::FreeNode(int nodeId)
{
	assert(0 <= nodeId && nodeId < m_nodeCapacity);
	assert(0 < m_nodeCount);
	m_nodes[nodeId].next = m_freeList;
	m_nodes[nodeId].height = -1;
	m_freeList = nodeId;
	--m_nodeCount;
}

void DynamicAABBTree::InsertLeaf(int leaf)
{
	if (m_root == -1)
	{
		m_root = leaf;
		m_nodes[m_root].parent = -1;
		return;
	}

	// Find the best sibling using surface area heuristic
	Box3 leafAABB = m_nodes[leaf].aabb;
	int nodeId = m_root;
	while (m_nodes[nodeId].IsLeaf() == false)
	{
		float area = ComputeBoxSurfaceArea(m_nodes[nodeId].aabb);
		Box3 mergedAABB = Box3(m_nodes[nodeId].aabb, leafAABB);
		float mergedArea = ComputeBoxSurfaceArea(mergedAABB);

		float cost = 2.0f * mergedArea;
		float inheritanceCost = 2.0f * (mergedArea - area);

		int child[2] = {m_nodes[nodeId].child1, m_nodes[nodeId].child2};
		float costChild[2];
		
		for (int k = 0; k < 2; ++k)
		{
			float ccost = 0.0f;
			int c = child[k];
			if (m_nodes[c].IsLeaf())
			{
				Box3 aabb = Box3(leafAABB, m_nodes[c].aabb);
				ccost = ComputeBoxSurfaceArea(aabb) + inheritanceCost;
			}
			else
			{
				Box3 aabb = Box3(leafAABB, m_nodes[c].aabb);
				float oldArea = ComputeBoxSurfaceArea(m_nodes[c].aabb);
				float newArea = ComputeBoxSurfaceArea(aabb);
				ccost = (newArea - oldArea) + inheritanceCost;
			}
			costChild[k] = ccost;
		}

		if (cost < costChild[0] && cost < costChild[1])
		{
			break;
		}

		nodeId = costChild[0] < costChild[1] ? child[0] : child[1];
	}
	
	int oldParent = m_nodes[nodeId].parent;
	int newParent = AllocNode();
	m_nodes[newParent].parent = oldParent;
	m_nodes[newParent].userData = nullptr;
	m_nodes[newParent].aabb = Box3(leafAABB, m_nodes[nodeId].aabb);
	m_nodes[newParent].height = m_nodes[nodeId].height + 1;

	if (oldParent != -1)
	{
		if (m_nodes[oldParent].child1 == nodeId)
		{
			m_nodes[oldParent].child1 = newParent;
		}
		else
		{
			m_nodes[oldParent].child2 = newParent;
		}

		m_nodes[newParent].child1 = nodeId;
		m_nodes[newParent].child2 = leaf;
		m_nodes[nodeId].parent = newParent;
		m_nodes[leaf].parent = newParent;
	}
	else
	{
		m_nodes[newParent].child1 = nodeId;
		m_nodes[newParent].child2 = leaf;
		m_nodes[nodeId].parent = newParent;
		m_nodes[leaf].parent = newParent;
		m_root = newParent;
	}

	// update AABBs from bottom up
	nodeId = m_nodes[leaf].parent;
	while (nodeId != -1)
	{
		nodeId = Balance(nodeId);

		int child1 = m_nodes[nodeId].child1;
		int child2 = m_nodes[nodeId].child2;

		assert(child1 != -1);
		assert(child2 != -1);

		m_nodes[nodeId].height = 1 + std::max(m_nodes[child1].height, m_nodes[child2].height);
		m_nodes[nodeId].aabb = Box3(m_nodes[child1].aabb, m_nodes[child2].aabb);

		nodeId = m_nodes[nodeId].parent;
	}
}

void DynamicAABBTree::RemoveLeaf(int leaf)
{
	if (leaf == m_root)
	{
		m_root = -1;
		return;
	}

	int parent = m_nodes[leaf].parent;
	int grandParent = m_nodes[parent].parent;
	int nodeId = m_nodes[parent].child1 == leaf ? nodeId = m_nodes[parent].child2 :	nodeId = m_nodes[parent].child1;

	if (grandParent != -1)
	{
		if (m_nodes[grandParent].child1 == parent)
		{
			m_nodes[grandParent].child1 = nodeId;
		}
		else
		{
			m_nodes[grandParent].child2 = nodeId;
		}
		m_nodes[nodeId].parent = grandParent;
		FreeNode(parent);

		nodeId = grandParent;
		while (nodeId != -1)
		{
			nodeId = Balance(nodeId);

			int child1 = m_nodes[nodeId].child1;
			int child2 = m_nodes[nodeId].child2;

			m_nodes[nodeId].aabb = Box3(m_nodes[child1].aabb, m_nodes[child2].aabb);
			m_nodes[nodeId].height = 1 + std::max(m_nodes[child1].height, m_nodes[child2].height);

			nodeId = m_nodes[nodeId].parent;
		}
	}
	else
	{
		m_root = nodeId;
		m_nodes[nodeId].parent = -1;
		FreeNode(parent);
	}
}

int DynamicAABBTree::Balance(int nodeA)
{
	assert(nodeA != -1);

	Node* A = &m_nodes[nodeA];
	if (A->IsLeaf() || A->height < 2)
	{
		return nodeA;
	}

	int nodeB = A->child1;
	int nodeC = A->child2;
	assert(0 <= nodeB && nodeB < m_nodeCapacity);
	assert(0 <= nodeC && nodeC < m_nodeCapacity);

	Node* B = &m_nodes[nodeB];
	Node* C = &m_nodes[nodeC];

	int balance = C->height - B->height;

	// Rotate C up
	if (balance > 1)
	{
		int nodeF = C->child1;
		int nodeG = C->child2;
		Node* F = &m_nodes[nodeF];
		Node* G = &m_nodes[nodeG];
		assert(0 <= nodeF && nodeF < m_nodeCapacity);
		assert(0 <= nodeG && nodeG < m_nodeCapacity);

		// Swap A and C
		C->child1 = nodeA;
		C->parent = A->parent;
		A->parent = nodeC;

		// A's old parent should point to C
		if (C->parent != -1)
		{
			if (m_nodes[C->parent].child1 == nodeA)
			{
				m_nodes[C->parent].child1 = nodeC;
			}
			else
			{
				assert(m_nodes[C->parent].child2 == nodeA);
				m_nodes[C->parent].child2 = nodeC;
			}
		}
		else
		{
			m_root = nodeC;
		}

		// Rotate
		if (F->height > G->height)
		{
			C->child2 = nodeF;
			A->child2 = nodeG;
			G->parent = nodeA;
			A->aabb = Box3(B->aabb, G->aabb);
			C->aabb = Box3(A->aabb, F->aabb);

			A->height = 1 + std::max(B->height, G->height);
			C->height = 1 + std::max(A->height, F->height);
		}
		else
		{
			C->child2 = nodeG;
			A->child2 = nodeF;
			F->parent = nodeA;
			A->aabb = Box3(B->aabb, F->aabb);
			C->aabb = Box3(A->aabb, G->aabb);

			A->height = 1 + std::max(B->height, F->height);
			C->height = 1 + std::max(A->height, G->height);
		}

		return nodeC;
	}
	
	// Rotate B up
	if (balance < -1)
	{
		int nodeD = B->child1;
		int nodeE = B->child2;
		Node* D = &m_nodes[nodeD];
		Node* E = &m_nodes[nodeE];
		assert(0 <= nodeD && nodeD < m_nodeCapacity);
		assert(0 <= nodeE && nodeE < m_nodeCapacity);

		// Swap A and B
		B->child1 = nodeA;
		B->parent = A->parent;
		A->parent = nodeB;

		// A's old parent should point to B
		if (B->parent != -1)
		{
			if (m_nodes[B->parent].child1 == nodeA)
			{
				m_nodes[B->parent].child1 = nodeB;
			}
			else
			{
				assert(m_nodes[B->parent].child2 == nodeA);
				m_nodes[B->parent].child2 = nodeB;
			}
		}
		else
		{
			m_root = nodeB;
		}

		// Rotate
		if (D->height > E->height)
		{
			B->child2 = nodeD;
			A->child1 = nodeE;
			E->parent = nodeA;
			A->aabb = Box3(C->aabb, E->aabb);
			B->aabb = Box3(A->aabb, D->aabb);

			A->height = 1 + std::max(C->height, E->height);
			B->height = 1 + std::max(A->height, D->height);
		}
		else
		{
			B->child2 = nodeE;
			A->child1 = nodeD;
			D->parent = nodeA;
			A->aabb = Box3(C->aabb, D->aabb);
			B->aabb = Box3(A->aabb, E->aabb);

			A->height = 1 + std::max(C->height, D->height);
			B->height = 1 + std::max(A->height, E->height);
		}

		return nodeB;
	}

	return nodeA;
}

int DynamicAABBTree::GetHeight() const
{
	if (m_root == -1)
	{
		return 0;
	}

	return m_nodes[m_root].height;
}

int DynamicAABBTree::ComputeHeight(int nodeId) const
{
	assert(0 <= nodeId && nodeId < m_nodeCapacity);
	const Node* node = &m_nodes[nodeId];

	if (node->IsLeaf())
	{
		return 0;
	}

	const int height1 = ComputeHeight(node->child1);
	const int height2 = ComputeHeight(node->child2);
	return 1 + std::max(height1, height2);
}

int DynamicAABBTree::ComputeHeight() const
{
	int height = ComputeHeight(m_root);
	return height;
}

float DynamicAABBTree::CalculateVolumeRatio() const
{
	if (m_root == -1)
	{
		return 0.0f;
	}

	const Node* root = &m_nodes[m_root];
	const float rootArea = ComputeBoxSurfaceArea(root->aabb);
	if (rootArea <= 1e-12f)
	{
		return 0.0f;
	}

	float totalArea = 0.0f;
	for (int i = 0; i < m_nodeCapacity; ++i)
	{
		const Node* node = &m_nodes[i];
		if (node->height < 0)
		{
			continue;
		}

		totalArea += ComputeBoxSurfaceArea(node->aabb);
	}

	return totalArea / rootArea;
}

int DynamicAABBTree::GetMaxBalance() const
{
	int maxBalance = 0;
	for (int i = 0; i < m_nodeCapacity; ++i)
	{
		const Node* node = &m_nodes[i];
		if (node->height <= 1)
		{
			continue;
		}

		assert(node->IsLeaf() == false);

		int child1 = node->child1;
		int child2 = node->child2;
		int balance = std::abs(m_nodes[child2].height - m_nodes[child1].height);
		maxBalance = std::max(maxBalance, balance);
	}

	return maxBalance;
}

bool DynamicAABBTree::ValidateRecursive(int nodeId) const
{
	if (nodeId == -1)
	{
		return true;
	}

	if (nodeId == m_root)
	{
		if (m_nodes[nodeId].parent != -1)
			return false;
	}

	const Node* node = &m_nodes[nodeId];

	int child1 = node->child1;
	int child2 = node->child2;

	if (node->IsLeaf())
	{
		if (child1 != -1 || child2 != -1 || node->height != 0)
			return false;
		return true;
	}

	if (!(0 <= child1 && child1 < m_nodeCapacity))
		return false;
	
	if (!(0 <= child2 && child2 < m_nodeCapacity))
		return false;

	if (m_nodes[child1].parent != nodeId)
		return false;
	
	if (m_nodes[child2].parent != nodeId)
		return false;

	return ValidateRecursive(child1) && ValidateRecursive(child2);
}

bool DynamicAABBTree::ValidateAABBs(int nodeId) const
{
	if (nodeId == -1)
	{
		return true;
	}

	const Node* node = &m_nodes[nodeId];

	int child1 = node->child1;
	int child2 = node->child2;

	if (node->IsLeaf())
	{
		if (child1 != -1 || child2 != -1 || node->height != 0)
			return false;
		return true;
	}

	if (!(0 <= child1 && child1 < m_nodeCapacity))
		return false;
	
	if (!(0 <= child2 && child2 < m_nodeCapacity))
		return false;

	int height1 = m_nodes[child1].height;
	int height2 = m_nodes[child2].height;
	int height = 1 + std::max(height1, height2);
	
	if (node->height != height)
		return false;

	Box3 aabb = Box3(m_nodes[child1].aabb, m_nodes[child2].aabb);

	if (aabb.Min != node->aabb.Min)
		return false;
	
	if (aabb.Max != node->aabb.Max)
		return false;

	return ValidateAABBs(child1) && ValidateAABBs(child2);
}

}
