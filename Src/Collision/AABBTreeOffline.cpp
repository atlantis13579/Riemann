
#include "AABBTreeOffline.h"
#include "AABBTreeInference.h"
#include <assert.h>
#include <algorithm>

namespace Riemann
{
	void AABBTreeNodeOffline::BuildHierarchyRecursive(AABBTreeBuildData& params, int Depth)
	{
		SubDivideAABBArray(params, Depth);

		if (!IsLeafNode())
		{
			this->child1->BuildHierarchyRecursive(params, Depth + 1);
			this->child2->BuildHierarchyRecursive(params, Depth + 1);
		}
	}

	int AABBTreeNodeOffline::SplitAxisBySpace(const AABBTreeBuildData& Params, int* pGeometries, int Num, int Axis)
	{
		const float SplitValue = (aabb.Min[Axis] + aabb.Max[Axis]) * 0.5f;
		int nSplitLeft = 0;

		for (int i = 0; i < Num; ++i)
		{
			const int Index = pGeometries[i];
			const float Value = Params.pCenterBuffer[Index][Axis];
			if (Value > SplitValue)
			{
				pGeometries[i] = pGeometries[nSplitLeft];
				pGeometries[nSplitLeft] = Index;
				++nSplitLeft;
			}
		}
		return nSplitLeft;
	}

	int	AABBTreeNodeOffline::SplitAxisByNumGeometries(const AABBTreeBuildData& Params, int* pGeometries, int Num, int Axis)
	{
		if (Num <= 1)
		{
			return Num;
		}

		const int mid = Num >> 1;
		const Vector3* centers = Params.pCenterBuffer;
		std::nth_element(
			pGeometries,
			pGeometries + mid,
			pGeometries + Num,
			[centers, Axis](int lhs, int rhs)
			{
				const float cl = centers[lhs][Axis];
				const float cr = centers[rhs][Axis];
				if (cl != cr)
				{
					return cl < cr;
				}
				return lhs < rhs;
			});
		return mid;
	}

	void AABBTreeNodeOffline::SubDivideAABBArray(AABBTreeBuildData& Params, int Depth)
	{
		int* geoms = Params.pIndicesBase + this->indexOffset;
		const int nGeoms = numGeometries;

		Vector3 means = Params.pCenterBuffer[geoms[0]];
		const Box3* pAABB = Params.pAABBArray;

		Vector3 bMin = pAABB[geoms[0]].Min;
		Vector3 bMax = pAABB[geoms[0]].Max;

		for (int i = 1; i < nGeoms; ++i)
		{
			int index = geoms[i];
			const Vector3& mMin = pAABB[index].Min;
			const Vector3& mMax = pAABB[index].Max;

			means += Params.pCenterBuffer[index];

			bMin = bMin.Min(mMin);
			bMax = bMax.Max(mMax);
		}

		aabb = Box3(bMin, bMax);

		const int maxLeafGeoms = std::max(1, std::min(16, Params.numGeometriesPerNode));
		if (nGeoms <= maxLeafGeoms)
		{
			return;
		}

		means *= 1.0f / float(nGeoms);

		Vector3 vars = Vector3::Zero();
		for (int i = 0; i < nGeoms; ++i)
		{
			const int index = geoms[i];
			Vector3 center = Params.pCenterBuffer[index];
			vars = vars + (center - means) * (center - means);
		}

		vars *= 1.0f / float(nGeoms - 1);

		const int axis = vars.LargestAxis();

		int	nSplitLeft = 0;
		if (Depth >= 48 || Params.splitter == SplitHeuristic::TreeBalance)
		{
			nSplitLeft = SplitAxisByNumGeometries(Params, geoms, nGeoms, axis);
		}
		else if (Params.splitter == SplitHeuristic::Space)
		{
			nSplitLeft = SplitAxisBySpace(Params, geoms, nGeoms, axis);
		}
		else
		{
			assert(false);
		}

		if (nSplitLeft == 0 || nSplitLeft == nGeoms)
		{
			if (nGeoms > maxLeafGeoms)
			{
				nSplitLeft = SplitAxisByNumGeometries(Params, geoms, nGeoms, axis);
			}
			else
			{
				return;
			}
		}

		this->child1 = Params.pAABBTree->AllocNodes();
		this->child2 = this->child1 + 1;

		assert(!IsLeafNode());
		this->child1->indexOffset = this->indexOffset;
		this->child1->numGeometries = nSplitLeft;
		this->child2->indexOffset = this->indexOffset + nSplitLeft;
		this->child2->numGeometries = numGeometries - nSplitLeft;
	}


	void AABBTreeOffline::Release()
	{
		for (size_t i = 0; i < Blocks.size(); ++i)
		{
			NodeBlock& s = Blocks[i];
			delete[]s.pMem;
		}

		Blocks.clear();
		nCurrentBlockIndex = 0;
		nTotalNodes = 0;
	}

	void AABBTreeOffline::Init(int nGeometries, int nGeometriesPerNode)
	{
		if (nGeometries <= 0)
		{
			return;
		}
		const int clampedPerNode = std::max(1, std::min(16, nGeometriesPerNode));
		const int maxSize = nGeometries * 2 - 1;
		const int estimatedFinalSize = std::max(1, maxSize <= 1024 ? maxSize : maxSize / clampedPerNode);
		pHead = new  AABBTreeNodeOffline[estimatedFinalSize];
		memset(pHead, 0, sizeof(AABBTreeNodeOffline) * estimatedFinalSize);

		pHead->indexOffset = 0;
		pHead->numGeometries = nGeometries;

		Blocks.emplace_back(pHead, 1, estimatedFinalSize);
		nCurrentBlockIndex = 0;
		nTotalNodes = 1;
	}

	void AABBTreeOffline::Build(AABBTreeBuildData& params)
	{
		if (pHead != nullptr)
		{
			pHead->BuildHierarchyRecursive(params, 0);
		}
	}

	AABBTreeNodeOffline* AABBTreeOffline::AllocNodes()
	{
		nTotalNodes += 2;
		NodeBlock& currentBlock = Blocks[nCurrentBlockIndex];
		if (currentBlock.nUsedNodes + 2 <= currentBlock.nMaxNodes)
		{
			AABBTreeNodeOffline* p = currentBlock.pMem + currentBlock.nUsedNodes;
			currentBlock.nUsedNodes += 2;
			return p;
		}
		else
		{
			// Allocate new Block
			const int size = 1024;
			AABBTreeNodeOffline* p = new AABBTreeNodeOffline[size];
			memset(p, 0, sizeof(AABBTreeNodeOffline) * size);

			Blocks.emplace_back(p, 2, size);
			nCurrentBlockIndex++;
			return p;
		}
	}

	CacheFriendlyAABBTree* AABBTreeOffline::BuildCacheFriendlyTree()
	{
		if (nTotalNodes <= 0)
		{
			return nullptr;
		}

		CacheFriendlyAABBTree* Compact = (CacheFriendlyAABBTree*)new char[sizeof(CacheFriendlyAABBTree) * nTotalNodes];
		memset(Compact, 0, sizeof(CacheFriendlyAABBTree) * nTotalNodes);

		int offset = 0;
		for (size_t k = 0; k < Blocks.size(); ++k)
		{
			const NodeBlock& block = Blocks[k];

			AABBTreeNodeOffline* p = block.pMem;
			for (int i = 0; i < block.nUsedNodes; ++i)
			{
				Compact[offset].aabb = p[i].aabb;
				if (p[i].IsLeafNode())
				{
					const uint32_t index = static_cast<uint32_t>(p[i].indexOffset);
					const uint32_t nPrimitives = static_cast<uint32_t>(p[i].numGeometries);
					assert(nPrimitives <= 16u);

					Compact[offset].Data = (index << 6) | ((nPrimitives & 31u) << 1) | 1u;
				}
				else
				{
					assert(p[i].child1);
					assert(p[i].child2);
					uint32_t localNodeIndex = 0xffffffff;
					uint32_t nodeBase = 0;
					for (size_t j = 0; j < Blocks.size(); ++j)
					{
						if (p[i].child1 >= Blocks[j].pMem && p[i].child1 < Blocks[j].pMem + Blocks[j].nUsedNodes)
						{
							localNodeIndex = (uint32_t)(p[i].child1 - Blocks[j].pMem);
							break;
						}
						nodeBase += Blocks[j].nUsedNodes;
					}
					const uint32_t nodeIndex = nodeBase + localNodeIndex;
					Compact[offset].Data = nodeIndex << 1;
				}
				offset++;
			}
		}

		return Compact;
	}
}