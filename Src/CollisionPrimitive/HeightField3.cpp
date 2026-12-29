
#include "HeightField3.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include "Capsule3.h"
#include "OrientedBox3.h"
#include "Triangle3.h"
#include "Ray3.h"
#include "Sphere3.h"
#include "../Maths/Maths.h"

namespace Riemann
{
	#define X_INDEX(_x)		((int)((_x - BV.Min.x) * InvDX))
	#define Z_INDEX(_z)		((int)((_z - BV.Min.z) * InvDZ))

	static const float HfCellThickness = 0.0001f;

	namespace
	{
		bool FiniteHeightFieldVector(const Vector3& Value)
		{
			return std::isfinite(Value.x) && std::isfinite(Value.y) && std::isfinite(Value.z);
		}

		float GridSpacing(float Low, float High, int Intervals)
		{
			const float Extent = High - Low;
			if (std::isfinite(Extent))
			{
				return Extent / Intervals;
			}
			return High / Intervals - Low / Intervals;
		}

		int16_t QuantizeSample(float Value)
		{
			return static_cast<int16_t>(std::round(std::max(-32768.0f, std::min(Value, 32767.0f))));
		}

		bool BrushInterval(float Center, float Radius, float Origin, float Spacing, int Last, int& FirstIndex, int& LastIndex)
		{
			// Subtract the grid origin before applying the radius, including on grids
			// translated far enough that adding the radius to Center would round it away.
			const float Delta = Center * 0.5f - Origin * 0.5f;
			const float HalfSpacing = Spacing * 0.5f;
			const float Low = (Delta - Radius * 0.5f) / HalfSpacing;
			const float High = (Delta + Radius * 0.5f) / HalfSpacing;
			if (Low > static_cast<float>(Last) || High < 0.0f)
			{
				return false;
			}
			FirstIndex = std::min(Last, static_cast<int>(std::ceil(std::max(0.0f, Low))));
			LastIndex = std::min(Last, static_cast<int>(std::floor(std::min(static_cast<float>(Last), High))));
			return FirstIndex <= LastIndex;
		}

		float AxisDistance(float Origin, float Spacing, int Index, float Center)
		{
			const float Delta = Origin - Center;
			if (std::isfinite(Delta))
			{
				return std::fma(Spacing, static_cast<float>(Index), Delta);
			}
			return std::fma(Spacing, static_cast<float>(Index), Origin) - Center;
		}

		float BrushWeight(const HeightField3& Field, int X, int Z, float CenterX, float CenterZ, float Radius, bool Linear)
		{
			const float Dx = AxisDistance(Field.BV.Min.x, Field.DX, X, CenterX);
			const float Dz = AxisDistance(Field.BV.Min.z, Field.DZ, Z, CenterZ);
			const float Distance = std::hypot(Dx, Dz);
			if (Distance > Radius)
			{
				return 0.0f;
			}
			return Linear ? 1.0f - Distance / Radius : 1.0f;
		}
	}

	HeightField3::HeightField3()
		: nX(0), nZ(0), BV(Vector3::Zero(), Vector3::Zero()), DX(0.0f), DZ(0.0f), InvDX(0.0f), InvDZ(0.0f)
		, HeightScale(1.0f), Cells(nullptr), Revision(0), mLastEditBounds(Box3::Empty())
		, mBlockCountX(0), mBlockCountZ(0), mBlocksRevision(0)
	{
	}

	void HeightField3::Init(const Box3& Bounds, int CountX, int CountZ)
	{
		const Box3 NewBounds = Bounds;
		nX = nZ = 0;
		DX = DZ = InvDX = InvDZ = 0.0f;
		BV = Box3(Vector3::Zero(), Vector3::Zero());
		Cells = nullptr;
		mCells.clear();
		mCoarseBlocks.clear();
		mBlockCountX = 0;
		mBlockCountZ = 0;
		mBlocksRevision = 0;
		Revision = 0;
		mLastEditBounds = Box3::Empty();
		if (CountX < 2 || CountZ < 2 || (uint64_t)CountX * (uint64_t)CountZ > (uint64_t)std::numeric_limits<int>::max()
			|| !FiniteHeightFieldVector(NewBounds.Min) || !FiniteHeightFieldVector(NewBounds.Max)
			|| NewBounds.Max.x <= NewBounds.Min.x || NewBounds.Max.z <= NewBounds.Min.z || NewBounds.Max.y < NewBounds.Min.y)
			return;
		const float SpacingX = GridSpacing(NewBounds.Min.x, NewBounds.Max.x, CountX - 1);
		const float SpacingZ = GridSpacing(NewBounds.Min.z, NewBounds.Max.z, CountZ - 1);
		if (!std::isfinite(SpacingX) || !std::isfinite(SpacingZ) ||
			!(SpacingX > 0.0f && SpacingZ > 0.0f) || !std::isfinite(1.0f / SpacingX) || !std::isfinite(1.0f / SpacingZ))
		{
			return;
		}
		nX = (uint32_t)CountX;
		nZ = (uint32_t)CountZ;
		BV = NewBounds;
		DX = SpacingX;
		DZ = SpacingZ;
		InvDX = 1.0f / DX;
		InvDZ = 1.0f / DZ;
	}

	void HeightField3::AllocMemory()
	{
	    if (nX < 2 || nZ < 2)
		return;
	    mCells.assign((size_t)nX * nZ, CellInfo{});
	    Cells = mCells.data();
	    ++Revision;
	    mLastEditBounds = BV;
	}

	bool HeightField3::IsValid() const
	{
		return Cells != nullptr && nX >= 2 && nZ >= 2 && DX > 0.0f && DZ > 0.0f
			&& (uint64_t)nX * nZ <= (uint64_t)std::numeric_limits<int>::max()
			&& std::isfinite(DX) && std::isfinite(DZ) && std::isfinite(InvDX) && std::isfinite(InvDZ) && std::isfinite(HeightScale)
			&& FiniteHeightFieldVector(BV.Min) && FiniteHeightFieldVector(BV.Max)
			&& std::fabs(HeightScale) > 1.0e-12f && std::fabs(HeightScale) <= std::numeric_limits<float>::max() / 32768.0f;
	}

	bool HeightField3::QuantizeHeight(float Height, int16_t& Sample) const
	{
	    if (!IsValid() || !std::isfinite(Height))
		return false;
	    // Clamp in floating point before conversion, including extremely large inputs.
	    Sample = QuantizeSample(Height / HeightScale);
	    return true;
	}

	bool HeightField3::GetBrushRange(float CenterX, float CenterZ, float Radius, int& MinX, int& MinZ, int& MaxX, int& MaxZ) const
	{
	    if (!IsValid() || !std::isfinite(CenterX) || !std::isfinite(CenterZ) || !std::isfinite(Radius) || Radius <= 0.0f)
		return false;
	    return BrushInterval(CenterX, Radius, BV.Min.x, DX, static_cast<int>(nX) - 1, MinX, MaxX)
		&& BrushInterval(CenterZ, Radius, BV.Min.z, DZ, static_cast<int>(nZ) - 1, MinZ, MaxZ);
	}

	void HeightField3::CompleteEdit(int MinX, int MinZ, int MaxX, int MaxZ, const Box3& PreviousBounds, bool RebuildBounds)
	{
	    if (RebuildBounds)
		RecalculateBounds();
	    ++Revision;
	    // A vertex changes the triangles on either side, including the old support
	    // surface when terrain is lowered. Keep a one-cell horizontal halo.
	    MinX = std::max(0, MinX - 1);
	    MinZ = std::max(0, MinZ - 1);
	    MaxX = std::min((int)nX - 1, MaxX + 1);
	    MaxZ = std::min((int)nZ - 1, MaxZ + 1);
	    float MinHeight = RebuildBounds ? PreviousBounds.Min.y : FLT_MAX;
	    float MaxHeight = RebuildBounds ? PreviousBounds.Max.y : -FLT_MAX;
	    for (int z = MinZ; z <= MaxZ; ++z)
		for (int x = MinX; x <= MaxX; ++x)
		{
			const float Height = GetHeight(z * nX + x);
			MinHeight = std::min(MinHeight, Height);
			MaxHeight = std::max(MaxHeight, Height);
		}
		mLastEditBounds = Box3(Vector3(std::fma(DX, static_cast<float>(MinX), BV.Min.x), MinHeight,
			std::fma(DZ, static_cast<float>(MinZ), BV.Min.z)),
			Vector3(std::fma(DX, static_cast<float>(MaxX), BV.Min.x), MaxHeight,
				std::fma(DZ, static_cast<float>(MaxZ), BV.Min.z)));
	}

	bool HeightField3::SetHeight(int x, int z, float height)
	{
		int16_t Sample;
		return QuantizeHeight(height, Sample) && SetHeightRaw(x, z, Sample);
	}

	bool HeightField3::SetHeightRaw(int x, int z, int16_t heightSample)
	{
		if (!IsValid() || x < 0 || z < 0 || x >= (int)nX || z >= (int)nZ)
		{
			return false;
		}
		CellInfo& cell = Cells[z * nX + x];
		if (cell.HeightSample == heightSample)
		{
			return true;
		}
		const Vector3 PreviousSample(0.0f, GetHeight(z * nX + x), 0.0f);
		const Box3 PreviousBounds(PreviousSample, PreviousSample);
		cell.HeightSample = heightSample;
		CompleteEdit(x, z, x, z, PreviousBounds);
		return true;
	}

	int HeightField3::SetHeightsRect(int X, int Z, int Width, int Height, const std::vector<float>& Heights)
	{
	    if (!IsValid() || Width <= 0 || Height <= 0 || (uint64_t)Width * (uint64_t)Height != Heights.size())
		return 0;
	    for (float Value : Heights)
		if (!std::isfinite(Value))
		    return 0;
	    const int MinX = (int)std::max<int64_t>(0, X), MinZ = (int)std::max<int64_t>(0, Z);
	    const int MaxX = (int)std::min<int64_t>((int64_t)nX - 1, (int64_t)X + Width - 1);
	    const int MaxZ = (int)std::min<int64_t>((int64_t)nZ - 1, (int64_t)Z + Height - 1);
	    if (MinX > MaxX || MinZ > MaxZ)
		return 0;
	    Box3 PreviousBounds = Box3::Empty();
	    int Changed = 0, ChangedMinX = MaxX, ChangedMinZ = MaxZ, ChangedMaxX = MinX, ChangedMaxZ = MinZ;
	    for (int z = MinZ; z <= MaxZ; ++z)
		for (int x = MinX; x <= MaxX; ++x)
		{
			int16_t Sample;
			QuantizeHeight(Heights[(size_t)((int64_t)z - Z) * Width + (size_t)((int64_t)x - X)], Sample);
			CellInfo& Cell = Cells[(size_t)z * nX + x];
			if (Cell.HeightSample == Sample)
			    continue;
			PreviousBounds.Encapsulate(Vector3(0.0f, (float)Cell.HeightSample * HeightScale, 0.0f));
			Cell.HeightSample = Sample;
			++Changed;
			ChangedMinX = std::min(ChangedMinX, x); ChangedMinZ = std::min(ChangedMinZ, z);
			ChangedMaxX = std::max(ChangedMaxX, x); ChangedMaxZ = std::max(ChangedMaxZ, z);
		}
	    if (Changed)
		CompleteEdit(ChangedMinX, ChangedMinZ, ChangedMaxX, ChangedMaxZ, PreviousBounds);
	    return Changed;
	}

	int HeightField3::ModifyHeightCircle(float centerX, float centerZ, float radius, float heightDelta, bool linearFalloff)
	{
		int MinX, MinZ, MaxX, MaxZ;
		if (!std::isfinite(heightDelta) || heightDelta == 0.0f || !GetBrushRange(centerX, centerZ, radius, MinX, MinZ, MaxX, MaxZ))
		    return 0;
		Box3 PreviousBounds = Box3::Empty();
		int modifiedCount = 0;
		int ChangedMinX = MaxX, ChangedMinZ = MaxZ, ChangedMaxX = MinX, ChangedMaxZ = MinZ;
		for (int z = MinZ; z <= MaxZ; ++z)
		{
			for (int x = MinX; x <= MaxX; ++x)
			{
				const float Weight = BrushWeight(*this, x, z, centerX, centerZ, radius, linearFalloff);
				if (Weight <= 0.0f)
				{
					continue;
				}
				const int index = static_cast<int>(z * nX + x);
				const float Height = std::fma(heightDelta, Weight, GetHeight(index));
				const int16_t quantized = QuantizeSample(Height / HeightScale);
				if (Cells[index].HeightSample != quantized)
				{
					PreviousBounds.Encapsulate(Vector3(0.0f, GetHeight(index), 0.0f));
					Cells[index].HeightSample = quantized;
					++modifiedCount;
					ChangedMinX = std::min(ChangedMinX, x); ChangedMinZ = std::min(ChangedMinZ, z);
					ChangedMaxX = std::max(ChangedMaxX, x); ChangedMaxZ = std::max(ChangedMaxZ, z);
				}
			}
		}
		if (modifiedCount > 0)
		{
			CompleteEdit(ChangedMinX, ChangedMinZ, ChangedMaxX, ChangedMaxZ, PreviousBounds);
		}
		return modifiedCount;
	}

	int HeightField3::FillHeightCircle(float CenterX, float CenterZ, float Radius, float TargetHeight, float Strength, bool LinearFalloff)
	{
		int MinX, MinZ, MaxX, MaxZ;
		if (!std::isfinite(TargetHeight) || !std::isfinite(Strength) || Strength <= 0.0f || Strength > 1.0f
			|| !GetBrushRange(CenterX, CenterZ, Radius, MinX, MinZ, MaxX, MaxZ))
			return 0;
		Box3 PreviousBounds = Box3::Empty();
		int Changed = 0, ChangedMinX = MaxX, ChangedMinZ = MaxZ, ChangedMaxX = MinX, ChangedMaxZ = MinZ;
		for (int z = MinZ; z <= MaxZ; ++z)
		for (int x = MinX; x <= MaxX; ++x)
		{
			const float Weight = Strength * BrushWeight(*this, x, z, CenterX, CenterZ, Radius, LinearFalloff);
			if (Weight <= 0.0f)
			{
				continue;
			}
			CellInfo& Cell = Cells[(size_t)z * nX + x];
			const float Height = Cell.HeightSample * HeightScale;
			const float NewHeight = std::fma(Weight, TargetHeight, (1.0f - Weight) * Height);
			const int16_t Sample = QuantizeSample(NewHeight / HeightScale);
			if (Cell.HeightSample == Sample)
			    continue;
			PreviousBounds.Encapsulate(Vector3(0.0f, (float)Height, 0.0f));
			Cell.HeightSample = Sample;
			++Changed;
			ChangedMinX = std::min(ChangedMinX, x); ChangedMinZ = std::min(ChangedMinZ, z);
			ChangedMaxX = std::max(ChangedMaxX, x); ChangedMaxZ = std::max(ChangedMaxZ, z);
		}
		if (Changed)
		    CompleteEdit(ChangedMinX, ChangedMinZ, ChangedMaxX, ChangedMaxZ, PreviousBounds);
		return Changed;
	}

	int HeightField3::SmoothHeightCircle(float CenterX, float CenterZ, float Radius, float Strength, int Iterations, bool LinearFalloff)
	{
		int MinX, MinZ, MaxX, MaxZ;
		if (!std::isfinite(Strength) || Strength <= 0.0f || Strength > 1.0f || Iterations <= 0
			|| !GetBrushRange(CenterX, CenterZ, Radius, MinX, MinZ, MaxX, MaxZ))
			return 0;
		const int ReadMinX = std::max(0, MinX - 1), ReadMinZ = std::max(0, MinZ - 1);
		const int ReadMaxX = std::min((int)nX - 1, MaxX + 1), ReadMaxZ = std::min((int)nZ - 1, MaxZ + 1);
		const size_t Width = (size_t)(ReadMaxX - ReadMinX + 1);
		// Smooth in sample units to keep the stencil bounded at every height scale.
		std::vector<float> Previous(Width * (ReadMaxZ - ReadMinZ + 1));
		for (int z = ReadMinZ; z <= ReadMaxZ; ++z)
		for (int x = ReadMinX; x <= ReadMaxX; ++x)
			Previous[(size_t)(z - ReadMinZ) * Width + x - ReadMinX] = static_cast<float>(Cells[(size_t)z * nX + x].HeightSample);
		std::vector<float> Current = Previous;
		// Jacobi updates read a snapshot, so the result is independent of traversal.
		// Only the brush and its one-sample read halo need scratch storage.
		for (int Iteration = 0; Iteration < Iterations; ++Iteration)
		{
			for (int z = MinZ; z <= MaxZ; ++z)
			for (int x = MinX; x <= MaxX; ++x)
			{
				const float Weight = Strength * BrushWeight(*this, x, z, CenterX, CenterZ, Radius, LinearFalloff);
				if (Weight <= 0.0f)
				{
					continue;
				}
				float Sum = 0.0f;
				int Count = 0;
				for (int zz = std::max(ReadMinZ, z - 1); zz <= std::min(ReadMaxZ, z + 1); ++zz)
				for (int xx = std::max(ReadMinX, x - 1); xx <= std::min(ReadMaxX, x + 1); ++xx)
				{
					Sum += Previous[(size_t)(zz - ReadMinZ) * Width + xx - ReadMinX];
					++Count;
				}
				const size_t Index = (size_t)(z - ReadMinZ) * Width + x - ReadMinX;
				Current[Index] = Previous[Index] + (Sum / Count - Previous[Index]) * Weight;
			}
			Previous.swap(Current);
		}
		Box3 PreviousBounds = Box3::Empty();
		int Changed = 0, ChangedMinX = MaxX, ChangedMinZ = MaxZ, ChangedMaxX = MinX, ChangedMaxZ = MinZ;
		for (int z = MinZ; z <= MaxZ; ++z)
		for (int x = MinX; x <= MaxX; ++x)
		{
			const int16_t Sample = QuantizeSample(Previous[(size_t)(z - ReadMinZ) * Width + x - ReadMinX]);
			CellInfo& Cell = Cells[(size_t)z * nX + x];
			if (Cell.HeightSample == Sample)
			    continue;
			PreviousBounds.Encapsulate(Vector3(0.0f, (float)Cell.HeightSample * HeightScale, 0.0f));
			Cell.HeightSample = Sample;
			++Changed;
			ChangedMinX = std::min(ChangedMinX, x); ChangedMinZ = std::min(ChangedMinZ, z);
			ChangedMaxX = std::max(ChangedMaxX, x); ChangedMaxZ = std::max(ChangedMaxZ, z);
		}
		if (Changed)
		    CompleteEdit(ChangedMinX, ChangedMinZ, ChangedMaxX, ChangedMaxZ, PreviousBounds);
		return Changed;
	}

	int HeightField3::DigCrater(float centerX, float centerZ, float radius, float depth, bool linearFalloff)
	{
		return ModifyHeightCircle(centerX, centerZ, radius, -std::abs(depth), linearFalloff);
	}

	bool HeightField3::SetTriangleHole(int cellX, int cellZ, int triangleIndex, bool hole)
	{
		if (!IsValid() || cellX < 0 || cellZ < 0 || cellX >= (int)nX - 1 || cellZ >= (int)nZ - 1 || triangleIndex < 0 || triangleIndex > 1)
		{
			return false;
		}
		CellInfo& cell = Cells[cellZ * nX + cellX];
		uint8_t& flag = triangleIndex == 0 ? cell.Tessellation0 : cell.Tessellation1;
		const uint8_t newFlag = (flag & 0x80) | (hole ? 0x7F : 0x00);
		if (flag != newFlag)
		{
			flag = newFlag;
			CompleteEdit(cellX, cellZ, cellX + 1, cellZ + 1, BV, false);
		}
		return true;
	}

	bool HeightField3::IsTriangleHole(int cellX, int cellZ, int triangleIndex) const
	{
		if (Cells == nullptr || cellX < 0 || cellZ < 0 || cellX >= (int)nX - 1 || cellZ >= (int)nZ - 1 || triangleIndex < 0 || triangleIndex > 1)
		{
			return false;
		}
		const CellInfo& cell = Cells[cellZ * nX + cellX];
		return ((triangleIndex == 0 ? cell.Tessellation0 : cell.Tessellation1) & 0x7F) == 0x7F;
	}

	void HeightField3::RecalculateBounds()
	{
		if (!IsValid())
		{
			return;
		}
		float minHeight = FLT_MAX;
		float maxHeight = -FLT_MAX;
		for (uint32_t i = 0; i < nX * nZ; ++i)
		{
			const float height = GetHeight((int)i);
			minHeight = std::min(minHeight, height);
			maxHeight = std::max(maxHeight, height);
		}
		BV.Min.y = minHeight;
		BV.Max.y = maxHeight;
		++Revision;
	}

	void HeightField3::EnsureCoarseBlocks() const
	{
		std::lock_guard<std::mutex> lock(mCoarseMutex.Mutex);
		if (mBlocksRevision == Revision && !mCoarseBlocks.empty())
		{
			return;
		}
		const uint32_t cellCountX = nX - 1u;
		const uint32_t cellCountZ = nZ - 1u;
		mBlockCountX = (cellCountX + kCoarseBlockSize - 1u) / kCoarseBlockSize;
		mBlockCountZ = (cellCountZ + kCoarseBlockSize - 1u) / kCoarseBlockSize;
		mCoarseBlocks.resize(static_cast<size_t>(mBlockCountX) * static_cast<size_t>(mBlockCountZ));

		for (uint32_t bz = 0; bz < mBlockCountZ; ++bz)
		{
			const uint32_t z0 = bz * kCoarseBlockSize;
			const uint32_t z1 = std::min(cellCountZ, z0 + kCoarseBlockSize);
			for (uint32_t bx = 0; bx < mBlockCountX; ++bx)
			{
				const uint32_t x0 = bx * kCoarseBlockSize;
				const uint32_t x1 = std::min(cellCountX, x0 + kCoarseBlockSize);
				float blkMinY = std::numeric_limits<float>::max();
				float blkMaxY = -std::numeric_limits<float>::max();
				for (uint32_t z = z0; z < z1; ++z)
				{
					for (uint32_t x = x0; x < x1; ++x)
					{
						float cellMinY = 0.0f;
						float cellMaxY = 0.0f;
						if (GetHeightRange(static_cast<int>(x), static_cast<int>(z), cellMinY, cellMaxY))
						{
							if (cellMinY < blkMinY)
							{
								blkMinY = cellMinY;
							}
							if (cellMaxY > blkMaxY)
							{
								blkMaxY = cellMaxY;
							}
						}
					}
				}
				mCoarseBlocks[static_cast<size_t>(bz) * mBlockCountX + bx] = CoarseBlock{blkMinY, blkMaxY};
			}
		}
		mBlocksRevision = Revision;
	}

	bool HeightField3::IntersectRayCellRange(const Vector3& Origin, const Vector3& Direction, int i, int j, float tStart, float tEnd, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const
	{
		float minH = 0.0f;
		float maxH = 0.0f;
		if (!GetHeightRange(i, j, minH, maxH))
		{
			return false;
		}

		Result->AddTestCount(1);

		const float y0 = Origin.y + Direction.y * tStart;
		const float y1 = Origin.y + Direction.y * tEnd;
		const float yEps = 1e-3f + 1e-5f * (std::fabs(y0) + std::fabs(y1));
		if (std::max(y0, y1) + yEps < minH || std::min(y0, y1) - yEps > maxH)
		{
			return false;
		}

		bool hit = false;
		float minT = FLT_MAX;

		Vector3 Tris[6];
		const int nT = GetCellTriangle(i, j, Tris);
		for (int k = 0; k < nT; k += 3)
		{
			float tt = 0.0f;
			if (Triangle3::RayIntersectTriangle(Origin, Direction, Tris[k], Tris[k + 1], Tris[k + 2], &tt) && tt < minT)
			{
				minT = tt;
				if (minT < Option.maxDist)
				{
					Result->hitTime = minT;
					Result->cellIndex = static_cast<uint32_t>(j) * nX + static_cast<uint32_t>(i);
					Result->faceIndex = GetTriangleFaceIndex(i, j, k / 3);
					Result->hitNormal = (Tris[k + 1] - Tris[k]).Cross(Tris[k + 2] - Tris[k]).SafeUnit();
					hit = true;
				}
			}
		}

		Result->AddTestCount(nT / 3);
		return hit;
	}

	bool HeightField3::IntersectRayCell(const Vector3& Origin, const Vector3& Direction, int i, int j, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const
	{
		float minH, maxH;
		if (!GetHeightRange(i, j, minH, maxH))
		    return false;

		Result->AddTestCount(1);

		if (fabsf(Direction.y) < 0.000001f)
		{
			if (Origin.y < minH || Origin.y > maxH)
			{
				return false;
			}
		}

		{
			Vector3 Bmin(BV.Min.x + i * DX, minH, BV.Min.z + j * DZ);
			Vector3 Bmax(BV.Min.x + (i + 1) * DX, maxH, BV.Min.z + (j + 1) * DZ);
			float t0, t1;
			if (!Ray3::RayIntersectAABB2(Origin, Direction, Bmin, Bmax, HfCellThickness, Option.maxDist, &t0, &t1))
			{
				return false;
			}
		}

		bool hit = false;
		float min_t = FLT_MAX;

		Vector3 Tris[6];
		int nT = GetCellTriangle(i, j, Tris);
		for (int k = 0; k < nT; k += 3)
		{
			float tt;
			if (Triangle3::RayIntersectTriangle(Origin, Direction, Tris[k], Tris[k + 1], Tris[k + 2], &tt) && tt < min_t)
			{
				min_t = tt;
				if (min_t < Option.maxDist)
				{
					Result->hitTime = min_t;
					Result->cellIndex = j * nX + i;
					Result->faceIndex = GetTriangleFaceIndex(i, j, k / 3);
					Result->hitNormal = (Tris[k + 1] - Tris[k]).Cross(Tris[k + 2] - Tris[k]).SafeUnit();
					hit = true;
				}
			}
		}

		Result->AddTestCount(nT / 3);

		return hit;
	}

	bool HeightField3::IntersectRayY(const Vector3& Origin, const Vector3& Direction, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const
	{
		const int i = X_INDEX(Origin.x);
		const int j = Z_INDEX(Origin.z);
		if (i < 0 || i >= (int)nX - 1 || j < 0 || j >= (int)nZ - 1)
		{
			return false;
		}

		bool hit = false;
		float min_t = FLT_MAX;

		Vector3 Tris[6];
		int nT = GetCellTriangle(i, j, Tris);
		for (int k = 0; k < nT; k += 3)
		{
			float tt;
			if (Triangle3::RayIntersectTriangle(Origin, Direction, Tris[k], Tris[k + 1], Tris[k + 2], &tt) && tt < min_t)
			{
				min_t = tt;
				if (min_t < Option.maxDist)
				{
					Result->hitTime = min_t;
					Result->cellIndex = j * nX + i;
					Result->faceIndex = GetTriangleFaceIndex(i, j, k / 3);
					Result->hitNormal = (Tris[k + 1] - Tris[k]).Cross(Tris[k + 2] - Tris[k]).SafeUnit();
					hit = true;
				}
			}
		}

		Result->AddTestCount(nT / 3);

		return hit;
	}

	bool HeightField3::IntersectRayBruteForce(const Vector3& Origin, const Vector3& Direction, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const
	{
		float min_dist = FLT_MAX;
		for (uint32_t i = 0; i < nX - 1; ++i)
		for (uint32_t j = 0; j < nZ - 1; ++j)
		{
			if (IntersectRayCell(Origin, Direction, i, j, Option, Result))
			{
				if (Result->hitTime < min_dist)
				{
					min_dist = Result->hitTime;
				}
			}
		}
		Result->hitTime = min_dist;
		return min_dist != FLT_MAX;
	}

	namespace
	{
		template <typename Visitor>
		bool TraverseGrid2D(float u0, float du, float v0, float dv,
			int32_t iMin, int32_t iMax, int32_t jMin, int32_t jMax,
			float cellU, float cellV, float tStart, float tEnd, Visitor&& visitor)
		{
			const float uStart = u0 + du * tStart;
			const float vStart = v0 + dv * tStart;
			int32_t i = static_cast<int32_t>(std::floor(uStart / cellU));
			int32_t j = static_cast<int32_t>(std::floor(vStart / cellV));
			if (i < iMin)
			{
				i = iMin;
			}
			else if (i > iMax)
			{
				i = iMax;
			}
			if (j < jMin)
			{
				j = jMin;
			}
			else if (j > jMax)
			{
				j = jMax;
			}

			const int32_t stepI = (du > 1e-12f) ? 1 : (du < -1e-12f ? -1 : 0);
			const int32_t stepJ = (dv > 1e-12f) ? 1 : (dv < -1e-12f ? -1 : 0);
			const float tDeltaI = (stepI != 0) ? (cellU / std::fabs(du)) : std::numeric_limits<float>::max();
			const float tDeltaJ = (stepJ != 0) ? (cellV / std::fabs(dv)) : std::numeric_limits<float>::max();

			float tMaxI = std::numeric_limits<float>::max();
			if (stepI > 0)
			{
				tMaxI = (static_cast<float>(i + 1) * cellU - u0) / du;
			}
			else if (stepI < 0)
			{
				tMaxI = (static_cast<float>(i) * cellU - u0) / du;
			}

			float tMaxJ = std::numeric_limits<float>::max();
			if (stepJ > 0)
			{
				tMaxJ = (static_cast<float>(j + 1) * cellV - v0) / dv;
			}
			else if (stepJ < 0)
			{
				tMaxJ = (static_cast<float>(j) * cellV - v0) / dv;
			}

			float tCurr = tStart;
			const uint32_t maxSteps = static_cast<uint32_t>((iMax - iMin + 1) + (jMax - jMin + 1) + 2);
			for (uint32_t step = 0; step < maxSteps; ++step)
			{
				const float tNextBoundary = std::min(tMaxI, tMaxJ);
				const float tCellEnd = std::min(tEnd, std::max(tCurr, tNextBoundary));
				if (visitor(i, j, tCurr, tCellEnd))
				{
					return true;
				}
				if (tNextBoundary > tEnd)
				{
					break;
				}
				if (tNextBoundary > tCurr)
				{
					tCurr = tNextBoundary;
				}
				if (tMaxI <= tMaxJ)
				{
					if (stepI == 0)
					{
						break;
					}
					i += stepI;
					tMaxI += tDeltaI;
					if (i < iMin || i > iMax)
					{
						break;
					}
				}
				else
				{
					if (stepJ == 0)
					{
						break;
					}
					j += stepJ;
					tMaxJ += tDeltaJ;
					if (j < jMin || j > jMax)
					{
						break;
					}
				}
			}
			return false;
		}
	}

	bool HeightField3::IntersectRay(const Vector3& Origin, const Vector3& Direction, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const
	{
		if (!IsValid() || Result == nullptr || !FiniteHeightFieldVector(Origin) || !FiniteHeightFieldVector(Direction))
		{
			return false;
		}
		if (Origin.y > BV.Max.y && Direction.y >= 0.0f)
		{
			return false;
		}
		else if (Origin.y < BV.Min.y && Direction.y <= 0.0f)
		{
			return false;
		}

		if (Direction.ParallelTo(Vector3::UnitY()))
		{
			// Handle the most common vertical ray case directly.
			return IntersectRayY(Origin, Direction, Option, Result);
		}

		Result->AddTestCount(1);

		float t0 = 0.0f;
		float t1 = 0.0f;
		if (!Ray3::RayIntersectAABB2(Origin, Direction, BV.Min, BV.Max, HfCellThickness, Option.maxDist, &t0, &t1))
		{
			return false;
		}

		EnsureCoarseBlocks();

		const float tEnter = std::max(0.0f, t0);
		const float tExit = std::min(Option.maxDist, t1);
		const float u0 = (Origin.x - BV.Min.x) * InvDX;
		const float du = Direction.x * InvDX;
		const float v0 = (Origin.z - BV.Min.z) * InvDZ;
		const float dv = Direction.z * InvDZ;
		const float blockSizeF = static_cast<float>(kCoarseBlockSize);

		return TraverseGrid2D(
			u0, du, v0, dv,
			0, static_cast<int32_t>(mBlockCountX) - 1,
			0, static_cast<int32_t>(mBlockCountZ) - 1,
			blockSizeF, blockSizeF,
			tEnter, tExit,
			[&](int32_t bx, int32_t bz, float tb0, float tb1) -> bool
			{
				const CoarseBlock& blk = mCoarseBlocks[static_cast<size_t>(bz) * mBlockCountX + static_cast<size_t>(bx)];
				if (blk.MinY > blk.MaxY)
				{
					return false;
				}
				const float y0 = Origin.y + Direction.y * tb0;
				const float y1 = Origin.y + Direction.y * tb1;
				const float yEps = 1e-3f + 1e-5f * (std::fabs(y0) + std::fabs(y1));
				if (std::max(y0, y1) + yEps < blk.MinY || std::min(y0, y1) - yEps > blk.MaxY)
				{
					return false;
				}
				const int32_t i0 = bx * static_cast<int32_t>(kCoarseBlockSize);
				const int32_t j0 = bz * static_cast<int32_t>(kCoarseBlockSize);
				const int32_t i1 = std::min(static_cast<int32_t>(nX) - 2, i0 + static_cast<int32_t>(kCoarseBlockSize) - 1);
				const int32_t j1 = std::min(static_cast<int32_t>(nZ) - 2, j0 + static_cast<int32_t>(kCoarseBlockSize) - 1);
				const float fineStart = std::max(tEnter, tb0 - 1e-4f);
				const float fineEnd = std::min(tExit, tb1 + 1e-4f);
				return TraverseGrid2D(
					u0, du, v0, dv, i0, i1, j0, j1, 1.0f, 1.0f, fineStart, fineEnd,
					[&](int32_t i, int32_t j, float tc0, float tc1) -> bool
					{
						return IntersectRayCellRange(Origin, Direction, i, j, tc0, tc1, Option, Result);
					});
			});
	}


	bool HeightField3::IntersectRay(const Vector3& Origin, const Vector3& Direction, float* t) const
	{
		HeightFieldHitOption Option;
		Option.hitBothSides = true;
		Option.maxDist = FLT_MAX;

		HeightFieldHitResult Result = { 0 };
		if (IntersectRay(Origin, Direction, Option, &Result))
		{
			*t = Result.hitTime;
			return true;
		}
		return false;
	}

	bool HeightField3::IntersectAABB(const Vector3& Bmin, const Vector3& Bmax) const
	{
		if (!IsValid())
		{
			return false;
		}
		Box3 Intersect;
		if (!BV.GetIntersection(Box3(Bmin, Bmax), Intersect))
		{
			return false;
		}

		const int i0 = std::max(0, std::min((int)nX - 2, X_INDEX(Intersect.Min.x)));
		const int j0 = std::max(0, std::min((int)nZ - 2, Z_INDEX(Intersect.Min.z)));
		const int i1 = std::max(0, std::min((int)nX - 2, X_INDEX(Intersect.Max.x)));
		const int j1 = std::max(0, std::min((int)nZ - 2, Z_INDEX(Intersect.Max.z)));
		for (int i = i0; i <= i1; ++i)
		{
			for (int j = j0; j <= j1; ++j)
			{
				float cellMinH = 0.0f;
				float cellMaxH = 0.0f;
				if (!GetHeightRange(i, j, cellMinH, cellMaxH))
				{
					continue;
				}
				if (cellMaxH < Bmin.y || cellMinH > Bmax.y)
				{
					continue;
				}
				Vector3 Tris[6];
				const int numVerts = GetCellTriangle(i, j, Tris);
				for (int k = 0; k < numVerts; k += 3)
				{
					if (Triangle3::IntersectAABB(Tris[k], Tris[k + 1], Tris[k + 2], Bmin, Bmax))
					{
						return true;
					}
				}
			}
		}

		return false;
	}

	template<class Shape>
	bool IntersectHF(const HeightField3* hf, const Shape& shape)
	{
		const Box3 b = shape.CalculateBoundingVolume();
		const Box3& BV = hf->BV;
		const float InvDX = hf->InvDX;
		const float InvDZ = hf->InvDZ;

		Box3 Intersect;
		if (!BV.GetIntersection(b, Intersect))
		{
			return false;
		}

		const int i0 = X_INDEX(Intersect.Min.x);
		const int j0 = Z_INDEX(Intersect.Min.z);
		const int i1 = X_INDEX(Intersect.Max.x);
		const int j1 = Z_INDEX(Intersect.Max.z);
		for (int i = i0; i <= i1; ++i)
		for (int j = j0; j <= j1; ++j)
		{
			Vector3 Tris[6];
			int n = hf->GetCellTriangle(i, j, Tris);
			for (int k = 0; k < n; k += 3)
			{
				if (shape.IntersectTriangle(Tris[k], Tris[k + 1], Tris[k + 2]))
				{
					return true;
				}
			}
		}

		return false;
	}

	bool HeightField3::IntersectOBB(const Vector3& Center, const Vector3& Extent, const Matrix3& rot) const
	{
		OrientedBox3 obb(Center, Extent, rot);
		return IntersectHF(this, obb);
	}

	bool HeightField3::IntersectSphere(const Vector3& Center, float Radius) const
	{
		Sphere3 sphere(Center, Radius);
		return IntersectHF(this, sphere);
	}

	bool HeightField3::IntersectCapsule(const Vector3& X0, const Vector3& X1, float Radius) const
	{
		Capsule3 capsule(X0, X1, Radius);
		return IntersectHF(this, capsule);
	}

	bool HeightField3::CalculateVolumeProperties(MassParameters* p, float Density) const
	{
		p->Volume = 0.0f;
		p->Mass = 0.0f;
		p->CenterOfMass = BV.GetCenter();
		p->BoundingVolume = BV;
		p->InertiaMat = Matrix3::Identity();
		return true;
	}

	bool HeightField3::GetCellBV(int i, int j, Box3& box) const
	{
		float minH, maxH;
		if (!GetHeightRange(i, j, minH, maxH))
		{
			return false;
		}
		box.Min = Vector3(BV.Min.x + DX * (i + 0), minH, BV.Min.z + DZ * (j + 0));
		box.Max = Vector3(BV.Min.x + DX * (i + 1), maxH, BV.Min.z + DZ * (j + 1));
		return true;
	}

	bool HeightField3::GetHeightRange(int i, int j, float& minH, float& maxH) const
	{
	    if (!IsValid() || i < 0 || j < 0 || i >= (int)nX - 1 || j >= (int)nZ - 1)
		return false;

	    bool tessFlag = Cells[i + j * nX].Tessellation0 & 0x80;
	    uint32_t i0 = j * nX + i;
	    uint32_t i1 = j * nX + i + 1;
	    uint32_t i2 = (j + 1) * nX + i;
	    uint32_t i3 = (j + 1) * nX + i + 1;
	    // i2---i3
	    // |    |
	    // |    |
	    // i0---i1
	    uint8_t Hole0 = Cells[i + j * nX].Tessellation0 & 0x7F;
	    uint8_t Hole1 = Cells[i + j * nX].Tessellation1 & 0x7F;

	    minH = FLT_MAX;
	    maxH = -FLT_MAX;

	    float Height0 = GetHeight(i0);
	    float Height1 = GetHeight(i1);
	    float Height2 = GetHeight(i2);
	    float Height3 = GetHeight(i3);

	    if (Hole0 != 0x7F && Hole1 != 0x7F)
	    {
		minH = Maths::Min(Height0, Height1, Height2, Height3);
		maxH = Maths::Max(Height0, Height1, Height2, Height3);
		return true;
	    }
		else if (Hole0 != 0x7F)
		{
			minH = Maths::Min(Maths::Min(Height0, Height2), (tessFlag ? Height3 : Height1));
			maxH = Maths::Max(Maths::Max(Height0, Height2), (tessFlag ? Height3 : Height1));
			return true;
		}
		else if (Hole1 != 0x7F)
		{
			minH = Maths::Min(Maths::Min(Height1, Height3), (tessFlag ? Height0 : Height2));
			maxH = Maths::Max(Maths::Max(Height1, Height3), (tessFlag ? Height0 : Height2));
			return true;
		}

		return false;
	}

	int HeightField3::GetCellTriangle(int i, int j, Vector3 Tris[6]) const
	{
	    if (!IsValid() || i < 0 || j < 0 || i >= (int)nX - 1 || j >= (int)nZ - 1)
		return 0;

	    bool tessFlag = Cells[i + j * nX].Tessellation0 & 0x80;
	    uint32_t i0 = j * nX + i;
	    uint32_t i1 = j * nX + i + 1;
	    uint32_t i2 = (j + 1) * nX + i;
	    uint32_t i3 = (j + 1) * nX + i + 1;
	    // i2---i3
	    // |    |
	    // |    |
	    // i0---i1
	    uint8_t Hole0 = Cells[i + j * nX].Tessellation0 & 0x7F;
	    uint8_t Hole1 = Cells[i + j * nX].Tessellation1 & 0x7F;

	    Vector3 Base = Vector3(BV.Min.x + DX * i, 0.0f, BV.Min.z + DZ * j);

	    float Height0 = GetHeight(i0);
	    float Height1 = GetHeight(i1);
	    float Height2 = GetHeight(i2);
	    float Height3 = GetHeight(i3);

	    int nt = 0;
	    if (Hole0 != 0x7F)
	    {
		Tris[0] = Base + Vector3(0.0f, Height2, DZ);
		Tris[1] = Base + Vector3(0.0f, Height0, 0.0f);
		Tris[2] = tessFlag ? Base + Vector3(DX, Height3, DZ) : Base + Vector3(DX, Height1, 0.0f);
		nt += 3;
	    }
		if (Hole1 != 0x7F)
		{
			Tris[nt + 0] = Base + Vector3(DX, Height3, DZ);
			Tris[nt + 1] = tessFlag ? Base + Vector3(0.0f, Height0, 0.0f) : Base + Vector3(0.0f, Height2, DZ);
			Tris[nt + 2] = Base + Vector3(DX, Height1, 0.0f);
			nt += 3;
		}

		return nt;
	}

	int HeightField3::GetCellTriangle(int i, int j, uint32_t Tris[6]) const
	{
	    if (!IsValid() || i < 0 || j < 0 || i >= (int)nX - 1 || j >= (int)nZ - 1)
		return 0;

	    bool tessFlag = Cells[i + j * nX].Tessellation0 & 0x80;
	    uint32_t i0 = j * nX + i;
	    uint32_t i1 = j * nX + i + 1;
	    uint32_t i2 = (j + 1) * nX + i;
	    uint32_t i3 = (j + 1) * nX + i + 1;
	    // i2---i3
	    // |    |
	    // |    |
	    // i0---i1
	    uint8_t Hole0 = Cells[i + j * nX].Tessellation0 & 0x7F;
	    uint8_t Hole1 = Cells[i + j * nX].Tessellation1 & 0x7F;

	    int nt = 0;
	    if (Hole0 != 0x7F)
	    {
		Tris[0] = i2;
		Tris[1] = i0;
		Tris[2] = tessFlag ? i3 : i1;
		nt += 3;
	    }
		if (Hole1 != 0x7F)
		{
			Tris[nt + 0] = i3;
			Tris[nt + 1] = tessFlag ? i0 : i2;
			Tris[nt + 2] = i1;
			nt += 3;
		}

		return nt;
	}

	void HeightField3::GetMesh(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices, std::vector<Vector3>& Normals)
	{
		Vertices.clear();
		Indices.clear();
		Normals.clear();

		if (Cells == nullptr || nX < 2 || nZ < 2)
		{
			return;
		}

		Vertices.resize(nX * nZ);
		for (uint32_t j = 0; j < nZ; j++)
		for (uint32_t i = 0; i < nX; i++)
		{
			const uint32_t idx = j * nX + i;
			Vertices[idx] = Vector3(BV.Min.x + DX * i, GetHeight(idx), BV.Min.z + DZ * j);
		}

		assert(Vertices.size() < 65535);
		Indices.reserve((nZ - 1) * (nX - 1) * 2 * 3);
		uint32_t Tris[6];

		for (uint32_t j = 0; j < (nZ - 1); ++j)
		for (uint32_t i = 0; i < (nX - 1); ++i)
		{
			int nT = GetCellTriangle(i, j, Tris);
			for (int k = 0; k < nT; k += 3)
			{
				Indices.push_back((uint16_t)Tris[k + 0]);
				Indices.push_back((uint16_t)Tris[k + 2]);
				Indices.push_back((uint16_t)Tris[k + 1]);
			}
		}

		std::vector<int> Count;
		Count.resize(Vertices.size(), 0);
		Normals.resize(Vertices.size(), Vector3::Zero());
		const int nTris = (int)Indices.size() / 3;
		for (int i = 0; i < nTris; ++i)
		{
			uint16_t i0 = Indices[3 * i + 0];
			uint16_t i1 = Indices[3 * i + 1];
			uint16_t i2 = Indices[3 * i + 2];
			const Vector3& v0 = Vertices[i0];
			const Vector3& v1 = Vertices[i1];
			const Vector3& v2 = Vertices[i2];
			Vector3 Nor = (v1 - v0).Cross(v2 - v0);
			if (Nor.SafeNormalize() == 0.0f)
			{
				continue;
			}
			Normals[i0] += Nor; Count[i0]++;
			Normals[i1] += Nor; Count[i1]++;
			Normals[i2] += Nor; Count[i2]++;
		}

		for (size_t i = 0; i < Normals.size(); ++i)
		{
			if (Count[i] > 0)
			{
				Normals[i] *= 1.0f / Count[i];
				if (Normals[i].SafeNormalize() > 0.0f)
				{
					continue;
				}
			}
			Normals[i] = Vector3::UnitY();
		}
	}

	void HeightField3::GetWireframe(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices)
	{

	}
}
