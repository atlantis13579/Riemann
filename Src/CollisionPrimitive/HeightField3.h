#pragma once

#include <assert.h>
#include <mutex>
#include <stdint.h>
#include <vector>

#include "PrimitiveType.h"
#include "../Maths/Box3.h"
#include "../Maths/Vector3.h"
#include "../Maths/Matrix3.h"

namespace Riemann
{
	struct HeightFieldHitOption
	{
		bool	hitBothSides;
		float	maxDist;
	};

	struct HeightFieldHitResult
	{
		float		hitTime;
		Vector3		hitNormal;
		uint32_t	cellIndex;
		uint32_t faceIndex;
		int		    hitTestCount;

		void AddTestCount(int Count)
		{
			hitTestCount += Count;
		}
	};

	class HeightField3
	{
	public:
		struct CellInfo
		{
			int16_t	HeightSample;
			uint8_t	Tessellation0;
			uint8_t	Tessellation1;
		};

		uint32_t 				nX;				// X
		uint32_t 				nZ;				// Z
		Box3					BV;
		float					DX, DZ;
		float					InvDX, InvDZ;
		float 					HeightScale;
		std::vector<CellInfo>	mCells;
		CellInfo*				Cells;
		uint64_t				Revision;

		HeightField3();

		HeightField3(const Box3& iBv, int inX, int inZ) : HeightField3()
		{
			Init(iBv, inX, inZ);
		}

		static constexpr PrimitiveType	StaticType()
		{
			return PrimitiveType::HEIGHTFIELD;
		}

		void	Init(const Box3& iBv, int inX, int inZ);
		void	AllocMemory();

		float 			GetHeight(const int idx) const
		{
			return (float)Cells[idx].HeightSample * HeightScale;
		}

		bool	SetHeight(int x, int z, float height);
		bool	SetHeightRaw(int x, int z, int16_t heightSample);
		// Samples are row-major (z * width + x). Destination bounds are clipped;
		// all supplied heights are validated before any sample is changed.
		int		SetHeightsRect(int x, int z, int width, int height, const std::vector<float>& heights);
		int		ModifyHeightCircle(float centerX, float centerZ, float radius, float heightDelta, bool linearFalloff = true);
		int		FillHeightCircle(float centerX, float centerZ, float radius, float targetHeight, float strength = 1.0f, bool linearFalloff = true);
		int		SmoothHeightCircle(float centerX, float centerZ, float radius, float strength = 1.0f, int iterations = 1, bool linearFalloff = true);
		int		DigCrater(float centerX, float centerZ, float radius, float depth, bool linearFalloff = true);
		bool	SetTriangleHole(int cellX, int cellZ, int triangleIndex, bool hole);
		uint32_t GetTriangleFaceIndex(int x, int z, int packedTriangle) const
		{
			return 2 * (z * nX + x) + (IsTriangleHole(x, z, 0) ? 1 : packedTriangle);
		}
		bool	IsTriangleHole(int cellX, int cellZ, int triangleIndex) const;
		void	RecalculateBounds();
		uint64_t GetRevision() const { return Revision; }
		// Includes adjacent triangles and both the old and new vertical extent.
		const Box3& GetLastEditBounds() const { return mLastEditBounds; }

		Vector3			GetCenter() const
		{
			return BV.GetCenter();
		}

		uint8_t			GetTessellationFlag0(int idx) const
		{
			return Cells[idx].Tessellation0;
		}

		uint8_t			GetTessellationFlag1(int idx) const
		{
			return Cells[idx].Tessellation1;
		}

		bool		IntersectAABB(const Vector3& Bmin, const Vector3& Bmax) const;
		bool		IntersectOBB(const Vector3& Center, const Vector3& Extent, const Matrix3& rot) const;
		bool		IntersectSphere(const Vector3& Center, float Radius) const;
		bool		IntersectCapsule(const Vector3& X0, const Vector3& X1, float Radius) const;
		bool		IntersectRay(const Vector3& Origin, const Vector3& Direction, float* t) const;
		bool		IntersectRay(const Vector3& Origin, const Vector3& Direction, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const;

		Vector3		GetSupport(const Vector3& Direction) const
		{
			assert(false);
			return Vector3::Zero();
		}

		int			GetSupportFace(const Vector3& Direction, Vector3* FacePoints) const
		{
			assert(false);
			return 0;
		}

		bool	CalculateVolumeProperties(MassParameters* p, float Density) const;

		inline Vector3	GetCellCenter2D(int i, int j) const
		{
			Vector3 v = Vector3(BV.Min.x + DX * (i + 0.5f), 0.0f, BV.Min.z + DZ * (j + 0.5f));
			return v;
		}

		bool	GetCellBV(int i, int j, Box3& box) const;
		bool	GetHeightRange(int i, int j, float& minH, float& maxH) const;
		int		GetCellTriangle(int i, int j, Vector3 Tris[6]) const;
		int		GetCellTriangle(int i, int j, uint32_t Tris[6]) const;

		void	GetMesh(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices, std::vector<Vector3>& Normals);
		void	GetWireframe(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices);

	private:
		static constexpr uint32_t kCoarseBlockSize = 16u;

		struct CoarseBlock
		{
			float MinY;
			float MaxY;
		};

		struct CoarseBlockMutex
		{
			mutable std::mutex Mutex;
			CoarseBlockMutex() = default;
			CoarseBlockMutex(const CoarseBlockMutex&)
			{
			}
			CoarseBlockMutex& operator=(const CoarseBlockMutex&)
			{
				return *this;
			}
		};

		bool IsValid() const;
		bool QuantizeHeight(float height, int16_t& sample) const;
		bool GetBrushRange(float centerX, float centerZ, float radius, int& minX, int& minZ, int& maxX, int& maxZ) const;
		void CompleteEdit(int minX, int minZ, int maxX, int maxZ, const Box3& previousBounds, bool rebuildBounds = true);
		void EnsureCoarseBlocks() const;
		Box3 mLastEditBounds;
		CoarseBlockMutex mCoarseMutex;
		mutable std::vector<CoarseBlock> mCoarseBlocks;
		mutable uint32_t mBlockCountX;
		mutable uint32_t mBlockCountZ;
		mutable uint64_t mBlocksRevision;

		bool IntersectRayBruteForce(const Vector3& Origin, const Vector3& Direction, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const;
		bool IntersectRayCell(const Vector3& Origin, const Vector3& Direction, int i, int j, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const;
		bool IntersectRayCellRange(const Vector3& Origin, const Vector3& Direction, int i, int j, float tStart, float tEnd, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const;
		bool IntersectRayY(const Vector3& Origin, const Vector3& Direction, const HeightFieldHitOption& Option, HeightFieldHitResult* Result) const;
	};
}
