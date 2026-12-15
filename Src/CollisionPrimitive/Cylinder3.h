#pragma once

#include <math.h>
#include <array>
#include <vector>

#include "PrimitiveType.h"
#include "../Maths/Box3.h"

namespace Riemann
{
	class ConvexMesh;
	class HeightField3;
	class TriangleMesh;

	class Cylinder3
	{
	public:
		float		Radius;
		float		Height;
		Vector3		X0, X1;

	public:
		Cylinder3()
		{
			Init(Vector3(0.0f, -1.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), 1.0f);
		}

		Cylinder3(const Vector3& iX0, const Vector3& iX1, float iRadius)
		{
			Init(iX0, iX1, iRadius);
		}

		void Init(const Vector3& iX0, const Vector3& iX1, float iRadius)
		{
			Radius = iRadius;
			Height = (iX0 - iX1).Length();
			X0 = iX0;
			X1 = iX1;
		}

		static constexpr PrimitiveType	StaticType()
		{
			return PrimitiveType::CYLINDER;
		}

	public:

		inline Vector3 GetCenter() const
		{
			return (X0 + X1) * 0.5f;
		}

		inline Vector3 GetAxis() const
		{
			return X1 - X0;
		}

		inline Vector3	GetUnitAxis() const
		{
			return (X1 - X0).Unit();
		}

		inline float GetHeight() const
		{
			return Height;
		}

		inline float GetHalfHeight() const
		{
			return Height * 0.5f;
		}
        
        inline float IsCircle() const
        {
            return Height < 1e-6f;
        }

		bool	CalculateVolumeProperties(MassParameters* p, float Density) const
		{
			p->Volume = CalculateVolume();
			p->Mass = p->Volume * Density;
			p->BoundingVolume = CalculateBoundingVolume();
			p->CenterOfMass = p->BoundingVolume.GetCenter();
			p->InertiaMat = CalculateInertiaTensor(p->Mass);
			return true;
		}

		float CalculateVolume() const
		{
			return CalculateVolume(Radius, Height);
		}

		static float CalculateVolume(float Radius, float Height)
		{
			return (float)M_PI * Radius * Radius * Height;
		}

		Box3 CalculateBoundingVolume() const
		{
			Box3 box(Vector3(-Radius, -Height * 0.5f, -Radius), Vector3(Radius, Height * 0.5f, Radius));
			Vector3 center = GetCenter();
			Vector3 axis = GetAxis();
			if (!axis.ParallelTo(Vector3::UnitY()) || center.SquareLength() > 1e-6f)
			{
				Quaternion quat;
				quat.FromTwoAxis(Vector3::UnitY(), axis);
				box = Box3::Transform(box, center, quat);
			}
			return box;
		}

		Matrix3 CalculateInertiaTensor(float Mass) const
		{
			return CalculateInertiaTensor(Radius, Height, Mass);
		}

		static Matrix3 CalculateInertiaTensor(float Radius, float Height, float Mass)
		{
			// https://www.wolframalpha.com/input/?i=cylinder
			float RR = Radius * Radius;
			float Diag12 = Mass / 12.0f * (3.0f * RR + Height * Height);
			float Diag3 = Mass / 2.0f * RR;
			return Matrix3(Diag12, Diag3, Diag12);
		}

		bool IntersectRay(const Vector3& Origin, const Vector3& Direction, float* t) const;
		static bool IntersectRayInfinityLength(const Vector3& Origin, const Vector3& Direction, float Radius, float* t);
		bool IntersectSegment(const Vector3& P0, const Vector3& P1) const;

		bool SweepAABB(const Vector3& Direction, const Vector3& bmin, const Vector3& bmax, Vector3* p, Vector3* n, float* t) const;
		bool SweepSphere(const Vector3& Direction, const Vector3& rCenter, float rRadius, Vector3* p, Vector3* n, float* t) const;
		bool SweepPlane(const Vector3& Direction, const Vector3& Normal, float D, Vector3* p, Vector3* n, float* t) const;
        bool SweepCylinder(const Vector3& Direction, const Vector3& X0, const Vector3& X1, float rRadius, Vector3* p, Vector3* n, float* t) const;
        bool SweepCapsule(const Vector3& Direction, const Vector3& X0, const Vector3& X1, float rRadius, Vector3* p, Vector3* n, float* t) const;
		bool SweepConvex(const Vector3& Direction, const ConvexMesh* convex, Vector3* p, Vector3* n, float* t) const;
		bool SweepTriangle(const Vector3& Direction, const Vector3 &A, const Vector3 &B, const Vector3 &C, Vector3* p, Vector3* n, float* t) const;
		bool SweepHeightField(const Vector3& Direction, const HeightField3* hf, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex = nullptr) const;
		bool SweepTriangleMesh(const Vector3& Direction, const TriangleMesh* trimesh, Vector3* p, Vector3* n, float* t, uint32_t* FaceIndex = nullptr) const;

		// A Fast and Robust GJK Implementation for Collision Detection of Convex Objects - Gino van den Bergen, page 8
		Vector3 GetSupport(const Vector3& Direction) const
		{
			Vector3 axis = X1 - X0;
			const float axisLen = axis.SafeNormalize();
			if (axisLen <= 1.0e-6f)
			{
				const float dirLen = Direction.Length();
				return X0 + (dirLen > 1.0e-6f ? Direction * (Radius / dirLen) : Vector3::Zero());
			}

			const Vector3 center = GetCenter();
			const float axialSign = Direction.Dot(axis) >= 0.0f ? 1.0f : -1.0f;
			const Vector3 axialSupport = axis * (axisLen * 0.5f * axialSign);
			Vector3 radialDir = Direction - axis * Direction.Dot(axis);
			if (radialDir.SafeNormalize() > 1.0e-6f)
			{
				radialDir *= Radius;
			}
			return center + axialSupport + radialDir;
		}

		static const std::array<Vector3, 8>& GetCylinderFaces()
		{
			// Approximation of top faces
			static const std::array<Vector3, 8> CylinderFaces =
			{
				Vector3(0.0f,		1.0f,	1.0f),
				Vector3(0.70710678f,	1.0f,	0.70710678f),
				Vector3(1.0f,		1.0f,	0.0f),
				Vector3(0.70710678f,	1.0f,	-0.70710678f),
				Vector3(-0.0f,		1.0f,	-1.0f),
				Vector3(-0.70710678f,	1.0f,	-0.70710678f),
				Vector3(-1.0f,		1.0f,	0.0f),
				Vector3(-0.70710678f,	1.0f,	0.70710678f)
			};
			return CylinderFaces;
		}

		int GetSupportFace(const Vector3& Direction, Vector3* FacePoints) const;

		void GetMesh(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices, std::vector<Vector3>& Normals);

		void GetWireframe(std::vector<Vector3>& Vertices, std::vector<uint16_t>& Indices);
	};

	static_assert(sizeof(Cylinder3) == 32, "sizeof(Cylinder3) not right");
}
