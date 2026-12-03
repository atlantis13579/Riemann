#pragma once

#include <vector>
#include "../Maths/Vector3.h"
#include "../Maths/Matrix3.h"

namespace Riemann
{
	template<typename Scalar>
	struct THullFace3
	{
		Maths::TVector3<Scalar>				norm;
		Scalar				w;
		std::vector<short>	verts;
	};

	template<typename Scalar>
	struct TConvexHull3
	{
		std::vector<Maths::TVector3<Scalar>>	verts;
		std::vector<THullFace3<Scalar>>	faces;
	};

	template<typename Scalar>
	struct TConvexHull3Options
	{
		Scalar DistanceTolerance = Scalar(80) * std::numeric_limits<Scalar>::epsilon();
	};

	template<typename Scalar>
	bool BuildConvexHull3(const Maths::TVector3<Scalar>* Points, int NumPoints, TConvexHull3<Scalar>& OutHull, const TConvexHull3Options<Scalar>& Options = TConvexHull3Options<Scalar>());
	template<typename Scalar>
	bool BuildConvexHull3(const std::vector<Maths::TVector3<Scalar>>& Points, TConvexHull3<Scalar>& OutHull, const TConvexHull3Options<Scalar>& Options = TConvexHull3Options<Scalar>());

	using HullFace3d = THullFace3<float>;
	using ConvexHull3d = TConvexHull3<float>;
	using ConvexHull3Options = TConvexHull3Options<float>;

	Matrix3 ComputePointCloudInertiaTensor_PCA(const Vector3* Vertices, int NumVertices);

	Matrix3 ComputePolyhedralInertiaTensor_VolumeIntegration(const ConvexHull3d& hull, float density, float& Volume, float& Mass, Vector3& CenterOfMass);
}
