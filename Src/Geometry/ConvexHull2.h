#pragma once

#include <vector>
#include "../Maths/Vector2.h"

namespace Riemann
{
	// Find the ConvexHull, O(N*logN) time, O(N) space
	template<typename Scalar>
	void ConvexHull_GrahamScan(const std::vector<Maths::TVector2<Scalar>>& points, std::vector<Maths::TVector2<Scalar>>* hull);

	// Find the ConvexHull, O(N*M) time, O(1) space
	template<typename Scalar>
	void ConvexHull_GiftWrapping(const std::vector<Maths::TVector2<Scalar>>& points, std::vector<Maths::TVector2<Scalar>>* hull);

	// Given a convex polygon, find the i1, i2 which maximize the |convex[i1] - convex[i2]|
	template<typename Scalar>
	void RotatingCaliper(const std::vector<Maths::TVector2<Scalar>>& convex, int* i1, int* i2);
}