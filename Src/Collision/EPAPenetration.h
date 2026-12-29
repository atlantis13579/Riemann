#pragma once

#include "../CollisionPrimitive/Simplex.h"

namespace Riemann
{
	enum class EPA_status
	{
		Valid,
		Touching,
		Degenerated,
		NonConvex,
		InvalidHull,
		OutOfFaces,
		OutOfVertices,
		AccuraryReached,
		FallBack,
		Failed
	};

	class EPAPenetration
	{
	public:
		EPA_status	status;
		Vector3		penetration_normal;
		float		penetration_depth;
		Vector3		p1;
		Vector3		p2;
		Simplex		result;

		EPAPenetration()
		{
			status = EPA_status::Failed;
			penetration_normal = Vector3(0, 0, 0);
			penetration_depth = 0.0f;
			p1 = Vector3(0, 0, 0);
			p2 = Vector3(0, 0, 0);
		}

		EPA_status Solve(const Simplex& simplex);
	};
}
