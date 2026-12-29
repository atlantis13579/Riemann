#pragma once

#include <cstring>
#include "../Maths/Vector2.h"

#define MAX_CONVEX_VERTICES		(8)

class Convex2
{
public:
	Vector2	Vertices[MAX_CONVEX_VERTICES];
	int		NumVertices;
	float	Rot;

	Convex2(const Vector2* _pv, const int _n)
	{
		const int count = _n < 0 ? 0 : (_n > MAX_CONVEX_VERTICES ? MAX_CONVEX_VERTICES : _n);
		if (_pv != nullptr && count > 0)
		{
			memcpy(Vertices, _pv, sizeof(Vertices[0]) * (size_t)count);
		}
		NumVertices = count;
		Rot = 0.0f;
	}

	Vector2 Support(const Vector2& Dir) const
	{
		if (NumVertices <= 0)
		{
			return Vector2::Zero();
		}
		const Vector2 localDir = Dir.Rotate(-Rot);
		float max_proj = -FLT_MAX;
		int max_i = 0;
		for (int i = 0; i < NumVertices; ++i)
		{
			const float proj = localDir.Dot(Vertices[i]);
			if (proj >= max_proj)
			{
				max_proj = proj;
				max_i = i;
			}
		}
		return Vertices[max_i].Rotate(Rot);
	}
};
