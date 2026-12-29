#pragma once

#include "../Maths/Vector2.h"

class OrientedBox2
{
public:
	Vector2	Center;
	Vector2	HalfExtent;
	float	Rot;

	OrientedBox2(const Vector2& _c, const Vector2& _h, float _rot)
	{
		Center = _c;
		HalfExtent = _h;
		Rot = _rot;
	}

public:
	Vector2 Support(const Vector2& Dir) const
	{
		const Vector2 DirLocal = Dir.Rotate(-Rot);
		const Vector2 OffsetLocal(
			DirLocal.x >= 0.0f ? HalfExtent.x : -HalfExtent.x,
			DirLocal.y >= 0.0f ? HalfExtent.y : -HalfExtent.y);
		return Center + OffsetLocal.Rotate(Rot);
	}
};