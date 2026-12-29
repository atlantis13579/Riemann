#pragma once

#include <algorithm>
#include <limits.h>
#include <utility>
#include <vector>
#include "../../Maths/Vector2.h"

template<typename T>
bool RasterizeLineBresenham(T* cell, int nx, int ny, int x1, int y1, int x2, int y2, T value)
{
	if (cell == nullptr || nx <= 0 || ny <= 0)
	{
		return false;
	}

	int F = 0;
	int x = 0;
	int y = 0;
	if (x1 > x2)
	{
		std::swap(x1, x2);
		std::swap(y1, y2);
	}

	if (x1 == x2)
	{
		if (y1 > y2)
		{
			std::swap(y1, y2);
		}
		if (x1 < 0 || x1 >= nx)
		{
			return true;
		}
		const int yStart = std::max(0, y1);
		const int yEnd = std::min(ny - 1, y2);
		for (y = yStart; y <= yEnd; ++y)
		{
			cell[y * nx + x1] = value;
		}
		return true;
	}
	else if (y1 == y2)
	{
		if (y1 < 0 || y1 >= ny)
		{
			return true;
		}
		const int xStart = std::max(0, x1);
		const int xEnd = std::min(nx - 1, x2);
		for (x = xStart; x <= xEnd; ++x)
		{
			cell[y1 * nx + x] = value;
		}
		return true;
	}

	const int dy = y2 - y1;
	const int dx = x2 - x1;
	const int dy2 = (dy << 1);
	const int dx2 = (dx << 1);
	const int dy2_minus_dx2 = dy2 - dx2;
	const int dy2_plus_dx2 = dy2 + dx2;

	if (dy >= 0)
	{
		if (dy <= dx)
		{
			F = dy2 - dx;
			x = x1;
			y = y1;
			while (x <= x2)
			{
				if (x >= 0 && x < nx && y >= 0 && y < ny)
				{
					cell[y * nx + x] = value;
				}
				if (F <= 0)
				{
					F += dy2;
				}
				else
				{
					++y;
					F += dy2_minus_dx2;
				}
				++x;
			}
		}
		else
		{
			F = dx2 - dy;
			x = x1;
			y = y1;
			while (y <= y2)
			{
				if (x >= 0 && x < nx && y >= 0 && y < ny)
				{
					cell[y * nx + x] = value;
				}
				if (F <= 0)
				{
					F += dx2;
				}
				else
				{
					++x;
					F -= dy2_minus_dx2;
				}
				++y;
			}
		}
	}
	else
	{
		if (dx >= -dy)
		{
			F = -dy2 - dx;
			x = x1;
			y = y1;
			while (x <= x2)
			{
				if (x >= 0 && x < nx && y >= 0 && y < ny)
				{
					cell[y * nx + x] = value;
				}
				if (F <= 0)
				{
					F -= dy2;
				}
				else
				{
					--y;
					F -= dy2_plus_dx2;
				}
				++x;
			}
		}
		else
		{
			F = dx2 + dy;
			x = x1;
			y = y1;
			while (y >= y2)
			{
				if (x >= 0 && x < nx && y >= 0 && y < ny)
				{
					cell[y * nx + x] = value;
				}
				if (F <= 0)
				{
					F += dx2;
				}
				else
				{
					++x;
					F += dy2_plus_dx2;
				}
				--y;
			}
		}
	}
	return true;
}

template<typename T>
bool RasterizeLineBresenham(T* cell, int nx, int x1, int y1, int x2, int y2, T value)
{
	return RasterizeLineBresenham(cell, nx, INT_MAX, x1, y1, x2, y2, value);
}

template<typename T>
void RasterizePolygon(T* cell, int nx, int ny, const std::vector<Vector2i>& polygons, T Value)
{
	if (cell == nullptr || nx <= 0 || ny <= 0 || polygons.empty())
	{
		return;
	}
	for (size_t j = 0; j < polygons.size(); ++j)
	{
		const size_t k = (j + 1) % polygons.size();
		const int x1 = polygons[j].x;
		const int y1 = polygons[j].y;
		const int x2 = polygons[k].x;
		const int y2 = polygons[k].y;
		RasterizeLineBresenham(cell, nx, ny, x1, y1, x2, y2, Value);
	}
}
