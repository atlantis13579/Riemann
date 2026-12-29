
#include "ImageProcessing.h"

#include <algorithm>
#include <cmath>
#include <vector>
#include <queue>
#include <map>

const int kMinPolygonPoints = 5;

int triangle_area(const Vector2i& p1, const Vector2i& p2, const Vector2i& p3)
{
	return std::abs((p2 - p1).Cross(p3 - p1));
}

namespace
{
	struct VWHeapNode
	{
		int area;
		int index;
		int version;

		bool operator>(const VWHeapNode& other) const
		{
			if (area != other.area)
			{
				return area > other.area;
			}
			return index > other.index;
		}
	};
}

void PolygonSimplification_VisvalingamWhyatt(std::vector<Vector2i>& polygon, int treshold)
{
	const int num = (int)polygon.size();
	if (num <= kMinPolygonPoints)
	{
		return;
	}

	std::vector<int> prev(num);
	std::vector<int> next(num);
	std::vector<int> version(num, 0);
	std::vector<unsigned char> removed(num, 0);
	std::priority_queue<VWHeapNode, std::vector<VWHeapNode>, std::greater<VWHeapNode>> minHeap;

	for (int i = 0; i < num; ++i)
	{
		prev[i] = (i + num - 1) % num;
		next[i] = (i + 1) % num;
		const int area = triangle_area(polygon[i], polygon[prev[i]], polygon[next[i]]);
		VWHeapNode node;
		node.area = area;
		node.index = i;
		node.version = 0;
		minHeap.push(node);
	}

	int remaining = num;
	while (remaining > kMinPolygonPoints && !minHeap.empty())
	{
		const VWHeapNode top = minHeap.top();
		minHeap.pop();

		if (removed[top.index] != 0 || top.version != version[top.index])
		{
			continue;
		}
		if (top.area > treshold)
		{
			break;
		}

		const int p = prev[top.index];
		const int n = next[top.index];
		removed[top.index] = 1;
		next[p] = n;
		prev[n] = p;
		--remaining;

		if (remaining <= 2)
		{
			break;
		}

		version[p] += 1;
		VWHeapNode prevNode;
		prevNode.area = std::max(top.area, triangle_area(polygon[p], polygon[prev[p]], polygon[next[p]]));
		prevNode.index = p;
		prevNode.version = version[p];
		minHeap.push(prevNode);

		if (n != p)
		{
			version[n] += 1;
			VWHeapNode nextNode;
			nextNode.area = std::max(top.area, triangle_area(polygon[n], polygon[prev[n]], polygon[next[n]]));
			nextNode.index = n;
			nextNode.version = version[n];
			minHeap.push(nextNode);
		}
	}

	std::vector<Vector2i> compacted;
	compacted.reserve((size_t)remaining);
	for (int i = 0; i < num; ++i)
	{
		if (removed[i] == 0)
		{
			compacted.push_back(polygon[i]);
		}
	}
	polygon.swap(compacted);
}

static int distanceToSegment(const Vector2i& p, const Vector2i& start, const Vector2i& end)
{
	const float dx = (float)(end.x - start.x);
	const float dy = (float)(end.y - start.y);
	const float lenSq = dx * dx + dy * dy;
	if (lenSq <= 1.0e-6f)
	{
		const float px = (float)(p.x - start.x);
		const float py = (float)(p.y - start.y);
		return (int)sqrtf(px * px + py * py);
	}

	float t = ((float)(p.x - start.x) * dx + (float)(p.y - start.y) * dy) / lenSq;
	t = std::max(0.0f, std::min(1.0f, t));
	const float projX = (float)start.x + t * dx;
	const float projY = (float)start.y + t * dy;
	const float diffX = (float)p.x - projX;
	const float diffY = (float)p.y - projY;
	return (int)sqrtf(diffX * diffX + diffY * diffY);
}

static void _douglas_peucker(const std::vector<Vector2i>& points, int istart, int iend, int treshold, std::vector<Vector2i>* filtered)
{
	if (iend - istart < 2)
	{
		return;
	}

	int dmax = 0;
	int index = istart;
	for (int i = istart + 1; i < iend; ++i)
	{
		const int d = distanceToSegment(points[i], points[istart], points[iend]);
		if (d > dmax)
		{
			index = i;
			dmax = d;
		}
	}

	if (dmax > treshold && index > istart && index < iend)
	{
		_douglas_peucker(points, istart, index, treshold, filtered);
		filtered->push_back(points[index]);
		_douglas_peucker(points, index, iend, treshold, filtered);
	}
}

void SegmentsSimplification_DouglasPeucker(std::vector<Vector2i>& polygon, int treshold, std::vector<Vector2i>* filtered)
{
	if (filtered == nullptr)
	{
		return;
	}
	filtered->clear();
	if (polygon.size() <= 2)
	{
		*filtered = polygon;
		return;
	}
	filtered->push_back(polygon.front());
	_douglas_peucker(polygon, 0, (int)polygon.size() - 1, treshold, filtered);
	filtered->push_back(polygon.back());
}

static float dot_product(const Vector2i& a, const Vector2i& b, const Vector2i& c)
{
	Vector2 ab = Vector2((float)(a.x - b.x), (float)(a.y - b.y));
	Vector2 cb = Vector2((float)(c.x - b.x), (float)(c.y - b.y));
	if (ab.SquareLength() <= 1.0e-12f || cb.SquareLength() <= 1.0e-12f)
	{
		return -1.0f;
	}
	ab.Normalize();
	cb.Normalize();
	return ab.Dot(cb);
}

void ConcaveHullSimplification(std::vector<Vector2i>& polygon, int treshold, std::vector<Vector2i>* new_polygon)
{
	if (new_polygon == nullptr)
	{
		return;
	}
	new_polygon->clear();
	if (polygon.size() < 3)
	{
		*new_polygon = polygon;
		return;
	}

	int max_i = -1;
	float max_dot = -2.0f;
	const int n = (int)polygon.size();
	for (int i = 0; i < n; ++i)
	{
		const float dot = dot_product(polygon[(i + n - 1) % n], polygon[i], polygon[(i + 1) % n]);
		if (dot > max_dot)
		{
			max_dot = dot;
			max_i = i;
		}
	}

	const float inflection_treshold = cosf(120.0f * 3.14159265f / 180.0f);

	if (max_i < 0)
	{
		*new_polygon = polygon;
		return;
	}

	std::vector<Vector2i> temp;
	std::vector<Vector2i> simply;

	int curr = max_i;
	int next = (curr + 1) % n;

	temp.push_back(polygon[curr]);
	while (true)
	{
		const bool need_break = (max_i == next);

		const float dot = dot_product(polygon[curr], polygon[next], polygon[(next + 1) % n]);
		temp.push_back(polygon[next]);
		if (dot > inflection_treshold || need_break)
		{
			simply.clear();
			SegmentsSimplification_DouglasPeucker(temp, treshold, &simply);
			if (simply.size() >= 2)
			{
				for (size_t j = 0; j + 1 < simply.size(); ++j)
				{
					new_polygon->push_back(simply[j]);
				}
			}
			temp.clear();

			curr = next;
			temp.push_back(polygon[curr]);
		}
		next = (next + 1) % n;

		if (need_break)
		{
			break;
		}
	}
}
