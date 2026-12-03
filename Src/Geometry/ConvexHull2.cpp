#include "ConvexHull2.h"
#include <algorithm>
#include <functional>

namespace Riemann
{
	template<typename Scalar>
	void ConvexHull_GrahamScan(const std::vector<Maths::TVector2<Scalar>>& points, std::vector<Maths::TVector2<Scalar>>* hull)
	{
		using Point = Maths::TVector2<Scalar>;
		std::vector<Point> sorted(points);
		std::sort(sorted.begin(), sorted.end(), [](const Point& a, const Point& b)
		{
			return a.y < b.y || (a.y == b.y && a.x < b.x);
		});
		sorted.erase(std::unique(sorted.begin(), sorted.end(), [](const Point& a, const Point& b)
		{
			return a.x == b.x && a.y == b.y;
		}), sorted.end());
		if (sorted.size() < 3)
		{
			*hull = sorted;
			return;
		}
		hull->clear();
		const std::function<void(const Point&, size_t)> append = [&](const Point& p, size_t start)
		{
			while (hull->size() >= start + 2)
			{
				const Point& a = (*hull)[hull->size() - 2];
				if ((hull->back() - a).Cross(p - a) > 0)
				{
					break;
				}
				hull->pop_back();
			}
			hull->push_back(p);
		};
		for (const Point& p : sorted)
		{
			append(p, 0);
		}
		const size_t last = hull->size() - 1;
		for (size_t i = sorted.size() - 1; i > 0; --i)
		{
			append(sorted[i - 1], last);
		}
		hull->pop_back();
	}

	template<typename Scalar>
	void ConvexHull_GiftWrapping(const std::vector<Maths::TVector2<Scalar>>& points, std::vector<Maths::TVector2<Scalar>>* hull)
	{
		using Point = Maths::TVector2<Scalar>;
		std::vector<Point> boundary;
		if (!points.empty())
		{
			const Point start = *std::min_element(points.begin(), points.end(), [](const Point& a, const Point& b)
			{
				return a.y < b.y || (a.y == b.y && a.x < b.x);
			});
			Point current = start;
			do
			{
				boundary.push_back(current);
				Point next = current;
				for (const Point& p : points)
				{
					const Point edge = next - current;
					const Point candidate = p - current;
					const Scalar cross = edge.Cross(candidate);
					if (cross < 0 || (cross == 0 && candidate.SquareLength() > edge.SquareLength()))
					{
						next = p;
					}
				}
				current = next;
			} while ((current.x != start.x || current.y != start.y) && boundary.size() < points.size());
		}
		hull->swap(boundary);
	}

	template<typename Scalar>
	void RotatingCaliper(const std::vector<Maths::TVector2<Scalar>>& convex, int* i1, int* i2)
	{
		const int count = static_cast<int>(convex.size());
		*i1 = count == 0 ? -1 : 0;
		*i2 = count > 1 ? 1 : *i1;
		if (count < 3)
		{
			return;
		}
		Scalar largest = 0;
		int j = 1;
		for (int i = 0; i < count; ++i)
		{
			const int next = (i + 1) % count;
			const Maths::TVector2<Scalar> edge = convex[next] - convex[i];
			while (std::abs(edge.Cross(convex[(j + 1) % count] - convex[i])) > std::abs(edge.Cross(convex[j] - convex[i])))
			{
				j = (j + 1) % count;
			}
			for (int endpoint : {i, next})
			{
				const Scalar distance = (convex[endpoint] - convex[j]).SquareLength();
				if (distance > largest)
				{
					largest = distance;
					*i1 = endpoint;
					*i2 = j;
				}
			}
		}
	}

	template void ConvexHull_GrahamScan(const std::vector<Maths::TVector2<float>>&, std::vector<Maths::TVector2<float>>*);
	template void ConvexHull_GiftWrapping(const std::vector<Maths::TVector2<float>>&, std::vector<Maths::TVector2<float>>*);
	template void RotatingCaliper(const std::vector<Maths::TVector2<float>>&, int*, int*);
	template void ConvexHull_GrahamScan(const std::vector<Maths::TVector2<double>>&, std::vector<Maths::TVector2<double>>*);
	template void ConvexHull_GiftWrapping(const std::vector<Maths::TVector2<double>>&, std::vector<Maths::TVector2<double>>*);
	template void RotatingCaliper(const std::vector<Maths::TVector2<double>>&, int*, int*);
}
