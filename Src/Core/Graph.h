#pragma once

#include <assert.h>
#include <algorithm>
#include <queue>
#include <set>
#include <vector>

namespace Riemann
{
	template <typename N>
	struct Graph
	{
		struct Edge
		{
			Edge(int _n0, int _n1) : n0(_n0), n1(_n1) {}
			int n0;
			int n1;
		};
		std::vector<N>		nodes;
		std::vector<Edge>	edges;

		void AddNode(const N& v)
		{
			nodes.push_back(v);
		}

		void AddEdge(int s, int e)
		{
			edges.emplace_back(s, e);
		}

		// Kahn's Algorithm for Topological Sort
		bool HasCycle() const
		{
			int n = (int)nodes.size();
			if (n <= 0)
			{
				return false;
			}

			std::vector<std::vector<int>> adjs(n);
			std::vector<int> degree(n, 0);
			for (size_t i = 0; i < edges.size(); ++i)
			{
				Edge e = edges[i];
				if (e.n0 < 0 || e.n0 >= n || e.n1 < 0 || e.n1 >= n)
				{
					continue;
				}
				if (e.n0 == e.n1)
				{
					return true;
				}
				adjs[e.n0].push_back(e.n1);
				degree[e.n1] += 1;
			}

			std::queue<int> qu;
			for (int i = 0; i < n; ++i)
			{
				if (degree[i] == 0)
				{
					qu.push(i);
				}
			}

			int visited = 0;
			while (!qu.empty())
			{
				int c = qu.front();
				qu.pop();
				++visited;

				const std::vector<int>& neighbors = adjs[c];
				for (size_t i = 0; i < neighbors.size(); ++i)
				{
					int next = neighbors[i];
					assert(degree[next] > 0);
					degree[next] -= 1;
					if (degree[next] == 0)
					{
						qu.push(next);
					}
				}
			}

			return visited != n;
		}

		void BuildAdjacencyMatrix(std::vector<bool>& adjs) const
		{
			size_t n = nodes.size();
			adjs.resize(n*n, false);
			for (size_t i = 0; i < edges.size(); ++i)
			{
				Edge e = edges[i];
				adjs[e.n0 * n + e.n1] = true;
			}
		}
	
		void BuildDegreeMatrix(std::vector<int>& degrees) const
		{
			size_t n = nodes.size();
			degrees.resize(n, 0);
			for (size_t i = 0; i < edges.size(); ++i)
			{
				Edge e = edges[i];
				degrees[e.n1] += 1;
			}
		}
	
		void BuildSparseAdjacencyMatrix(std::vector<int>& entry, std::vector<int>& adjs)
		{
			std::vector<Edge>	edges1 = edges;
			std::vector<Edge>	edges2 = edges;

			struct EdgeOrder
			{
				bool operator()(const Edge& a, const Edge& b) const
				{
					if (a.n0 == b.n0)
						return a.n1 < b.n1;
					return a.n0 < b.n0;
				}
			};
			const EdgeOrder sort{};
		
			// Make Edge Ascending
			for (size_t i = 0; i < edges1.size(); ++i)
			{
				Edge &a = edges1[i];
				if (a.n0 > a.n1)
				{
					std::swap(a.n0, a.n1);
				}
			}
		
			std::sort(edges1.begin(), edges1.end(), sort);
		
			// Make Edge Descending
			for (size_t i = 0; i < edges2.size(); ++i)
			{
				Edge& a = edges2[i];
				if (a.n0 < a.n1)
				{
					std::swap(a.n0, a.n1);
				}
			}
			std::sort(edges2.begin(), edges2.end(), sort);
		
			entry.resize(nodes.size());
			adjs.clear();
		
			for (size_t i = 0; i < entry.size(); ++i)
			{
				entry[i] = -1;
			}
		
			// Merge edges1 and edges2
			size_t pivot1 = 0, pivot2 = 0;
			int n = (int)nodes.size();
			for (int i = 0; i < n; ++i)
			{
				size_t size_old = adjs.size();
			
				while (pivot2 < edges2.size() && edges2[pivot2].n0 == i)
				{
					adjs.push_back(edges2[pivot2].n1);
					pivot2++;
				}
			
				while (pivot1 < edges1.size() && edges1[pivot1].n0 == i)
				{
					if (edges1[pivot1].n0 != edges1[pivot1].n1)
					{
						adjs.push_back(edges1[pivot1].n1);
					}
					pivot1++;
				}
			
				if (adjs.size() > size_old)
				{
					entry[i] = (int)size_old;
				}
			}
		}
	
		static bool GetAdjacencyList(const std::vector<int>& entry, int adjs, int n0, int *entry0, int *entry1)
		{
			if (entry[n0] == -1)
			{
				return false;
			}
		
			int j0 = entry[n0], j1 = adjs - 1;
			for (size_t j = n0 + 1; j < entry.size(); ++j)
			{
				if (entry[j] != -1)
				{
					j1 = entry[j] - 1;
					break;
				}
			}
		
			*entry0 = j0;
			*entry1 = j1;
			return true;
		}
	};

	template <typename N, typename E>
	struct GraphNE
	{
		struct Edge
		{
			Edge(int _n0, int _n1, const E& _obj, int _edge_idx = -1) : n0(_n0), n1(_n1), obj(_obj), edge_idx(_edge_idx) {}
			int n0;
			int n1;
			E   obj;
			int edge_idx;
		};
		struct EdgeAdj
		{
			EdgeAdj(int _n1, const E& _obj, int _edge_idx = -1) : n1(_n1), obj(_obj), edge_idx(_edge_idx) {}
			int n1;
			E   obj;
			int edge_idx;
		};
		std::vector<N>		nodes;
		std::vector<Edge>	edges;

		void AddNode(const N& n)
		{
			nodes.push_back(n);
		}

		void AddEdge(int n1, int n2, const E& e)
		{
			edges.emplace_back(n1, n2, e);
		}

		void BuildSparseAdjacencyMatrix(std::vector<int>& entry, std::vector<EdgeAdj>& adjs)
		{
			std::vector<Edge>  edges1 = edges;
			std::vector<Edge>  edges2 = edges;

			// Make Edge Ascending
			for (size_t i = 0; i < edges1.size(); ++i)
			{
				Edge& a = edges1[i];
				a.edge_idx = (int)i;
				if (a.n0 > a.n1)
				{
					std::swap(a.n0, a.n1);
				}
			}

			struct EdgeOrder
			{
				bool operator()(const Edge& a, const Edge& b) const
				{
					if (a.n0 == b.n0)
					{
						return a.n1 < b.n1;
					}
					return a.n0 < b.n0;
				}
			};
			const EdgeOrder sort{};

			std::sort(edges1.begin(), edges1.end(), sort);

			// Make Edge Descending
			for (size_t i = 0; i < edges2.size(); ++i)
			{
				Edge& a = edges2[i];
				a.edge_idx = (int)i;
				if (a.n0 < a.n1)
				{
					std::swap(a.n0, a.n1);
				}
			}
			std::sort(edges2.begin(), edges2.end(), sort);

			entry.resize(nodes.size());
			adjs.clear();

			for (size_t i = 0; i < entry.size(); ++i)
			{
				entry[i] = -1;
			}

			// Merge edges1 and edges2
			size_t pivot1 = 0, pivot2 = 0;
			int n = (int)nodes.size();
			for (int i = 0; i < n; ++i)
			{
				size_t size_old = adjs.size();

				while (pivot2 < edges2.size() && edges2[pivot2].n0 == i)
				{
					adjs.emplace_back(edges2[pivot2].n1, edges2[pivot2].obj, edges2[pivot2].edge_idx);
					pivot2++;
				}

				while (pivot1 < edges1.size() && edges1[pivot1].n0 == i)
				{
					if (edges1[pivot1].n0 != edges1[pivot1].n1)
					{
						adjs.emplace_back(edges1[pivot1].n1, edges1[pivot1].obj, edges1[pivot1].edge_idx);
					}
					pivot1++;
				}

				if (adjs.size() > size_old)
				{
					entry[i] = (int)size_old;
				}
			}
		}

		void BuildNodeIslands(const std::vector<bool>& separate, std::vector<std::vector<N>>* islands)
		{
			islands->clear();

			std::vector<bool> in_island;
			std::vector<int> entry;
			std::vector<EdgeAdj> adjs;
			BuildSparseAdjacencyMatrix(entry, adjs);

			int n = (int)nodes.size();

			in_island.resize(n);
			for (int i = 0; i < n; ++i)
			{
				in_island[i] = false;
			}

			for (int i = 0; i < n; ++i)
			{
				if (entry[i] == -1 || separate[i] || in_island[i])
				{
					continue;
				}

				std::vector<N> island;

				// BFS
				std::queue<int> qu;
				std::set<int> in_queue;
				qu.push(i);
				in_queue.insert(i);
				while (!qu.empty())
				{
					int curr = qu.front();
					qu.pop();

					island.push_back(nodes[curr]);
					in_island[curr] = true;

					if (entry[curr] == -1 || separate[curr])
					{
						continue;
					}

					int j0, j1;
					Graph<N>::GetAdjacencyList(entry, (int)adjs.size(), curr, &j0, &j1);
					assert(j0 <= j1);

					for (int j = j0; j <= j1; ++j)
					{
						if (in_queue.count(adjs[j].n1) != 0)
							continue;
						qu.push(adjs[j].n1);
						in_queue.insert(adjs[j].n1);
					}
				}

				islands->push_back(std::move(island));
			}
		}

		void BuildEdgeIslands(const std::vector<bool>& separate, std::vector<std::vector<E>>* islands)
		{
			islands->clear();

			std::vector<bool> in_island;
			std::vector<int> entry;
			std::vector<EdgeAdj> adjs;
			BuildSparseAdjacencyMatrix(entry, adjs);
		
			int n = (int)nodes.size();
			std::vector<bool> visited_edge(edges.size(), false);

			in_island.resize(n);
			for (int i = 0; i < n; ++i)
			{
				in_island[i] = false;
			}

			for (int i = 0; i < n; ++i)
			{
				if (entry[i] == -1 || separate[i] || in_island[i])
				{
					continue;
				}

				std::vector<E> island;

				// BFS
				std::queue<int> qu;
				std::vector<bool> in_queue(n, false);
				qu.push(i);
				in_queue[i] = true;
				while (!qu.empty())
				{
					int curr = qu.front();
					qu.pop();

					in_island[curr] = true;

					if (entry[curr] == -1 || separate[curr])
					{
						continue;
					}

					int j0 = 0;
					int j1 = 0;
					Graph<N>::GetAdjacencyList(entry, (int)adjs.size(), curr, &j0, &j1);
					assert(j0 <= j1);

					for (int j = j0; j <= j1; ++j)
					{
						const int edge_idx = adjs[j].edge_idx;
						if (edge_idx >= 0 && (size_t)edge_idx < visited_edge.size())
						{
							if (visited_edge[edge_idx])
							{
								continue;
							}
							visited_edge[edge_idx] = true;
						}
						island.push_back(adjs[j].obj);
						const int neighbor = adjs[j].n1;
						if (neighbor >= 0 && neighbor < n && !in_queue[neighbor])
						{
							qu.push(neighbor);
							in_queue[neighbor] = true;
						}
					}
				}

				islands->push_back(std::move(island));
			}
		}

	};

}
