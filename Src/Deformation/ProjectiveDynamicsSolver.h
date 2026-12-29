#pragma once

#include <vector>
#include "../Maths/Vector3.h"
#include "../Maths/Matrix3.h"

namespace Riemann
{
#define MAX_NODES 100000
#define MAX_TETS 100000

	struct Node
	{
		Vector3 position;
		float mass;
		Node()
			: position(Vector3::Zero())
			, mass(0.0f)
		{
		}
		Node(const Vector3& _position, float _mass)
			: position(_position)
			, mass(_mass)
		{
		}
	};

	struct TetrahedralNode
	{
		int node[4];
		float weight;
		float volume;
		Matrix3 Dm;
		Matrix3 Bm;
		TetrahedralNode() = default;
		TetrahedralNode(int _n1, int _n2, int _n3, int _n4, float _weight, float _volume, const Matrix3& _Dm)
			: weight(_weight)
			, volume(_volume)
			, Dm(_Dm)
			, Bm(_Dm.Invertible() ? _Dm.Inverse() : Matrix3::Zero())
		{
			node[0] = _n1;
			node[1] = _n2;
			node[2] = _n3;
			node[3] = _n4;
		}
	};

	class TetrahedralMesh
	{
	public:
		TetrahedralMesh();
		~TetrahedralMesh();

		void AddNode(const Node& node)
		{
			m_nodes.push_back(node);
			m_restpos.push_back(node.position);
		}

		Matrix3 GenerateD(const Vector3& v0, const Vector3& v1, const Vector3& v2, const Vector3& v3) const
		{
			return Matrix3(
				v0.x - v3.x, v1.x - v3.x, v2.x - v3.x,
				v0.y - v3.y, v1.y - v3.y, v2.y - v3.y,
				v0.z - v3.z, v1.z - v3.z, v2.z - v3.z);
		}

		void AddTetrahedral(int t1, int t2, int t3, int t4, float weight)
		{
			const Matrix3 Dm = GenerateD(m_restpos[(size_t)t1], m_restpos[(size_t)t2], m_restpos[(size_t)t3], m_restpos[(size_t)t4]);
			const float vol = (1.0f / 6.0f) * fabsf(Dm.Determinant());
			m_tets.push_back(TetrahedralNode(t1, t2, t3, t4, weight, vol, Dm));
		}

		void AddTetrahedral(int t[4], float weight)
		{
			AddTetrahedral(t[0], t[1], t[2], t[3], weight);
		}

		const Node& GetNode(int index) const
		{
			return m_nodes[(size_t)index];
		}

		Node& GetNode(int index)
		{
			return m_nodes[(size_t)index];
		}

		void SetPosition(int index, const Vector3& pos)
		{
			m_nodes[(size_t)index].position = pos;
			m_restpos[(size_t)index] = pos;
		}

		const Vector3& GetPosition(int index) const
		{
			return m_nodes[(size_t)index].position;
		}

		const TetrahedralNode* GetTetrahedral(int index) const
		{
			if (index < 0 || (size_t)index >= m_tets.size())
			{
				return nullptr;
			}
			return &m_tets[(size_t)index];
		}

		const Vector3& GetRestPosition(int index) const
		{
			return m_restpos[(size_t)index];
		}

		int GetNumNodes() const
		{
			return (int)m_nodes.size();
		}

		int GetNumTetrahedrals() const
		{
			return (int)m_tets.size();
		}

		void GetTransforms(int tetindex, Matrix3& Ds, Matrix3& F, Matrix3& R, Matrix3& S) const;

		Matrix3 GetRotationMatrix(int tetindex, Matrix3& Ds) const;

		Vector3 GetCentroid(int i, int j) const;

	private:
		std::vector<Node> m_nodes;
		std::vector<Vector3> m_restpos;
		std::vector<TetrahedralNode> m_tets;
	};

#define MAX_ITERATIONS 5
#define DAMPING 0.95f

	class ProjectiveDynamicsSolver
	{
	public:
		explicit ProjectiveDynamicsSolver(TetrahedralMesh* _tetmesh);
		~ProjectiveDynamicsSolver();

		void Init();
		void Simulate();

		void SetPosition(int nodeindex, Vector3 pos);
		void SetVelocity(int nodeindex, Vector3 vel);
		void SetExtForce(int nodeindex, Vector3 force);
		void AddExtForce(int nodeindex, Vector3 force);
		void SetPinnedNode(int node, bool isConstrained);

	private:
		void InitLaplacianMatrix();
		void InitMassMatrix();
		void InitSystemMatrix();
		void SolveLinearSystem();
		bool IsConstrainedNode(int node) const;

	private:
		TetrahedralMesh* m_tetmesh;
		float m_DT;
		int m_nNodes;
		int m_nTets;
		int m_nDof;
		bool m_systemDirty;

		std::vector<float> m_nodeMass;
		std::vector<int> m_lapRowPtr;
		std::vector<int> m_lapColIdx;
		std::vector<float> m_lapVal;
		std::vector<float> m_lapDiag;

		std::vector<int> m_sysRowPtr;
		std::vector<int> m_sysColIdx;
		std::vector<float> m_sysVal;
		std::vector<float> m_sysInvDiag;

		std::vector<int> m_dirichletRowPtr;
		std::vector<int> m_dirichletColIdx;
		std::vector<float> m_dirichletVal;

		std::vector<float> m_qn;
		std::vector<float> m_q;
		std::vector<float> m_sn;
		std::vector<float> m_v;
		std::vector<float> m_fext;
		std::vector<float> m_b;
		std::vector<uint8_t> m_pinned;
		std::vector<Vector3> m_pinTargets;

		std::vector<float> m_cgR;
		std::vector<float> m_cgZ;
		std::vector<float> m_cgD;
		std::vector<float> m_cgQ;
	};
}
