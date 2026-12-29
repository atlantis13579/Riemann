#include "ProjectiveDynamicsSolver.h"
#include "TetrahedralMaterial.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace Riemann
{
	namespace
	{
		Matrix3 ClosestProperRotation(const Matrix3& F)
		{
			DeformationGradient Grad;
			for (int row = 0; row < 3; ++row)
			{
				for (int col = 0; col < 3; ++col)
				{
					Grad[row][col] = (double)F(row, col);
				}
			}
			const DeformationGradient Rot = TetrahedralElasticity::ClosestRotation(Grad);
			return Matrix3(
				(float)Rot[0][0], (float)Rot[0][1], (float)Rot[0][2],
				(float)Rot[1][0], (float)Rot[1][1], (float)Rot[1][2],
				(float)Rot[2][0], (float)Rot[2][1], (float)Rot[2][2]);
		}

		void ComputeElementGradients(const Matrix3& Bm, Vector3 outGrad[4])
		{
			outGrad[0] = Vector3(Bm(0, 0), Bm(0, 1), Bm(0, 2));
			outGrad[1] = Vector3(Bm(1, 0), Bm(1, 1), Bm(1, 2));
			outGrad[2] = Vector3(Bm(2, 0), Bm(2, 1), Bm(2, 2));
			outGrad[3] = -(outGrad[0] + outGrad[1] + outGrad[2]);
		}

		float DotArray(const std::vector<float>& a, const std::vector<float>& b)
		{
			double sum = 0.0;
			for (size_t i = 0; i < a.size(); ++i)
			{
				sum += (double)a[i] * (double)b[i];
			}
			return (float)sum;
		}
	}

	TetrahedralMesh::TetrahedralMesh()
	{
	}

	TetrahedralMesh::~TetrahedralMesh()
	{
	}

	void TetrahedralMesh::GetTransforms(int tetindex, Matrix3& Ds, Matrix3& F, Matrix3& R, Matrix3& S) const
	{
		const TetrahedralNode* t = GetTetrahedral(tetindex);
		if (t == nullptr)
		{
			F = Matrix3::Identity();
			R = Matrix3::Identity();
			S = Matrix3::Identity();
			return;
		}

		F = Ds * t->Bm;
		R = ClosestProperRotation(F);
		S = R.Transpose() * F;
	}

	Matrix3 TetrahedralMesh::GetRotationMatrix(int tetindex, Matrix3& Ds) const
	{
		const TetrahedralNode* t = GetTetrahedral(tetindex);
		if (t == nullptr)
		{
			return Matrix3::Identity();
		}

		const Matrix3 F = Ds * t->Bm;
		return ClosestProperRotation(F);
	}

	Vector3 TetrahedralMesh::GetCentroid(int index1, int index2) const
	{
		int count = 0;
		Vector3 curr = Vector3(0.0f, 0.0f, 0.0f);

		for (int i = index1; i < index2; ++i)
		{
			const TetrahedralNode* t = GetTetrahedral(i);
			if (t == nullptr)
			{
				continue;
			}

			const int i0 = t->node[0];
			const int i1 = t->node[1];
			const int i2 = t->node[2];
			const int i3 = t->node[3];

			const Node& n0 = GetNode(i0);
			const Node& n1 = GetNode(i1);
			const Node& n2 = GetNode(i2);
			const Node& n3 = GetNode(i3);

			curr.x += (n0.position.x + n1.position.x + n2.position.x + n3.position.x) * 0.25f;
			curr.y += (n0.position.y + n1.position.y + n2.position.y + n3.position.y) * 0.25f;
			curr.z += (n0.position.z + n1.position.z + n2.position.z + n3.position.z) * 0.25f;

			++count;
		}

		if (count > 0)
		{
			curr.x /= (float)count;
			curr.y /= (float)count;
			curr.z /= (float)count;
		}

		return curr;
	}

	ProjectiveDynamicsSolver::ProjectiveDynamicsSolver(TetrahedralMesh* _tetmesh)
		: m_tetmesh(_tetmesh)
		, m_DT(1.0f / 60.0f)
		, m_nNodes(_tetmesh ? _tetmesh->GetNumNodes() : 0)
		, m_nTets(_tetmesh ? _tetmesh->GetNumTetrahedrals() : 0)
		, m_nDof(m_nNodes * 3)
		, m_systemDirty(true)
	{
		m_nodeMass.assign((size_t)m_nNodes, 0.0f);
		m_qn.assign((size_t)m_nDof, 0.0f);
		m_q.assign((size_t)m_nDof, 0.0f);
		m_sn.assign((size_t)m_nDof, 0.0f);
		m_v.assign((size_t)m_nDof, 0.0f);
		m_fext.assign((size_t)m_nDof, 0.0f);
		m_b.assign((size_t)m_nDof, 0.0f);
		m_pinned.assign((size_t)m_nNodes, 0);
		m_pinTargets.assign((size_t)m_nNodes, Vector3::Zero());

		for (int i = 0; i < m_nNodes; ++i)
		{
			const Vector3 pos = m_tetmesh->GetNode(i).position;
			m_q[(size_t)i * 3] = pos.x;
			m_q[(size_t)i * 3 + 1] = pos.y;
			m_q[(size_t)i * 3 + 2] = pos.z;
			m_qn[(size_t)i * 3] = pos.x;
			m_qn[(size_t)i * 3 + 1] = pos.y;
			m_qn[(size_t)i * 3 + 2] = pos.z;
			m_pinTargets[(size_t)i] = pos;
		}
	}

	ProjectiveDynamicsSolver::~ProjectiveDynamicsSolver()
	{
	}

	bool ProjectiveDynamicsSolver::IsConstrainedNode(int node) const
	{
		if (m_pinned[(size_t)node] != 0)
		{
			return true;
		}
		const float mass = m_nodeMass[(size_t)node];
		const float stiffness = (size_t)node < m_lapDiag.size() ? m_lapDiag[(size_t)node] : 0.0f;
		return mass <= 0.0f && stiffness <= 1.0e-12f;
	}

	void ProjectiveDynamicsSolver::SetPinnedNode(int node, bool isConstrained)
	{
		if (node < 0 || node >= m_nNodes)
		{
			return;
		}
		const uint8_t flag = isConstrained ? 1 : 0;
		if (m_pinned[(size_t)node] != flag)
		{
			m_pinned[(size_t)node] = flag;
			m_systemDirty = true;
		}
		if (isConstrained)
		{
			m_pinTargets[(size_t)node] = Vector3(
				m_q[(size_t)node * 3],
				m_q[(size_t)node * 3 + 1],
				m_q[(size_t)node * 3 + 2]);
		}
	}

	void ProjectiveDynamicsSolver::InitLaplacianMatrix()
	{
		m_lapRowPtr.assign((size_t)m_nNodes + 1, 0);
		m_lapColIdx.clear();
		m_lapVal.clear();
		m_lapDiag.assign((size_t)m_nNodes, 0.0f);

		if (m_nNodes <= 0)
		{
			return;
		}

		std::vector<std::vector<std::pair<int, float>>> adj((size_t)m_nNodes);
		for (int i = 0; i < m_nTets; ++i)
		{
			const TetrahedralNode* t = m_tetmesh->GetTetrahedral(i);
			if (t == nullptr || t->volume <= 0.0f || t->weight <= 0.0f)
			{
				continue;
			}

			Vector3 grad[4];
			ComputeElementGradients(t->Bm, grad);
			const float tetWeight = t->weight * t->volume;

			for (int a = 0; a < 4; ++a)
			{
				const int row = t->node[a];
				if (row < 0 || row >= m_nNodes)
				{
					continue;
				}
				for (int b = 0; b < 4; ++b)
				{
					const int col = t->node[b];
					if (col < 0 || col >= m_nNodes)
					{
						continue;
					}
					const float entry = tetWeight * grad[a].Dot(grad[b]);
					adj[(size_t)row].push_back(std::make_pair(col, entry));
				}
			}
		}

		for (int row = 0; row < m_nNodes; ++row)
		{
			std::vector<std::pair<int, float>>& entries = adj[(size_t)row];
			entries.push_back(std::make_pair(row, 0.0f));
			std::sort(entries.begin(), entries.end(),
				[](const std::pair<int, float>& lhs, const std::pair<int, float>& rhs)
				{
					return lhs.first < rhs.first;
				});

			m_lapRowPtr[(size_t)row] = (int)m_lapColIdx.size();
			int prevCol = -1;
			for (size_t k = 0; k < entries.size(); ++k)
			{
				const int col = entries[k].first;
				const float val = entries[k].second;
				if (col == prevCol)
				{
					m_lapVal.back() += val;
				}
				else
				{
					m_lapColIdx.push_back(col);
					m_lapVal.push_back(val);
					prevCol = col;
				}
			}

			for (int k = m_lapRowPtr[(size_t)row]; k < (int)m_lapColIdx.size(); ++k)
			{
				if (m_lapColIdx[(size_t)k] == row)
				{
					m_lapDiag[(size_t)row] = m_lapVal[(size_t)k];
					break;
				}
			}
		}
		m_lapRowPtr[(size_t)m_nNodes] = (int)m_lapColIdx.size();
	}

	void ProjectiveDynamicsSolver::InitMassMatrix()
	{
		m_nodeMass.assign((size_t)m_nNodes, 0.0f);
		for (int i = 0; i < m_nNodes; ++i)
		{
			const float mass = m_tetmesh->GetNode(i).mass;
			if (std::isfinite(mass) && mass > 0.0f)
			{
				m_nodeMass[(size_t)i] = mass;
			}
		}
	}

	void ProjectiveDynamicsSolver::InitSystemMatrix()
	{
		m_sysRowPtr.assign((size_t)m_nNodes + 1, 0);
		m_sysColIdx.clear();
		m_sysVal.clear();
		m_sysInvDiag.assign((size_t)m_nNodes, 1.0f);

		m_dirichletRowPtr.assign((size_t)m_nNodes + 1, 0);
		m_dirichletColIdx.clear();
		m_dirichletVal.clear();

		const float invDt2 = 1.0f / (m_DT * m_DT);
		for (int row = 0; row < m_nNodes; ++row)
		{
			m_sysRowPtr[(size_t)row] = (int)m_sysColIdx.size();
			m_dirichletRowPtr[(size_t)row] = (int)m_dirichletColIdx.size();

			if (IsConstrainedNode(row))
			{
				m_sysColIdx.push_back(row);
				m_sysVal.push_back(1.0f);
				m_sysInvDiag[(size_t)row] = 1.0f;
				continue;
			}

			const int begin = m_lapRowPtr[(size_t)row];
			const int end = m_lapRowPtr[(size_t)row + 1];
			for (int k = begin; k < end; ++k)
			{
				const int col = m_lapColIdx[(size_t)k];
				const float lapValue = m_lapVal[(size_t)k];
				if (col == row)
				{
					const float diag = m_nodeMass[(size_t)row] * invDt2 + lapValue;
					const float safeDiag = diag > 1.0e-12f ? diag : 1.0f;
					m_sysColIdx.push_back(col);
					m_sysVal.push_back(safeDiag);
					m_sysInvDiag[(size_t)row] = 1.0f / safeDiag;
				}
				else if (IsConstrainedNode(col))
				{
					if (fabsf(lapValue) > 0.0f)
					{
						m_dirichletColIdx.push_back(col);
						m_dirichletVal.push_back(lapValue);
					}
				}
				else if (fabsf(lapValue) > 0.0f)
				{
					m_sysColIdx.push_back(col);
					m_sysVal.push_back(lapValue);
				}
			}
		}

		m_sysRowPtr[(size_t)m_nNodes] = (int)m_sysColIdx.size();
		m_dirichletRowPtr[(size_t)m_nNodes] = (int)m_dirichletColIdx.size();
		m_systemDirty = false;
	}

	void ProjectiveDynamicsSolver::Init()
	{
		if (m_tetmesh == nullptr)
		{
			return;
		}

		const int prevNodes = m_nNodes;
		m_nNodes = m_tetmesh->GetNumNodes();
		m_nTets = m_tetmesh->GetNumTetrahedrals();
		m_nDof = m_nNodes * 3;

		if (m_nNodes != prevNodes)
		{
			m_pinned.resize((size_t)m_nNodes, 0);
			m_pinTargets.resize((size_t)m_nNodes, Vector3::Zero());
		}

		m_qn.assign((size_t)m_nDof, 0.0f);
		m_q.assign((size_t)m_nDof, 0.0f);
		m_sn.assign((size_t)m_nDof, 0.0f);
		m_v.assign((size_t)m_nDof, 0.0f);
		m_fext.assign((size_t)m_nDof, 0.0f);
		m_b.assign((size_t)m_nDof, 0.0f);
		m_cgR.assign((size_t)m_nDof, 0.0f);
		m_cgZ.assign((size_t)m_nDof, 0.0f);
		m_cgD.assign((size_t)m_nDof, 0.0f);
		m_cgQ.assign((size_t)m_nDof, 0.0f);

		for (int i = 0; i < m_nNodes; ++i)
		{
			const Vector3 pos = m_tetmesh->GetNode(i).position;
			m_qn[(size_t)i * 3] = pos.x;
			m_qn[(size_t)i * 3 + 1] = pos.y;
			m_qn[(size_t)i * 3 + 2] = pos.z;
			m_q[(size_t)i * 3] = pos.x;
			m_q[(size_t)i * 3 + 1] = pos.y;
			m_q[(size_t)i * 3 + 2] = pos.z;
			if (m_pinned[(size_t)i] == 0 || i >= prevNodes)
			{
				m_pinTargets[(size_t)i] = pos;
			}
			else
			{
				m_q[(size_t)i * 3] = m_pinTargets[(size_t)i].x;
				m_q[(size_t)i * 3 + 1] = m_pinTargets[(size_t)i].y;
				m_q[(size_t)i * 3 + 2] = m_pinTargets[(size_t)i].z;
				m_qn[(size_t)i * 3] = m_pinTargets[(size_t)i].x;
				m_qn[(size_t)i * 3 + 1] = m_pinTargets[(size_t)i].y;
				m_qn[(size_t)i * 3 + 2] = m_pinTargets[(size_t)i].z;
			}
		}

		InitLaplacianMatrix();
		InitMassMatrix();
		InitSystemMatrix();
	}

	void ProjectiveDynamicsSolver::SetPosition(int nodeindex, Vector3 pos)
	{
		if (nodeindex < 0 || nodeindex >= m_nNodes)
		{
			return;
		}
		m_q[(size_t)nodeindex * 3] = pos.x;
		m_q[(size_t)nodeindex * 3 + 1] = pos.y;
		m_q[(size_t)nodeindex * 3 + 2] = pos.z;

		m_qn[(size_t)nodeindex * 3] = pos.x;
		m_qn[(size_t)nodeindex * 3 + 1] = pos.y;
		m_qn[(size_t)nodeindex * 3 + 2] = pos.z;

		m_pinTargets[(size_t)nodeindex] = pos;
		m_tetmesh->GetNode(nodeindex).position = pos;
	}

	void ProjectiveDynamicsSolver::SetVelocity(int nodeindex, Vector3 vel)
	{
		if (nodeindex < 0 || nodeindex >= m_nNodes)
		{
			return;
		}
		m_v[(size_t)nodeindex * 3] = vel.x;
		m_v[(size_t)nodeindex * 3 + 1] = vel.y;
		m_v[(size_t)nodeindex * 3 + 2] = vel.z;
	}

	void ProjectiveDynamicsSolver::SetExtForce(int nodeindex, Vector3 force)
	{
		if (nodeindex < 0 || nodeindex >= m_nNodes)
		{
			return;
		}
		m_fext[(size_t)nodeindex * 3] = force.x;
		m_fext[(size_t)nodeindex * 3 + 1] = force.y;
		m_fext[(size_t)nodeindex * 3 + 2] = force.z;
	}

	void ProjectiveDynamicsSolver::AddExtForce(int nodeindex, Vector3 force)
	{
		if (nodeindex < 0 || nodeindex >= m_nNodes)
		{
			return;
		}
		m_fext[(size_t)nodeindex * 3] += force.x;
		m_fext[(size_t)nodeindex * 3 + 1] += force.y;
		m_fext[(size_t)nodeindex * 3 + 2] += force.z;
	}

	void ProjectiveDynamicsSolver::SolveLinearSystem()
	{
		if (m_nNodes <= 0)
		{
			return;
		}

		m_cgR.resize((size_t)m_nDof);
		m_cgZ.resize((size_t)m_nDof);
		m_cgD.resize((size_t)m_nDof);
		m_cgQ.resize((size_t)m_nDof);

		for (int row = 0; row < m_nNodes; ++row)
		{
			float ax0 = 0.0f;
			float ax1 = 0.0f;
			float ax2 = 0.0f;
			const int begin = m_sysRowPtr[(size_t)row];
			const int end = m_sysRowPtr[(size_t)row + 1];
			for (int k = begin; k < end; ++k)
			{
				const size_t col3 = (size_t)m_sysColIdx[(size_t)k] * 3;
				const float a = m_sysVal[(size_t)k];
				ax0 += a * m_q[col3];
				ax1 += a * m_q[col3 + 1];
				ax2 += a * m_q[col3 + 2];
			}
			const size_t row3 = (size_t)row * 3;
			const float invDiag = m_sysInvDiag[(size_t)row];
			m_cgR[row3] = m_b[row3] - ax0;
			m_cgR[row3 + 1] = m_b[row3 + 1] - ax1;
			m_cgR[row3 + 2] = m_b[row3 + 2] - ax2;
			m_cgZ[row3] = m_cgR[row3] * invDiag;
			m_cgZ[row3 + 1] = m_cgR[row3 + 1] * invDiag;
			m_cgZ[row3 + 2] = m_cgR[row3 + 2] * invDiag;
			m_cgD[row3] = m_cgZ[row3];
			m_cgD[row3 + 1] = m_cgZ[row3 + 1];
			m_cgD[row3 + 2] = m_cgZ[row3 + 2];
		}

		const float epsilon = 1.0e-5f;
		const int maxIterations = 128;
		const float r0Sq = DotArray(m_cgR, m_cgR);
		if (!(r0Sq > 1.0e-20f))
		{
			return;
		}
		float rz = DotArray(m_cgR, m_cgZ);
		const float tolSq = epsilon * epsilon * r0Sq;

		for (int it = 0; it < maxIterations; ++it)
		{
			for (int row = 0; row < m_nNodes; ++row)
			{
				float ad0 = 0.0f;
				float ad1 = 0.0f;
				float ad2 = 0.0f;
				const int begin = m_sysRowPtr[(size_t)row];
				const int end = m_sysRowPtr[(size_t)row + 1];
				for (int k = begin; k < end; ++k)
				{
					const size_t col3 = (size_t)m_sysColIdx[(size_t)k] * 3;
					const float a = m_sysVal[(size_t)k];
					ad0 += a * m_cgD[col3];
					ad1 += a * m_cgD[col3 + 1];
					ad2 += a * m_cgD[col3 + 2];
				}
				const size_t row3 = (size_t)row * 3;
				m_cgQ[row3] = ad0;
				m_cgQ[row3 + 1] = ad1;
				m_cgQ[row3 + 2] = ad2;
			}

			const float dq = DotArray(m_cgD, m_cgQ);
			if (!std::isfinite(dq) || dq <= 1.0e-24f || !std::isfinite(rz) || rz <= 0.0f)
			{
				break;
			}
			const float alpha = rz / dq;
			for (int i = 0; i < m_nDof; ++i)
			{
				m_q[(size_t)i] += alpha * m_cgD[(size_t)i];
				m_cgR[(size_t)i] -= alpha * m_cgQ[(size_t)i];
			}

			const float rSq = DotArray(m_cgR, m_cgR);
			if (!std::isfinite(rSq) || rSq <= tolSq)
			{
				break;
			}

			for (int row = 0; row < m_nNodes; ++row)
			{
				const size_t row3 = (size_t)row * 3;
				const float invDiag = m_sysInvDiag[(size_t)row];
				m_cgZ[row3] = m_cgR[row3] * invDiag;
				m_cgZ[row3 + 1] = m_cgR[row3 + 1] * invDiag;
				m_cgZ[row3 + 2] = m_cgR[row3 + 2] * invDiag;
			}

			const float nextRz = DotArray(m_cgR, m_cgZ);
			const float beta = nextRz / rz;
			for (int i = 0; i < m_nDof; ++i)
			{
				m_cgD[(size_t)i] = m_cgZ[(size_t)i] + beta * m_cgD[(size_t)i];
			}
			rz = nextRz;
		}
	}

	void ProjectiveDynamicsSolver::Simulate()
	{
		if (m_tetmesh == nullptr || m_nNodes <= 0)
		{
			return;
		}
		if (m_lapRowPtr.empty())
		{
			Init();
		}
		else if (m_systemDirty)
		{
			InitSystemMatrix();
		}

		const float dt2 = m_DT * m_DT;
		const float invDt2 = 1.0f / dt2;

		for (int node = 0; node < m_nNodes; ++node)
		{
			const size_t base = (size_t)node * 3;
			m_qn[base] = m_q[base];
			m_qn[base + 1] = m_q[base + 1];
			m_qn[base + 2] = m_q[base + 2];

			if (IsConstrainedNode(node))
			{
				const Vector3 target = m_pinned[(size_t)node] != 0
					? m_pinTargets[(size_t)node]
					: Vector3(m_qn[base], m_qn[base + 1], m_qn[base + 2]);
				m_q[base] = target.x;
				m_q[base + 1] = target.y;
				m_q[base + 2] = target.z;
				m_sn[base] = target.x;
				m_sn[base + 1] = target.y;
				m_sn[base + 2] = target.z;
			}
			else
			{
				const float mass = m_nodeMass[(size_t)node];
				const float accelScale = mass > 0.0f ? (dt2 / mass) : 0.0f;
				for (size_t c = 0; c < 3; ++c)
				{
					m_sn[base + c] = m_qn[base + c] + m_DT * m_v[base + c] * DAMPING + accelScale * m_fext[base + c];
				}
			}

			m_fext[base] = 0.0f;
			m_fext[base + 1] = 0.0f;
			m_fext[base + 2] = 0.0f;
		}

		for (int n = 0; n < MAX_ITERATIONS; ++n)
		{
			for (int node = 0; node < m_nNodes; ++node)
			{
				const size_t base = (size_t)node * 3;
				if (IsConstrainedNode(node))
				{
					m_b[base] = m_sn[base];
					m_b[base + 1] = m_sn[base + 1];
					m_b[base + 2] = m_sn[base + 2];
				}
				else
				{
					const float inertialWeight = m_nodeMass[(size_t)node] * invDt2;
					m_b[base] = inertialWeight * m_sn[base];
					m_b[base + 1] = inertialWeight * m_sn[base + 1];
					m_b[base + 2] = inertialWeight * m_sn[base + 2];
				}
			}

			for (int i = 0; i < m_nTets; ++i)
			{
				const TetrahedralNode* t = m_tetmesh->GetTetrahedral(i);
				if (t == nullptr || t->volume <= 0.0f || t->weight <= 0.0f)
				{
					continue;
				}

				const int i0 = t->node[0];
				const int i1 = t->node[1];
				const int i2 = t->node[2];
				const int i3 = t->node[3];

				const Vector3 v0(m_q[(size_t)i0 * 3], m_q[(size_t)i0 * 3 + 1], m_q[(size_t)i0 * 3 + 2]);
				const Vector3 v1(m_q[(size_t)i1 * 3], m_q[(size_t)i1 * 3 + 1], m_q[(size_t)i1 * 3 + 2]);
				const Vector3 v2(m_q[(size_t)i2 * 3], m_q[(size_t)i2 * 3 + 1], m_q[(size_t)i2 * 3 + 2]);
				const Vector3 v3(m_q[(size_t)i3 * 3], m_q[(size_t)i3 * 3 + 1], m_q[(size_t)i3 * 3 + 2]);

				Matrix3 D = m_tetmesh->GenerateD(v0, v1, v2, v3);
				const Matrix3 R = m_tetmesh->GetRotationMatrix(i, D);

				Vector3 grad[4];
				ComputeElementGradients(t->Bm, grad);
				const float tetWeight = t->weight * t->volume;

				for (int a = 0; a < 4; ++a)
				{
					const int nodeIdx = t->node[a];
					if (nodeIdx < 0 || nodeIdx >= m_nNodes || IsConstrainedNode(nodeIdx))
					{
						continue;
					}
					const Vector3 rhs = (R * grad[a]) * tetWeight;
					const size_t base = (size_t)nodeIdx * 3;
					m_b[base] += rhs.x;
					m_b[base + 1] += rhs.y;
					m_b[base + 2] += rhs.z;
				}
			}

			for (int row = 0; row < m_nNodes; ++row)
			{
				if (IsConstrainedNode(row))
				{
					continue;
				}
				const size_t row3 = (size_t)row * 3;
				const int begin = m_dirichletRowPtr[(size_t)row];
				const int end = m_dirichletRowPtr[(size_t)row + 1];
				for (int k = begin; k < end; ++k)
				{
					const size_t col3 = (size_t)m_dirichletColIdx[(size_t)k] * 3;
					const float coeff = m_dirichletVal[(size_t)k];
					m_b[row3] -= coeff * m_sn[col3];
					m_b[row3 + 1] -= coeff * m_sn[col3 + 1];
					m_b[row3 + 2] -= coeff * m_sn[col3 + 2];
				}
			}

			SolveLinearSystem();
		}

		for (int node = 0; node < m_nNodes; ++node)
		{
			const size_t base = (size_t)node * 3;
			if (IsConstrainedNode(node))
			{
				m_q[base] = m_sn[base];
				m_q[base + 1] = m_sn[base + 1];
				m_q[base + 2] = m_sn[base + 2];
			}
			m_v[base] = (m_q[base] - m_qn[base]) / m_DT;
			m_v[base + 1] = (m_q[base + 1] - m_qn[base + 1]) / m_DT;
			m_v[base + 2] = (m_q[base + 2] - m_qn[base + 2]) / m_DT;
			m_tetmesh->GetNode(node).position = Vector3(m_q[base], m_q[base + 1], m_q[base + 2]);
		}
	}
}
