#include "StrainSolver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace Riemann
{
	namespace
	{
		bool IsFinite(const Vector3& Value)
		{
			return std::isfinite(Value.x) && std::isfinite(Value.y) && std::isfinite(Value.z);
		}

		float Magnitude(const Vector3& Value)
		{
			return std::hypot(Value.x, std::hypot(Value.y, Value.z));
		}

		float PositiveSetting(float Value, float Fallback)
		{
			return std::isfinite(Value) && Value > 0.0f ? Value : Fallback;
		}

		float NonNegativeSetting(float Value, float Fallback)
		{
			return std::isfinite(Value) && Value >= 0.0f ? Value : Fallback;
		}

		float Dot(const std::vector<float>& A, const std::vector<float>& B)
		{
			float Value = 0.0f;
			for (size_t i = 0; i < A.size(); ++i)
			{
				Value = std::fma(A[i], B[i], Value);
			}
			return Value;
		}

		void ClearBondResults(StrainBondInfo& Info)
		{
			Info.ImpulseLinear = Info.ImpulseAngular = Vector3::Zero();
			Info.ForceLinear = Info.Torque = Vector3::Zero();
			Info.Stress = Info.Tension = Info.Compression = Info.Shear = Info.Bending = Info.Torsion = 0.0f;
		}
	}

	StrainSolver::StrainSolver(const ConnectionGraph& Graph, const StrainSolverSettings& Settings)
	{
		SetSettings(Settings);
		ResetGraph(Graph);
	}

	StrainSolver::StrainSolver(const DestructionSet& DestructSet, const StrainSolverSettings& Settings)
	{
		SetSettings(Settings);
		ResetGraph(DestructSet.GetGraph());
		SetAllNodesInfo(DestructSet);
	}

	void StrainSolver::SetSettings(const StrainSolverSettings& Settings)
	{
		mSettings = Settings;
		mSettings.Hardness = PositiveSetting(Settings.Hardness, 1000.0f);
		mSettings.StressLinearFactor = NonNegativeSetting(Settings.StressLinearFactor, 0.25f);
		mSettings.StressAngularFactor = NonNegativeSetting(Settings.StressAngularFactor, 0.75f);
		mSettings.RelativeTolerance = PositiveSetting(Settings.RelativeTolerance, 1.0e-6f);
		mSettings.AbsoluteTolerance = PositiveSetting(Settings.AbsoluteTolerance, 1.0e-7f);
	}

	void StrainSolver::ResetGraph(const ConnectionGraph& Graph)
	{
		mNodes.assign(Graph.Size(), RuntimeNode());
		mRuntimeBonds.clear();
		SyncGraph(Graph);
		Reset();
	}

	uint32_t StrainSolver::SyncGraph(const ConnectionGraph& Graph)
	{
		bool Changed = mNodes.size() != Graph.Size();
		mNodes.resize(Graph.Size());
		std::map<std::pair<int, int>, RuntimeBond> Previous;
		for (const RuntimeBond& Existing : mRuntimeBonds)
		{
			Previous[std::make_pair(Existing.Info.Node0, Existing.Info.Node1)] = Existing;
		}
		std::set<int> ReservedIndices;
		for (size_t Node = 0; Node < Graph.Size(); ++Node)
		{
			for (const Bond& Existing : Graph[Node].Bonds)
			{
			    if (Existing.bond_index >= 0)
				ReservedIndices.insert(Existing.bond_index);
			}
		}
		std::set<int> AssignedIndices;
		std::set<std::pair<int, int>> Pairs;
		std::vector<RuntimeBond> Rebuilt;
		int GeneratedIndex = 0;
		for (size_t Node = 0; Node < Graph.Size(); ++Node)
		{
			for (const Bond& Existing : Graph[Node].Bonds)
			{
				const int Other = Existing.GetOther((int)Node);
				if (Other <= (int)Node || (size_t)Other >= Graph.Size() || !mNodes[Node].Enabled
					|| !mNodes[(size_t)Other].Enabled || !std::isfinite(Existing.strength) || Existing.strength <= 0.0f)
					continue;
				const std::pair<int, int> Pair((int)Node, Other);
				if (!Pairs.insert(Pair).second)
				    continue;
				const auto Old = Previous.find(Pair);
				int BondIndex = Existing.bond_index;
				if (BondIndex < 0 && Old != Previous.end() && !ReservedIndices.count(Old->second.Info.BondIndex)
					&& !AssignedIndices.count(Old->second.Info.BondIndex))
					BondIndex = Old->second.Info.BondIndex;
				if (BondIndex < 0 || AssignedIndices.count(BondIndex))
				{
				    while (ReservedIndices.count(GeneratedIndex) || AssignedIndices.count(GeneratedIndex))
					++GeneratedIndex;
				    BondIndex = GeneratedIndex++;
				}
				AssignedIndices.insert(BondIndex);
				RuntimeBond Current;
				if (Old != Previous.end())
				{
					Current = Old->second;
					Changed = Changed || Current.Info.BondIndex != BondIndex;
					Previous.erase(Old);
				}
				else
					Changed = true;
				Current.Info.Node0 = (int)Node;
				Current.Info.Node1 = Other;
				Current.Info.BondIndex = BondIndex;
				if (Current.GraphHealth != Existing.strength)
				    Current.Info.Health = Existing.strength;
				Current.GraphHealth = Existing.strength;
				Rebuilt.push_back(Current);
			}
		}
		const uint32_t Removed = (uint32_t)Previous.size();
		Changed = Changed || Removed > 0;
		mRuntimeBonds.swap(Rebuilt);
		UpdateBondGeometry();
		if (Changed)
		    ClearSolution();
		else
		    PublishBonds();
		return Removed;
	}

	void StrainSolver::EnsureNodeCount(size_t Count)
	{
	    if (mNodes.size() < Count)
		mNodes.resize(Count);
	}

	bool StrainSolver::IsActiveNode(int Index) const
	{
		return Index >= 0 && (size_t)Index < mNodes.size() && mNodes[(size_t)Index].Enabled;
	}

	void StrainSolver::SetNodeInfo(int Index, float Mass, float Volume, const Vector3& Position, bool Static)
	{
	    if (Index < 0 || !std::isfinite(Mass) || Mass <= 0.0f || !std::isfinite(Volume) || Volume <= 0.0f || !IsFinite(Position))
		return;
	    EnsureNodeCount((size_t)Index + 1);
	    RuntimeNode &Node = mNodes[(size_t)Index];
	    const bool Changed = !Node.InfoInitialized || Node.Info.Mass != Mass || Node.Info.Volume != Volume || Node.Info.IsStatic != Static || Node.Info.LocalPosition != Position || !Node.Enabled;
	    if (!Changed)
		return;
	    Node.Info.Mass = Mass;
	    Node.Info.Volume = Volume;
	    Node.Info.LocalPosition = Position;
	    Node.Info.IsStatic = Static;
	    Node.Enabled = true;
	    Node.InfoInitialized = true;
	    if (!Node.CustomInertia)
	    {
		const float Radius = std::cbrt(Volume * 3.0f / (4.0f * 3.14159265358979323846f));
		const float Inertia = std::max(0.4f * Mass * Radius * Radius, 1.0e-12f);
		Node.Info.Inertia = Matrix3(Inertia, Inertia, Inertia);
		Node.InverseInertia = Matrix3(1.0f / Inertia, 1.0f / Inertia, 1.0f / Inertia);
	    }
		UpdateBondGeometry();
		ClearSolution();
	}

	bool StrainSolver::SetNodeInertia(int Index, const Matrix3& Inertia)
	{
	    if (!IsActiveNode(Index))
		return false;
	    float Scale = 0.0f;
	    for (int Row = 0; Row < 3; ++Row)
	    {
		for (int Column = 0; Column < 3; ++Column)
		{
		    if (!std::isfinite(Inertia[Row][Column]))
			return false;
		    Scale = std::max(Scale, std::fabs(Inertia[Row][Column]));
		}
		}
		if (Scale <= 0.0f)
		    return false;
		for (int Row = 0; Row < 3; ++Row)
		{
			for (int Column = 0; Column < Row; ++Column)
			{
			    if (std::fabs(Inertia[Row][Column] - Inertia[Column][Row]) > Scale * 1.0e-6f)
				return false;
			}
		}
		Matrix3 Normalized = Inertia;
		Normalized /= Scale;
		if (Normalized[0][0] <= 0.0f
			|| Normalized[0][0] * Normalized[1][1] - Normalized[0][1] * Normalized[1][0] <= 0.0f
			|| Normalized.Determinant() <= 1.0e-12f)
			return false;
		Matrix3 Inverse = Normalized.Inverse();
		for (int Row = 0; Row < 3; ++Row)
		{
			for (int Column = 0; Column < 3; ++Column)
			{
				const float Value = Inverse[Row][Column] / Scale;
				if (!std::isfinite(Value))
				{
					return false;
				}
				Inverse[Row][Column] = Value;
			}
		}
		RuntimeNode& Node = mNodes[(size_t)Index];
		Node.CustomInertia = true;
		bool Changed = false;
		for (int Row = 0; Row < 3; ++Row)
		{
		    for (int Column = 0; Column < 3; ++Column)
			Changed = Changed || Node.Info.Inertia[Row][Column] != Inertia[Row][Column];
		}
		if (Changed)
		{
			Node.Info.Inertia = Inertia;
			Node.InverseInertia = Inverse;
			ClearSolution();
		}
		return true;
	}

	void StrainSolver::SetAllNodesInfo(const DestructionSet& DestructSet, float Density)
	{
		Density = PositiveSetting(Density, 1.0f);
		const std::vector<DestructionChunk>& Chunks = DestructSet.GetChunks();
		EnsureNodeCount(Chunks.size());
		bool Disabled = false;
		bool ChangedAny = false;
		for (size_t Index = 0; Index < mNodes.size(); ++Index)
		{
			if (Index >= Chunks.size() || Chunks[Index].IsFree || Chunks[Index].IsSmashed)
			{
				Disabled = Disabled || mNodes[Index].Enabled;
				mNodes[Index].Enabled = false;
				mNodes[Index].Impulse = mNodes[Index].AngularImpulse = mNodes[Index].Force = mNodes[Index].Torque = Vector3::Zero();
				continue;
			}
			const DestructionChunk& Chunk = Chunks[Index];
			const float Volume = PositiveSetting(Chunk.Volume, 1.0e-3f);
			const float Mass = PositiveSetting(Chunk.Mass, Volume * Density);
			if (!IsFinite(Chunk.Centroid))
			{
				continue;
			}
			RuntimeNode& Node = mNodes[Index];
			const bool NodeChanged = !Node.InfoInitialized
				|| Node.Info.Mass != Mass
				|| Node.Info.Volume != Volume
				|| Node.Info.IsStatic != Chunk.IsStatic
				|| Node.Info.LocalPosition != Chunk.Centroid
				|| !Node.Enabled;
			if (NodeChanged)
			{
				Node.Info.Mass = Mass;
				Node.Info.Volume = Volume;
				Node.Info.LocalPosition = Chunk.Centroid;
				Node.Info.IsStatic = Chunk.IsStatic;
				Node.Enabled = true;
				Node.InfoInitialized = true;
				ChangedAny = true;
			}
			if (!Node.CustomInertia)
			{
				const Vector3 Size = Chunk.Bounds.GetSize();
				Matrix3 NextInertia;
				Matrix3 NextInverseInertia;
				if (IsFinite(Size) && Size.x > 0.0f && Size.y > 0.0f && Size.z > 0.0f)
				{
					const Vector3 Squared(Size.x * Size.x, Size.y * Size.y, Size.z * Size.z);
					const float Ix = std::max(Mass * (Squared.y + Squared.z) / 12.0f, 1.0e-12f);
					const float Iy = std::max(Mass * (Squared.x + Squared.z) / 12.0f, 1.0e-12f);
					const float Iz = std::max(Mass * (Squared.x + Squared.y) / 12.0f, 1.0e-12f);
					NextInertia = Matrix3(Ix, Iy, Iz);
					NextInverseInertia = Matrix3(1.0f / Ix, 1.0f / Iy, 1.0f / Iz);
				}
				else
				{
					const float Radius = std::cbrt(Volume * 3.0f / (4.0f * 3.14159265358979323846f));
					const float Inertia = std::max(0.4f * Mass * Radius * Radius, 1.0e-12f);
					NextInertia = Matrix3(Inertia, Inertia, Inertia);
					NextInverseInertia = Matrix3(1.0f / Inertia, 1.0f / Inertia, 1.0f / Inertia);
				}
				bool InertiaChanged = false;
				for (int Row = 0; Row < 3; ++Row)
				{
					for (int Column = 0; Column < 3; ++Column)
					{
						if (Node.Info.Inertia[Row][Column] != NextInertia[Row][Column])
						{
							InertiaChanged = true;
						}
					}
				}
				if (InertiaChanged || NodeChanged)
				{
					Node.Info.Inertia = NextInertia;
					Node.InverseInertia = NextInverseInertia;
					ChangedAny = true;
				}
			}
		}
		if (Disabled)
		{
			mRuntimeBonds.erase(std::remove_if(mRuntimeBonds.begin(), mRuntimeBonds.end(), [this](const RuntimeBond& Bond)
			{
				return !IsActiveNode(Bond.Info.Node0) || !IsActiveNode(Bond.Info.Node1);
			}), mRuntimeBonds.end());
		}
		if (ChangedAny || Disabled)
		{
			UpdateBondGeometry();
			ClearSolution();
		}
	}

	void StrainSolver::UpdateBondGeometry()
	{
		for (RuntimeBond& Bond : mRuntimeBonds)
		{
			const Vector3 A = mNodes[(size_t)Bond.Info.Node0].Info.LocalPosition;
			const Vector3 B = mNodes[(size_t)Bond.Info.Node1].Info.LocalPosition;
			if (!Bond.CustomGeometry)
			{
				Bond.Info.Centroid = (A + B) * 0.5f;
				Bond.Info.Normal = (B - A).SquareLength() > 1.0e-12f ? (B - A).SafeUnit() : Vector3::UnitX();
			}
			Bond.Offset0 = Bond.Info.Centroid - A;
			Bond.Offset1 = Bond.Info.Centroid - B;
		}
	}

	bool StrainSolver::SetBondGeometry(int Index, const Vector3& Centroid, const Vector3& Normal, float Area)
	{
	    if (!IsFinite(Centroid) || !IsFinite(Normal) || Normal.SquareLength() < 1.0e-12f || !std::isfinite(Area) || Area <= 0.0f)
		return false;
	    for (RuntimeBond &Bond : mRuntimeBonds)
	    {
		if (Bond.Info.BondIndex != Index)
		    continue;
		Bond.Info.Centroid = Centroid;
		Bond.Info.Normal = Normal.SafeUnit();
		Bond.Info.Area = Area;
		Bond.CustomGeometry = true;
		UpdateBondGeometry();
		ClearSolution();
		return true;
	    }
		return false;
	}

	bool StrainSolver::SetBondHealth(int Index, float Health)
	{
	    if (!std::isfinite(Health) || Health < 0.0f)
		return false;
	    if (Health == 0.0f)
		return RemoveBond(Index);
	    for (RuntimeBond &Bond : mRuntimeBonds)
	    {
		if (Bond.Info.BondIndex != Index)
		    continue;
		Bond.Info.Health = Health;
		PublishBonds();
		return true;
	    }
		return false;
	}

	bool StrainSolver::RemoveBond(int Index)
	{
		const auto Found = std::find_if(mRuntimeBonds.begin(), mRuntimeBonds.end(), [Index](const RuntimeBond& Bond) { return Bond.Info.BondIndex == Index; });
		if (Found == mRuntimeBonds.end())
		    return false;
		mRuntimeBonds.erase(Found);
		ClearSolution();
		return true;
	}

	void StrainSolver::AddForce(int Index, const Vector3& Force, StrainForceMode Mode)
	{
	    if (!IsActiveNode(Index) || mNodes[(size_t)Index].Info.IsStatic || !IsFinite(Force))
		return;
	    RuntimeNode &Node = mNodes[(size_t)Index];
	    switch (Mode)
	    {
	    case StrainForceMode::Impulse:
		Node.Impulse += Force;
		break;
	    case StrainForceMode::VelocityChange:
		Node.Impulse += Force * Node.Info.Mass;
		break;
	    case StrainForceMode::Force:
		Node.Force += Force;
		break;
	    case StrainForceMode::Acceleration:
		Node.Force += Force * Node.Info.Mass;
		break;
	    }
	}

	bool StrainSolver::AddTorque(int Index, const Vector3& Torque, StrainForceMode Mode)
	{
	    if (!IsActiveNode(Index) || mNodes[(size_t)Index].Info.IsStatic || !IsFinite(Torque))
		return false;
	    RuntimeNode &Node = mNodes[(size_t)Index];
	    switch (Mode)
	    {
	    case StrainForceMode::Impulse:
		Node.AngularImpulse += Torque;
		break;
	    case StrainForceMode::VelocityChange:
		Node.AngularImpulse += Node.Info.Inertia * Torque;
		break;
	    case StrainForceMode::Force:
		Node.Torque += Torque;
		break;
	    case StrainForceMode::Acceleration:
		Node.Torque += Node.Info.Inertia * Torque;
		break;
	    default:
		return false;
	    }
		return true;
	}

	bool StrainSolver::AddForceAtPosition(int Index, const Vector3& Position, const Vector3& Force, StrainForceMode Mode)
	{
	    if (!IsActiveNode(Index) || mNodes[(size_t)Index].Info.IsStatic || !IsFinite(Position) || !IsFinite(Force))
		return false;
	    const bool MassScaled = Mode == StrainForceMode::VelocityChange || Mode == StrainForceMode::Acceleration;
	    const bool Continuous = Mode == StrainForceMode::Force || Mode == StrainForceMode::Acceleration;
	    if (Mode != StrainForceMode::Impulse && Mode != StrainForceMode::VelocityChange && !Continuous)
		return false;
	    const RuntimeNode &Node = mNodes[(size_t)Index];
	    const Vector3 PhysicalForce = MassScaled ? Force * Node.Info.Mass : Force;
	    const Vector3 Torque = (Position - Node.Info.LocalPosition).Cross(PhysicalForce);
	    AddForce(Index, PhysicalForce, Continuous ? StrainForceMode::Force : StrainForceMode::Impulse);
	    return AddTorque(Index, Torque, Continuous ? StrainForceMode::Force : StrainForceMode::Impulse);
	}

	int StrainSolver::FindNearestClusterNode(const DestructionCluster& Cluster, const Vector3& Position) const
	{
		int Best = -1;
		float Distance = std::numeric_limits<float>::max();
		for (int Index : Cluster.GetSourceIndices())
		{
		    if (!IsActiveNode(Index) || mNodes[(size_t)Index].Info.IsStatic)
			continue;
		    const float Current = (mNodes[(size_t)Index].Info.LocalPosition - Position).SquareLength();
		    if (Current < Distance)
		    {
			Best = Index;
			Distance = Current;
		    }
		}
		return Best;
	}

	bool StrainSolver::AddForce(const DestructionCluster& Cluster, const Vector3& Position, const Vector3& Force, StrainForceMode Mode)
	{
		return AddForceAtPosition(FindNearestClusterNode(Cluster, Position), Position, Force, Mode);
	}

	bool StrainSolver::AddGravityForce(const DestructionCluster& Cluster, const Vector3& Gravity)
	{
	    if (!IsFinite(Gravity))
		return false;
	    bool Applied = false;
	    for (int Index : Cluster.GetSourceIndices())
	    {
		if (!IsActiveNode(Index) || mNodes[(size_t)Index].Info.IsStatic)
		    continue;
		AddForce(Index, Gravity, StrainForceMode::Acceleration);
		Applied = true;
	    }
		return Applied;
	}

	bool StrainSolver::AddAngularVelocity(const DestructionCluster& Cluster, const Vector3& Center, const Vector3& AngularVelocity)
	{
	    if (!IsFinite(Center) || !IsFinite(AngularVelocity))
		return false;
	    bool Applied = false;
	    for (int Index : Cluster.GetSourceIndices())
	    {
		if (!IsActiveNode(Index) || mNodes[(size_t)Index].Info.IsStatic)
		    continue;
		const Vector3 R = mNodes[(size_t)Index].Info.LocalPosition - Center;
		// Outward centrifugal loading must be balanced by internal tension.
		AddForce(Index, -AngularVelocity.Cross(AngularVelocity.Cross(R)), StrainForceMode::Acceleration);
		Applied = true;
	    }
		return Applied;
	}

	void StrainSolver::ApplyImpulseResponse(const std::vector<float>& Bonds, std::vector<float>& Nodes) const
	{
		Nodes.assign(mNodes.size() * 6, 0.0f);
		for (size_t i = 0; i < mRuntimeBonds.size(); ++i)
		{
			const RuntimeBond& Bond = mRuntimeBonds[i];
			const float* Impulse = &Bonds[i * 6];
			for (int End = 0; End < 2; ++End)
			{
				const size_t Index = (size_t)(End == 0 ? Bond.Info.Node0 : Bond.Info.Node1);
				const Vector3 R = End == 0 ? Bond.Offset0 : Bond.Offset1;
				const float Sign = End == 0 ? 1.0f : -1.0f;
				float* Node = &Nodes[Index * 6];
				for (int Axis = 0; Axis < 3; ++Axis)
				    Node[Axis] += Sign * Impulse[Axis];
				Node[3] += Sign * (Impulse[3] + R.y * Impulse[2] - R.z * Impulse[1]);
				Node[4] += Sign * (Impulse[4] + R.z * Impulse[0] - R.x * Impulse[2]);
				Node[5] += Sign * (Impulse[5] + R.x * Impulse[1] - R.y * Impulse[0]);
			}
		}
		for (size_t i = 0; i < mNodes.size(); ++i)
		{
			const RuntimeNode& Node = mNodes[i];
			float* Value = &Nodes[i * 6];
			if (Node.Info.IsStatic || !Node.Enabled)
			{
				std::fill(Value, Value + 6, 0.0f);
				continue;
			}
			for (int Axis = 0; Axis < 3; ++Axis)
			    Value[Axis] /= Node.Info.Mass;
			float Angular[3] = {};
			for (int Row = 0; Row < 3; ++Row)
			{
			    for (int Column = 0; Column < 3; ++Column)
				Angular[Row] += Node.InverseInertia[Row][Column] * Value[Column + 3];
			}
			std::copy(Angular, Angular + 3, Value + 3);
		}
	}

	void StrainSolver::ApplyJacobian(const std::vector<float>& Nodes, std::vector<float>& Bonds) const
	{
		Bonds.resize(mRuntimeBonds.size() * 6);
		for (size_t i = 0; i < mRuntimeBonds.size(); ++i)
		{
			const RuntimeBond& Bond = mRuntimeBonds[i];
			const float* A = &Nodes[(size_t)Bond.Info.Node0 * 6];
			const float* B = &Nodes[(size_t)Bond.Info.Node1 * 6];
			float* Value = &Bonds[i * 6];
			Value[0] = A[0] - B[0] + A[4] * Bond.Offset0.z - A[5] * Bond.Offset0.y - B[4] * Bond.Offset1.z + B[5] * Bond.Offset1.y;
			Value[1] = A[1] - B[1] + A[5] * Bond.Offset0.x - A[3] * Bond.Offset0.z - B[5] * Bond.Offset1.x + B[3] * Bond.Offset1.z;
			Value[2] = A[2] - B[2] + A[3] * Bond.Offset0.y - A[4] * Bond.Offset0.x - B[3] * Bond.Offset1.y + B[4] * Bond.Offset1.x;
			for (int Axis = 3; Axis < 6; ++Axis)
			    Value[Axis] = A[Axis] - B[Axis];
		}
	}

	void StrainSolver::ApplyMatrix(const std::vector<float>& Input, std::vector<float>& Output, std::vector<float>& NodeScratch) const
	{
		ApplyImpulseResponse(Input, NodeScratch);
		ApplyJacobian(NodeScratch, Output);
	}

	float StrainSolver::RefreshResidual(const std::vector<float>& Solution, const std::vector<float>& NodeVelocity,
		std::vector<float>& Scratch, std::vector<float>& Residual) const
	{
		// Evaluate the constraint mismatch after summing velocities at the nodes.
		ApplyImpulseResponse(Solution, Scratch);
		for (size_t I = 0; I < Scratch.size(); ++I)
		{
			Scratch[I] += NodeVelocity[I];
		}
		ApplyJacobian(Scratch, Residual);
		for (float& Value : Residual)
		{
			Value = -Value;
		}
		return Dot(Residual, Residual);
	}

	void StrainSolver::Solve(uint32_t IterationCount, bool WarmStart)
	{
		// The equilibrium system is (J M^-1 J^T) lambda = -J v.
		// Each multiply visits nodes and bonds; no dense global matrix is stored.
		const size_t Dimension = mRuntimeBonds.size() * 6;
		std::vector<float> NodeVelocity(mNodes.size() * 6, 0.0f);
		for (size_t i = 0; i < mNodes.size(); ++i)
		{
			for (int Axis = 0; Axis < 3; ++Axis)
			{
				NodeVelocity[i * 6 + Axis] = mNodes[i].VelocityLinear[Axis];
				NodeVelocity[i * 6 + Axis + 3] = mNodes[i].VelocityAngular[Axis];
			}
		}
		// Normalize the velocity units by a power of two before forming squared
		// residuals. The returned impulses and velocities retain their physical units.
		float PeakVelocity = 0.0f;
		for (float Value : NodeVelocity)
		{
			PeakVelocity = std::max(PeakVelocity, std::abs(Value));
		}
		const int Exponent = PeakVelocity > 0.0f ? std::ilogb(PeakVelocity) : 0;
		for (float& Value : NodeVelocity)
		{
			Value = std::scalbn(Value, -Exponent);
		}
		std::vector<float> RHS;
		ApplyJacobian(NodeVelocity, RHS);
		const float RHSNorm = std::sqrt(Dot(RHS, RHS));
		const float AbsoluteTolerance = std::scalbn(mSettings.AbsoluteTolerance, -Exponent);
		const float Threshold = AbsoluteTolerance + mSettings.RelativeTolerance * RHSNorm;
		std::vector<float> Solution(Dimension, 0.0f), InverseDiagonal(Dimension, 1.0f);
		std::vector<float> Residual(Dimension), Direction(Dimension), Preconditioned(Dimension), Product, Scratch;
		for (size_t i = 0; i < mRuntimeBonds.size(); ++i)
		{
			const RuntimeBond& Bond = mRuntimeBonds[i];
			for (int Axis = 0; Axis < 3; ++Axis)
			{
				if (WarmStart && RHSNorm > AbsoluteTolerance)
				{
					Solution[i * 6 + Axis] = std::scalbn(Bond.Info.ImpulseLinear[Axis], -Exponent);
					Solution[i * 6 + Axis + 3] = std::scalbn(Bond.Info.ImpulseAngular[Axis], -Exponent);
				}
				Vector3 Unit = Vector3::Zero();
				Unit[Axis] = 1.0f;
				float Linear = 0.0f, Angular = 0.0f;
				for (int End = 0; End < 2; ++End)
				{
					const RuntimeNode& Node = mNodes[(size_t)(End == 0 ? Bond.Info.Node0 : Bond.Info.Node1)];
					if (Node.Info.IsStatic || !Node.Enabled)
					    continue;
					const Vector3 Cross = (End == 0 ? Bond.Offset0 : Bond.Offset1).Cross(Unit);
					Linear += 1.0f / Node.Info.Mass + Cross.Dot(Node.InverseInertia * Cross);
					Angular += Node.InverseInertia[Axis][Axis];
				}
				InverseDiagonal[i * 6 + Axis] = Linear > 0.0f ? 1.0f / Linear : 1.0f;
				InverseDiagonal[i * 6 + Axis + 3] = Angular > 0.0f ? 1.0f / Angular : 1.0f;
			}
		}
		float ResidualSquared = RefreshResidual(Solution, NodeVelocity, Scratch, Residual);
		for (size_t i = 0; i < Dimension; ++i)
		{
			Direction[i] = Preconditioned[i] = Residual[i] * InverseDiagonal[i];
		}
		float RZ = Dot(Residual, Preconditioned);
		mLastIterations = 0;
		while (mLastIterations < IterationCount && ResidualSquared > Threshold * Threshold)
		{
			ApplyMatrix(Direction, Product, Scratch);
			const float Denominator = Dot(Direction, Product);
			if (!std::isfinite(Denominator) || Denominator <= 0.0f || RZ <= 0.0f)
			{
				break;
			}
			const float Alpha = RZ / Denominator;
			for (size_t i = 0; i < Dimension; ++i)
			{
				Solution[i] = std::fma(Alpha, Direction[i], Solution[i]);
				Residual[i] = std::fma(-Alpha, Product[i], Residual[i]);
			}
			++mLastIterations;
			ResidualSquared = Dot(Residual, Residual);
			const bool Restart = ResidualSquared <= Threshold * Threshold;
			if (Restart)
			{
				ResidualSquared = RefreshResidual(Solution, NodeVelocity, Scratch, Residual);
			}
			for (size_t i = 0; i < Dimension; ++i)
			{
				Preconditioned[i] = Residual[i] * InverseDiagonal[i];
			}
			const float NextRZ = Dot(Residual, Preconditioned);
			const float Beta = Restart ? 0.0f : NextRZ / RZ;
			for (size_t i = 0; i < Dimension; ++i)
			{
				Direction[i] = std::fma(Beta, Direction[i], Preconditioned[i]);
			}
			RZ = NextRZ;
		}
		const float ResidualNorm = std::sqrt(RefreshResidual(Solution, NodeVelocity, Scratch, Residual));
		mConverged = std::isfinite(ResidualNorm) && ResidualNorm <= Threshold;
		mRelativeResidual = ResidualNorm == 0.0f ? 0.0f : ResidualNorm / std::max(RHSNorm, AbsoluteTolerance);
		for (size_t i = 0; i < mRuntimeBonds.size(); ++i)
		{
			for (int Axis = 0; Axis < 3; ++Axis)
			{
				mRuntimeBonds[i].Info.ImpulseLinear[Axis] = std::scalbn(Solution[i * 6 + Axis], Exponent);
				mRuntimeBonds[i].Info.ImpulseAngular[Axis] = std::scalbn(Solution[i * 6 + Axis + 3], Exponent);
			}
		}
		// Scratch contains the final node velocities in scaled units.
		for (size_t i = 0; i < mNodes.size(); ++i)
		{
			for (int Axis = 0; Axis < 3; ++Axis)
			{
				mNodes[i].VelocityLinear[Axis] = std::scalbn(Scratch[i * 6 + Axis], Exponent);
				mNodes[i].VelocityAngular[Axis] = std::scalbn(Scratch[i * 6 + Axis + 3], Exponent);
			}
		}
	}

	void StrainSolver::Update(float Dt)
	{
	    if (!std::isfinite(Dt) || Dt <= 0.0f)
		return;
	    for (RuntimeNode &Node : mNodes)
	    {
		if (Node.Info.IsStatic || !Node.Enabled)
		{
		    Node.VelocityLinear = Node.VelocityAngular = Vector3::Zero();
		}
		else
		{
		    Node.VelocityLinear = (Node.Impulse + Node.Force * Dt) / Node.Info.Mass;
		    Node.VelocityAngular = Node.InverseInertia * (Node.AngularImpulse + Node.Torque * Dt);
		}
		}
		Solve(StrainSolverSettings::GetIterationsPerFrame(mSettings, (uint32_t)mRuntimeBonds.size()), mSettings.WarmStart && !bResetRequested);
		bResetRequested = false;
		for (RuntimeNode &Node : mNodes)
		    Node.Impulse = Node.AngularImpulse = Node.Force = Node.Torque = Vector3::Zero();
		for (RuntimeBond& Bond : mRuntimeBonds)
		{
			StrainBondInfo& Info = Bond.Info;
			Info.ForceLinear = Info.ImpulseLinear / Dt;
			Info.Torque = Info.ImpulseAngular / Dt;
			const float NormalLoad = Info.ForceLinear.Dot(Info.Normal);
			const float Twist = Info.Torque.Dot(Info.Normal);
			const Vector3 TangentialLoad = Info.ForceLinear - Info.Normal * NormalLoad;
			const Vector3 Bend = Info.Torque - Info.Normal * Twist;
			// Equivalent circular sections: I = A*r^2/4 and polar I = A*r^2/2.
			const float Radius = std::sqrt(Info.Area / 3.14159265358979323846f);
			Info.Bending = 4.0f * Magnitude(Bend) / (Info.Area * Radius);
			Info.Torsion = 2.0f * std::fabs(Twist) / (Info.Area * Radius);
			Info.Tension = std::max(NormalLoad, 0.0f) / Info.Area + Info.Bending;
			Info.Compression = std::max(-NormalLoad, 0.0f) / Info.Area + Info.Bending;
			Info.Shear = Magnitude(TangentialLoad) / Info.Area + Info.Torsion;
			Info.Stress = (mSettings.StressLinearFactor * Magnitude(Info.ForceLinear) / Info.Area
				+ mSettings.StressAngularFactor * std::hypot(Info.Bending, Info.Torsion)) / mSettings.Hardness;
		}
		PublishBonds();
		CalculateError();
		++mFrameCount;
	}

	void StrainSolver::PublishBonds()
	{
		mBonds.clear();
		mOverstressedBondIndices.clear();
		for (const RuntimeBond& Bond : mRuntimeBonds)
		{
			mBonds.push_back(Bond.Info);
			if (Bond.Info.Stress > Bond.Info.Health)
			    mOverstressedBondIndices.push_back(Bond.Info.BondIndex);
		}
	}

	void StrainSolver::ClearSolution()
	{
	    for (RuntimeBond &Bond : mRuntimeBonds)
		ClearBondResults(Bond.Info);
	    mErrorLinear = mErrorAngular = mRelativeResidual = 0.0f;
	    mLastIterations = 0;
	    mConverged = true;
	    bResetRequested = true;
	    PublishBonds();
	}

	void StrainSolver::Reset()
	{
		for (RuntimeNode& Node : mNodes)
		{
			Node.Impulse = Node.AngularImpulse = Node.Force = Node.Torque = Vector3::Zero();
			Node.VelocityLinear = Node.VelocityAngular = Vector3::Zero();
		}
		ClearSolution();
		mFrameCount = 0;
	}

	void StrainSolver::CalculateError()
	{
		mErrorLinear = mErrorAngular = 0.0f;
		for (const RuntimeBond& Bond : mRuntimeBonds)
		{
			const RuntimeNode& A = mNodes[(size_t)Bond.Info.Node0];
			const RuntimeNode& B = mNodes[(size_t)Bond.Info.Node1];
			const Vector3 Error = A.VelocityLinear + A.VelocityAngular.Cross(Bond.Offset0)
				- B.VelocityLinear - B.VelocityAngular.Cross(Bond.Offset1);
			mErrorLinear = std::hypot(mErrorLinear, Magnitude(Error));
			mErrorAngular = std::hypot(mErrorAngular, Magnitude(A.VelocityAngular - B.VelocityAngular));
		}
	}

	void StrainSolver::GenerateFractureCommands(DestructionFractureBuffer& Commands) const
	{
		Commands.BondFractures = mOverstressedBondIndices;
	}

	const StrainBondInfo* StrainSolver::GetBondInfo(int Index) const
	{
	    for (const StrainBondInfo &Bond : mBonds)
		if (Bond.BondIndex == Index)
		    return &Bond;
	    return nullptr;
	}

	float StrainSolver::GetBondStress(int Index) const
	{
		const StrainBondInfo* Bond = GetBondInfo(Index);
		return Bond ? Bond->Stress : 0.0f;
	}

	Vector3 StrainSolver::GetNodeLinearVelocity(int Index) const
	{
		return IsActiveNode(Index) ? mNodes[(size_t)Index].VelocityLinear : Vector3::Zero();
	}

	Vector3 StrainSolver::GetNodeAngularVelocity(int Index) const
	{
		return IsActiveNode(Index) ? mNodes[(size_t)Index].VelocityAngular : Vector3::Zero();
	}
}
