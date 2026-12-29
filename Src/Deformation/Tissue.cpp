#include "Tissue.h"
#include "DeformableBody.h"
#include "../CollisionPrimitive/Triangle3.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace Riemann
{
	MuscleFiber MuscleFiber::Create(const Vector3 Rest[4], const Vector3& Direction, float Shortening, float Compliance)
	{
		const Vector3 A = Rest[1] - Rest[0];
		const Vector3 B = Rest[2] - Rest[0];
		const Vector3 C = Rest[3] - Rest[0];
		const float Determinant = A.Dot(B.Cross(C));
		const float Scale = std::max({A.Length(), B.Length(), C.Length()});
		const float Length = Direction.Length();
		if (!std::isfinite(Determinant) || std::fabs(Determinant) <= 1e-7f * Scale * Scale * Scale ||
			!std::isfinite(Length) || Length <= 0.0f || !std::isfinite(Compliance) || Compliance < 0.0f ||
			!(Shortening > 0.0f && Shortening < 1.0f))
		{
			throw std::invalid_argument("Invalid muscle rest shape or fiber properties");
		}
		MuscleFiber Fiber;
		const Vector3 Axis = Direction / Length;
		Fiber.Gradient[1] = Axis.Dot(B.Cross(C)) / Determinant;
		Fiber.Gradient[2] = Axis.Dot(C.Cross(A)) / Determinant;
		Fiber.Gradient[3] = Axis.Dot(A.Cross(B)) / Determinant;
		Fiber.Gradient[0] = -(Fiber.Gradient[1] + Fiber.Gradient[2] + Fiber.Gradient[3]);
		Fiber.Shortening = Shortening;
		// The energy of a constant-strain element scales with its rest volume.
		Fiber.Compliance = Compliance / (std::fabs(Determinant) / 6.0f);
		return Fiber;
	}

	void MuscleFiber::BeginStep(float Dt)
	{
		if (!(Dt > 0.0f) || !std::isfinite(Dt))
		{
			throw std::invalid_argument("Invalid muscle activation timestep");
		}
		const float ResponseTime = Excitation > Activation ? 0.045f : 0.12f;
		Activation += (Excitation - Activation) * -std::expm1(-Dt / ResponseTime);
		Lambda = 0.0f;
	}

	void MuscleFiber::Project(Vector3* Positions[4], const float InverseMass[4], float Dt)
	{
		if (!(Dt > 0.0f) || !std::isfinite(Dt))
		{
			throw std::invalid_argument("Invalid muscle projection timestep");
		}
		if (Activation <= 1e-6f)
		{
			return;
		}
		Vector3 Fiber = Vector3::Zero();
		for (int I = 1; I < 4; ++I)
		{
			Fiber += (*Positions[I] - *Positions[0]) * Gradient[I];
		}
		const float Stretch = Fiber.Length();
		float Weight = 0.0f;
		for (int I = 0; I < 4; ++I)
		{
			Weight += InverseMass[I] * Gradient[I] * Gradient[I];
		}
		if (Stretch <= 1e-8f || Weight <= 0.0f)
		{
			return;
		}
		const float Alpha = Compliance / (Activation * Dt * Dt);
		const float Error = Stretch - (1.0f - Activation * Shortening);
		// Fibers pull along F*a. They cannot push if the surrounding tissue shortens further.
		const float Next = std::min(0.0f, Lambda - (Error + Alpha * Lambda) / (Weight + Alpha));
		const Vector3 Correction = Fiber * ((Next - Lambda) / Stretch);
		for (int I = 0; I < 4; ++I)
		{
			*Positions[I] += Correction * (InverseMass[I] * Gradient[I]);
		}
		Lambda = Next;
	}

	SkinSlidingSurface::SkinSlidingSurface(const std::vector<Index3>& Triangles)
		: m_Faces(Triangles), m_Neighbors(Triangles.size(), Index3(-1, -1, -1))
	{
		if (Triangles.empty())
		{
			throw std::invalid_argument("Empty sliding surface");
		}
		std::map<std::pair<int, int>, std::pair<int, int>> Edges;
		for (int Face = 0; Face < static_cast<int>(Triangles.size()); ++Face)
		{
			const Index3& T = Triangles[Face];
			for (int Edge = 0; Edge < 3; ++Edge)
			{
				const int A = T[Edge];
				const int B = T[(Edge + 1) % 3];
				if (A < 0 || A == B)
				{
					throw std::invalid_argument("Invalid sliding surface triangle");
				}
				m_LargestIndex = std::max(m_LargestIndex, A);
				m_VertexFaces[A].push_back(Face);
				const std::pair<int, int> Key = std::minmax(A, B);
				const auto Existing = Edges.find(Key);
				if (Existing == Edges.end())
				{
					Edges.emplace(Key, std::make_pair(Face, Edge));
				}
				else
				{
					const std::pair<int, int>& Other = Existing->second;
					if (m_Neighbors[Other.first][Other.second] >= 0 || m_Faces[Other.first][Other.second] == A)
					{
						throw std::invalid_argument("Sliding surface requires consistently oriented manifold edges");
					}
					m_Neighbors[Face][Edge] = Other.first;
					m_Neighbors[Other.first][Other.second] = Face;
				}
			}
		}
	}

	namespace
	{
		struct SkinProjection
		{
			Vector3 Weights = Vector3::Zero(), Point = Vector3::Zero(), Normal = Vector3::Zero();
			float DistanceSquared = std::numeric_limits<float>::infinity();
		};

		SkinProjection ProjectFace(const Vector3& P, const Index3& Face, const std::vector<DeformableParticle>& Carrier)
		{
			const Vector3& A = Carrier[Face.a].Position;
			const Vector3 B = Carrier[Face.b].Position - A;
			const Vector3 C = Carrier[Face.c].Position - A;
			const Vector3 N = B.Cross(C);
			const float AreaSquared = N.SquareLength();
			SkinProjection Result;
			if (AreaSquared <= 1e-12f * B.SquareLength() * C.SquareLength())
			{
				return Result;
			}
			const float Scale = std::sqrt(std::max(B.SquareLength(), C.SquareLength()));
			const Vector3 Local = Triangle3::ClosestPointOnTriangleToPoint((P - A) / Scale,
				Vector3::Zero(), B / Scale, C / Scale) * Scale;
			Result.Normal = N / std::sqrt(AreaSquared);
			Result.Weights.y = Local.Cross(C).Dot(N) / AreaSquared;
			Result.Weights.z = B.Cross(Local).Dot(N) / AreaSquared;
			Result.Weights.x = 1.0f - Result.Weights.y - Result.Weights.z;
			Result.Point = A + Local;
			Result.DistanceSquared = (P - Result.Point).SquareLength();
			return Result;
		}

		void SolveSkinRow(DeformableParticle& Skin, std::vector<DeformableParticle>& Carrier, const Index3& Face,
			const Vector3& Weights, const Vector3& Direction, float Error, float Alpha, float& Lambda, Vector3& Multiplier,
			float MinLambda, float MaxLambda)
		{
			const float SkinInverseMass = Skin.Pinned ? 0.0f : Skin.InverseMass;
			float Weight = SkinInverseMass;
			float InverseMass[3];
			for (int I = 0; I < 3; ++I)
			{
				const DeformableParticle& P = Carrier[Face[I]];
				InverseMass[I] = P.Pinned ? 0.0f : P.InverseMass;
				Weight += InverseMass[I] * Weights[I] * Weights[I];
			}
			if (Weight <= 0.0f)
			{
				return;
			}
			const float RawDelta = -(Error + Alpha * Lambda) / (Weight + Alpha);
			const float Next = std::max(MinLambda, std::min(MaxLambda, Lambda + RawDelta));
			const float Delta = Next - Lambda;
			if (Delta == 0.0f)
			{
				return;
			}
			const Vector3 Correction = Direction * Delta;
			Skin.Position += Correction * SkinInverseMass;
			for (int I = 0; I < 3; ++I)
			{
				Carrier[Face[I]].Position -= Correction * (Weights[I] * InverseMass[I]);
			}
			Lambda = Next;
			Multiplier += Correction;
		}
	}

	void SkinSlidingSurface::Project(SkinBinding& Binding, DeformableParticle& Skin, std::vector<DeformableParticle>& Carrier, float Dt) const
	{
		if (!(Dt > 0.0f) || !std::isfinite(Dt) || Carrier.size() <= static_cast<size_t>(m_LargestIndex) ||
			static_cast<size_t>(Binding.HomeFace) >= m_Faces.size() || static_cast<size_t>(Binding.CurrentFace) >= m_Faces.size())
		{
			throw std::invalid_argument("Invalid sliding skin projection state");
		}
		int Face = Binding.CurrentFace;
		SkinProjection Closest = ProjectFace(Skin.Position, m_Faces[Face], Carrier);
		for (;;)
		{
			int Next = Face;
			const int* Candidates = m_Neighbors[Face].Data();
			size_t Count = 3;
			// Crossing a vertex fan can require traversing multiple faces with the
			// same edge distance. Compare every incident face at that vertex.
			for (int I = 0; I < 3; ++I)
			{
				if (Closest.Weights[I] >= 1.0f - 1e-5f)
				{
					const std::vector<int>& Fan = m_VertexFaces.at(m_Faces[Face][I]);
					Candidates = Fan.data();
					Count = Fan.size();
					break;
				}
			}
			for (size_t I = 0; I < Count; ++I)
			{
				const int Adjacent = Candidates[I];
				if (Adjacent < 0 || Adjacent == Face)
				{
					continue;
				}
				const SkinProjection Candidate = ProjectFace(Skin.Position, m_Faces[Adjacent], Carrier);
				if (Candidate.DistanceSquared < Closest.DistanceSquared * (1.0f - 1e-6f))
				{
					Closest = Candidate;
					Next = Adjacent;
				}
			}
			if (Next == Face)
			{
				break;
			}
			Face = Next;
		}
		if (!std::isfinite(Closest.DistanceSquared))
		{
			return;
		}
		Binding.CurrentFace = Face;
		const Index3& Home = m_Faces[Binding.HomeFace];
		const Vector3 Anchor = Carrier[Home.a].Position +
			(Carrier[Home.b].Position - Carrier[Home.a].Position) * Binding.HomeWeights.y +
			(Carrier[Home.c].Position - Carrier[Home.a].Position) * Binding.HomeWeights.z;
		const float Unbounded = std::numeric_limits<float>::infinity();
		const Vector3 Tether = Skin.Position - Anchor;
		const float Length = Tether.Length();
		if (std::isfinite(Binding.ShearCompliance))
		{
			if (Length > Binding.Thickness)
			{
				SolveSkinRow(Skin, Carrier, Home, Binding.HomeWeights, Tether / Length, Length - Binding.Thickness,
					Binding.ShearCompliance / (Dt * Dt), Binding.ShearLambda, Binding.Multiplier, -Unbounded, 0.0f);
				Closest = ProjectFace(Skin.Position, m_Faces[Face], Carrier);
			}
			else if (Binding.ShearLambda < 0.0f)
			{
				if (Length > 1.0e-8f)
				{
					SolveSkinRow(Skin, Carrier, Home, Binding.HomeWeights, Tether / Length, Length - Binding.Thickness,
						Binding.ShearCompliance / (Dt * Dt), Binding.ShearLambda, Binding.Multiplier, -Unbounded, 0.0f);
					Closest = ProjectFace(Skin.Position, m_Faces[Face], Carrier);
				}
				else
				{
					Binding.ShearLambda = 0.0f;
				}
			}
		}
		if (std::isfinite(Closest.DistanceSquared))
		{
			// Enforce unilateral non-adhesive separation while allowing the contact point to migrate.
			const Vector3 Offset = Skin.Position - Closest.Point;
			const float Gap = Offset.Dot(Closest.Normal);
			for (int Edge = 0; Edge < 3; ++Edge)
			{
				if (m_Neighbors[Face][Edge] < 0 && Closest.Weights[(Edge + 2) % 3] <= 1e-5f)
				{
					const Vector3 Tangent = Offset - Closest.Normal * Gap;
					const float Excess = Tangent.Length();
					if (Excess > 1e-6f)
					{
						float Lambda = 0.0f;
						SolveSkinRow(Skin, Carrier, m_Faces[Face], Closest.Weights, Tangent / Excess,
							Excess, 0.0f, Lambda, Binding.Multiplier, -Unbounded, 0.0f);
					}
					break;
				}
			}
			SolveSkinRow(Skin, Carrier, m_Faces[Face], Closest.Weights, Closest.Normal,
				Gap - Binding.Thickness, 0.0f, Binding.NormalLambda, Binding.Multiplier, 0.0f, Unbounded);
		}
	}

	int DeformableBody::AddMuscleFiber(int Element, const Vector3& RestDirection, float Shortening, float Compliance)
	{
		RequireIdle();
		const DeformableTetrahedron& Tet = m_Tetrahedra.at(Element);
		Vector3 Rest[4];
		for (int I = 0; I < 4; ++I)
		{
			Rest[I] = m_Particles[Tet.Particles[I]].InitialPosition;
		}
		MuscleFiber Fiber = MuscleFiber::Create(Rest, RestDirection, Shortening, Compliance);
		Fiber.Element = Element;
		m_MuscleFibers.push_back(Fiber);
		return static_cast<int>(m_MuscleFibers.size()) - 1;
	}

	void DeformableBody::SetMuscleExcitation(int Fiber, float Excitation)
	{
		RequireIdle();
		if (!(Excitation >= 0.0f && Excitation <= 1.0f))
		{
			throw std::invalid_argument("Muscle excitation must be in [0,1]");
		}
		m_MuscleFibers.at(Fiber).Excitation = Excitation;
	}

	void DeformableBody::SolveMuscleFibers(float Dt)
	{
		for (MuscleFiber& Fiber : m_MuscleFibers)
		{
			const DeformableTetrahedron& Tet = m_Tetrahedra[Fiber.Element];
			Vector3* Positions[4];
			float InverseMass[4];
			for (int I = 0; I < 4; ++I)
			{
				const int Particle = Tet.Particles[I];
				Positions[I] = &m_Particles[Particle].Position;
				InverseMass[I] = GetInverseMass(Particle);
			}
			Fiber.Project(Positions, InverseMass, Dt);
		}
	}

	uint64_t DeformableBody::AttachSlidingSkin(int Particle, DeformableBody& Carrier, std::shared_ptr<const SkinSlidingSurface> Surface,
		int Face, const Vector3& Weights, float Thickness, float ShearCompliance)
	{
		if (!Surface || &Carrier == this || Surface->GetLargestIndex() >= Carrier.GetParticleCount() ||
			!std::isfinite(Thickness) || Thickness < 0.0f || !(ShearCompliance >= 0.0f) ||
			!(Weights.x >= 0.0f && Weights.y >= 0.0f && Weights.z >= 0.0f) ||
			!(std::fabs(Weights.x + Weights.y + Weights.z - 1.0f) < 1e-5f))
		{
			throw std::invalid_argument("Invalid skin attachment");
		}
		const Vector3 Normalized = Weights / (Weights.x + Weights.y + Weights.z);
		const Index3& Triangle = Surface->GetFace(Face);
		const BarycentricPoint Anchor = BarycentricPoint::Triangle(Triangle, Normalized);
		// Store the regular material anchor as well, so body removal and island grouping
		// use the same attachment lifecycle as fixed soft-soft connections.
		const uint64_t Id = AttachToBody(BarycentricPoint::Vertex(Particle), &Carrier, Anchor);
		Attachment& Link = m_Attachments.back();
		Link.SlidingSurface = std::move(Surface);
		Link.Skin.HomeFace = Link.Skin.CurrentFace = Face;
		Link.Skin.HomeWeights = Normalized;
		Link.Skin.Thickness = Thickness;
		Link.Skin.ShearCompliance = ShearCompliance;
		return Id;
	}
}
