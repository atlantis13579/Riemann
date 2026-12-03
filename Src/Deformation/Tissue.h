#pragma once

#include "../Maths/Index3.h"
#include "../Maths/Vector3.h"
#include <array>
#include <map>
#include <vector>

namespace Riemann
{
	struct DeformableParticle;

	// Material-space derivative of a tetrahedron along its muscle fiber.
	struct MuscleFiber
	{
		std::array<float, 4> Gradient = {};
		int Element = -1;
		float Shortening = 0.3f;
		float Compliance = 0.0f; // Inverse element stiffness for dimensionless fiber stretch.
		float Excitation = 0.0f;
		float Activation = 0.0f;
		float Lambda = 0.0f;

		static MuscleFiber Create(const Vector3 Rest[4], const Vector3& Direction, float Shortening, float Compliance);
		void BeginStep(float Dt);
		void Project(Vector3* Positions[4], const float InverseMass[4], float Dt);
	};

	struct SkinBinding
	{
		int HomeFace = 0;
		int CurrentFace = 0;
		Vector3 HomeWeights = Vector3::Zero();
		float Thickness = 0.0f;
		float ShearCompliance = 0.0f;
		float NormalLambda = 0.0f;
		float ShearLambda = 0.0f;
		Vector3 Multiplier = Vector3::Zero();
	};

	// The carrier skin interface can include faces omitted from a cutaway rendering.
	class SkinSlidingSurface
	{
	public:
		explicit SkinSlidingSurface(const std::vector<Index3>& Triangles);
		const Index3& GetFace(int Index) const { return m_Faces.at(Index); }
		int GetLargestIndex() const { return m_LargestIndex; }
		void Project(SkinBinding& Binding, DeformableParticle& Skin, std::vector<DeformableParticle>& Carrier, float Dt) const;
	private:
		std::vector<Index3> m_Faces;
		std::vector<Index3> m_Neighbors;
		std::map<int, std::vector<int>> m_VertexFaces;
		int m_LargestIndex = -1;
	};
}
