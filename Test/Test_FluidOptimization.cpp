#include "Test.h"
#include <algorithm>
#include <vector>
#include "../Src/Fluid/FluidSimulation.h"
#include "../Src/Fluid/AerodynamicsSimulation.h"
#include "../Src/Fluid/MACGridSampling.h"

// Compare MAC ghost-face interpolation with an independent reference.

namespace
{
	float ReferenceMAC(const std::vector<Vector3>& Field, const Vector3i& Size,
		Vector3 P, int Component)
	{
		P[Component] -= 0.5f;
		const Vector3i Base((int)std::floor(P.x), (int)std::floor(P.y), (int)std::floor(P.z));
		const Vector3 T = P - Vector3((float)Base.x, (float)Base.y, (float)Base.z);
		float Result = 0.0f;
		for (int Z = 0; Z < 2; ++Z)
		for (int Y = 0; Y < 2; ++Y)
		for (int X = 0; X < 2; ++X)
		{
			Vector3i C(Base.x + X, Base.y + Y, Base.z + Z);
			if (C[Component] < 0 || C[Component] >= Size[Component])
			    continue;
			for (int Axis = 0; Axis < 3; ++Axis)
			    C[Axis] = std::max(0, std::min(Size[Axis] - 1, C[Axis]));
			Result += Field[C.x + Size.x * (C.y + Size.y * C.z)][Component]
				* (X ? T.x : 1 - T.x) * (Y ? T.y : 1 - T.y) * (Z ? T.z : 1 - T.z);
		}
		return Result;
	}
}

void TestFluidOptimization()
{
	using namespace Riemann;
	const Vector3i Size(7, 5, 9);
	std::vector<Vector3> Field(Size.x * Size.y * Size.z);
	for (size_t I = 0; I < Field.size(); ++I)
		Field[I] = Vector3(std::sin((float)I), std::cos(0.31f * (float)I), std::sin(0.7f * (float)I));
	for (int I = 0; I < 2000; ++I)
	{
		const Vector3 P(-1.1f + (I % 37) * 0.27f, -1.2f + (I % 29) * 0.3f, -1.3f + (I % 41) * 0.31f);
		const Vector3 Value = SampleMACVelocity(Field.data(), Size, P);
		for (int C = 0; C < 3; ++C)
		    EXPECT_NEAR(Value[C], ReferenceMAC(Field, Size, P, C), 5.0e-6f);
	}

}
