
#include "Test.h"

#include "../Src/Maths/Tensor.h"
#include "../Src/Maths/Box1.h"
#include "../Src/Maths/Box3.h"
#include "../Src/Maths/Maths.h"
#include "../Src/Maths/Matrix2.h"
#include "../Src/Maths/MatrixMxN.h"
#include "../Src/Maths/Transform.h"
#include "../Src/Maths/VectorN.h"
#include "../Src/Maths/Float16.h"
#include "../Src/Maths/Frame3.h"
#include "../Src/Geometry/Spline.h"
#include "../Src/Maths/Frustum.h"

static bool SameRotation(const Quaternion& a, const Quaternion& b, float eps = 1e-4f)
{
	return (a.ToRotationMatrix3() - b.ToRotationMatrix3()).L1Norm() < eps;
}

void TestVector3()
{
	printf("Running Vector3\n");

	Vector3 A = Vector3(1.0f, 1.0f, 0.0f);
	Vector3 B = Vector3(0.0f, 1.0f, 0.0f);
	Vector3 C = A.Perp(B);
	Vector3 D = Vector3(1.0f, 0.0f, 0.0f);
	EXPECT_SAME(C, D);

	Vector3 zero = Vector3::Zero();
	const Vector3 diagonal = Vector3(1.0f, -1.0f, 1.0f).Unit();
	for (float magnitude : {std::numeric_limits<float>::min(), std::numeric_limits<float>::max()})
	{
		const Vector3 direction(magnitude, -magnitude, magnitude);
		EXPECT_NEAR((direction.UnitOr(D) - diagonal).Length(), 0.0f, 1.0e-6f);
	}
	EXPECT_SAME(zero.UnitOr(D), D);
	EXPECT(zero.IsZero());
	EXPECT_NEAR(Vector3(3.0f, 4.0f, 0.0f).Length(), 5.0f, 1e-6f);
}

void TestMat3()
{
	printf("Running TestMat3\n");

	Matrix3 mat, m1, m2;
	m1.LoadRotateY(1.0f);
	m2.LoadRotateZ(2.0f);
	mat = m1 * m2;
	Matrix3 invMat = mat.Inverse();
	Matrix3 transpose = mat.Transpose();
	EXPECT(fabsf((invMat - transpose).L2Norm()) < 1e-6f);
	Vector3 v(1.0f, 20.0f, -5.0f);
	Vector3 v1 = invMat * v, v2 = v * mat, v3 = transpose * v;
	EXPECT_SAME(v1, v2);
	EXPECT_SAME(v1, v3);

	mat.Column(1) = v;
	Vector3 c = mat.Column(1);
	EXPECT_SAME(c, v);

	Matrix3 outer = Matrix3::OuterProduct(Vector3(1.0f, 2.0f, 3.0f), Vector3(4.0f, 5.0f, 6.0f));
	EXPECT_NEAR(outer[0][2], 6.0f, 1e-6f);
	EXPECT_NEAR(outer[1][2], 12.0f, 1e-6f);
	EXPECT_NEAR(outer[2][2], 18.0f, 1e-6f);

	Matrix3 rx;
	rx.LoadRotateX(PI_OVER_2);
	EXPECT_SAME(rx * Vector3::UnitX(), Vector3::UnitX());

	Vector3 points[] = { Vector3(1.0f, 2.0f, 3.0f), Vector3(-1.0f, -2.0f, -3.0f) };
	Matrix3 covariance = Matrix3::ComputeCovarianceMatrix(points, 2);
	EXPECT_NEAR(covariance[0][2], 3.0f, 1e-6f);
	EXPECT_NEAR(covariance[2][0], 3.0f, 1e-6f);

	Matrix3 twoAxis;
	twoAxis.FromTwoAxis(Vector3::UnitY(), -Vector3::UnitY());
	EXPECT_SAME(twoAxis * Vector3::UnitY(), -Vector3::UnitY());

	return;
}

void TestMathsMatrix2()
{
	printf("Running TestMathsMatrix2\n");

	Matrix2 rot;
	rot.LoadRotation(PI_OVER_2);
	EXPECT_SAME(rot * Vector2::UnitX(), Vector2::UnitY());

	Matrix2 m(1.0f, 2.0f, 3.0f, 4.0f);
	Matrix2 id = m * m.Inverse();
	EXPECT_NEAR((id - Matrix2::Identity()).L1Norm(), 0.0f, 1e-5f);

	Matrix2 symmetric(2.0f, 1.0f, 1.0f, 2.0f);
	float eigenValues[2];
	Vector2 eigenVectors[2];
	symmetric.SolveEigenSymmetric(eigenValues, eigenVectors);
	EXPECT_NEAR(eigenValues[0], 1.0f, 1e-6f);
	EXPECT_NEAR(eigenValues[1], 3.0f, 1e-6f);
}

void TestBasicMath()
{
	printf("Running TestBasicMath\n");
	Matrix3 mat1, mat2;
	Quaternion q1, q2;
	Vector3 v1, v2, s1, s2;

	mat1.FromAxisAngle(Vector3::UnitX(), Maths::ToRadian(45.0f));
	q1.FromRotationAxis(Vector3::UnitX(), Maths::ToRadian(45.0f));
	mat2 = q1.ToRotationMatrix3();

	float dist = (mat1 - mat2).L1Norm();
	EXPECT1(dist < 0.0001f, dist);

	v1 = Vector3(1.0f, 2.0f, 3.0f);

	mat1.FromAxisAngle(v1.Unit(), Maths::ToRadian(30.0f));
	q1.FromRotationMatrix3(mat1);
	mat2 = q1.ToRotationMatrix3();

	dist = (mat1 - mat2).L1Norm();
	EXPECT1(dist < 0.0001f, dist);

	Transform3 trans;
	trans.SetRotation(q1);
	trans.SetTranslation(v1);
	Transform3::Decompose(trans.GetWorldMatrix(), v2, q2);

	EXPECT1((v1 - v2).SquareLength() < 0.000001f, (v1 - v2).SquareLength());
	EXPECT1(SameRotation(q1, q2, 0.000001f), (q1 - q2).SquareLength());

	s1 = Vector3(2.0f, 1.0f, 3.0f);
	trans.SetScale(s1);
	
	Transform3::Decompose(trans.GetWorldMatrix(), v2, q2, s2);

	EXPECT((v1 - v2).SquareLength() < 0.0001f);
	EXPECT(SameRotation(q1, q2));
	EXPECT((s1 - s2).SquareLength() < 0.0001f);

	trans.SetScale(Vector3::One());
	Transform3::Decompose(trans.GetWorldMatrix() * trans.GetWorldMatrix(), v2, q2, s2);

	EXPECT((v1 + v1 - v2).SquareLength() < 0.00001f);
	EXPECT(SameRotation(q1 * q1, q2, 0.001f));

	return;
}

void TestTransformDecompose()
{
	printf("Running TestTransformDecompose\n");

	Vector3 translation(1.0f, -2.0f, 3.0f);
	Vector3 scale(2.0f, 3.0f, 4.0f);
	Quaternion rotation;
	rotation.FromRotationAxis(Vector3(1.0f, 2.0f, 3.0f).Unit(), Maths::ToRadian(37.0f));

	Matrix4 composed = Transform3::Compose(translation, rotation, scale);
	Vector3 decomposed_translation;
	Vector3 decomposed_scale;
	Quaternion decomposed_rotation;
	Transform3::Decompose(composed, decomposed_translation, decomposed_rotation, decomposed_scale);

	EXPECT((translation - decomposed_translation).SquareLength() < 1e-6f);
	EXPECT((scale - decomposed_scale).SquareLength() < 1e-5f);
	EXPECT(SameRotation(rotation, decomposed_rotation));

	Matrix4 norm_test;
	norm_test.LoadZero();
	norm_test[3][3] = 2.0f;
	EXPECT_NEAR(norm_test.L1Norm(), 2.0f, 1e-6f);
	EXPECT_NEAR(norm_test.L2Norm(), 4.0f, 1e-6f);

	Quaternion inv_rotation;
	inv_rotation.FromRotateZ(PI_OVER_2);
	Matrix4 world = Transform3::Compose(translation, inv_rotation);
	Matrix4 inv_world = Transform3::ComposeInv(translation, inv_rotation);
	EXPECT((inv_world * world - Matrix4::Identity()).L1Norm() < 1e-5f);

	Box3 src_box(Vector3(-1.0f), Vector3(1.0f));
	Box3 scaled_box = Box3::Transform(src_box, translation, inv_rotation, scale);
	Box3 expected_box = Box3::Transform(src_box, Transform3::Compose(translation, inv_rotation, scale));
	EXPECT_SAME(scaled_box.Min, expected_box.Min);
	EXPECT_SAME(scaled_box.Max, expected_box.Max);
}

void TestTensor()
{
	printf("Running TestTensor\n");
	Maths::Tensor<float, 4> t(10, 20, 30, 40);
	t(0, 0, 0, 0) = 1.0f;
	t(9, 19, 29, 39) = 2.0f;

	Maths::Tensor<float, 1> t2 = t[9][19][29];

	EXPECT(t2[39] == 2.0f);
	EXPECT(t.GetRank() == 4);

	Maths::Tensor<float, 2> a(2, 2);
	a(0, 0) = 1.0f;
	a(1, 1) = 4.0f;
	Maths::Tensor<float, 2> b = a;
	b(0, 0) = 2.0f;
	EXPECT(a(0, 0) == 1.0f);
	EXPECT(b(1, 1) == 4.0f);

	Maths::Tensor<float, 2> c;
	c = a;
	c(1, 1) = 8.0f;
	EXPECT(a(1, 1) == 4.0f);
	EXPECT(c(0, 0) == 1.0f);
}

void TestFloat16()
{
	// float	x1 = Float16::FromFloat32(1.0f).ToFloat();
	// float	x2 = Float16::FromFloat32(1.111111f).ToFloat();
	printf("Running TestFloat16\n");
	std::vector<Vector3> cc;
	std::vector<float> dd, d2;
	for (int i = 0; i <= 20; ++i)
	{
		float t = 1.0f * i / 20;
		Vector3 p0 = Vector3(0, 0, 0);
		Vector3 p1 = Vector3(1, 0, 1);
		Vector3 t1 = Riemann::CubicHermite::Calculate(p0, p1, Vector3(1, 0, 1).Unit(), Vector3(1, 0, 1).Unit(), t);
		Vector3 t2 = LinearInterp(p0, p1, t);
		cc.push_back(t1);
		if (i != 0)
		{
			dd.push_back((t1 - cc[i - 1]).Length());
			d2.push_back((t1 - t2).Length());
		}
	}
	return;
}

void TestFrame3()
{
	printf("Running TestFrame3\n");

	Vector3 Origin(10.0f, 10.0f, 10.0f);
	Vector3 Normal(0.0f, 1.0f, 0.0f);
	Maths::Frame3 PlaneFrame(Origin, Normal, true);

	Vector3 X, Y, Z;
	PlaneFrame.GetAxes(X, Y, Z);

	bool right_handed = PlaneFrame.IsRightHanded();
    (void)right_handed;

	Vector3 local(2.0f, 3.0f, 4.0f);
	Vector3 world = Origin + PlaneFrame.OrthogonalCompose(local);
	EXPECT_SAME(PlaneFrame.OrthogonalDecompose(world), local);
	return;
}

void TestQuaternion()
{
	printf("Running TestQuaternion\n");

	Quaternion qx;
	qx.FromRotateX(PI_OVER_2);
	Quaternion qy;
	qy.FromRotateY(PI_OVER_2);

	EXPECT_NEAR(qx.Dot(qx), 1.0f, 1e-6f);
	EXPECT_NEAR(qx.Dot(qy), 0.5f, 1e-6f);
	EXPECT(SameRotation(Quaternion::Nlerp(qx, qx, 0.5f), qx));
	EXPECT(SameRotation(Quaternion::Nlerp(qx, -qx, 0.5f), qx));

	Quaternion scaled = qx * 2.0f;
	Quaternion identity = scaled * scaled.Inverse();
	EXPECT_NEAR(identity.x, 0.0f, 1e-6f);
	EXPECT_NEAR(identity.y, 0.0f, 1e-6f);
	EXPECT_NEAR(identity.z, 0.0f, 1e-6f);
	EXPECT_NEAR(identity.w, 1.0f, 1e-6f);

	Quaternion twoAxis;
	twoAxis.FromTwoAxis(Vector3::UnitY(), -Vector3::UnitY());
	EXPECT_SAME(twoAxis * Vector3::UnitY(), -Vector3::UnitY());

	Quaternion dir = Maths::DirectionToQuat(Vector3::UnitY());
	EXPECT_SAME(dir * Vector3::UnitX(), Vector3::UnitY());
}

void TestMathUtilities()
{
	printf("Running TestMathUtilities\n");

	Maths::VectorN<3> v{ 3.0f, 4.0f, 0.0f };
	EXPECT_NEAR(v.L1Norm(), 7.0f, 1e-6f);
	EXPECT_NEAR(v.L2Norm(), 5.0f, 1e-6f);
	EXPECT_NEAR(v.LpNorm(2), 5.0f, 1e-6f);

	Maths::MatrixMxN<2, 2> m{ 3.0f, 4.0f, 0.0f, 0.0f };
	EXPECT_NEAR(m.L1Norm(), 7.0f, 1e-6f);
	EXPECT_NEAR(m.L2Norm(), 5.0f, 1e-6f);
	EXPECT_NEAR(m.LpNorm(2), 5.0f, 1e-6f);

	Box1 interval(0.0f, 1.0f);
	interval.Encapsulate(Box1(-1.0f, 2.0f));
	EXPECT_NEAR(interval.Min, -1.0f, 1e-6f);
	EXPECT_NEAR(interval.Max, 2.0f, 1e-6f);

	Vector3 triple = Maths::VectorTripleProduct(Vector3::UnitX(), Vector3::UnitX(), Vector3::UnitY());
	EXPECT_SAME(triple, -Vector3::UnitY());
}

void TestMaths()
{
	TestVector3();
	TestMat3();
	TestMathsMatrix2();
	TestBasicMath();
	TestTransformDecompose();
	TestTensor();
	TestFloat16();
	TestFrame3();
	TestQuaternion();
	TestMathUtilities();
}
