#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	const Matrix3x3 Sample{ 2.0f, -1.0f, 0.5f, 3.0f, 4.0f, -2.0f, 1.0f, 0.0f, 5.0f };
	const Vector3 V(1.0f, -2.0f, 3.0f);
}

TEST(Matrix3x3, RotationMatchesQuaternion)
{
	const Quaternion rotation = TiltedRotation();
	CHECK(IsNear(V * Matrix3x3::CreateRotation(rotation), Quaternion::RotateVector(rotation, V)));
}

TEST(Matrix3x3, RotationMatchesMatrix4x4)
{
	const Quaternion rotation = TiltedRotation();
	const Matrix3x3 ours = Matrix3x3::CreateRotation(rotation);
	const Daydream::Matrix4x4 theirs = Daydream::Matrix4x4::CreateRotation(rotation);
	for (int row = 0; row < 3; ++row)
		for (int column = 0; column < 3; ++column)
			CHECK(IsNear(ours[row][column], theirs[row][column]));
}

TEST(Matrix3x3, ProductAppliesLeftFirst)
{
	const Matrix3x3 rotation = Matrix3x3::CreateRotation(TiltedRotation());
	CHECK(IsNear(V * (Sample * rotation), (V * Sample) * rotation));
	CHECK(!IsNear(V * (Sample * rotation), (V * rotation) * Sample));
}

TEST(Matrix3x3, StartsAsIdentity)
{
	CHECK(IsNear(V * Matrix3x3(), V, 0.0f));
	CHECK(IsNear(V * Matrix3x3::Zero(), Vector3(), 0.0f));
	CHECK(IsNear(Sample + Sample - Sample * 2.0f, Matrix3x3::Zero(), 0.0f));
}

TEST(Matrix3x3, InverseOfRotationIsTranspose)
{
	const Matrix3x3 rotation = Matrix3x3::CreateRotation(TiltedRotation());
	CHECK(IsNear(rotation.Inversed(), rotation.Transposed()));
}

TEST(Matrix3x3, InverseUndoesMatrix)
{
	CHECK(IsNear(Sample * Sample.Inversed(), Matrix3x3::Identity()));
	CHECK(IsNear(Sample.Inversed() * Sample, Matrix3x3::Identity()));
}

TEST(Matrix3x3, InverseOfTinyInertiaIsNotTreatedAsZero)
{
	const Matrix3x3 inverse = Matrix3x3::CreateDiagonal(Vector3(1e-7f, 2e-7f, 4e-7f)).Inversed();
	CHECK(IsNear(inverse * 1e-7f, Matrix3x3::CreateDiagonal(Vector3(1.0f, 0.5f, 0.25f))));
}

TEST(Matrix3x3, InverseOfSingularIsZero)
{
	const Matrix3x3 singular{ 1.0f, 2.0f, 3.0f, 2.0f, 4.0f, 6.0f, 0.0f, 1.0f, 1.0f };
	CHECK(IsNear(singular.Inversed(), Matrix3x3::Zero(), 0.0f));
	CHECK(IsNear(Matrix3x3::Zero().Inversed(), Matrix3x3::Zero(), 0.0f));
}

TEST(Matrix3x3, SkewIsCrossProduct)
{
	const Vector3 axis(0.5f, 4.0f, -1.0f);
	CHECK(IsNear(V * Matrix3x3::CreateSkew(axis), Vector3::Cross(axis, V)));
}
