#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

TEST(Mass, Sphere)
{
	const MassData mass = ComputeSphereMass(0.5f, 1000.0f);
	CHECK(IsNear(mass.mass, 523.5988f, 0.01f));
	CHECK(IsNear(mass.inertia, Matrix3::Diagonal(Vector3(52.35988f, 52.35988f, 52.35988f)), 0.001f));
}

// 박스를 잘게 나눈 점들의 관성을 더해서 공식과 비교한다
TEST(Mass, BoxMatchesSumOfPoints)
{
	const Vector3 half(0.1f, 1.0f, 0.3f);
	const MassData mass = ComputeBoxMass(half, 100.0f);
	CHECK(IsNear(mass.mass, 24.0f, 0.001f));

	constexpr int Count = 40;
	double x = 0.0, y = 0.0, z = 0.0;
	for (int i = 0; i < Count; ++i)
	{
		const double t = (i + 0.5) / Count * 2.0 - 1.0;
		x += t * half.x * t * half.x / Count;
		y += t * half.y * t * half.y / Count;
		z += t * half.z * t * half.z / Count;
	}
	const Vector3 expected = Vector3(y + z, x + z, x + y) * mass.mass;
	CHECK(IsNear(mass.inertia, Matrix3::Diagonal(expected), 0.01f));
}
