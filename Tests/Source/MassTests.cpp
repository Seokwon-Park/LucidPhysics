#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

// 박스를 서로 다른 크기로 둘로 자른 뒤 합치면 원래 박스가 된다. 기울어진 채로도 마찬가지다
TEST(Mass, CombinedPiecesMatchWhole)
{
	const Pose pose{ Vector3(5.0f, -1.0f, 2.0f), TiltedRotation() };
	const MassData whole = TransformMass(ComputeMass(Shape::MakeBox(Vector3(1.0f, 0.5f, 0.3f)), 10.0f), pose);

	const Pose left = pose.TransformPose(Pose{ Vector3(-0.75f, 0.0f, 0.0f) });
	const Pose right = pose.TransformPose(Pose{ Vector3(0.25f, 0.0f, 0.0f) });
	const MassData combined = CombineMass(
		TransformMass(ComputeMass(Shape::MakeBox(Vector3(0.25f, 0.5f, 0.3f)), 10.0f), left),
		TransformMass(ComputeMass(Shape::MakeBox(Vector3(0.75f, 0.5f, 0.3f)), 10.0f), right));

	CHECK(IsNear(combined.mass, whole.mass));
	CHECK(IsNear(combined.localCenter, whole.localCenter));
	CHECK(IsNear(combined.inertia, whole.inertia));
}

// 모양을 돌려 붙인 것과 꼭짓점을 돌려 만든 것은 같다
TEST(Mass, TransformMatchesMovedVertices)
{
	const Pose pose{ Vector3(1.0f, 2.0f, 3.0f), TiltedRotation() };
	const auto hull = MakeTetrahedron();
	REQUIRE(hull != nullptr);

	auto moved = hull->vertices;
	for (Vector3& vertex : moved)
		vertex = pose.TransformPoint(vertex);
	const auto movedHull = BuildConvexHull(moved, { { 0, 2, 1 }, { 0, 1, 3 }, { 0, 3, 2 }, { 1, 2, 3 } });
	REQUIRE(movedHull != nullptr);

	const MassData expected = ComputeMass(Shape::MakeHull(movedHull), 10.0f);
	const MassData result = TransformMass(ComputeMass(Shape::MakeHull(hull), 10.0f), pose);
	CHECK(IsNear(result.mass, expected.mass));
	CHECK(IsNear(result.localCenter, expected.localCenter));
	CHECK(IsNear(result.inertia, expected.inertia));
}

TEST(Mass, CombineWithNothing)
{
	const MassData box = ComputeMass(Shape::MakeBox(Vector3(1.0f, 2.0f, 3.0f)), 1.0f);
	CHECK(IsNear(CombineMass(MassData{}, box).inertia, box.inertia));
	CHECK(CombineMass(MassData{}, MassData{}).mass == 0.0f);
}
