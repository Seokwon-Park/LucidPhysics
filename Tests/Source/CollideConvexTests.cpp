#include "ClipFace.h"
#include "Collide.h"
#include "Gjk.h"
#include "RandomShapes.h"
#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr ShapeType Types[4] = { ShapeType::Sphere, ShapeType::Box, ShapeType::Capsule, ShapeType::Hull };
	const Vector3 Up(0.0f, 1.0f, 0.0f);

	// 캡슐을 X축으로 눕힌다
	const Quaternion LyingAlongX = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), Daydream::Math::PI * 0.5f);

	Shape HullBox(const Vector3& _half) { return Shape::MakeHull(BuildConvexHull(BoxVertices(_half), BoxFaces())); }

	bool IsPolytope(const Shape& _shape) { return _shape.type == ShapeType::Box || _shape.type == ShapeType::Hull; }

	Shape WithoutRadius(Shape _shape)
	{
		_shape.radius = 0.0f;
		return _shape;
	}

	Float32 GetDeepest(const Manifold& _manifold)
	{
		Float32 result = 1e9f;
		for (UInt32 i = 0; i < _manifold.pointCount; ++i)
			result = std::fmin(result, _manifold.points[i].separation);
		return result;
	}
}

// 찾은 두 점이 각자의 안에 있고, 그 방향에서 본 틈이 두 점의 거리와 같으면 그보다 가까운 점은 없다
TEST(Gjk, DistanceIsExact)
{
	std::mt19937 random(11);
	for (const ShapeType typeA : Types)
		for (const ShapeType typeB : Types)
		{
			int wrongGap = 0, outside = 0, falseOverlap = 0;
			for (int i = 0; i < 1000; ++i)
			{
				const Shape a = WithoutRadius(RandomShape(random, typeA));
				const Shape b = WithoutRadius(RandomShape(random, typeB));
				const Vector3 direction = RandomVector(random, -1.0f, 1.0f).Normalized();
				Pose poseB{ Vector3(), RandomRotation(random) };
				const Float32 gap = i % 3 == 0 ? RandomRange(random, 0.002f, 0.02f) : RandomRange(random, 0.02f, 3.0f);
				poseB.position = RandomVector(random, -0.5f, 0.5f);
				poseB.position += direction * (gap - GetSeparationAlong(a, Pose{}, b, poseB, direction));

				const GjkResult result = GjkDistance(a, b, poseB);
				if (result.distance <= 0.0f)
				{
					++falseOverlap;
					continue;
				}
				const Vector3 normal = (result.pointB - result.pointA) / result.distance;
				wrongGap += IsNear(GetSeparationAlong(a, Pose{}, b, poseB, normal), result.distance, 5e-4f) ? 0 : 1;
				outside += GetDistanceOutside(a, Pose{}, result.pointA) < 1e-4f && GetDistanceOutside(b, poseB, result.pointB) < 1e-4f ? 0 : 1;
			}
			CHECK(wrongGap == 0);
			CHECK(outside == 0);
			CHECK(falseOverlap == 0);
		}
}

// 넓은 바닥 위의 작은 물체. 크기 차이가 커도 거리와 방향이 맞아야 한다
TEST(Gjk, SmallShapeOnHugeFloor)
{
	std::mt19937 random(12);
	const Shape floor = HullBox(Vector3(50.0f, 1.0f, 50.0f));
	int failures = 0, wrongNormal = 0;
	for (int i = 0; i < 10000; ++i)
	{
		const Shape small = WithoutRadius(RandomShape(random, Types[i % 4]));
		const Float32 height = RandomRange(random, 0.05f, 0.5f);
		Pose pose{ Vector3(RandomRange(random, -45.0f, 45.0f), 0.0f, RandomRange(random, -45.0f, 45.0f)), RandomRotation(random) };
		pose.position.y = 1.0f + height - GetWorldSupport(small, pose, Up * -1.0f).y;
		const GjkResult result = GjkDistance(floor, small, pose);
		const Float32 distance = result.distance;
		failures += IsNear(distance, height, 1e-4f) ? 0 : 1;
		wrongNormal += (result.pointB - result.pointA).y / distance > 0.99999f ? 0 : 1;
	}
	CHECK(wrongNormal == 0);
	CHECK(failures == 0);
}

// 쌓인 물체처럼 축이 나란하면 심플렉스가 납작해지기 쉽다. 답은 축마다 벌어진 거리로 안다
TEST(Gjk, AlignedBoxes)
{
	std::mt19937 random(19);
	int failures = 0;
	for (int i = 0; i < 20000; ++i)
	{
		const auto pick = [&] { return 0.25f * static_cast<Float32>(1 + random() % 8); };
		const Vector3 halfA(pick(), pick(), pick());
		const Vector3 halfB(pick(), pick(), pick());
		const Vector3 position((random() % 25) * 0.25f - 3.0f, (random() % 25) * 0.25f - 3.0f, (random() % 25) * 0.25f - 3.0f);
		const Pose pose{ position, i % 2 == 0 ? Quaternion() : Turn(RandomVector(random, -1.0f, 1.0f), 1e-4f) };

		Vector3 gap;
		for (int axis = 0; axis < 3; ++axis)
			gap[axis] = std::fmax(std::abs(position[axis]) - halfA[axis] - halfB[axis], 0.0f);
		failures += IsNear(GjkDistance(Shape::MakeBox(halfA), Shape::MakeBox(halfB), pose).distance, gap.Length(), 1e-3f) ? 0 : 1;
	}
	CHECK(failures == 0);
}

TEST(Gjk, OverlapIsZero)
{
	std::mt19937 random(13);
	int failures = 0;
	for (int i = 0; i < 4000; ++i)
	{
		// 점과 선분끼리는 겹칠 부피가 없으므로 한쪽은 박스나 다면체
		const Shape a = RandomShape(random, i % 2 == 0 ? ShapeType::Box : ShapeType::Hull);
		const Shape b = WithoutRadius(RandomShape(random, Types[i / 2 % 4]));
		Pose poseB{ Vector3(), RandomRotation(random) };
		const Vector3 insideA = RandomPointInside(random, a);
		poseB.position = insideA - poseB.TransformPoint(b.type == ShapeType::Sphere ? Vector3() : RandomPointInside(random, b));
		failures += GetDistanceOutside(a, Pose{}, insideA) > -1e-3f || GjkDistance(a, b, poseB).distance < 1e-4f ? 0 : 1;
	}
	CHECK(failures == 0);
}

// 네 모양의 모든 쌍을 겹쳐 놓고, 무작위 방향들과 비교해 정말 가장 얕은 방향으로 밀어내는지 본다
TEST(CollideConvex, OverlappingPairsUseShallowestDirection)
{
	std::mt19937 random(14);
	for (const ShapeType typeA : Types)
		for (const ShapeType typeB : Types)
		{
			int missing = 0, notShallowest = 0, wrongDepth = 0, outside = 0, badNormal = 0, duplicateIds = 0;
			for (int i = 0; i < 400; ++i)
			{
				const Shape a = RandomShape(random, typeA);
				const Shape b = RandomShape(random, typeB);
				const Pose poseA{ RandomVector(random, -5.0f, 5.0f), RandomRotation(random) };
				Pose poseB{ Vector3(), RandomRotation(random) };
				poseB.position = poseA.TransformPoint(RandomPointInside(random, a)) - poseB.TransformPoint(RandomPointInside(random, b));

				const Manifold result = Collide(a, poseA, b, poseB);
				if (result.pointCount == 0)
				{
					++missing;
					continue;
				}
				badNormal += IsNear(result.normal.Length(), 1.0f) ? 0 : 1;
				duplicateIds += HasUniqueIds(result) ? 0 : 1;

				// 뼈대가 떨어져 있으면 앞에서 확인한 GJK가 정확한 깊이를 안다. 아니면 법선 방향에서 본 깊이
				const Float32 core = GjkDistance(a, b, poseA.InverseTransformPose(poseB)).distance;
				const Float32 depth = core > 0.002f && !(IsPolytope(a) && IsPolytope(b))
					? core - a.radius - b.radius : GetSeparationAlong(a, poseA, b, poseB, result.normal);

				// 뼈대까지 겹치면 5mm 안에서 비슷한 두 방향 중 면을 고른다. 점은 그 면 안에 있으므로 그만큼 얕게 재기도 한다
				wrongDepth += IsNear(GetDeepest(result), depth, core > 0.0f ? 0.006f : 0.03f) ? 0 : 1;
				for (int k = 0; k < 200; ++k)
					if (GetSeparationAlong(a, poseA, b, poseB, RandomVector(random, -1.0f, 1.0f).Normalized()) > depth + 0.011f)
					{
						++notShallowest;
						break;
					}
				for (UInt32 k = 0; k < result.pointCount; ++k)
				{
					const ContactPoint& point = result.points[k];
					const Vector3 half = result.normal * (point.separation * 0.5f);
					outside += GetDistanceOutside(a, poseA, point.position - half) < 0.006f
						&& GetDistanceOutside(b, poseB, point.position + half) < 0.006f ? 0 : 1;
				}
			}
			if (missing + notShallowest + wrongDepth + outside + badNormal + duplicateIds > 0)
				std::printf("    %d-%d: missing %d, not shallowest %d, wrong depth %d, outside %d, normal %d, ids %d\n",
					static_cast<int>(typeA), static_cast<int>(typeB), missing, notShallowest, wrongDepth, outside, badNormal, duplicateIds);
			CHECK(missing == 0);
			CHECK(notShallowest == 0);
			CHECK(wrongDepth == 0);
			CHECK(outside == 0);
			CHECK(badNormal == 0);
			CHECK(duplicateIds == 0);
		}
}

// 떨어진 거리는 앞에서 확인한 GJK로 안다. 여유보다 멀면 점이 없고, 가까우면 있어야 한다
TEST(CollideConvex, ContactAppearsWithinMargin)
{
	std::mt19937 random(15);
	for (const ShapeType typeA : Types)
		for (const ShapeType typeB : Types)
		{
			int tooEarly = 0, missing = 0;
			for (int i = 0; i < 1000; ++i)
			{
				const Shape a = RandomShape(random, typeA);
				const Shape b = RandomShape(random, typeB);
				const Vector3 direction = RandomVector(random, -1.0f, 1.0f).Normalized();
				const Pose poseA{ RandomVector(random, -5.0f, 5.0f), RandomRotation(random) };
				Pose poseB{ poseA.position, RandomRotation(random) };
				poseB.position += direction * (RandomRange(random, -0.03f, 0.05f) - GetSeparationAlong(a, poseA, b, poseB, direction));

				const Float32 core = GjkDistance(a, b, poseA.InverseTransformPose(poseB)).distance;
				const Float32 distance = core - a.radius - b.radius;
				const bool hasPoint = Collide(a, poseA, b, poseB).pointCount > 0;

				// 다면체끼리는 면과 모서리의 방향만 보므로 꼭짓점끼리 마주 볼 때 실제보다 가깝다고 본다
				const bool isExact = !IsPolytope(a) || !IsPolytope(b);
				tooEarly += hasPoint && distance > ContactMargin + (isExact ? 0.003f : 0.03f) ? 1 : 0;
				missing += !hasPoint && distance < (isExact ? ContactMargin - 0.003f : 0.0f) && (core > 0.0f || !isExact) ? 1 : 0;
			}
			if (tooEarly + missing > 0)
				std::printf("    %d-%d: too early %d, missing %d\n", static_cast<int>(typeA), static_cast<int>(typeB), tooEarly, missing);
			CHECK(tooEarly == 0);
			CHECK(missing == 0);
		}
}

// 거의 나란히 놓인 다면체는 모서리끼리의 외적이 0에 가까워 엉뚱한 방향이 나오기 쉽다
TEST(CollideConvex, NearlyAlignedPairsUseShallowestDirection)
{
	std::mt19937 random(20);
	int badNormal = 0, notShallowest = 0;
	for (int i = 0; i < 4000; ++i)
	{
		const Vector3 halfA = RandomVector(random, 0.2f, 1.0f);
		const Vector3 halfB = RandomVector(random, 0.2f, 1.0f);
		const Shape a = HullBox(halfA);
		const Shape b = i % 2 == 0 ? HullBox(halfB) : Shape::MakeCapsule(halfB.y, 0.1f);
		const Quaternion rotation = RandomRotation(random);
		const Pose poseA{ RandomVector(random, -5.0f, 5.0f), rotation };
		const Quaternion tiny = Turn(RandomVector(random, -1.0f, 1.0f), std::pow(10.0f, RandomRange(random, -6.0f, -1.0f)));
		const Pose poseB{ poseA.TransformPoint(halfA * RandomVector(random, -0.9f, 0.9f)), tiny * rotation };

		const Manifold result = Collide(a, poseA, b, poseB);
		badNormal += result.pointCount > 0 && IsNear(result.normal.Length(), 1.0f) ? 0 : 1;
		const Float32 depth = GetSeparationAlong(a, poseA, b, poseB, result.normal);
		for (int axis = 0; axis < 6; ++axis)
		{
			Vector3 direction;
			direction[axis / 2] = axis % 2 == 0 ? 1.0f : -1.0f;
			direction = Quaternion::RotateVector(rotation, direction);
			if (GetSeparationAlong(a, poseA, b, poseB, direction) > depth + 0.011f)
			{
				++notShallowest;
				break;
			}
		}
	}
	CHECK(badNormal == 0);
	CHECK(notShallowest == 0);
}

// 모든 조합과 비교한다. 비슷하면 먼저 찾은 것을 쓰므로 몇 퍼센트는 작을 수 있다
TEST(ClipFace, ReducedPointsCoverWidestArea)
{
	std::mt19937 random(22);
	int failures = 0;
	for (int i = 0; i < 300; ++i)
	{
		ContactPoint points[12];
		const int count = 5 + static_cast<int>(random() % 8);
		const Float32 stretch = RandomRange(random, 0.2f, 1.0f);
		for (int k = 0; k < count; ++k)
		{
			const Float32 angle = 2.0f * Daydream::Math::PI * (k + RandomRange(random, 0.0f, 0.9f)) / count;
			points[k].position = Vector3(std::cos(angle), 0.0f, std::sin(angle) * stretch);
		}
		const auto area = [](const Vector3& _a, const Vector3& _b, const Vector3& _c, const Vector3& _d)
			{ return Vector3::Cross(_c - _a, _d - _b).Length(); };

		Float32 widest = 0.0f;
		for (int a = 0; a < count; ++a)
			for (int b = a + 1; b < count; ++b)
				for (int c = b + 1; c < count; ++c)
					for (int d = c + 1; d < count; ++d)
						widest = std::fmax(widest, area(points[a].position, points[b].position, points[c].position, points[d].position));
		Manifold result;
		AddReduced(result, points, count);
		failures += result.pointCount == 4 && area(result.points[0].position, result.points[1].position,
			result.points[2].position, result.points[3].position) > widest * 0.95f ? 0 : 1;
	}
	CHECK(failures == 0);
}

TEST(CollideConvex, SwappingShapesFlipsNormal)
{
	std::mt19937 random(16);
	int failures = 0;
	for (int i = 0; i < 1600; ++i)
	{
		const Shape a = RandomShape(random, Types[i % 4]);
		const Shape b = RandomShape(random, Types[i / 4 % 4]);
		if (a.type == b.type)
			continue;       // 같은 종류는 깊이가 비슷할 때 A의 면을 고르므로 바꾸면 다른 방향이 나올 수 있다
		const Pose poseA{ Vector3(), RandomRotation(random) };
		Pose poseB{ Vector3(), RandomRotation(random) };
		poseB.position = poseA.TransformPoint(RandomPointInside(random, a)) - poseB.TransformPoint(RandomPointInside(random, b));
		const Manifold first = Collide(a, poseA, b, poseB);
		const Manifold second = Collide(b, poseB, a, poseA);
		failures += first.pointCount == second.pointCount && IsNear(first.normal, second.normal * -1.0f)
			&& IsNear(first.points[0].position, second.points[0].position) ? 0 : 1;
	}
	CHECK(failures == 0);
}

// 박스를 다면체로 만들어도 박스끼리의 코드와 같은 답이 나와야 한다
TEST(CollideConvex, HullBoxMatchesBox)
{
	std::mt19937 random(17);
	int failures = 0, compared = 0;
	for (int i = 0; i < 2000; ++i)
	{
		const Vector3 halfA = RandomVector(random, 0.1f, 1.0f);
		const Vector3 halfB = RandomVector(random, 0.1f, 1.0f);
		const Pose poseA{ RandomVector(random, -5.0f, 5.0f), RandomRotation(random) };
		Pose poseB{ Vector3(), RandomRotation(random) };
		poseB.position = poseA.TransformPoint(halfA * RandomVector(random, -1.0f, 1.0f)) - poseB.TransformPoint(halfB * RandomVector(random, -1.0f, 1.0f));

		const Manifold box = Collide(Shape::MakeBox(halfA), poseA, Shape::MakeBox(halfB), poseB);
		const Manifold hull = Collide(HullBox(halfA), poseA, HullBox(halfB), poseB);
		const Manifold mixed = Collide(Shape::MakeBox(halfA), poseA, HullBox(halfB), poseB);
		failures += box.pointCount == hull.pointCount && box.pointCount == mixed.pointCount
			&& IsNear(box.normal, hull.normal, 1e-3f) && IsNear(box.normal, mixed.normal, 1e-3f)
			&& IsNear(GetDeepest(box), GetDeepest(hull), 1e-3f) && IsNear(GetDeepest(box), GetDeepest(mixed), 1e-3f) ? 0 : 1;
		++compared;
	}
	std::printf("    %d of %d differ\n", failures, compared);
	CHECK(failures <= compared / 200);      // 두 축이 거의 같은 깊이면 계산 오차로 다른 쪽을 고를 수 있다
}

TEST(CollideCapsule, LyingOnFaceHasTwoPoints)
{
	const Shape capsule = Shape::MakeCapsule(0.5f, 0.2f);
	for (const Shape& ground : { Shape::MakeBox(Vector3(2.0f, 1.0f, 2.0f)), HullBox(Vector3(2.0f, 1.0f, 2.0f)) })
	{
		const Manifold result = Collide(ground, Pose{}, capsule, Pose{ Vector3(0.3f, 1.19f, 0.4f), LyingAlongX });
		REQUIRE(result.pointCount == 2);
		CHECK(IsNear(result.normal, Up));
		CHECK(HasUniqueIds(result));
		for (UInt32 i = 0; i < 2; ++i)
		{
			CHECK(IsNear(result.points[i].separation, -0.01f));
			CHECK(IsNear(std::abs(result.points[i].position.x - 0.3f), 0.5f));
			CHECK(IsNear(result.points[i].position.y, 0.995f));
			CHECK(IsNear(result.points[i].position.z, 0.4f));
		}
	}

	// 박스보다 긴 캡슐은 박스의 끝에서 잘린다. 조금 기울어도 마찬가지다
	for (const Float32 degrees : { 0.0f, 1.0f, -1.0f })
	{
		const Pose pose{ Vector3(0.0f, 0.69f, 0.0f), Turn(Vector3(0.0f, 0.0f, 1.0f), 90.0f + degrees) };
		const Manifold result = Collide(Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)), Pose{}, Shape::MakeCapsule(2.0f, 0.2f), pose);
		REQUIRE(result.pointCount == 2);
		CHECK(IsNear(result.normal, Up));
		CHECK(IsNear(std::abs(result.points[0].position.x), 0.5f, 0.005f));
		CHECK(IsNear(result.points[0].position.x, -result.points[1].position.x, 0.005f));
	}
}

TEST(CollideCapsule, AlongEdgeHasTwoPoints)
{
	const Float32 side = std::sqrt(0.5f);
	const Shape capsule = Shape::MakeCapsule(0.3f, 0.2f);
	const Vector3 outward(0.0f, side, side);
	const Pose pose{ Vector3(0.1f, 0.5f, 0.5f) + outward * 0.19f, LyingAlongX };
	const Manifold result = Collide(Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)), Pose{}, capsule, pose);
	REQUIRE(result.pointCount == 2);
	CHECK(IsNear(result.normal, outward, 1e-3f));
	CHECK(HasUniqueIds(result));
	CHECK(IsNear(result.points[0].separation, -0.01f, 1e-3f));
	CHECK(IsNear(std::abs(result.points[0].position.x - result.points[1].position.x), 0.6f, 1e-3f));

	// 모서리의 양 끝은 높이가 같아서 어느 쪽 꼭짓점이든 뽑힐 수 있다. 그래도 번호는 그대로다
	std::mt19937 random(23);
	int changes = 0;
	for (int i = 0; i < 100; ++i)
	{
		Pose moved = pose;
		moved.position += RandomVector(random, -1e-4f, 1e-4f);
		moved.orientation = Turn(RandomVector(random, -1.0f, 1.0f), 0.005f) * pose.orientation;
		changes += HasSameIds(result, Collide(Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)), Pose{}, capsule, moved)) ? 0 : 1;
	}
	CHECK(changes == 0);

	// 서 있으면 끝의 반구 하나로 닿는다
	const Manifold standing = Collide(Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)), Pose{}, capsule, Pose{ Vector3(0.1f, 0.99f, 0.0f) });
	CHECK(standing.pointCount > 0);
	CHECK(IsNear(standing.normal, Up));
	CHECK(IsNear(GetDeepest(standing), -0.01f));
}

TEST(CollideCapsule, CapsulePairs)
{
	const Shape capsule = Shape::MakeCapsule(0.5f, 0.2f);
	const Manifold side = Collide(capsule, Pose{}, capsule, Pose{ Vector3(0.39f, 0.3f, 0.0f) });
	REQUIRE(side.pointCount == 2);
	CHECK(IsNear(side.normal, Vector3(1.0f, 0.0f, 0.0f)));
	CHECK(IsNear(side.points[0].position, Vector3(0.195f, -0.2f, 0.0f)));
	CHECK(IsNear(side.points[1].position, Vector3(0.195f, 0.5f, 0.0f)));
	CHECK(IsNear(side.points[0].separation, -0.01f));

	const Manifold crossed = Collide(capsule, Pose{}, capsule, Pose{ Vector3(0.1f, 0.2f, 0.39f), LyingAlongX });
	REQUIRE(crossed.pointCount == 1);
	CHECK(IsNear(crossed.normal, Vector3(0.0f, 0.0f, 1.0f)));
	CHECK(IsNear(crossed.points[0].position, Vector3(0.0f, 0.2f, 0.195f)));

	const Manifold endToEnd = Collide(capsule, Pose{}, capsule, Pose{ Vector3(0.0f, 1.39f, 0.0f) });
	REQUIRE(endToEnd.pointCount == 1);
	CHECK(IsNear(endToEnd.normal, Up));
	CHECK(IsNear(endToEnd.points[0].separation, -0.01f));

	// 뼈대까지 만나도 옆으로 밀어낸다
	const Manifold same = Collide(capsule, Pose{}, capsule, Pose{});
	CHECK(same.pointCount == 2);
	CHECK(IsNear(same.normal.y, 0.0f));
	CHECK(IsNear(same.normal.Length(), 1.0f));
	const Manifold cross = Collide(capsule, Pose{}, capsule, Pose{ Vector3(), LyingAlongX });
	REQUIRE(cross.pointCount == 1);
	CHECK(IsNear(std::abs(cross.normal.z), 1.0f));
	CHECK(IsNear(cross.points[0].separation, -0.4f));

	const Manifold ball = Collide(Shape::MakeSphere(0.3f), Pose{ Vector3(0.49f, 0.2f, 0.0f) }, capsule, Pose{});
	REQUIRE(ball.pointCount == 1);
	CHECK(IsNear(ball.normal, Vector3(-1.0f, 0.0f, 0.0f)));
	CHECK(IsNear(ball.points[0].separation, -0.01f));
	CHECK(IsNear(ball.points[0].position, Vector3(0.195f, 0.2f, 0.0f)));
}

// 면이 여덟보다 많은 꼭짓점을 가져도 네 점이 무게중심을 넉넉히 둘러싼다
TEST(CollideHull, RoundPrismHasWideSupport)
{
	const Shape prism = Shape::MakeHull(MakePrism(32, 0.5f, 0.5f));
	for (int degrees = 0; degrees < 12; ++degrees)
	{
		const Manifold result = Collide(prism, Pose{}, prism, Pose{ Vector3(0.0f, 0.99f, 0.0f), Turn(Up, static_cast<Float32>(degrees)) });
		REQUIRE(result.pointCount == 4);
		CHECK(HasUniqueIds(result));
		CHECK(IsNear(result.normal, Up));
		for (int k = 0; k < 36; ++k)
		{
			const Vector3 direction = Quaternion::RotateVector(Turn(Up, k * 10.0f), Vector3(1.0f, 0.0f, 0.0f));
			Float32 farthest = -1.0f;
			for (const ContactPoint& point : result.points)
				farthest = std::fmax(farthest, Vector3::Dot(point.position, direction));
			CHECK(farthest > 0.3f);
		}
	}
}

// 가만히 있는 물체의 점 번호는 작은 흔들림에 바뀌지 않아야 한다
TEST(CollideConvex, IdsSurviveTinyMovement)
{
	std::mt19937 random(18);
	const Shape ground = Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f));
	const Shape hullGround = HullBox(Vector3(0.5f, 0.5f, 0.5f));
	const Shape tops[] = { HullBox(Vector3(0.5f, 0.5f, 0.5f)), Shape::MakeHull(MakePrism(5, 0.5f, 0.5f)),
		Shape::MakeHull(MakePrism(32, 0.5f, 0.5f)), Shape::MakeCapsule(0.3f, 0.5f), Shape::MakeCapsule(1.0f, 0.5f) };
	for (const Shape& bottom : { ground, hullGround })
		for (const Shape& shape : tops)
			for (const Float32 degrees : { 0.0f, 10.0f, 45.0f })
			{
				const Quaternion lying = shape.type == ShapeType::Capsule ? LyingAlongX : Quaternion();
				const Pose top{ Vector3(0.0f, 0.995f, 0.0f), Turn(Up, degrees) * lying };
				const Manifold first = Collide(bottom, Pose{}, shape, top);
				CHECK(first.pointCount == (shape.type == ShapeType::Capsule ? 2u : 4u));
				int changes = 0;
				for (int i = 0; i < 100; ++i)
				{
					Pose moved = top;
					moved.position += RandomVector(random, -1e-4f, 1e-4f);
					moved.orientation = Turn(RandomVector(random, -1.0f, 1.0f), 0.005f) * top.orientation;
					changes += HasSameIds(first, Collide(bottom, Pose{}, shape, moved)) ? 0 : 1;
				}
				if (changes > 0)
					std::printf("    type %d, %g degrees: %d changes\n", static_cast<int>(shape.type), degrees, changes);
				CHECK(changes == 0);
			}
}
