#include <random>

#include "Collide.h"
#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	const Vector3 Up(0.0f, 1.0f, 0.0f);

	Shape UnitBox() { return Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)); }

	Quaternion Turn(const Vector3& _axis, Float32 _degrees)
	{
		return Quaternion::FromAxisAngle(_axis, _degrees * Daydream::Math::DegToRad);
	}

	Float32 RandomRange(std::mt19937& _random, Float32 _min, Float32 _max)
	{
		return std::uniform_real_distribution<Float32>(_min, _max)(_random);
	}

	Vector3 RandomVector(std::mt19937& _random, Float32 _min, Float32 _max)
	{
		const Float32 x = RandomRange(_random, _min, _max);
		const Float32 y = RandomRange(_random, _min, _max);
		const Float32 z = RandomRange(_random, _min, _max);
		return Vector3(x, y, z);
	}

	Quaternion RandomRotation(std::mt19937& _random)
	{
		return Turn(RandomVector(_random, -1.0f, 1.0f), RandomRange(_random, 0.0f, 360.0f));
	}

	Vector3 GetWorldSupport(const Shape& _shape, const Pose& _pose, const Vector3& _direction)
	{
		return _pose.TransformPoint(GetSupport(_shape, Quaternion::RotateVector(_pose.orientation.Conjugate(), _direction)));
	}

	// _direction에서 봤을 때 B가 A보다 얼마나 앞에 있는지. 음수면 겹쳐 보인다
	Float32 GetSeparationAlong(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB, const Vector3& _direction)
	{
		return Vector3::Dot(GetWorldSupport(_b, _poseB, _direction * -1.0f) - GetWorldSupport(_a, _poseA, _direction), _direction);
	}

	bool IsInsideBox(const Shape& _box, const Pose& _pose, const Vector3& _point, Float32 _margin)
	{
		const Vector3 local = Quaternion::RotateVector(_pose.orientation.Conjugate(), _point - _pose.position);
		return std::abs(local.x) <= _box.halfExtents.x + _margin && std::abs(local.y) <= _box.halfExtents.y + _margin
			&& std::abs(local.z) <= _box.halfExtents.z + _margin;
	}

	bool HasSameIds(const Manifold& _a, const Manifold& _b)
	{
		if (_a.pointCount != _b.pointCount)
			return false;
		for (UInt32 i = 0; i < _a.pointCount; ++i)
			if (_a.points[i].featureId != _b.points[i].featureId)
				return false;
		return true;
	}

	bool HasUniqueIds(const Manifold& _manifold)
	{
		for (UInt32 i = 0; i < _manifold.pointCount; ++i)
			for (UInt32 j = i + 1; j < _manifold.pointCount; ++j)
				if (_manifold.points[i].featureId == _manifold.points[j].featureId)
					return false;
		return true;
	}
}

TEST(CollideBoxes, FaceOnFaceHasFourPoints)
{
	const Pose a{ Vector3(1.0f, 2.0f, 3.0f) };
	const Pose b{ Vector3(1.2f, 2.95f, 3.0f) };
	const Manifold result = Collide(UnitBox(), a, UnitBox(), b);
	CHECK(IsNear(result.normal, Up));
	REQUIRE(result.pointCount == 4);
	CHECK(HasUniqueIds(result));
	for (const ContactPoint& point : result.points)
	{
		CHECK(IsNear(point.separation, -0.05f));
		CHECK(IsNear(point.position.y, 2.475f));
		// 겹친 부분은 X로 0.7~1.5, Z로 2.5~3.5
		CHECK(IsNear(point.position.x, 0.7f, 0.002f) || IsNear(point.position.x, 1.5f, 0.002f));
		CHECK(IsNear(std::abs(point.position.z - 3.0f), 0.5f, 0.002f));
	}
}

TEST(CollideBoxes, NormalPointsFromAToB)
{
	const Pose center{};
	for (const Vector3& direction : { Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f) })
	{
		// 기울어진 쪽의 면이 뽑히지 않도록 한쪽만 돌린다. 두 번째는 B의 면이 기준이 된다
		const Pose tilted{ direction * 1.1f, Turn(Vector3(1.0f, 1.0f, 1.0f), 20.0f) };
		const Manifold first = Collide(UnitBox(), center, UnitBox(), tilted);
		const Manifold second = Collide(UnitBox(), tilted, UnitBox(), center);
		CHECK(first.pointCount > 0 && second.pointCount > 0);
		CHECK(Vector3::Dot(first.normal, direction) > 0.7f);
		CHECK(Vector3::Dot(second.normal, direction) < -0.7f);
	}
}

// 두 막대의 모서리가 십자로 닿는다. 값은 손으로 계산했다
TEST(CollideBoxes, CrossedEdgesHaveOnePoint)
{
	const Float32 top = std::sqrt(0.5f);        // 45도 돌린 막대의 위쪽 모서리 높이
	const Shape alongX = Shape::MakeBox(Vector3(1.0f, 0.5f, 0.5f));
	const Shape alongZ = Shape::MakeBox(Vector3(0.5f, 0.5f, 1.0f));
	const Pose a{ Vector3(), Turn(Vector3(1.0f, 0.0f, 0.0f), 45.0f) };
	const Pose b{ Vector3(0.3f, 2.0f * top - 0.1f, 0.2f), Turn(Vector3(0.0f, 0.0f, 1.0f), 45.0f) };
	const Manifold result = Collide(alongX, a, alongZ, b);
	REQUIRE(result.pointCount == 1);
	CHECK(IsNear(result.normal, Up));
	CHECK(IsNear(result.points[0].separation, -0.1f));
	CHECK(IsNear(result.points[0].position, Vector3(0.3f, top - 0.05f, 0.0f)));
}

TEST(CollideBoxes, FindsPointsJustBeforeTouching)
{
	const Manifold near = Collide(UnitBox(), Pose{}, UnitBox(), Pose{ Vector3(0.0f, 1.01f, 0.0f) });
	REQUIRE(near.pointCount == 4);
	CHECK(IsNear(near.points[0].separation, 0.01f));
	CHECK(Collide(UnitBox(), Pose{}, UnitBox(), Pose{ Vector3(0.0f, 1.03f, 0.0f) }).pointCount == 0);
}

// 어떤 방향으로 벌려 놓았는지 알고 만든 쌍이므로 절대 닿지 않았다
TEST(CollideBoxes, SeparatedPairsDoNotTouch)
{
	std::mt19937 random(3);
	int failures = 0;
	for (int i = 0; i < 2000; ++i)
	{
		const Shape a = Shape::MakeBox(RandomVector(random, 0.1f, 1.0f));
		const Shape b = Shape::MakeBox(RandomVector(random, 0.1f, 1.0f));
		const Pose poseA{ RandomVector(random, -5.0f, 5.0f), RandomRotation(random) };
		Pose poseB{ poseA.position, RandomRotation(random) };

		// 분리축이 될 수 있는 방향으로 벌린다. 아무 방향이나 쓰면 축으로 잰 거리가 실제보다 짧을 수 있다
		const int axis = i % 3;
		Vector3 direction;
		direction[axis] = 1.0f;
		direction = Quaternion::RotateVector((i % 2 == 0) ? poseA.orientation : poseB.orientation, direction);
		poseB.position += direction * (ContactMargin + 0.001f - GetSeparationAlong(a, poseA, b, poseB, direction));
		if (Collide(a, poseA, b, poseB).pointCount != 0)
			++failures;
	}
	CHECK(failures == 0);
}

TEST(CollideBoxes, OverlappingPairsUseShallowestDirection)
{
	std::mt19937 random(4);
	int missing = 0, notShallowest = 0, tooDeep = 0, outside = 0, duplicateIds = 0, edgeContacts = 0;
	for (int i = 0; i < 2000; ++i)
	{
		const Shape a = Shape::MakeBox(RandomVector(random, 0.1f, 1.0f));
		const Shape b = Shape::MakeBox(RandomVector(random, 0.1f, 1.0f));
		const Pose poseA{ RandomVector(random, -5.0f, 5.0f), RandomRotation(random) };
		Pose poseB{ Vector3(), RandomRotation(random) };

		// 각자의 안쪽 점 하나씩을 같은 자리에 놓으므로 반드시 겹친다
		const Vector3 insideA = poseA.TransformPoint(a.halfExtents * RandomVector(random, -1.0f, 1.0f));
		const Vector3 insideB = poseB.TransformPoint(b.halfExtents * RandomVector(random, -1.0f, 1.0f));
		poseB.position = insideA - insideB;

		const Manifold result = Collide(a, poseA, b, poseB);
		if (result.pointCount == 0)
		{
			++missing;
			continue;
		}
		edgeContacts += (result.points[0].featureId >> 24) == 16 ? 1 : 0;
		duplicateIds += HasUniqueIds(result) ? 0 : 1;

		const Float32 depth = GetSeparationAlong(a, poseA, b, poseB, result.normal);
		for (int k = 0; k < 300; ++k)
		{
			const Vector3 direction = RandomVector(random, -1.0f, 1.0f).Normalized();
			if (GetSeparationAlong(a, poseA, b, poseB, direction) > depth + 0.011f)     // 축을 고를 때의 여유 두 번
			{
				++notShallowest;
				break;
			}
		}
		for (UInt32 k = 0; k < result.pointCount; ++k)
		{
			const ContactPoint& point = result.points[k];
			const Vector3 half = result.normal * (point.separation * 0.5f);
			tooDeep += point.separation < depth - 1e-3f ? 1 : 0;
			outside += IsInsideBox(a, poseA, point.position - half, 0.003f) && IsInsideBox(b, poseB, point.position + half, 0.003f) ? 0 : 1;
		}
	}
	CHECK(missing == 0);
	CHECK(notShallowest == 0);
	CHECK(tooDeep == 0);
	CHECK(outside == 0);
	CHECK(duplicateIds == 0);
	CHECK(edgeContacts > 100);      // 모서리끼리 닿는 경우도 충분히 시험했는지
}

// 위에 놓인 박스를 돌려도 네 점이 무게중심을 넉넉히 둘러싸야 기울지 않는다
TEST(CollideBoxes, TurnedBoxStaysSupported)
{
	for (int degrees = 0; degrees <= 90; ++degrees)
	{
		const Pose top{ Vector3(0.0f, 0.99f, 0.0f), Turn(Up, static_cast<Float32>(degrees)) };
		const Manifold result = Collide(UnitBox(), Pose{}, UnitBox(), top);
		REQUIRE(result.pointCount == 4);
		for (int k = 0; k < 36; ++k)
		{
			const Vector3 direction = Quaternion::RotateVector(Turn(Up, k * 10.0f), Vector3(1.0f, 0.0f, 0.0f));
			Float32 farthest = -1.0f;
			for (const ContactPoint& point : result.points)
				farthest = std::fmax(farthest, Vector3::Dot(point.position, direction));
			CHECK(farthest > 0.38f);
		}
	}
}

// 기울어져 한쪽이 더 깊으면 가장 깊은 점이 남아야 한다
TEST(CollideBoxes, TiltedBoxKeepsDeepestPoint)
{
	const Shape floor = Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f));
	int failures = 0;
	for (const Float32 tiltDegrees : { 1.5f, 5.0f, 10.0f })
	{
		for (int degrees = 0; degrees < 360; degrees += 5)
		{
			const Quaternion tilt = Turn(Quaternion::RotateVector(Turn(Up, static_cast<Float32>(degrees)), Vector3(1.0f, 0.0f, 0.0f)), tiltDegrees);
			const Pose bottom{};
			const Pose top{ Vector3(0.0f, 0.95f, 0.0f), tilt * Turn(Up, 25.0f) };
			const Manifold result = Collide(floor, bottom, UnitBox(), top);
			REQUIRE(result.pointCount > 0);

			// 법선이 바닥의 면이면 윗박스의 밑면이, 아니면 바닥의 윗면이 잘린 것이다
			// 잘린 면에서 상대 면의 넓이 안에 드는 가장 깊은 자리를 촘촘히 찾는다
			const bool isFloorReference = IsNear(result.normal, Up);
			const Pose& cut = isFloorReference ? top : bottom;
			const Pose& reference = isFloorReference ? bottom : top;
			const Float32 cutSide = isFloorReference ? -0.5f : 0.5f;

			Float32 lowest = 1.0f;
			for (int x = 0; x <= 50; ++x)
				for (int z = 0; z <= 50; ++z)
				{
					const Vector3 point = cut.TransformPoint(Vector3(x * 0.02f - 0.5f, cutSide, z * 0.02f - 0.5f));
					const Vector3 local = Quaternion::RotateVector(reference.orientation.Conjugate(), point - reference.position);
					if (std::abs(local.x) <= 0.5f && std::abs(local.z) <= 0.5f)
						lowest = std::fmin(lowest, std::abs(local.y) - 0.5f);
				}

			Float32 deepest = 1.0f;
			for (UInt32 i = 0; i < result.pointCount; ++i)
				deepest = std::fmin(deepest, result.points[i].separation);
			failures += deepest < lowest + 0.006f ? 0 : 1;
		}
	}
	CHECK(failures == 0);
}

// 가만히 있는 박스도 계산 오차만큼은 흔들린다. 그래도 점의 번호는 그대로여야 한다
TEST(CollideBoxes, IdsSurviveTinyMovement)
{
	std::mt19937 random(5);
	for (const Float32 degrees : { 0.0f, 10.0f, 30.0f, 45.0f, 90.0f })
	{
		const Pose bottom{ Vector3(3.0f, 0.5f, -2.0f), Turn(Up, 17.0f) };
		const Pose top{ Vector3(3.0f, 1.495f, -2.0f), Turn(Up, 17.0f + degrees) };
		const Manifold first = Collide(UnitBox(), bottom, UnitBox(), top);
		CHECK(first.pointCount == 4);

		int changes = 0;
		for (int i = 0; i < 100; ++i)
		{
			Pose moved = top;
			moved.position += RandomVector(random, -1e-4f, 1e-4f);
			moved.orientation = Turn(RandomVector(random, -1.0f, 1.0f), 0.005f) * top.orientation;
			changes += HasSameIds(first, Collide(UnitBox(), bottom, UnitBox(), moved)) ? 0 : 1;
		}
		CHECK(changes == 0);
	}
}

TEST(CollideSpheres, TouchingAndApart)
{
	const Shape small = Shape::MakeSphere(0.5f);
	const Shape big = Shape::MakeSphere(1.0f);
	const Manifold result = Collide(small, Pose{}, big, Pose{ Vector3(0.0f, 1.4f, 0.0f) });
	REQUIRE(result.pointCount == 1);
	CHECK(IsNear(result.normal, Up));
	CHECK(IsNear(result.points[0].separation, -0.1f));
	CHECK(IsNear(result.points[0].position, Vector3(0.0f, 0.45f, 0.0f)));

	CHECK(Collide(small, Pose{}, big, Pose{ Vector3(0.0f, 1.53f, 0.0f) }).pointCount == 0);

	const Manifold same = Collide(small, Pose{}, big, Pose{});
	CHECK(same.pointCount == 1);
	CHECK(IsNear(same.normal.Length(), 1.0f));
}

TEST(CollideSphereBox, FaceEdgeAndInside)
{
	const Shape ball = Shape::MakeSphere(0.5f);
	const Shape box = Shape::MakeBox(Vector3(2.0f, 1.0f, 2.0f));
	const Pose boxPose{ Vector3(10.0f, 0.0f, 0.0f), Turn(Up, 30.0f) };
	const auto place = [&](const Vector3& _local) { return Pose{ boxPose.TransformPoint(_local) }; };

	const Manifold face = Collide(ball, place(Vector3(0.3f, 1.4f, 0.2f)), box, boxPose);
	REQUIRE(face.pointCount == 1);
	CHECK(IsNear(face.normal, Up * -1.0f));
	CHECK(IsNear(face.points[0].separation, -0.1f));
	CHECK(IsNear(face.points[0].position, boxPose.TransformPoint(Vector3(0.3f, 0.95f, 0.2f))));

	// 박스가 먼저 와도 법선은 A에서 B로
	const Manifold flipped = Collide(box, boxPose, ball, place(Vector3(0.3f, 1.4f, 0.2f)));
	CHECK(flipped.pointCount == 1);
	CHECK(IsNear(flipped.normal, Up));
	CHECK(IsNear(flipped.points[0].position, face.points[0].position));

	const Manifold edge = Collide(ball, place(Vector3(2.3f, 1.3f, 0.0f)), box, boxPose);
	REQUIRE(edge.pointCount == 1);
	CHECK(IsNear(edge.points[0].separation, 0.3f * std::sqrt(2.0f) - 0.5f));
	CHECK(IsNear(edge.normal, Quaternion::RotateVector(boxPose.orientation, Vector3(-1.0f, -1.0f, 0.0f).Normalized())));

	const Manifold inside = Collide(ball, place(Vector3(0.0f, -0.9f, 0.0f)), box, boxPose);
	REQUIRE(inside.pointCount == 1);
	CHECK(IsNear(inside.normal, Up));
	CHECK(IsNear(inside.points[0].separation, -0.6f));

	CHECK(Collide(ball, place(Vector3(2.5f, 1.5f, 0.0f)), box, boxPose).pointCount == 0);
}
