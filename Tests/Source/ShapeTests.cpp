#include <random>

#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	DreamTL::Array<Shape> AllShapes()
	{
		return {
			Shape::MakeSphere(0.7f),
			Shape::MakeBox(Vector3(0.2f, 1.0f, 0.5f)),
			Shape::MakeCapsule(0.8f, 0.3f),
			Shape::MakeHull(MakeTetrahedron()),
		};
	}

	// 서포트 함수를 쓰지 않고 정의대로 검사한다
	bool IsInside(const Shape& _shape, const Vector3& _p, Float32 _margin = 0.0f)
	{
		switch (_shape.type)
		{
		case ShapeType::Sphere:
			return _p.Length() <= _shape.radius + _margin;
		case ShapeType::Box:
			return std::abs(_p.x) <= _shape.halfExtents.x + _margin && std::abs(_p.y) <= _shape.halfExtents.y + _margin
				&& std::abs(_p.z) <= _shape.halfExtents.z + _margin;
		case ShapeType::Capsule:
		{
			const Float32 y = std::fmax(-_shape.halfHeight, std::fmin(_shape.halfHeight, _p.y));
			return (_p - Vector3(0.0f, y, 0.0f)).Length() <= _shape.radius + _margin;
		}
		case ShapeType::Hull:
			for (const auto& face : _shape.hull->faces)
				if (Vector3::Dot(face.normal, _p) - face.offset > _margin)
					return false;
			return true;
		}
		return false;
	}

	Vector3 RandomVector(std::mt19937& _random, Float32 _size)
	{
		std::uniform_real_distribution<Float32> range(-_size, _size);
		const Float32 x = range(_random), y = range(_random), z = range(_random);
		return Vector3(x, y, z);
	}
}

TEST(Shape, SupportIsFarthestPoint)
{
	std::mt19937 random(1);
	for (const Shape& shape : AllShapes())
	{
		DreamTL::Array<Vector3> inside;
		const AABB box = ComputeAABB(shape, Pose{});
		for (int i = 0; i < 5000; ++i)
		{
			const Vector3 point = (box.min + box.max) * 0.5f + RandomVector(random, 0.5f) * (box.max - box.min);
			if (IsInside(shape, point))
				inside.Add(point);
		}
		REQUIRE(inside.Size() > 500);

		int failures = 0;
		for (int i = 0; i < 1000; ++i)
		{
			const Vector3 direction = RandomVector(random, 5.0f);
			const Vector3 support = GetSupport(shape, direction);
			if (!IsInside(shape, support, 1e-4f))
				++failures;
			for (const Vector3& point : inside)
				if (Vector3::Dot(point - support, direction) > 1e-4f)
					++failures;
		}
		CHECK(failures == 0);
	}
}

TEST(Shape, SupportInExactAxisOrZeroDirection)
{
	for (const Shape& shape : AllShapes())
		for (const Vector3& direction : { Vector3(), Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f) })
			CHECK(IsInside(shape, GetSupport(shape, direction), 1e-4f));

	const Shape box = Shape::MakeBox(Vector3(1.0f, 2.0f, 3.0f));
	const Vector3 corner = GetSupport(box, Vector3(0.0f, -1.0f, 0.0f));
	CHECK(IsNear(std::abs(corner.x), 1.0f) && IsNear(corner.y, -2.0f) && IsNear(std::abs(corner.z), 3.0f));
}

// AABB의 여섯 면은 월드 축 방향으로 가장 먼 점과 같아야 한다. 크지도 작지도 않다
TEST(Shape, AABBFitsExactly)
{
	std::mt19937 random(2);
	for (const Shape& shape : AllShapes())
	{
		for (int i = 0; i < 100; ++i)
		{
			const Pose pose{ RandomVector(random, 10.0f), Quaternion::FromAxisAngle(RandomVector(random, 1.0f), 0.1f * i) };
			const auto support = [&](const Vector3& _direction)
			{
				return pose.TransformPoint(GetSupport(shape, Quaternion::RotateVector(pose.orientation.Conjugate(), _direction)));
			};
			const Vector3 max(support(Vector3(1.0f, 0.0f, 0.0f)).x, support(Vector3(0.0f, 1.0f, 0.0f)).y, support(Vector3(0.0f, 0.0f, 1.0f)).z);
			const Vector3 min(support(Vector3(-1.0f, 0.0f, 0.0f)).x, support(Vector3(0.0f, -1.0f, 0.0f)).y, support(Vector3(0.0f, 0.0f, -1.0f)).z);

			const AABB box = ComputeAABB(shape, pose);
			CHECK(IsNear(box.min, min, 1e-4f));
			CHECK(IsNear(box.max, max, 1e-4f));
		}
	}
}

// 모양 안을 작은 칸으로 채워 질량과 관성을 직접 더한 값과 비교한다
TEST(Shape, MassMatchesSumOfCells)
{
	constexpr int Count = 100;
	constexpr double Density = 10.0;
	for (const Shape& shape : AllShapes())
	{
		const AABB box = ComputeAABB(shape, Pose{});
		const Vector3 cell = (box.max - box.min) / static_cast<Float32>(Count);
		const double cellMass = static_cast<double>(cell.x) * cell.y * cell.z * Density;

		double mass = 0.0;
		double first[3] = {};
		double second[3][3] = {};
		for (int x = 0; x < Count; ++x)
			for (int y = 0; y < Count; ++y)
				for (int z = 0; z < Count; ++z)
				{
					const Vector3 p = box.min + cell * Vector3(x + 0.5f, y + 0.5f, z + 0.5f);
					if (!IsInside(shape, p))
						continue;
					mass += cellMass;
					for (int row = 0; row < 3; ++row)
					{
						first[row] += cellMass * p[row];
						for (int column = 0; column < 3; ++column)
							second[row][column] += cellMass * p[row] * p[column];
					}
				}

		Matrix3x3 covariance = Matrix3x3::Zero();
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				covariance[row][column] = static_cast<Float32>(second[row][column] - first[row] * first[column] / mass);
		const Float32 trace = covariance[0][0] + covariance[1][1] + covariance[2][2];
		const Matrix3x3 inertia = Matrix3x3::Identity() * trace - covariance;

		const MassData result = ComputeMass(shape, static_cast<Float32>(Density));
		const Float32 expected = static_cast<Float32>(mass);
		CHECK(IsNear(result.mass, expected, expected * 0.02f));
		CHECK(IsNear(result.localCenter, Vector3(first[0] / mass, first[1] / mass, first[2] / mass), 0.01f));
		CHECK(IsNear(result.inertia, inertia, trace * 0.02f));
	}
}

TEST(Shape, BoxHullMassMatchesBox)
{
	const Vector3 half(0.2f, 1.0f, 0.5f);
	const Vector3 center(3.0f, -2.0f, 1.0f);
	const auto hull = BuildConvexHull(BoxVertices(half, center), BoxFaces());
	REQUIRE(hull != nullptr);

	const MassData expected = ComputeMass(Shape::MakeBox(half), 1.0f);
	const MassData result = ComputeMass(Shape::MakeHull(hull), 1.0f);
	CHECK(IsNear(result.mass, expected.mass, 1e-5f));
	CHECK(IsNear(result.localCenter, center, 1e-5f));
	CHECK(IsNear(result.inertia, expected.inertia, 1e-5f));
}

TEST(Shape, CapsuleWithoutHeightIsSphere)
{
	const MassData capsule = ComputeMass(Shape::MakeCapsule(0.0f, 0.5f), 10.0f);
	const MassData sphere = ComputeMass(Shape::MakeSphere(0.5f), 10.0f);
	CHECK(IsNear(capsule.mass, sphere.mass));
	CHECK(IsNear(capsule.inertia, sphere.inertia));
}
