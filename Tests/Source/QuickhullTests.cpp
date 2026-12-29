#include "RandomShapes.h"
#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 Pi = Daydream::Math::PI;
	using Points = DreamTL::Array<Vector3>;

	Float32 GetSize(const Points& _points)
	{
		Vector3 min = _points[0], max = _points[0];
		for (const Vector3& point : _points)
		{
			min = Vector3::Min(min, point);
			max = Vector3::Max(max, point);
		}
		return (max - min).Length();
	}

	// 가장 멀리 나온 점이 나온 거리. 점들의 크기가 1일 때로 고친 값
	Float32 GetWorstGap(const ConvexHull& _hull, const Points& _points)
	{
		Float32 worst = 0.0f;
		for (const auto& face : _hull.faces)
			for (const Vector3& point : _points)
				worst = std::fmax(worst, Vector3::Dot(face.normal, point) - face.offset);
		return worst / GetSize(_points);
	}

	bool UsesOnlyGivenPoints(const ConvexHull& _hull, const Points& _points)
	{
		for (const Vector3& vertex : _hull.vertices)
			if (!_points.Contains(vertex))
				return false;
		return true;
	}

	Points MakeGridBox()
	{
		Points points;
		for (int x = 0; x < 6; ++x)
			for (int y = 0; y < 6; ++y)
				for (int z = 0; z < 6; ++z)
					points.Add(Vector3(x * 0.2f, y * 0.4f, z * 0.6f));
		return points;
	}

	Points MakeCylinder(int _sides, int _rings)
	{
		Points points;
		for (int ring = 0; ring < _rings; ++ring)
			for (int i = 0; i < _sides; ++i)
				points.Add(Vector3(std::cos(2.0f * Pi * i / _sides), ring * 0.5f, std::sin(2.0f * Pi * i / _sides)));
		return points;
	}

	Points MakeRandomSphere(std::mt19937& _random, int _count)
	{
		Points points;
		for (int i = 0; i < _count; ++i)
			points.Add(RandomVector(_random, -1.0f, 1.0f).Normalized());
		return points;
	}

	void Transform(Points& _points, const Quaternion& _rotation, const Vector3& _offset, Float32 _scale)
	{
		for (Vector3& point : _points)
			point = (Quaternion::RotateVector(_rotation, point) + _offset) * _scale;
	}
}

TEST(Quickhull, FlatSidesBecomeOneFace)
{
	// 표면과 속에 점이 가득한 상자에서 꼭짓점 여덟과 사각형 여섯만 남는다. 돌려 놓으면 점들이 정확히 한 평면에 있지 않다
	std::mt19937 random(1);
	for (int i = 0; i < 50; ++i)
	{
		Points points = MakeGridBox();
		if (i > 0)
			Transform(points, RandomRotation(random), RandomVector(random, -3.0f, 3.0f), RandomRange(random, 0.01f, 100.0f));
		const auto hull = BuildConvexHullFromPoints(points);
		REQUIRE(hull != nullptr);
		CHECK(hull->vertices.Size() == 8);
		CHECK(hull->faces.Size() == 6);
		CHECK(hull->edges.Size() == 24);
		CHECK(UsesOnlyGivenPoints(*hull, points));
		CHECK(GetWorstGap(*hull, points) < 1e-5f);
	}
}

TEST(Quickhull, MatchesHandMadeShape)
{
	// 면을 직접 적어 만든 것과 질량, 관성이 같다. 점의 순서를 섞고 겹치는 점과 안쪽 점을 넣는다
	std::mt19937 random(2);
	for (int i = 0; i < 200; ++i)
	{
		const auto expected = RandomHull(random);
		REQUIRE(expected != nullptr);
		const Shape shape = Shape::MakeHull(expected);
		Points points;
		for (int k = 0; k < 3; ++k)
			for (const Vector3& vertex : expected->vertices)
				points.Add(vertex);
		for (int k = 0; k < 50; ++k)
			points.Add(RandomPointInside(random, shape));
		for (UInt32 k = 0; k < points.Size(); ++k)
			std::swap(points[k], points[random() % points.Size()]);

		const auto hull = BuildConvexHullFromPoints(points);
		REQUIRE(hull != nullptr);
		CHECK(hull->vertices.Size() == expected->vertices.Size());
		CHECK(hull->faces.Size() == expected->faces.Size());
		const MassData a = ComputeMass(Shape::MakeHull(hull), 1.0f);
		const MassData b = ComputeMass(shape, 1.0f);
		CHECK(IsNear(a.mass, b.mass, b.mass * 1e-4f));
		CHECK(IsNear(a.localCenter, b.localCenter, 1e-4f));
		CHECK(IsNear(a.inertia[0][0], b.inertia[0][0], b.inertia[0][0] * 1e-3f));
	}
}

TEST(Quickhull, WrapsAwkwardPoints)
{
	// 거의 평평하거나, 아주 얇거나, 완만하게 휘었거나, 작은 덩어리로 뭉쳤거나, 눈금 위에 놓인 점들. 만들고 나면 어떤 점도 밖에 있지 않다
	std::mt19937 random(3);
	Float32 worst = 0.0f;
	int failed = 0;
	constexpr int Kinds = 9;
	for (int i = 0; i < 100 * Kinds; ++i)
	{
		Points points;
		for (int k = 0; k < 160; ++k)
		{
			Vector3 p = RandomVector(random, -1.0f, 1.0f);
			const Float32 tiny = std::pow(10.0f, -static_cast<Float32>(random() % 6 + 1));
			switch (i % Kinds)
			{
			case 0: break;
			case 1: p.y *= 0.01f; break;
			case 2: p = Vector3(p.x * 0.01f, p.y, p.z * 0.01f); break;
			case 3: p = Vector3(static_cast<Float32>(random() % 4), static_cast<Float32>(random() % 4), static_cast<Float32>(random() % 4)); break;
			case 4: p[random() % 3] = (random() % 2 == 0 ? 1.0f : -1.0f) + p.x * tiny; break;
			case 5: p = k < 8 || points.IsEmpty() ? p : points[random() % 8] + p * tiny; break;
			case 6: p = Vector3(p.x, k % 2 == 0 ? -1.0f : -0.01f * (p.x * p.x + p.z * p.z), p.z); break;
			case 7: p = Vector3(p.x, k < 8 ? -1.0f : -0.0005f * (p.x * p.x + p.z * p.z), p.z); break;
			case 8:
			{
				// 완만한 지붕. 위쪽 점들이 평면 열둘에 나뉘어 놓인다
				const Float32 angle = std::floor((std::atan2(p.z, p.x) / Pi + 1.0f) * 6.0f) * Pi / 6.0f;
				p = Vector3(p.x, k % 4 == 0 ? -1.0f : 0.05f * (p.x * std::cos(angle) + p.z * std::sin(angle)), p.z);
				break;
			}
			}
			points.Add(p);
		}
		Transform(points, i % 2 == 0 ? Quaternion() : RandomRotation(random), RandomVector(random, -2.0f, 2.0f),
			std::pow(10.0f, static_cast<Float32>(i % 5) - 2.0f));
		const auto hull = BuildConvexHullFromPoints(points, ConvexHull::MaxVertices);
		if (hull == nullptr)
		{
			++failed;
			continue;
		}
		CHECK(UsesOnlyGivenPoints(*hull, points));

		// 아주 완만한 언덕(7)은 다시 만들 때마다 조금씩 눌린다
		const Float32 gap = GetWorstGap(*hull, points);
		CHECK(gap < (i % Kinds == 7 ? 4e-4f : 1.5e-4f));
		worst = std::fmax(worst, gap);
	}
	std::printf("    failed %d, worst gap %g\n", failed, worst);
	CHECK(failed == 0);
}

TEST(Quickhull, KeepsWithinLimits)
{
	std::mt19937 random(4);
	const Points points = MakeRandomSphere(random, 2000);
	Float32 previous = 1.0f;
	for (const UInt32 limit : { 4u, 8u, 16u, 32u, 64u, 1000u })
	{
		const auto hull = BuildConvexHullFromPoints(points, limit);
		REQUIRE(hull != nullptr);
		const UInt32 expected = limit < ConvexHull::MaxVertices ? limit : ConvexHull::MaxVertices;
		CHECK(hull->vertices.Size() == expected);
		CHECK(hull->faces.Size() <= ConvexHull::MaxFaces);
		CHECK(UsesOnlyGivenPoints(*hull, points));

		// 많이 나온 점부터 쓰므로 꼭짓점을 두 배로 늘리면 남는 거리가 눈에 띄게 준다
		const Float32 gap = GetWorstGap(*hull, points);
		CHECK(gap < previous * 0.8f);
		previous = gap;
	}
	std::printf("    gap with %d vertices %g\n", ConvexHull::MaxVertices, previous);
	CHECK(previous < 0.03f);
	CHECK(BuildConvexHullFromPoints(points)->vertices.Size() == 32);
}

TEST(Quickhull, SpendsVerticesOnRealCorners)
{
	// 옆면이 여러 단으로 나뉜 16각기둥은 꼭짓점 32개로 딱 맞게 감싼다. 옆면 가운데의 점에 자리를 쓰면 모자란다
	std::mt19937 random(7);
	for (int i = 0; i < 20; ++i)
	{
		Points points = MakeCylinder(16, 9);
		Transform(points, RandomRotation(random), Vector3(), 1.0f);
		const auto hull = BuildConvexHullFromPoints(points, 32);
		REQUIRE(hull != nullptr);
		CHECK(hull->vertices.Size() == 32);
		CHECK(hull->faces.Size() == 18);
		CHECK(GetWorstGap(*hull, points) < 1e-5f);
	}
}

TEST(Quickhull, RoundEndsAreSimplified)
{
	// 밑면의 변이 한계보다 많은 원기둥도 만든다
	for (const int sides : { 32, 33, 64, 200 })
	{
		const Points points = MakeCylinder(sides, 4);
		const auto hull = BuildConvexHullFromPoints(points, ConvexHull::MaxVertices);
		REQUIRE(hull != nullptr);
		CHECK(GetWorstGap(*hull, points) < (sides == 32 ? 1e-5f : 0.02f));
		CHECK(sides != 32 || hull->faces.Size() == 34);
	}
}

TEST(Quickhull, RejectsBadInput)
{
	const Float32 infinity = std::numeric_limits<Float32>::infinity();
	CHECK(BuildConvexHullFromPoints({}) == nullptr);
	CHECK(BuildConvexHullFromPoints({ Vector3(), Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f) }) == nullptr);

	Points same, line, flat;
	for (int i = 0; i < 20; ++i)
	{
		same.Add(Vector3(1.0f, 2.0f, 3.0f));
		line.Add(Vector3(1.0f, 2.0f, 3.0f) * (0.1f * i));
		flat.Add(Quaternion::RotateVector(TiltedRotation(), Vector3(static_cast<Float32>(i % 5), 0.0f, static_cast<Float32>(i / 5))));
	}
	CHECK(BuildConvexHullFromPoints(same) == nullptr);
	CHECK(BuildConvexHullFromPoints(line) == nullptr);
	CHECK(BuildConvexHullFromPoints(flat) == nullptr);

	for (const Float32 bad : { infinity, -infinity, std::numeric_limits<Float32>::quiet_NaN() })
	{
		for (int axis = 0; axis < 3; ++axis)
		{
			Points points = MakeGridBox();
			points[100][axis] = bad;
			CHECK(BuildConvexHullFromPoints(points) == nullptr);
		}
	}
}

TEST(Quickhull, WorksAwayFromOrigin)
{
	std::mt19937 random(5);
	for (int i = 0; i < 20; ++i)
	{
		Points points = MakeGridBox();
		Transform(points, RandomRotation(random), RandomVector(random, -1.0f, 1.0f).Normalized() * 1000.0f, 1.0f);
		const auto hull = BuildConvexHullFromPoints(points);
		REQUIRE(hull != nullptr);
		CHECK(hull->vertices.Size() == 8 && hull->faces.Size() == 6);
	}
}

TEST(Quickhull, RocksPileUp)
{
	// 울퉁불퉁한 돌을 쏟으면 바닥에 쌓여 모두 잠든다
	World world;
	const auto add = [&](BodyType _type, const Shape& _shape, const Vector3& _position)
	{
		BodyDesc body;
		body.type = _type;
		body.position = _position;
		const BodyId id = world.CreateBody(body);
		ShapeDesc shape;
		shape.shape = _shape;
		(void)world.AddShape(id, shape);
		return id;
	};
	(void)add(BodyType::Static, Shape::MakeBox(Vector3(20.0f, 1.0f, 20.0f)), Vector3(0.0f, -1.0f, 0.0f));
	std::mt19937 random(6);
	DreamTL::Array<BodyId> rocks;
	for (int i = 0; i < 40; ++i)
	{
		Points points = MakeRandomSphere(random, 60);
		const Vector3 scale = RandomVector(random, 0.25f, 0.5f);
		for (Vector3& point : points)
			point = point * scale;
		const auto hull = BuildConvexHullFromPoints(points, 20);
		REQUIRE(hull != nullptr);
		rocks.Add(add(BodyType::Dynamic, Shape::MakeHull(hull), Vector3((i % 3) * 0.8f, 1.0f + (i / 3) * 1.0f, (i % 2) * 0.8f)));
	}
	for (int i = 0; i < 900; ++i)
		world.Step(1.0f / 60.0f);
	CHECK(world.GetAwakeBodyCount() == 0);
	for (const BodyId rock : rocks)
		CHECK(world.GetPosition(rock).y > 0.1f && world.GetPosition(rock).y < 4.0f);
}
