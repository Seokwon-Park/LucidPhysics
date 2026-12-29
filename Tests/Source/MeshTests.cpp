#include "Collide.h"
#include "RandomShapes.h"
#include "RayCast.h"
#include "TestFramework.h"
#include "TriangleMesh.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	const Vector3 Up(0.0f, 1.0f, 0.0f);
	constexpr ShapeType Types[4] = { ShapeType::Sphere, ShapeType::Box, ShapeType::Capsule, ShapeType::Hull };

	struct MeshData
	{
		DreamTL::Array<Vector3> vertices;
		DreamTL::Array<UInt32> indices;

		void AddQuad(const Vector3& _a, const Vector3& _b, const Vector3& _c, const Vector3& _d)
		{
			const UInt32 first = static_cast<UInt32>(vertices.Size());
			for (const Vector3& v : { _a, _b, _c, _d })
				vertices.Add(v);
			for (const UInt32 i : { 0u, 1u, 2u, 0u, 2u, 3u })
				indices.Add(first + i);
		}

		[[nodiscard]] Shape Make() const { return Shape::MakeMesh(BuildTriangleMesh(vertices, indices)); }
	};

	// 원점이 가운데인 _cells × _cells칸짜리 땅. 칸마다 꼭짓점을 따로 가진다. 렌더링 메시가 이렇다
	template<typename Height>
	MeshData MakeGround(int _cells, Float32 _cellSize, const Height& _height)
	{
		MeshData data;
		const auto at = [&](int _x, int _z)
		{
			const Float32 x = (_x - _cells / 2) * _cellSize;
			const Float32 z = (_z - _cells / 2) * _cellSize;
			return Vector3(x, _height(x, z), z);
		};
		for (int x = 0; x < _cells; ++x)
			for (int z = 0; z < _cells; ++z)
				data.AddQuad(at(x, z), at(x, z + 1), at(x + 1, z + 1), at(x + 1, z));
		return data;
	}

	Shape MakeFlatGround(int _cells = 40, Float32 _cellSize = 0.5f)
	{
		return MakeGround(_cells, _cellSize, [](Float32, Float32) { return 0.0f; }).Make();
	}

	// 다면체의 표면을 삼각형으로 나눈다
	Shape MakeHullMesh(const ConvexHull& _hull)
	{
		MeshData data;
		for (const Vector3& v : _hull.vertices)
			data.vertices.Add(v);
		for (const auto& face : _hull.faces)
		{
			const UInt16 first = face.firstEdge;
			for (UInt16 e = _hull.edges[first].next; _hull.edges[e].next != first; e = _hull.edges[e].next)
				for (const UInt16 edge : { first, e, _hull.edges[e].next })
					data.indices.Add(_hull.edges[edge].origin);
		}
		return data.Make();
	}

	Shape MakeBoxMesh(const Vector3& _halfExtents)
	{
		return MakeHullMesh(*BuildConvexHull(BoxVertices(_halfExtents), BoxFaces()));
	}

	BodyId Add(World& _world, BodyType _type, const Shape& _shape, const Vector3& _position = Vector3(), const Quaternion& _orientation = Quaternion(),
		const ShapeDesc& _desc = {})
	{
		BodyDesc body;
		body.type = _type;
		body.position = _position;
		body.orientation = _orientation;
		const BodyId id = _world.CreateBody(body);
		ShapeDesc desc = _desc;
		desc.shape = _shape;
		(void)_world.AddShape(id, desc);
		return id;
	}

	void Run(World& _world, int _steps)
	{
		for (int i = 0; i < _steps; ++i)
			_world.Step(1.0f / 60.0f);
	}

	Float32 GetDeepest(const Manifold& _manifold)
	{
		Float32 result = 1e9f;
		for (UInt32 i = 0; i < _manifold.pointCount; ++i)
			result = std::fmin(result, _manifold.points[i].separation);
		return result;
	}

	DreamTL::Array<Manifold> CollideShapes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		DreamTL::Array<Manifold> result;
		CollideAll(_a, _poseA, _b, _poseB, result);
		return result;
	}
}

TEST(Mesh, RejectsBadInput)
{
	const DreamTL::Array<Vector3> vertices = { Vector3(), Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), Vector3(2.0f, 0.0f, 0.0f) };
	CHECK(BuildTriangleMesh(vertices, { 0, 1, 2 }) != nullptr);
	CHECK(BuildTriangleMesh(vertices, {}) == nullptr);
	CHECK(BuildTriangleMesh({}, {}) == nullptr);
	CHECK(BuildTriangleMesh(vertices, { 0, 1 }) == nullptr);
	CHECK(BuildTriangleMesh(vertices, { 0, 1, 4 }) == nullptr);
	CHECK(BuildTriangleMesh(vertices, { 0, 1, 1 }) == nullptr);
	CHECK(BuildTriangleMesh(vertices, { 0, 1, 3 }) == nullptr);      // 한 직선
	for (const Float32 bad : { std::numeric_limits<Float32>::infinity(), std::numeric_limits<Float32>::quiet_NaN() })
		CHECK(BuildTriangleMesh({ Vector3(), Vector3(bad, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f) }, { 0, 1, 2 }) == nullptr);

	// 넓이가 없는 것만 빼고 나머지는 남긴다
	const auto mesh = BuildTriangleMesh(vertices, { 0, 1, 3, 0, 1, 2, 2, 2, 1 });
	REQUIRE(mesh != nullptr);
	CHECK(mesh->triangles.Size() == 1);
	CHECK(IsNear(mesh->triangles[0].normal, Vector3(0.0f, 0.0f, 1.0f)));
}

TEST(Mesh, ConnectsSharedEdges)
{
	// 칸마다 꼭짓점이 따로 있어도 자리가 같으면 이어진다
	const Shape ground = MakeFlatGround(4, 1.0f);
	const TriangleMesh& mesh = *ground.mesh;
	CHECK(mesh.vertices.Size() == 25);
	CHECK(mesh.triangles.Size() == 32);
	int open = 0;
	for (UInt32 i = 0; i < mesh.triangles.Size(); ++i)
		for (int side = 0; side < 3; ++side)
		{
			const UInt32 neighbor = mesh.triangles[i].neighbors[side];
			if (neighbor == TriangleMesh::None)
			{
				++open;
				continue;
			}
			const auto& back = mesh.triangles[neighbor].neighbors;
			CHECK(back[0] == i || back[1] == i || back[2] == i);
		}
	CHECK(open == 16);
	CHECK(mesh.links.Size() == 2 * (32 * 3 + 16) / 2);
	CHECK(mesh.linkStarts[0] == 0 && mesh.linkStarts.Last() == mesh.links.Size());
	for (UInt32 v = 0; v < mesh.vertices.Size(); ++v)
		for (UInt32 i = mesh.linkStarts[v]; i < mesh.linkStarts[v + 1]; ++i)
			CHECK((mesh.vertices[mesh.links[i]] - mesh.vertices[v]).Length() < 1.5f && mesh.links[i] != v);

	// 세 삼각형이 만나는 변은 이어지지 않은 것으로 본다
	const auto fan = BuildTriangleMesh({ Vector3(), Up, Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f), Vector3(-1.0f, 0.0f, 0.0f) },
		{ 0, 1, 2, 1, 0, 3, 0, 1, 4 });
	for (const auto& triangle : fan->triangles)
		for (const UInt32 neighbor : triangle.neighbors)
			CHECK(neighbor == TriangleMesh::None);

	// 셋이 만나거나, 둘이 만나도 앞면이 서로 반대쪽이면 이어지지 않는다
	const DreamTL::Array<Vector3> points = { Vector3(), Up, Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f), Vector3(-1.0f, 0.0f, 0.0f) };
	CHECK(BuildTriangleMesh(points, { 0, 1, 2, 0, 1, 4, 1, 0, 3 })->triangles[0].neighbors[0] == TriangleMesh::None);
	CHECK(BuildTriangleMesh(points, { 0, 1, 2, 0, 1, 3 })->triangles[0].neighbors[0] == TriangleMesh::None);
	CHECK(BuildTriangleMesh(points, { 0, 1, 2, 1, 0, 3 })->triangles[0].neighbors[0] == 1);
}

TEST(Mesh, RaysMatchSolidShape)
{
	// 바깥에서 쏜 광선은 속이 찬 다면체와 같은 자리에 맞는다. 안에서 쏘면 뒷면이라 맞지 않는다
	std::mt19937 random(1);
	int hits = 0;
	for (int i = 0; i < 2000; ++i)
	{
		const Shape solid = Shape::MakeHull(RandomHull(random));
		const Shape mesh = MakeHullMesh(*solid.hull);
		for (int k = 0; k < 5; ++k)
		{
			const Vector3 target = RandomPointInside(random, solid);
			const Vector3 origin = target + RandomVector(random, -1.0f, 1.0f).Normalized() * RandomRange(random, 0.0f, 6.0f);
			const Vector3 direction = (target + RandomVector(random, -0.5f, 0.5f) - origin).Normalized();
			const Float32 length = RandomRange(random, 1.0f, 8.0f);
			RaySurface a, b;
			const bool hitsSolid = RayCastShape(solid, origin, direction, length, a);
			const bool hitsMesh = RayCastShape(mesh, origin, direction, length, b);
			if (hitsSolid != hitsMesh)
			{
				// 표면을 스치거나 광선이 표면에서 시작하거나 끝나면 어느 쪽이든 괜찮다
				const RaySurface& hit = hitsSolid ? a : b;
				const Vector3 point = origin + direction * hit.distance;
				const bool isGrazing = GetDistanceOutside(solid, Pose(), point + direction * 0.002f) > -1e-4f;
				CHECK(isGrazing || hit.distance < 1e-3f || hit.distance > length - 1e-3f);
				continue;
			}
			if (hitsSolid)
			{
				++hits;
				CHECK(IsNear(a.distance, b.distance, 2e-3f));
			}
		}
	}
	CHECK(hits > 3000);
}

TEST(Mesh, RaysDoNotSlipThroughSeams)
{
	// 꼭짓점과 변을 정확히 겨눈다
	std::mt19937 random(2);
	const Shape ground = MakeGround(20, 0.37f, [](Float32 _x, Float32 _z) { return 0.3f * std::sin(_x * 1.3f) * std::cos(_z); }).Make();
	const TriangleMesh& mesh = *ground.mesh;
	int missed = 0;
	for (int i = 0; i < 40000; ++i)
	{
		const auto& triangle = mesh.triangles[random() % mesh.triangles.Size()];
		const int side = static_cast<int>(random() % 3);
		if (triangle.neighbors[side] == TriangleMesh::None)
			continue;
		const Vector3& start = mesh.vertices[triangle.vertices[side]];
		const Vector3& end = mesh.vertices[triangle.vertices[(side + 1) % 3]];
		if (std::abs(start.x) > 3.4f || std::abs(start.z) > 3.4f || std::abs(end.x) > 3.4f || std::abs(end.z) > 3.4f)
			continue;
		const Vector3 target = start + (end - start) * (i % 2 == 0 ? RandomRange(random, 0.0f, 1.0f) : 0.0f);
		const Vector3 origin = target + Vector3(RandomRange(random, -2.0f, 2.0f), RandomRange(random, 4.0f, 30.0f), RandomRange(random, -2.0f, 2.0f));
		RaySurface surface;
		const Vector3 direction = i % 5 == 0 ? Up * -1.0f : (target - origin).Normalized();
		if (!RayCastShape(ground, i % 5 == 0 ? target + Up * 7.0f : origin, direction, 100.0f, surface))
			++missed;
	}
	CHECK(missed == 0);

	// 여러 층이면 순서와 상관없이 가장 가까운 것
	MeshData floors;
	for (const Float32 y : { 1.0f, 3.0f, 0.0f, 2.0f })
		floors.AddQuad(Vector3(-1.0f, y, -1.0f), Vector3(-1.0f, y, 1.0f), Vector3(1.0f, y, 1.0f), Vector3(1.0f, y, -1.0f));
	RaySurface surface;
	REQUIRE(RayCastShape(floors.Make(), Vector3(0.2f, 5.0f, 0.1f), Up * -1.0f, 100.0f, surface));
	CHECK(IsNear(surface.distance, 2.0f));
}

TEST(Mesh, OnlyFrontBlocks)
{
	World world;
	const BodyId ground = Add(world, BodyType::Static, MakeFlatGround(4, 1.0f));
	RayHit hit;
	CHECK(world.RayCastClosest(Ray{ Vector3(0.3f, 2.0f, 0.2f), Up * -1.0f }, hit));
	CHECK(hit.body == ground && IsNear(hit.normal, Up) && IsNear(hit.distance, 2.0f));
	CHECK(!world.RayCastClosest(Ray{ Vector3(0.3f, -2.0f, 0.2f), Up }, hit));
	CHECK(world.CastShape(Shape::MakeSphere(0.5f), Quaternion(), Ray{ Vector3(0.3f, 2.0f, 0.2f), Up * -1.0f }, hit));
	CHECK(!world.CastShape(Shape::MakeSphere(0.5f), Quaternion(), Ray{ Vector3(0.3f, -2.0f, 0.2f), Up }, hit));

	// 아래에서 던진 공은 지나갔다가 떨어지면서 위에 얹힌다
	const BodyId ball = Add(world, BodyType::Dynamic, Shape::MakeSphere(0.2f), Vector3(0.0f, -1.0f, 0.0f));
	world.SetLinearVelocity(ball, Vector3(0.0f, 7.0f, 0.0f));
	Run(world, 20);
	CHECK(world.GetPosition(ball).y > 0.5f);
	Run(world, 200);
	CHECK(IsNear(world.GetPosition(ball).y, 0.2f, 0.01f));

	// 아주 빨라도 뒤에서는 지나간다
	world.SetTransform(ball, Vector3(0.0f, -1.0f, 0.0f), Quaternion());
	world.SetLinearVelocity(ball, Vector3(0.0f, 200.0f, 0.0f));
	Run(world, 3);
	CHECK(world.GetPosition(ball).y > 5.0f);

	// 가운데가 뒤에 있으면 겹쳐 있어도 미는 데 막히지 않는다
	CHECK(!world.CastShape(Shape::MakeSphere(0.5f), Quaternion(), Ray{ Vector3(0.3f, -0.1f, 0.2f), Vector3(1.0f, -0.5f, 0.0f), 0.5f }, hit));
}

TEST(Mesh, PushesOutSunkBody)
{
	// 닿아 있다가 눌려서 가운데까지 파묻힌 것은 다시 밀어낸다. 처음 닿는 것이면 뒤에서 온 것이다
	const Shape ground = MakeFlatGround(4, 1.0f);
	const Shape ball = Shape::MakeSphere(0.2f);
	const Pose sunk{ Vector3(0.3f, -0.02f, 0.2f) };
	DreamTL::Array<Manifold> manifolds;
	CollideAll(ground, Pose(), ball, sunk, manifolds);
	CHECK(manifolds.IsEmpty());
	CollideAll(ground, Pose(), ball, sunk, manifolds, 0.05f);
	REQUIRE(manifolds.Size() == 1);
	CHECK(IsNear(manifolds[0].normal, Up));

	World world;
	(void)Add(world, BodyType::Static, ground);
	const BodyId body = Add(world, BodyType::Dynamic, ball, Vector3(0.3f, 0.2f, 0.2f));
	Run(world, 5);
	world.SetTransform(body, sunk.position, Quaternion());
	Run(world, 120);
	CHECK(IsNear(world.GetPosition(body).y, 0.2f, 0.01f));
}

TEST(Mesh, PushesOutPiercingCapsule)
{
	// 뼈대가 면을 꿰뚫어도 앞으로 밀고, 파묻힌 끝까지의 깊이를 안다
	const Shape ground = MakeFlatGround(4, 1.0f);
	const Shape capsule = Shape::MakeCapsule(0.5f, 0.1f);
	for (const Float32 degrees : { 0.0f, 40.0f, 80.0f })
	{
		const Pose pose{ Vector3(0.3f, 0.02f, 0.2f), Turn(Vector3(0.0f, 0.0f, 1.0f), degrees) };
		const auto manifolds = CollideShapes(ground, Pose(), capsule, pose);
		REQUIRE(manifolds.Size() == 1);
		CHECK(IsNear(manifolds[0].normal, Up));
		CHECK(GetDeepest(manifolds[0]) < -0.1f);
	}
}

TEST(Mesh, KeepsSupportingPoints)
{
	// 1.5cm 낮은 가장자리보다 실제로 받치는 두 둑의 점을 고른다
	const auto ridges = [](Float32 _x, Float32) { return std::abs(std::abs(_x) - 0.3f) < 0.06f ? 0.0f : -0.015f; };
	const Shape box = Shape::MakeBox(Vector3(0.5f, 0.2f, 0.5f));
	int supporting = 0;
	for (const Manifold& manifold : CollideShapes(MakeGround(40, 0.1f, ridges).Make(), Pose(), box, Pose{ Vector3(0.0f, 0.199f, 0.0f) }))
	{
		if (!IsNear(manifold.normal, Up))
			continue;
		for (UInt32 i = 0; i < manifold.pointCount; ++i)
			supporting += manifold.points[i].separation < 0.001f && std::abs(manifold.points[i].position.x) < 0.4f;
	}
	CHECK(supporting == 4);

	// 한가운데가 솟았으면 둘레만 고르지 않고 가장 깊은 점도 넣는다
	const auto bump = [](Float32 _x, Float32 _z) { return std::abs(_x) < 0.06f && std::abs(_z) < 0.06f ? 0.0f : -0.008f; };
	Float32 deepest = 0.0f;
	for (const Manifold& manifold : CollideShapes(MakeGround(40, 0.1f, bump).Make(), Pose(), box, Pose{ Vector3(0.0f, 0.19f, 0.0f) }))
		deepest = std::fmin(deepest, GetDeepest(manifold));
	CHECK(IsNear(deepest, -0.01f, 1e-3f));
}

TEST(Mesh, KeepsPointIdsAcrossSeams)
{
	// 미끄러져 다른 삼각형으로 넘어가도 박스의 꼭짓점은 같은 번호를 가진다. 그래야 지난 충격량에서 이어서 푼다
	const Shape ground = MakeFlatGround();
	const Shape box = Shape::MakeBox(Vector3(0.3f, 0.2f, 0.4f));
	const auto first = CollideShapes(ground, Pose(), box, Pose{ Vector3(0.0f, 0.2f, 0.0f), Turn(Up, 20.0f) });
	REQUIRE(first.Size() == 1 && first[0].pointCount == 4);
	for (int i = 1; i < 40; ++i)
	{
		const auto moved = CollideShapes(ground, Pose(), box, Pose{ Vector3(i * 0.037f, 0.2f, i * 0.021f), Turn(Up, 20.0f) });
		REQUIRE(moved.Size() == 1 && moved[0].pointCount == 4);
		CHECK(HasSameIds(first[0], moved[0]));
	}
}

TEST(Mesh, FlatGroundMatchesBox)
{
	// 잘게 나눈 바닥은 넓은 박스 하나와 같은 접촉을 준다. 이음매 때문에 옆으로 밀거나 접촉이 갈라지면 안 된다
	std::mt19937 random(3);
	const Shape ground = MakeFlatGround();
	const Shape box = Shape::MakeBox(Vector3(10.0f, 5.0f, 10.0f));
	const Pose boxPose{ Vector3(0.0f, -5.0f, 0.0f) };
	int touching = 0;
	int split = 0;
	int wrongDepth = 0;
	for (int i = 0; i < 8000; ++i)
	{
		const Shape shape = RandomShape(random, Types[i % 4]);
		Pose pose{ RandomVector(random, -4.0f, 4.0f), i % 3 == 0 ? Turn(Up, RandomRange(random, 0.0f, 360.0f)) : RandomRotation(random) };
		pose.position.y -= GetWorldSupport(shape, pose, Up * -1.0f).y + RandomRange(random, -0.01f, 0.035f);
		if (pose.TransformPoint(GetMiddle(shape)).y <= 0.0f)
			continue;
		const auto manifolds = CollideShapes(ground, Pose(), shape, pose);
		const Manifold expected = Collide(box, boxPose, shape, pose);
		if (expected.pointCount == 0)
		{
			CHECK(manifolds.IsEmpty());
			continue;
		}
		++touching;
		REQUIRE(!manifolds.IsEmpty());
		split += manifolds.Size() > 1;
		for (const Manifold& manifold : manifolds)
			CHECK(IsNear(manifold.normal, Up, 1e-3f));
		wrongDepth += !IsNear(GetDeepest(manifolds[0]), GetDeepest(expected), 0.006f);
	}
	std::printf("    touching %d, split %d, wrong depth %d\n", touching, split, wrongDepth);
	CHECK(touching > 6000);
	CHECK(split == 0);
	CHECK(wrongDepth == 0);
}

TEST(Mesh, MatchesSolidShape)
{
	// 다면체를 껍데기로 바꿔도 얕게 겹쳤을 때 밀어내는 방향과 깊이가 같다
	std::mt19937 random(4);
	int touching = 0;
	int missing = 0;
	int wrongDepth = 0;
	int wrongNormal = 0;
	for (int i = 0; i < 8000; ++i)
	{
		const Shape solid = Shape::MakeHull(RandomHull(random));
		const Shape mesh = MakeHullMesh(*solid.hull);
		const Shape shape = RandomShape(random, Types[i % 4]);
		const Pose meshPose{ RandomVector(random, -3.0f, 3.0f), RandomRotation(random) };
		Pose pose{ Vector3(), RandomRotation(random) };

		// 멀리 두고 밀어서 살짝 겹치게 한다
		const Vector3 direction = RandomVector(random, -1.0f, 1.0f).Normalized();
		pose.position = meshPose.TransformPoint(RandomPointInside(random, solid)) + direction * 10.0f;
		Float32 low = 0.0f, high = 10.0f;
		for (int k = 0; k < 20; ++k)
		{
			const Float32 middle = (low + high) * 0.5f;
			const Manifold touch = Collide(solid, meshPose, shape, Pose{ pose.position - direction * middle, pose.orientation });
			(touch.pointCount > 0 && GetDeepest(touch) < -0.003f ? high : low) = middle;
		}
		pose.position -= direction * high;
		const Manifold expected = Collide(solid, meshPose, shape, pose);
		if (expected.pointCount == 0 || GetDeepest(expected) < -0.02f)
			continue;
		++touching;
		const auto manifolds = CollideShapes(mesh, meshPose, shape, pose);
		if (manifolds.IsEmpty())
		{
			++missing;
			continue;
		}
		Float32 deepest = 1e9f;
		Vector3 normal;
		for (const Manifold& manifold : manifolds)
		{
			if (GetDeepest(manifold) < deepest)
			{
				deepest = GetDeepest(manifold);
				normal = manifold.normal;
			}
		}
		wrongDepth += !IsNear(deepest, GetDeepest(expected), 0.006f);

		// 그 방향으로 밀어내면 실제로 벗어나야 한다. 긴 모양은 방향이 조금만 틀려도 크게 어긋나므로 속이 찬 쪽과 견준다
		const Float32 along = GetSeparationAlong(solid, meshPose, shape, pose, normal);
		const Float32 expectedAlong = GetSeparationAlong(solid, meshPose, shape, pose, expected.normal);
		wrongNormal += along < std::fmin(expectedAlong, GetDeepest(expected)) - 0.006f;
	}
	std::printf("    touching %d, missing %d, wrong depth %d, wrong normal %d\n", touching, missing, wrongDepth, wrongNormal);
	CHECK(touching > 7000);
	CHECK(missing == 0);
	CHECK(wrongDepth <= touching / 1000);
	CHECK(wrongNormal <= touching / 1000);
}

TEST(Mesh, OrderDoesNotMatter)
{
	std::mt19937 random(5);
	const Shape ground = MakeGround(10, 0.5f, [](Float32 _x, Float32 _z) { return 0.4f * std::sin(_x * 2.0f) * std::cos(_z * 1.7f); }).Make();
	for (int i = 0; i < 2000; ++i)
	{
		const Shape shape = RandomShape(random, Types[i % 4]);
		const Pose meshPose{ RandomVector(random, -3.0f, 3.0f), RandomRotation(random) };
		const Pose pose = meshPose.TransformPose(Pose{ RandomVector(random, -1.0f, 1.0f), RandomRotation(random) });
		const auto a = CollideShapes(ground, meshPose, shape, pose);
		const auto b = CollideShapes(shape, pose, ground, meshPose);
		REQUIRE(a.Size() == b.Size());
		for (UInt32 k = 0; k < a.Size(); ++k)
		{
			CHECK(a[k].normal == b[k].normal * -1.0f && HasSameIds(a[k], b[k]));
			CHECK(IsNear(a[k].normal.Length(), 1.0f, 1e-3f));
			CHECK(a[k].pointCount >= 1 && a[k].pointCount <= 4);
			CHECK(GetDeepest(a[k]) <= ContactMargin);
		}
	}
	CHECK(CollideShapes(ground, Pose(), ground, Pose()).IsEmpty());
}

TEST(Mesh, SlidesOverSeams)
{
	// 마찰 없는 바닥을 미끄러지면 속도가 그대로여야 한다. 이음매에 걸리면 느려지거나 튀어 오른다
	const Shape shapes[] = { Shape::MakeBox(Vector3(0.3f, 0.2f, 0.4f)), Shape::MakeSphere(0.3f), Shape::MakeCapsule(0.4f, 0.2f),
		Shape::MakeHull(MakePrism(8, 0.3f, 0.2f)), Shape::MakeBox(Vector3(0.05f, 0.05f, 0.05f)) };
	for (const Shape& shape : shapes)
	{
		for (const Float32 speed : { 0.5f, 3.0f, 12.0f })
		{
			for (const Float32 degrees : { 0.0f, 31.0f, 45.0f })
			{
				World world(AlwaysAwake());
				ShapeDesc slippery;
				slippery.friction = 0.0f;
				(void)Add(world, BodyType::Static, MakeFlatGround(80, 0.43f), Vector3(), Quaternion(), slippery);
				const Quaternion lying = shape.type == ShapeType::Capsule ? Turn(Vector3(0.0f, 0.0f, 1.0f), 90.0f) : Quaternion();
				const Float32 height = -GetWorldSupport(shape, Pose{ Vector3(), lying }, Up * -1.0f).y;
				const BodyId body = Add(world, BodyType::Dynamic, shape, Vector3(-5.0f, height, -5.0f), Turn(Up, 17.0f) * lying, slippery);
				const Vector3 velocity = Quaternion::RotateVector(Turn(Up, -degrees), Vector3(speed, 0.0f, 0.0f));
				Run(world, 30);
				world.SetLinearVelocity(body, velocity);
				Float32 highest = 0.0f;
				Float32 spin = 0.0f;
				for (int i = 0; i < 50; ++i)
				{
					world.Step(1.0f / 60.0f);
					highest = std::fmax(highest, world.GetPosition(body).y);
					spin = std::fmax(spin, world.GetAngularVelocity(body).Length());
				}
				const Vector3 end = world.GetLinearVelocity(body);
				CHECK(IsNear(end, velocity, 0.01f * speed + 0.005f));
				CHECK(highest < height + 0.003f);
				CHECK(spin < 0.02f);
			}
		}
	}
}

TEST(Mesh, RollsOverSeams)
{
	// 마찰이 있는 바닥에서 굴러가는 공이 박스 위에서와 같이 움직인다
	Vector3 ends[2];
	for (int i = 0; i < 2; ++i)
	{
		World world(AlwaysAwake());
		if (i == 0)
			(void)Add(world, BodyType::Static, MakeFlatGround(60, 0.31f));
		else
			(void)Add(world, BodyType::Static, Shape::MakeBox(Vector3(10.0f, 1.0f, 10.0f)), Vector3(0.0f, -1.0f, 0.0f));
		const BodyId ball = Add(world, BodyType::Dynamic, Shape::MakeSphere(0.25f), Vector3(-4.0f, 0.25f, -3.0f));
		world.SetLinearVelocity(ball, Vector3(3.0f, 0.0f, 2.0f));
		Run(world, 120);
		ends[i] = world.GetPosition(ball);
	}
	CHECK(IsNear(ends[0], ends[1], 0.01f));
}

TEST(Mesh, CornerGivesTwoManifolds)
{
	// 바닥과 벽이 이어진 메시의 구석에 놓은 박스. 접촉은 둘이지만 이벤트는 한 번씩만 나온다
	MeshData data;
	data.AddQuad(Vector3(0.0f, 0.0f, -2.0f), Vector3(0.0f, 0.0f, 2.0f), Vector3(4.0f, 0.0f, 2.0f), Vector3(4.0f, 0.0f, -2.0f));
	data.AddQuad(Vector3(0.0f, 0.0f, 2.0f), Vector3(0.0f, 0.0f, -2.0f), Vector3(0.0f, 3.0f, -2.0f), Vector3(0.0f, 3.0f, 2.0f));
	for (const bool isMeshFirst : { true, false })
	{
		WorldDesc desc;
		desc.gravity = Vector3(-3.0f, -9.81f, 0.0f);
		World world(desc);
		ShapeDesc slippery;
		slippery.friction = 0.0f;
		BodyId box;
		if (isMeshFirst)
			(void)Add(world, BodyType::Static, data.Make(), Vector3(), Quaternion(), slippery);
		box = Add(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)), Vector3(0.52f, 0.52f, 0.1f));
		if (!isMeshFirst)
			(void)Add(world, BodyType::Static, data.Make(), Vector3(), Quaternion(), slippery);

		int begins = 0;
		int ends = 0;
		const auto count = [&]
		{
			for (const ContactEvent& event : world.GetContactEvents())
			{
				begins += event.type == ContactEventType::Begin;
				ends += event.type == ContactEventType::End;
			}
		};
		for (int i = 0; i < 90; ++i)
		{
			world.Step(1.0f / 60.0f);
			count();
		}
		CHECK(!world.IsAwake(box));
		CHECK(IsNear(world.GetPosition(box), Vector3(0.5f, 0.5f, 0.1f), 0.01f));
		REQUIRE(world.GetContacts().Size() == 2);
		for (const Contact& contact : world.GetContacts())
		{
			CHECK(contact.isTouching);
			CHECK(contact.manifold.pointCount == 4);
		}
		CHECK(begins == 1 && ends == 0);

		// 자고 있는 동안 접촉이 남아 있고, 옮기면 한 번 떨어진다
		Run(world, 5);
		CHECK(world.GetContacts().Size() == 2);
		world.SetTransform(box, Vector3(2.0f, 2.0f, 0.0f), Quaternion());
		world.Step(1.0f / 60.0f);
		count();
		CHECK(begins == 1 && ends == 1);

		// 바디를 지워도 한 번이다
		Run(world, 120);
		REQUIRE(world.GetContacts().Size() == 2);
		(void)world.DestroyBody(box);
		CHECK(world.GetContacts().IsEmpty());
		world.Step(1.0f / 60.0f);
		ends = 0;
		count();
		CHECK(ends == 1);
	}
}

TEST(Mesh, CliffPushesSideways)
{
	// 턱의 옆면에 부딪힌 박스는 옆으로 막혀야지 위로 튀어 오르면 안 된다
	std::mt19937 random(6);
	MeshData data;
	const auto top = [](int _i) { return Vector3(0.0f, 0.4f + 0.05f * std::sin(_i * 1.7f), _i * 0.3f); };
	for (int i = -12; i < 12; ++i)
	{
		const Vector3 a = top(i), b = top(i + 1);
		const Vector3 bottomA(0.0f, 0.0f, a.z), bottomB(0.0f, 0.0f, b.z), back(3.0f, 0.0f, 0.0f);
		data.AddQuad(bottomA - back, bottomB - back, bottomB, bottomA);
		data.AddQuad(bottomA, bottomB, b, a);
		data.AddQuad(a, b, b + back, a + back);
	}
	const Shape cliff = data.Make();
	for (int i = 0; i < 40; ++i)
	{
		World world(AlwaysAwake());
		ShapeDesc slippery;
		slippery.friction = 0.0f;
		(void)Add(world, BodyType::Static, cliff, Vector3(), Quaternion(), slippery);
		const Shape shape = i % 2 == 0 ? Shape::MakeBox(Vector3(0.3f, 0.5f, 0.3f)) : Shape::MakeCapsule(0.3f, 0.3f);
		BodyDesc desc;
		desc.position = Vector3(-1.5f, i % 2 == 0 ? 0.5f : 0.6f, RandomRange(random, -2.0f, 2.0f));
		desc.angularLock = { true, true, true };
		desc.orientation = Turn(Up, i % 4 == 0 ? 0.0f : RandomRange(random, 0.0f, 90.0f));
		desc.linearVelocity = Vector3(RandomRange(random, 1.0f, 8.0f), 0.0f, RandomRange(random, -1.0f, 1.0f));
		const BodyId body = world.CreateBody(desc);
		slippery.shape = shape;
		(void)world.AddShape(body, slippery);
		Float32 highest = 0.0f;
		for (int k = 0; k < 90; ++k)
		{
			world.Step(1.0f / 60.0f);
			highest = std::fmax(highest, world.GetPosition(body).y - desc.position.y);
		}
		CHECK(highest < 0.05f);
		CHECK(world.GetPosition(body).x < 0.1f);
	}
}

TEST(Mesh, TerrainHoldsPile)
{
	// 울퉁불퉁한 땅에 온갖 모양을 쏟는다. 아무것도 빠지거나 튀어 나가지 않고 멈춘다
	std::mt19937 random(7);
	const auto height = [](Float32 _x, Float32 _z) { return 0.35f * std::sin(_x * 1.1f) * std::cos(_z * 0.9f) + 0.03f * (_x * _x + _z * _z); };
	World world;
	(void)Add(world, BodyType::Static, MakeGround(60, 0.35f, height).Make());
	DreamTL::Array<BodyId> bodies;
	for (int i = 0; i < 75; ++i)
	{
		const Vector3 position((i % 5 - 2) * 1.6f, 2.5f + i / 25 * 2.0f, (i / 5 % 5 - 2) * 1.6f);
		Shape shape = RandomShape(random, Types[i % 4]);
		bodies.Add(Add(world, BodyType::Dynamic, shape, position, RandomRotation(random)));
	}
	Float32 fastest = 0.0f;
	for (int i = 0; i < 500; ++i)
	{
		world.Step(1.0f / 60.0f);
		for (const BodyId id : bodies)
			fastest = std::fmax(fastest, world.GetLinearVelocity(id).Length());
	}
	int fallen = 0;
	int moving = 0;
	for (const BodyId id : bodies)
	{
		const Vector3 center = world.GetCenterOfMass(id);
		fallen += center.y < height(center.x, center.z);
		moving += world.GetLinearVelocity(id).Length() > 0.1f;
	}
	std::printf("    fallen %d, moving %d, fastest %.1f\n", fallen, moving, fastest);
	CHECK(fallen == 0);
	CHECK(moving <= 6);
	CHECK(fastest < 25.0f);
}

TEST(Mesh, StopsFastBodies)
{
	std::mt19937 random(8);
	const auto height = [](Float32 _x, Float32 _z) { return 0.3f * std::sin(_x) * std::cos(_z); };
	const Shape ground = MakeGround(60, 0.5f, height).Make();
	int fallen = 0;
	for (int i = 0; i < 300; ++i)
	{
		World world;
		(void)Add(world, BodyType::Static, ground, Vector3(0.0f, 3.0f, 0.0f));
		const Shape shape = i % 2 == 0 ? Shape::MakeSphere(0.1f) : RandomShape(random, Types[i % 4]);
		const BodyId body = Add(world, BodyType::Dynamic, shape, Vector3(0.0f, 8.0f, 0.0f), RandomRotation(random));
		world.SetLinearVelocity(body, Vector3(RandomRange(random, -100.0f, 100.0f), -200.0f, RandomRange(random, -100.0f, 100.0f)));
		world.SetAngularVelocity(body, RandomVector(random, -20.0f, 20.0f));
		Run(world, 5);
		const Vector3 center = world.GetCenterOfMass(body);
		fallen += center.y < 3.0f + height(center.x, center.z);
	}
	CHECK(fallen == 0);
}

TEST(Mesh, CastMatchesSolidShape)
{
	std::mt19937 random(9);
	int hits = 0;
	int different = 0;
	for (int i = 0; i < 4000; ++i)
	{
		const Shape solid = Shape::MakeHull(RandomHull(random));
		const Vector3 position = RandomVector(random, -2.0f, 2.0f);
		const Quaternion orientation = RandomRotation(random);
		World a, b;
		(void)Add(a, BodyType::Static, solid, position, orientation);
		(void)Add(b, BodyType::Static, MakeHullMesh(*solid.hull), position, orientation);
		const Shape shape = RandomShape(random, Types[i % 4]);
		const Vector3 direction = RandomVector(random, -1.0f, 1.0f).Normalized();
		const Ray ray{ position - direction * 6.0f + RandomVector(random, -0.7f, 0.7f), direction, 12.0f };
		const Quaternion turn = RandomRotation(random);
		RayHit hitA, hitB;
		const bool hitsA = a.CastShape(shape, turn, ray, hitA);
		const bool hitsB = b.CastShape(shape, turn, ray, hitB);
		if (hitsA && hitsB)
		{
			++hits;
			different += !IsNear(hitA.distance, hitB.distance, 0.003f) || Vector3::Dot(hitA.normal, hitB.normal) < 0.98f;
		}
		else
			different += hitsA != hitsB;
	}
	std::printf("    hits %d, different %d\n", hits, different);
	CHECK(hits > 2000);
	CHECK(different <= hits / 200);      // 모서리끼리 스치면 1mm 차이로 갈린다
}

TEST(Mesh, CastSlidesAlongGround)
{
	// 바닥에 선 채로 옆으로 밀면 이음매에 막히지 않는다
	World world;
	(void)Add(world, BodyType::Static, MakeFlatGround());
	for (const Shape& shape : { Shape::MakeCapsule(0.5f, 0.3f), Shape::MakeBox(Vector3(0.3f, 0.8f, 0.3f)), Shape::MakeSphere(0.8f) })
	{
		for (const Float32 gap : { -0.004f, 0.0f, 0.0005f, 0.002f })
		{
			for (int i = 0; i < 24; ++i)
			{
				const Vector3 direction = Quaternion::RotateVector(Turn(Up, i * 15.0f), Vector3(1.0f, 0.0f, 0.0f));
				RayHit hit;
				CHECK(!world.CastShape(shape, Quaternion(), Ray{ Vector3(0.13f, 0.8f + gap, 0.21f), direction, 5.0f }, hit));
			}
		}
		RayHit hit;
		CHECK(world.CastShape(shape, Quaternion(), Ray{ Vector3(0.13f, 0.799f, 0.21f), Up * -1.0f, 0.0f }, hit));
		CHECK(IsNear(hit.distance, 0.0f) && IsNear(hit.normal, Up, 1e-3f) && IsNear(hit.point.y, 0.0f, 0.01f));

		// 깊이 겹친 채로 시작해도 메시 위의 점과 위쪽 방향을 준다
		CHECK(world.CastShape(shape, Quaternion(), Ray{ Vector3(3.13f, 0.3f, 0.21f), Up * -1.0f, 1.0f }, hit));
		CHECK(IsNear(hit.distance, 0.0f) && IsNear(hit.normal, Up, 1e-3f));
		CHECK(IsNear(hit.point.y, 0.0f, 0.01f) && hit.point.x > 2.5f);

		// 조금씩 내려가며 스쳐도 이음매가 아니라 면에 닿은 것으로 나온다
		for (int i = 0; i < 24; ++i)
		{
			const Vector3 direction = Quaternion::RotateVector(Turn(Up, i * 15.0f), Vector3(1.0f, -0.002f, 0.0f));
			if (world.CastShape(shape, Quaternion(), Ray{ Vector3(0.13f, 0.803f, 0.21f), direction, 3.0f }, hit))
				CHECK(IsNear(hit.normal, Up, 1e-3f));
		}
	}

	// 모서리에 닿은 채로 비스듬히 벗어나는 것은 막지 않는다
	World edge;
	(void)Add(edge, BodyType::Static, MakeBoxMesh(Vector3(1.0f, 1.0f, 1.0f)));
	const Vector3 touching = Vector3(1.0f, 1.0f, 0.1f) + Vector3(1.0f, 1.0f, 0.0f).Normalized() * 0.299f;
	RayHit hit;
	CHECK(!edge.CastShape(Shape::MakeSphere(0.3f), Quaternion(), Ray{ touching, Vector3(1.0f, -0.5f, 0.0f), 2.0f }, hit));
	CHECK(edge.CastShape(Shape::MakeSphere(0.3f), Quaternion(), Ray{ touching, Vector3(0.5f, -1.0f, 0.0f), 2.0f }, hit));
}

TEST(Mesh, OverlapsOnlyAtSurface)
{
	World world;
	ShapeDesc sensor;
	sensor.isSensor = true;
	const BodyId shell = Add(world, BodyType::Static, MakeBoxMesh(Vector3(1.0f, 1.0f, 1.0f)), Vector3(0.0f, 0.0f, 0.0f), TiltedRotation(), sensor);
	QueryFilter filter;
	filter.includeSensors = true;
	DreamTL::Array<ShapeId> found;
	const Vector3 axis = Quaternion::RotateVector(TiltedRotation(), Vector3(1.0f, 0.0f, 0.0f));
	const auto overlaps = [&](Float32 _distance)
	{
		world.OverlapShape(Shape::MakeSphere(0.3f), Pose{ axis * _distance }, found, filter);
		return found.Size() == 1 && world.GetBody(found[0]) == shell;
	};
	CHECK(!overlaps(0.0f));
	CHECK(!overlaps(0.69f));
	CHECK(overlaps(0.71f));
	CHECK(overlaps(1.0f));
	CHECK(overlaps(1.29f));
	CHECK(!overlaps(1.31f));

	// 센서로 두면 껍데기를 지날 때마다 들어오고 나간다
	WorldDesc noGravity;
	noGravity.gravity = Vector3();
	World space(noGravity);
	(void)Add(space, BodyType::Static, MakeBoxMesh(Vector3(1.0f, 1.0f, 1.0f)), Vector3(), Quaternion(), sensor);
	const BodyId ball = Add(space, BodyType::Dynamic, Shape::MakeSphere(0.2f), Vector3(-3.0f, 0.1f, 0.2f));
	space.SetLinearVelocity(ball, Vector3(3.0f, 0.0f, 0.0f));
	int begins = 0;
	int ends = 0;
	for (int i = 0; i < 120; ++i)
	{
		space.Step(1.0f / 60.0f);
		for (const ContactEvent& event : space.GetContactEvents())
		{
			begins += event.type == ContactEventType::SensorBegin;
			ends += event.type == ContactEventType::SensorEnd;
		}
	}
	CHECK(begins == 2 && ends == 2);
	CHECK(IsNear(space.GetLinearVelocity(ball), Vector3(3.0f, 0.0f, 0.0f)));
}

TEST(Mesh, StaysStatic)
{
	World world;
	const Shape ground = MakeFlatGround(4, 1.0f);
	for (const BodyType type : { BodyType::Dynamic, BodyType::Kinematic })
	{
		BodyDesc desc;
		desc.type = type;
		const BodyId body = world.CreateBody(desc);
		ShapeDesc shape;
		shape.shape = ground;
		CHECK(world.AddShape(body, shape).IsNull());
	}
	const BodyId body = Add(world, BodyType::Static, ground);
	world.SetBodyType(body, BodyType::Dynamic);
	CHECK(world.GetBodyType(body) == BodyType::Static);
	CHECK(ComputeMass(ground, 1000.0f).mass == 0.0f);

	// 옮기고 돌려도 그 자리에서 막는다
	const Quaternion tilt = Turn(Vector3(0.0f, 0.0f, 1.0f), 180.0f);
	world.SetTransform(body, Vector3(1.0f, 5.0f, 2.0f), tilt);
	RayHit hit;
	CHECK(world.RayCastClosest(Ray{ Vector3(1.2f, 0.0f, 2.3f), Up }, hit));
	CHECK(IsNear(hit.distance, 5.0f) && IsNear(hit.normal, Up * -1.0f));
	const AABB box = ComputeAABB(ground, Pose{ Vector3(1.0f, 5.0f, 2.0f), tilt });
	CHECK(IsNear(box.min, Vector3(-1.0f, 5.0f, 0.0f), 1e-3f) && IsNear(box.max, Vector3(3.0f, 5.0f, 4.0f), 1e-3f));
}
