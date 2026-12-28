#include "Bounds.h"
#include "Collide.h"
#include "Gjk.h"
#include "RandomShapes.h"
#include "RayCast.h"
#include "TestFramework.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	const Vector3 X(1.0f, 0.0f, 0.0f);
	const Vector3 Y(0.0f, 1.0f, 0.0f);

	ShapeId AddShape(World& _world, BodyType _type, const Shape& _shape, const Pose& _pose)
	{
		BodyDesc desc;
		desc.type = _type;
		desc.position = _pose.position;
		desc.orientation = _pose.orientation;
		return _world.AddShape(_world.CreateBody(desc), ShapeDesc{ _shape });
	}

	// 여러 모양을 흩어 놓고 몇 Step 움직인 World. 트리가 지금 자리를 따라오는지도 함께 본다
	struct Scene
	{
		World world;
		DreamTL::Array<ShapeId> shapes;

		explicit Scene(std::mt19937& _random)
		{
			for (int i = 0; i < 150; ++i)
			{
				shapes.Add(AddShape(world, static_cast<BodyType>(i % 3), RandomShape(_random, static_cast<ShapeType>(_random() % 4)),
					Pose{ RandomVector(_random, -6.0f, 6.0f), RandomRotation(_random) }));
				world.SetLinearVelocity(world.GetBody(shapes.Last()), RandomVector(_random, -10.0f, 10.0f));
			}
			for (int i = 0; i < 20; ++i)
				world.Step(1.0f / 60.0f);
			for (int i = 0; i < 20; ++i)
				world.SetTransform(world.GetBody(shapes[i * 7]), RandomVector(_random, -6.0f, 6.0f), RandomRotation(_random));
			for (const ShapeId id : shapes)
				CHECK(IsNear(world.GetPose(id).position, world.GetPosition(world.GetBody(id)), 1e-4f));
		}
	};
}

TEST(Query, RayHitsSurfaceFirst)
{
	std::mt19937 random(11);
	int hits[4] = {}, misses[4] = {}, insides = 0;
	for (int i = 0; i < 8000; ++i)
	{
		const int type = i % 4;
		const Shape shape = RandomShape(random, static_cast<ShapeType>(type));
		const Vector3 origin = RandomVector(random, -2.0f, 2.0f);
		Vector3 direction = (RandomPointInside(random, shape) + RandomVector(random, -1.0f, 1.0f) - origin).Normalized();
		if (i % 10 == 0)
			direction = Vector3(i % 30 == 0 ? 1.0f : 0.0f, i % 30 == 10 ? -1.0f : 0.0f, i % 30 == 20 ? 1.0f : 0.0f);      // 축과 나란하게
		RaySurface surface;
		const bool isHit = RayCastShape(shape, origin, direction, 10.0f, surface);

		if (GetDistanceOutside(shape, Pose(), origin) < 0.0f)
		{
			CHECK(!isHit);
			++insides;
			continue;
		}
		const Float32 end = isHit ? surface.distance : 10.0f;
		for (int k = 0; k < 300; ++k)
			CHECK(GetDistanceOutside(shape, Pose(), origin + direction * (end * k / 300.0f)) > -2e-3f);
		if (isHit)
		{
			const Vector3 point = origin + direction * surface.distance;
			CHECK(IsNear(GetDistanceOutside(shape, Pose(), point), 0.0f, 1e-3f));
			CHECK(IsNear(surface.normal.Length(), 1.0f, 1e-3f));
			CHECK(Vector3::Dot(surface.normal, direction) <= 1e-3f);
			CHECK(IsNear(GetDistanceOutside(shape, Pose(), point + surface.normal * 0.1f), 0.1f, 2e-3f));

			// 거리 제한은 딱 그 자리에서 갈린다
			RaySurface again;
			CHECK(RayCastShape(shape, origin, direction, surface.distance + 1e-3f, again));
			CHECK(!RayCastShape(shape, origin, direction, surface.distance - 1e-3f, again));
		}
		++(isHit ? hits : misses)[type];
	}
	std::printf("    hits %d %d %d %d, misses %d %d %d %d, inside %d\n", hits[0], hits[1], hits[2], hits[3], misses[0], misses[1], misses[2], misses[3], insides);
	for (int type = 0; type < 4; ++type)
		CHECK(hits[type] > 500 && misses[type] > 100);
	CHECK(insides > 100);
}

TEST(Query, PathReachesOnlyBoxesOnTheWay)
{
	const Vector3 direction = Vector3(1.0f, 1.0f, 0.0f).Normalized();
	const auto boxAt = [](Float32 _x, Float32 _y) { return AABB{ Vector3(_x - 0.5f, _y - 0.5f, -0.5f), Vector3(_x + 0.5f, _y + 0.5f, 0.5f) }; };
	const BoxPath ray(Vector3(), direction);
	CHECK(Reaches(ray, boxAt(5.0f, 5.0f), 10.0f));
	CHECK(!Reaches(ray, boxAt(5.0f, 5.0f), 5.0f));          // 너무 멀다
	CHECK(!Reaches(ray, boxAt(-5.0f, -5.0f), 10.0f));       // 뒤에 있다
	CHECK(!Reaches(ray, boxAt(5.0f, 3.0f), 10.0f));         // 옆으로 지나간다
	CHECK(Reaches(BoxPath(Vector3(), direction, Vector3(1.0f, 1.0f, 1.0f)), boxAt(5.0f, 3.0f), 10.0f));
	CHECK(Reaches(BoxPath(Vector3(), X), boxAt(5.0f, 0.5f), 10.0f));        // 면에 딱 걸쳐도 된다
	CHECK(!Reaches(BoxPath(Vector3(), X), boxAt(5.0f, 0.6f), 10.0f));
}

TEST(Query, FarRayIsAccurate)
{
	// 1km 밖에서 쏴도 지름 20cm짜리를 정확히 맞힌다
	for (const Shape& shape : { Shape::MakeSphere(0.1f), Shape::MakeCapsule(0.5f, 0.1f), Shape::MakeBox(Vector3(0.1f, 0.5f, 0.1f)) })
	{
		RaySurface surface;
		CHECK(RayCastShape(shape, Vector3(-1000.0f, 0.05f, 0.0f), X, 2000.0f, surface));
		CHECK(IsNear(surface.distance, 999.9f, 0.02f));
		CHECK(!RayCastShape(shape, Vector3(-1000.0f, 0.05f, 0.11f), X, 2000.0f, surface));
	}
}

TEST(Query, WorldRayMatchesEveryShape)
{
	std::mt19937 random(12);
	int total = 0;
	for (int sceneIndex = 0; sceneIndex < 4; ++sceneIndex)
	{
		const Scene scene(random);
		for (int i = 0; i < 300; ++i)
		{
			const Ray ray{ RandomVector(random, -8.0f, 8.0f), RandomVector(random, -3.0f, 3.0f), RandomRange(random, 1.0f, 30.0f) };
			const Vector3 direction = ray.direction.Normalized();
			DreamTL::Array<RayHit> expected;
			for (const ShapeId id : scene.shapes)
			{
				const Pose pose = scene.world.GetPose(id);
				RaySurface surface;
				if (RayCastShape(scene.world.GetShape(id), pose.InverseTransformPoint(ray.origin),
					Quaternion::RotateVector(pose.orientation.Conjugate(), direction), ray.maxDistance, surface))
					expected.Add(RayHit{ scene.world.GetBody(id), id, ray.origin + direction * surface.distance,
						Quaternion::RotateVector(pose.orientation, surface.normal), surface.distance });
			}
			DreamTL::Array<RayHit> all;
			scene.world.RayCastAll(ray, all);
			CHECK(all.Size() == expected.Size());
			for (const RayHit& hit : expected)
			{
				bool isFound = false;
				for (const RayHit& other : all)
					isFound = isFound || (other.shape == hit.shape && other.body == hit.body && IsNear(other.point, hit.point, 1e-3f)
						&& IsNear(other.normal, hit.normal, 1e-3f));
				CHECK(isFound);
			}
			for (UInt32 k = 1; k < all.Size(); ++k)
				CHECK(all[k - 1].distance <= all[k].distance);

			RayHit closest;
			const bool isHit = scene.world.RayCastClosest(ray, closest);
			CHECK(isHit == !expected.IsEmpty());
			CHECK(scene.world.RayCastAny(ray) == isHit);
			if (isHit && !all.IsEmpty())
				CHECK(closest.distance == all[0].distance);
			total += static_cast<int>(all.Size());
		}
	}
	std::printf("    %d hits\n", total);
	CHECK(total > 300);
}

TEST(Query, FilterSkipsShapes)
{
	World world;
	DreamTL::Array<ShapeId> shapes;
	for (int i = 0; i < 4; ++i)
	{
		BodyDesc body;
		body.type = BodyType::Static;
		body.position = Vector3(2.0f + i * 2.0f, 0.0f, 0.0f);
		ShapeDesc shape;
		shape.shape = Shape::MakeSphere(0.5f);
		shape.categoryBits = i == 1 ? 2 : 1;
		shape.isSensor = i == 0;
		shapes.Add(world.AddShape(world.CreateBody(body), shape));
	}
	const Ray ray{ Vector3(), X * 5.0f };
	const Shape probe = Shape::MakeSphere(0.1f);
	const Shape wide = Shape::MakeBox(Vector3(20.0f, 1.0f, 1.0f));
	const auto check = [&](const QueryFilter& _filter, int _first, UInt32 _count)
	{
		RayHit hit;
		CHECK(world.RayCastClosest(ray, hit, _filter) && hit.shape == shapes[_first]);
		CHECK(IsNear(hit.point, Vector3(1.5f + _first * 2.0f, 0.0f, 0.0f), 1e-3f));
		CHECK(IsNear(hit.normal, X * -1.0f, 1e-3f));
		CHECK(world.CastShape(probe, Quaternion(), ray, hit, _filter) && hit.shape == shapes[_first]);
		CHECK(world.RayCastAny(ray, _filter));
		DreamTL::Array<RayHit> hits;
		world.RayCastAll(ray, hits, _filter);
		CHECK(hits.Size() == _count);
		DreamTL::Array<ShapeId> overlaps;
		world.OverlapShape(wide, Pose(), overlaps, _filter);
		CHECK(overlaps.Size() == _count);
	};
	check({}, 1, 3);
	check({ .includeSensors = true }, 0, 4);
	check({ .maskBits = 1 }, 2, 2);
	check({ .ignoreBody = world.GetBody(shapes[1]) }, 2, 2);
	check({ .maskBits = 1, .ignoreBody = world.GetBody(shapes[2]) }, 3, 1);
	CHECK(!world.RayCastAny(ray, { .maskBits = 4 }));
}

TEST(Query, CastStopsJustBeforeSurface)
{
	std::mt19937 random(13);
	int hits = 0, misses = 0;
	for (int sceneIndex = 0; sceneIndex < 3; ++sceneIndex)
	{
		const Scene scene(random);
		const auto getDistance = [&](const Shape& _shape, const Pose& _pose)
		{
			Float32 result = 1e9f;
			for (const ShapeId id : scene.shapes)
			{
				const Shape& other = scene.world.GetShape(id);
				const Float32 distance = GjkDistance(_shape, other, _pose.InverseTransformPose(scene.world.GetPose(id))).distance;
				result = std::fmin(result, distance - _shape.radius - other.radius);
			}
			return result;
		};
		for (int i = 0; i < 200; ++i)
		{
			const Shape shape = RandomShape(random, static_cast<ShapeType>(i % 4));
			const Ray ray{ RandomVector(random, -8.0f, 8.0f), RandomVector(random, -1.0f, 1.0f), RandomRange(random, 1.0f, 15.0f) };
			const Quaternion orientation = RandomRotation(random);
			const Vector3 direction = ray.direction.Normalized();
			if (getDistance(shape, Pose{ ray.origin, orientation }) < 0.01f)
				continue;
			RayHit hit;
			const bool isHit = scene.world.CastShape(shape, orientation, ray, hit);
			const Float32 end = isHit ? hit.distance : ray.maxDistance;
			for (int k = 0; k <= 50; ++k)
				CHECK(getDistance(shape, Pose{ ray.origin + direction * (end * k / 50.0f), orientation }) > 0.0f);
			if (isHit)
			{
				const Shape& other = scene.world.GetShape(hit.shape);
				const Pose pose{ ray.origin + direction * hit.distance, orientation };
				CHECK(getDistance(shape, pose) < 0.0015f);
				CHECK(IsNear(GetDistanceOutside(other, scene.world.GetPose(hit.shape), hit.point), 0.0f, 2e-3f));
				CHECK(Vector3::Dot(hit.normal, direction) < 0.0f);
			}
			++(isHit ? hits : misses);
		}
	}
	std::printf("    %d hits, %d misses\n", hits, misses);
	CHECK(hits > 150 && misses > 50);
}

TEST(Query, CastFromContactSlidesButDoesNotSink)
{
	// 바닥에 선 캡슐. 살짝 떠 있거나, 딱 닿았거나, 파고들었거나, 깊이 박혔을 때 모두 같다
	World world;
	(void)AddShape(world, BodyType::Static, Shape::MakeBox(Vector3(20.0f, 1.0f, 20.0f)), Pose{ Vector3(0.0f, -1.0f, 0.0f), Quaternion() });
	const ShapeId wall = AddShape(world, BodyType::Static, Shape::MakeBox(Vector3(0.5f, 3.0f, 3.0f)), Pose{ Vector3(5.5f, 0.0f, 0.0f), Quaternion() });
	const Shape capsule = Shape::MakeCapsule(0.5f, 0.3f);
	for (const Float32 height : { 0.0005f, 0.0f, -0.005f, -0.4f })
	{
		const Vector3 origin(0.0f, 0.8f + height, 0.0f);
		RayHit hit;
		CHECK(world.CastShape(capsule, Quaternion(), Ray{ origin, X, 10.0f }, hit));
		CHECK(hit.shape == wall);
		CHECK(IsNear(hit.distance, 4.7f, 0.002f));
		CHECK(IsNear(hit.normal, X * -1.0f, 1e-3f));
		CHECK(!world.CastShape(capsule, Quaternion(), Ray{ origin, Y, 10.0f }, hit));

		CHECK(world.CastShape(capsule, Quaternion(), Ray{ origin, Y * -1.0f, 10.0f }, hit));
		CHECK(hit.distance == 0.0f);
		CHECK(IsNear(hit.normal, Y, 1e-3f));
	}
}

TEST(Query, OverlapMatchesEveryShape)
{
	std::mt19937 random(14);
	int total = 0;
	for (int sceneIndex = 0; sceneIndex < 4; ++sceneIndex)
	{
		const Scene scene(random);
		for (int i = 0; i < 200; ++i)
		{
			const Shape shape = RandomShape(random, static_cast<ShapeType>(i % 4));
			const Pose pose{ RandomVector(random, -7.0f, 7.0f), RandomRotation(random) };
			DreamTL::Array<ShapeId> found;
			scene.world.OverlapShape(shape, pose, found);
			for (const ShapeId id : scene.shapes)
			{
				// 표면에 아슬아슬하게 걸친 것은 어느 쪽이어도 된다
				const Manifold manifold = Collide(shape, pose, scene.world.GetShape(id), scene.world.GetPose(id));
				Float32 separation = 1.0f;
				for (UInt32 k = 0; k < manifold.pointCount; ++k)
					separation = std::fmin(separation, manifold.points[k].separation);
				if (std::abs(separation) > 1e-3f)
					CHECK(found.Contains(id) == (separation < 0.0f));
			}
			total += static_cast<int>(found.Size());
		}
	}
	CHECK(total > 200);
}
