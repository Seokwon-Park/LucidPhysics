#include "Continuous.h"
#include "Gjk.h"
#include "RandomShapes.h"
#include "TestFramework.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;

	WorldDesc NoGravity(bool _enableContinuous = true)
	{
		WorldDesc desc = AlwaysAwake();
		desc.gravity = Vector3();
		desc.enableContinuous = _enableContinuous;
		return desc;
	}

	BodyId AddBody(World& _world, BodyType _type, const ShapeDesc& _shape, const Pose& _pose, bool _isBullet = false)
	{
		BodyDesc desc;
		desc.type = _type;
		desc.position = _pose.position;
		desc.orientation = _pose.orientation;
		desc.isBullet = _isBullet;
		desc.angularDamping = 0.0f;
		const BodyId id = _world.CreateBody(desc);
		(void)_world.AddShape(id, _shape);
		return id;
	}

	Float32 GetDistance(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		return GjkDistance(_a, _b, _poseA.InverseTransformPose(_poseB)).distance - _a.radius - _b.radius;
	}
}

TEST(Continuous, ImpactIsFirstTouch)
{
	// 촘촘히 잘라서 직접 잰 거리와 견준다
	constexpr Float32 Gap = 0.005f;
	std::mt19937 random(3);
	int hits = 0, misses = 0, spins = 0;
	for (int i = 0; i < 2000; ++i)
	{
		const Shape a = RandomShape(random, static_cast<ShapeType>(i % 4));
		const Shape b = RandomShape(random, static_cast<ShapeType>(i / 4 % 4));
		const Pose localA{ RandomVector(random, -0.5f, 0.5f), RandomRotation(random) };
		Sweep sweepA, sweepB;
		sweepA.localCenter = RandomVector(random, -0.5f, 0.5f);
		sweepA.startCenter = RandomVector(random, -4.0f, 4.0f);
		sweepA.displacement = sweepA.startCenter * -2.0f + RandomVector(random, -1.5f, 1.5f);
		sweepA.startOrientation = RandomRotation(random);
		sweepA.turn = i % 3 == 0 ? Vector3() : RandomVector(random, -1.5f, 1.5f);
		sweepB.startOrientation = RandomRotation(random);
		sweepB.displacement = i % 2 == 0 ? Vector3() : RandomVector(random, -1.0f, 1.0f);
		sweepB.turn = i % 5 == 0 ? RandomVector(random, -1.0f, 1.0f) : Vector3();
		const auto distanceAt = [&](Float32 _time)
		{
			return GetDistance(a, sweepA.GetPose(_time).TransformPose(localA), b, sweepB.GetPose(_time));
		};
		if (distanceAt(0.0f) < 0.05f)
			continue;

		const Impact impact = FindImpact(MovingShape{ a, localA, sweepA }, MovingShape{ b, Pose(), sweepB }, Gap);
		const Float32 end = impact.isHit ? impact.time : 1.0f;
		Float32 closest = 1e9f;
		for (int k = 0; k < 200; ++k)
			closest = std::fmin(closest, distanceAt(end * k / 200.0f));
		CHECK(closest > Gap * 0.45f);
		if (impact.isHit)
		{
			const Float32 distance = distanceAt(impact.time);
			CHECK(distance > Gap * 0.45f);
			CHECK(distance < Gap * 1.01f);
			CHECK(IsNear(impact.normal.Length(), 1.0f, 1e-3f));
			spins += sweepA.turn != Vector3() ? 1 : 0;
		}
		++(impact.isHit ? hits : misses);
	}
	std::printf("    %d hits (%d spinning), %d misses\n", hits, spins, misses);
	CHECK(hits > 500 && misses > 100 && spins > 300);
}

TEST(Continuous, SweepFollowsBody)
{
	std::mt19937 random(8);
	for (int i = 0; i < 200; ++i)
	{
		RigidBody body;
		body.massData.localCenter = RandomVector(random, -1.0f, 1.0f);
		body.startOrientation = RandomRotation(random);
		body.startCenter = RandomVector(random, -3.0f, 3.0f);
		body.orientation = RandomRotation(random);
		body.centerOfMass = RandomVector(random, -3.0f, 3.0f);
		const Sweep sweep = MakeSweep(body);
		const Vector3 local = RandomVector(random, -1.0f, 1.0f);
		const auto place = [&](const Vector3& _center, const Quaternion& _orientation)
		{
			return _center + Quaternion::RotateVector(_orientation, local - body.massData.localCenter);
		};
		CHECK(IsNear(sweep.GetPose(0.0f).TransformPoint(local), place(body.startCenter, body.startOrientation), 1e-4f));
		CHECK(IsNear(sweep.GetPose(1.0f).TransformPoint(local), place(body.centerOfMass, body.orientation), 1e-3f));
	}
}

TEST(Continuous, FarthestDistanceCoversShape)
{
	std::mt19937 random(9);
	for (int i = 0; i < 400; ++i)
	{
		const Shape shape = RandomShape(random, static_cast<ShapeType>(i % 4));
		const Pose pose{ RandomVector(random, -2.0f, 2.0f), RandomRotation(random) };
		const Vector3 center = RandomVector(random, -2.0f, 2.0f);
		const Float32 limit = GetFarthestDistance(shape, pose, center);
		Float32 farthest = 0.0f;
		for (int k = 0; k < 200; ++k)
			farthest = std::fmax(farthest, Vector3::Distance(pose.TransformPoint(GetSupport(shape, RandomVector(random, -1.0f, 1.0f))), center));
		CHECK(farthest <= limit * 1.0001f);
		CHECK(farthest > limit * 0.6f);
	}
}

TEST(Continuous, BulletNeverPassesThinPlate)
{
	for (const bool enable : { true, false })
	{
		std::mt19937 random(7);
		int passed = 0;
		for (int i = 0; i < 400; ++i)
		{
			World world(NoGravity(enable));
			ShapeDesc plate;
			plate.shape = i % 2 == 0 ? Shape::MakeBox(Vector3(2.0f, 2.0f, 0.005f))
				: Shape::MakeHull(BuildConvexHull(BoxVertices(Vector3(2.0f, 2.0f, 0.005f)), BoxFaces()));
			const Pose platePose{ RandomVector(random, -5.0f, 5.0f), RandomRotation(random) };
			(void)AddBody(world, BodyType::Static, plate, platePose);

			const Shape bullets[] = { Shape::MakeSphere(0.01f), Shape::MakeBox(Vector3(0.01f, 0.01f, 0.03f)),
				Shape::MakeCapsule(0.02f, 0.01f), Shape::MakeHull(MakeOctahedron(0.02f)) };
			ShapeDesc bullet;
			bullet.shape = bullets[i / 2 % 4];
			bullet.restitution = i % 3 == 0 ? 0.5f : 0.0f;
			const Vector3 target(RandomRange(random, -1.5f, 1.5f), RandomRange(random, -1.5f, 1.5f), 0.0f);
			const Vector3 start = target + Vector3(RandomRange(random, -4.0f, 4.0f), RandomRange(random, -4.0f, 4.0f), RandomRange(random, 3.0f, 12.0f));
			const BodyId id = AddBody(world, BodyType::Dynamic, bullet, Pose{ platePose.TransformPoint(start), RandomRotation(random) });
			world.SetLinearVelocity(id, Quaternion::RotateVector(platePose.orientation, (target - start).Normalized()) * 300.0f);
			world.SetAngularVelocity(id, RandomVector(random, -20.0f, 20.0f));
			// 판의 앞에서 뒤로 넘어간 자리가 판 안이면 뚫은 것이다. 가장자리로 돌아간 것은 괜찮다
			Vector3 previous = start;
			for (int step = 0; step < 6; ++step)
			{
				world.Step(DeltaTime);
				const Vector3 now = platePose.InverseTransformPoint(world.GetPosition(id));
				if (previous.z > 0.0f && now.z <= 0.0f)
				{
					const Vector3 crossing = previous + (now - previous) * (previous.z / (previous.z - now.z));
					passed += std::abs(crossing.x) < 2.0f && std::abs(crossing.y) < 2.0f ? 1 : 0;
				}
				previous = now;
			}
		}
		std::printf("    continuous %d: %d of 400 passed through\n", enable ? 1 : 0, passed);
		CHECK(enable ? passed == 0 : passed > 300);
	}
}

TEST(Continuous, SpinningRodDoesNotSkipPost)
{
	// 한 Step에 1라디안씩 도는 막대. 가는 기둥을 건너뛰지 않고 부딪혀 되돌아온다
	// 두 번째 기둥은 막대 끝이 가장 멀리 나가는 곳에 있다. 처음과 끝의 상자만 보면 놓친다
	for (int i = 0; i < 4; ++i)
	{
		const bool enable = i % 2 == 0;
		const bool isFar = i / 2 == 1;
		World world(NoGravity(enable));
		ShapeDesc post;
		post.shape = Shape::MakeCapsule(1.0f, 0.02f);
		(void)AddBody(world, BodyType::Static, post, Pose{ Vector3(isFar ? 2.98f : 0.8f, 0.0f, 0.0f), Quaternion() });
		ShapeDesc rod;
		rod.shape = Shape::MakeCapsule(isFar ? 3.0f : 1.0f, 0.02f);
		const BodyId id = AddBody(world, BodyType::Dynamic, rod, Pose{ Vector3(),
			Turn(Vector3(0.0f, 1.0f, 0.0f), isFar ? 90.0f - 0.5f * Daydream::Math::RadToDeg : 0.0f) * Turn(Vector3(1.0f, 0.0f, 0.0f), 90.0f) });
		world.SetAngularVelocity(id, Vector3(0.0f, 60.0f, 0.0f));
		Float32 slowest = 60.0f;
		for (int step = 0; step < (isFar ? 2 : 10); ++step)
		{
			world.Step(DeltaTime);
			slowest = std::fmin(slowest, world.GetAngularVelocity(id).y);
		}
		CHECK(enable ? slowest < 30.0f : slowest > 59.0f);
	}
}

TEST(Continuous, SlidesOverSeams)
{
	// 바닥을 여러 장 이어 놓고 빠르게 미끄러뜨린다. 이음매의 옆면에 걸리면 안 된다
	for (const Shape& shape : { Shape::MakeBox(Vector3(0.3f, 0.3f, 0.3f)), Shape::MakeSphere(0.3f), Shape::MakeCapsule(0.3f, 0.3f),
		Shape::MakeBox(Vector3(0.05f, 0.05f, 0.05f)), Shape::MakeSphere(0.01f) })
	{
		World world(AlwaysAwake());
		for (int i = 0; i < 80; ++i)
		{
			ShapeDesc tile;
			tile.shape = Shape::MakeBox(Vector3(0.5f, 0.5f, 2.0f));
			tile.friction = 0.0f;
			(void)AddBody(world, BodyType::Static, tile, Pose{ Vector3(i * 1.0f, -0.5f, 0.0f), Quaternion() });
		}
		ShapeDesc desc;
		desc.shape = shape;
		desc.friction = 0.0f;
		const BodyId id = AddBody(world, BodyType::Dynamic, desc, Pose{ Vector3(1.0f, GetSupport(shape, Vector3(0.0f, 1.0f, 0.0f)).y, 0.0f), Quaternion() });
		for (int i = 0; i < 30; ++i)
			world.Step(DeltaTime);
		world.SetLinearVelocity(id, Vector3(40.0f, 0.0f, 0.0f));
		const Float32 start = world.GetPosition(id).x;
		for (int i = 0; i < 90; ++i)
			world.Step(DeltaTime);
		std::printf("    went %g of 60 m at %g m/s\n", world.GetPosition(id).x - start, world.GetLinearVelocity(id).x);
		CHECK(IsNear(world.GetPosition(id).x - start, 60.0f, 0.5f));
		CHECK(IsNear(world.GetLinearVelocity(id).x, 40.0f, 0.1f));
	}
}

TEST(Continuous, WedgedBodiesDoNotSpeedUp)
{
	// 크기가 제각각인 모양을 겹쳐서 쏟는다. 깊이 끼인 것을 붙잡기만 하면 속도가 끝없이 쌓인다
	std::mt19937 random(4);
	World world(AlwaysAwake());
	ShapeDesc floor;
	floor.shape = Shape::MakeBox(Vector3(50.0f, 1.0f, 50.0f));
	(void)AddBody(world, BodyType::Static, floor, Pose{ Vector3(0.0f, -1.0f, 0.0f), Quaternion() });
	DreamTL::Array<BodyId> bodies;
	for (int i = 0; i < 200; ++i)
	{
		ShapeDesc shape;
		shape.shape = RandomShape(random, i % 2 == 0 ? ShapeType::Box : ShapeType::Hull);
		bodies.Add(AddBody(world, BodyType::Dynamic, shape, Pose{ Vector3((i % 7) * 2.0f, 2.0f + (i / 49) * 2.0f, (i / 7 % 7) * 2.0f), Quaternion() }));
	}
	for (int i = 0; i < 400; ++i)
		world.Step(DeltaTime);
	Float32 fastest = 0.0f;
	for (const BodyId id : bodies)
		fastest = std::fmax(fastest, world.GetLinearVelocity(id).Length());
	std::printf("    fastest %g m/s\n", fastest);
	CHECK(fastest < 10.0f);
}

TEST(Continuous, OnlyBulletHitsMovingBodies)
{
	for (const bool isBullet : { true, false })
	{
		World world(NoGravity());
		ShapeDesc plate;
		plate.shape = Shape::MakeBox(Vector3(0.01f, 1.0f, 1.0f));
		const BodyId target = AddBody(world, BodyType::Dynamic, plate, Pose{ Vector3(4.0f, 0.0f, 0.0f), Quaternion() });
		ShapeDesc ball;
		ball.shape = Shape::MakeSphere(0.05f);
		const BodyId id = AddBody(world, BodyType::Dynamic, ball, Pose(), isBullet);
		world.SetLinearVelocity(id, Vector3(200.0f, 0.0f, 0.0f));
		for (int i = 0; i < 10; ++i)
			world.Step(DeltaTime);
		CHECK((world.GetLinearVelocity(target).x > 0.1f) == isBullet);
		CHECK((world.GetPosition(id).x < world.GetPosition(target).x) == isBullet);
	}
}

TEST(Continuous, BulletsPassEachOther)
{
	World world(NoGravity());
	ShapeDesc ball;
	ball.shape = Shape::MakeSphere(0.05f);
	const BodyId a = AddBody(world, BodyType::Dynamic, ball, Pose(), true);
	const BodyId b = AddBody(world, BodyType::Dynamic, ball, Pose{ Vector3(6.0f, 0.0f, 0.0f), Quaternion() }, true);
	world.SetLinearVelocity(a, Vector3(120.0f, 0.0f, 0.0f));
	world.SetLinearVelocity(b, Vector3(-120.0f, 0.0f, 0.0f));
	world.Step(DeltaTime);
	world.Step(DeltaTime);
	CHECK(IsNear(world.GetPosition(a).x, 4.0f, 0.01f));
	CHECK(IsNear(world.GetPosition(b).x, 2.0f, 0.01f));
}

TEST(Continuous, FastBallBouncesBack)
{
	World world(NoGravity());
	ShapeDesc wall;
	wall.shape = Shape::MakeBox(Vector3(0.01f, 5.0f, 5.0f));
	(void)AddBody(world, BodyType::Static, wall, Pose{ Vector3(7.0f, 0.0f, 0.0f), Quaternion() });
	ShapeDesc ball;
	ball.shape = Shape::MakeSphere(0.1f);
	ball.restitution = 1.0f;
	const BodyId id = AddBody(world, BodyType::Dynamic, ball, Pose());
	world.SetLinearVelocity(id, Vector3(100.0f, 0.0f, 0.0f));
	Float32 approach = 0.0f;
	for (int i = 0; i < 10; ++i)
	{
		world.Step(DeltaTime);
		CHECK(world.GetPosition(id).x < 6.9f);         // 벽 앞에서 선다
		for (const ContactEvent& event : world.GetContactEvents())
			approach = std::fmax(approach, event.approachSpeed);
	}
	CHECK(IsNear(world.GetLinearVelocity(id).x, -100.0f, 0.5f));
	CHECK(IsNear(approach, 100.0f, 0.5f));
}

TEST(Continuous, FilteredAndJoinedBodiesPass)
{
	for (int way = 0; way < 3; ++way)
	{
		World world(NoGravity());
		ShapeDesc wall;
		wall.shape = Shape::MakeBox(Vector3(0.01f, 5.0f, 5.0f));
		wall.isSensor = way == 1;
		const BodyId wallId = AddBody(world, BodyType::Static, wall, Pose{ Vector3(4.0f, 0.0f, 0.0f), Quaternion() });
		ShapeDesc ball;
		ball.shape = Shape::MakeSphere(0.1f);
		ball.maskBits = way == 0 ? 2u : ~0u;
		const BodyId id = AddBody(world, BodyType::Dynamic, ball, Pose());
		if (way == 2)
			(void)world.CreateJoint(JointDesc{ .type = JointType::Ball, .bodyA = wallId, .bodyB = id, .frequency = 0.01f });
		world.SetLinearVelocity(id, Vector3(300.0f, 0.0f, 0.0f));
		world.Step(DeltaTime);
		CHECK(IsNear(world.GetPosition(id).x, 5.0f, 0.05f));
	}
}
