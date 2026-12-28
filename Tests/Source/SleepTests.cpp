#include <functional>

#include "Collide.h"
#include "RandomShapes.h"
#include "TestFramework.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;
	const Vector3 HalfBox(0.5f, 0.5f, 0.5f);

	BodyId AddBody(World& _world, BodyType _type, const Shape& _shape, const Vector3& _position, bool _allowSleep = true)
	{
		BodyDesc body;
		body.type = _type;
		body.position = _position;
		body.allowSleep = _allowSleep;
		const BodyId id = _world.CreateBody(body);
		ShapeDesc shape;
		shape.shape = _shape;
		(void)_world.AddShape(id, shape);
		return id;
	}

	BodyId AddBox(World& _world, const Vector3& _position)
	{
		return AddBody(_world, BodyType::Dynamic, Shape::MakeBox(HalfBox), _position);
	}

	BodyId AddFloor(World& _world)
	{
		return AddBody(_world, BodyType::Static, Shape::MakeBox(Vector3(50.0f, 1.0f, 50.0f)), Vector3(0.0f, -1.0f, 0.0f));
	}

	void StepSeconds(World& _world, Float32 _seconds)
	{
		const int count = static_cast<int>(_seconds / DeltaTime + 0.5f);
		for (int i = 0; i < count; ++i)
			_world.Step(DeltaTime);
	}

	// 모두 잠들 때까지 걸린 시간. _limit 안에 잠들지 않으면 _limit
	Float32 StepUntilAsleep(World& _world, Float32 _limit)
	{
		Float32 time = 0.0f;
		for (; time < _limit && _world.GetAwakeBodyCount() > 0; time += DeltaTime)
			_world.Step(DeltaTime);
		return time;
	}
}

TEST(Sleep, TowerSleepsWakesAndSleepsAgain)
{
	World world;
	(void)AddFloor(world);
	BodyId boxes[10];
	for (int i = 0; i < 10; ++i)
		boxes[i] = AddBox(world, Vector3(0.0f, 0.5f + i, 0.0f));
	const Float32 first = StepUntilAsleep(world, 10.0f);
	CHECK(first < 2.0f);

	// 잠든 동안에는 조금도 움직이지 않는다
	Vector3 positions[10];
	for (int i = 0; i < 10; ++i)
		positions[i] = world.GetPosition(boxes[i]);
	StepSeconds(world, 5.0f);
	for (int i = 0; i < 10; ++i)
	{
		CHECK(!world.IsAwake(boxes[i]));
		CHECK(world.GetPosition(boxes[i]) == positions[i]);
		CHECK(world.GetLinearVelocity(boxes[i]) == Vector3());
	}

	// 맨 위에 떨어뜨린 것이 닿는 순간 맨 아래까지 깬다
	const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.3f, 0.3f, 0.3f)), Vector3(0.0f, 11.5f, 0.0f));
	world.Step(DeltaTime);
	CHECK(world.IsAwake(ball));
	CHECK(world.GetAwakeBodyCount() == 1);
	for (int i = 0; i < 120 && !world.IsAwake(boxes[9]); ++i)
		world.Step(DeltaTime);
	CHECK(world.GetAwakeBodyCount() == 11);
	const Float32 second = StepUntilAsleep(world, 20.0f);
	std::printf("    asleep after %g s, again after %g s\n", first, second);
	CHECK(second < 5.0f);
	CHECK(IsNear(world.GetPosition(ball).y, 10.3f, 0.05f));
}

TEST(Sleep, CrookedTowersSleepToo)
{
	std::mt19937 random(2);
	Float32 slowest = 0.0f;
	for (int run = 0; run < 10; ++run)
	{
		World world;
		(void)AddFloor(world);
		for (int i = 0; i < 10; ++i)
			(void)AddBox(world, Vector3(RandomRange(random, -0.02f, 0.02f), 0.5f + i, RandomRange(random, -0.02f, 0.02f)));
		slowest = std::fmax(slowest, StepUntilAsleep(world, 10.0f));
	}
	std::printf("    slowest %g s\n", slowest);
	CHECK(slowest < 2.0f);
}

TEST(Sleep, ScatteredBoxesAllSleep)
{
	std::mt19937 random(4);
	World world;
	(void)AddFloor(world);
	for (int i = 0; i < 200; ++i)
	{
		const BodyId id = AddBody(world, BodyType::Dynamic, Shape::MakeBox(RandomVector(random, 0.25f, 0.6f)), Vector3());
		world.SetTransform(id, Vector3((i % 7) * 1.2f, 2.0f + (i / 49) * 2.2f, (i / 7 % 7) * 1.2f), RandomRotation(random));
	}
	std::printf("    asleep after %g s\n", StepUntilAsleep(world, 30.0f));
	CHECK(world.GetAwakeBodyCount() == 0);
	world.Step(DeltaTime);
	CHECK(world.GetAwakeBodyCount() == 0);
}

TEST(Sleep, WakingDoesNotShakeTower)
{
	// 접촉과 충격량을 그대로 두고 자므로 깨는 순간에도 이미 풀려 있다
	World world;
	(void)AddFloor(world);
	BodyId boxes[10];
	for (int i = 0; i < 10; ++i)
		boxes[i] = AddBox(world, Vector3(0.0f, 0.5f + i, 0.0f));
	REQUIRE(StepUntilAsleep(world, 10.0f) < 10.0f);
	const Vector3 top = world.GetPosition(boxes[9]);
	world.WakeUp(boxes[4]);
	CHECK(world.GetAwakeBodyCount() == 10);
	Float32 fastest = 0.0f;
	for (int i = 0; i < 20; ++i)
	{
		world.Step(DeltaTime);
		for (const BodyId box : boxes)
			fastest = std::fmax(fastest, world.GetLinearVelocity(box).Length());
	}
	std::printf("    fastest %g m/s\n", fastest);
	CHECK(fastest < 0.04f);
	CHECK(IsNear(world.GetPosition(boxes[9]), top, 0.01f));
}

TEST(Sleep, HitTowerFallsAsIfItWereAwake)
{
	// 잠든 탑을 쳤을 때와 깨어 있던 탑을 쳤을 때가 거의 같다
	Vector3 positions[2][5];
	for (int run = 0; run < 2; ++run)
	{
		World world(run == 0 ? WorldDesc() : AlwaysAwake());
		(void)AddFloor(world);
		BodyId boxes[5];
		for (int i = 0; i < 5; ++i)
			boxes[i] = AddBox(world, Vector3(0.0f, 0.5f + i, 0.0f));
		StepSeconds(world, 3.0f);
		CHECK((world.GetAwakeBodyCount() == 0) == (run == 0));
		const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.4f), Vector3(-3.0f, 2.5f, 0.0f));
		world.SetLinearVelocity(ball, Vector3(12.0f, 0.0f, 0.0f));
		StepSeconds(world, 0.6f);
		CHECK(world.GetAwakeBodyCount() == 6);
		for (int i = 0; i < 5; ++i)
			positions[run][i] = world.GetPosition(boxes[i]);
	}
	Float32 worst = 0.0f;
	for (int i = 0; i < 5; ++i)
		worst = std::fmax(worst, Vector3::Distance(positions[0][i], positions[1][i]));
	std::printf("    difference %g m, hit box moved to x %g\n", worst, positions[0][2].x);
	CHECK(positions[0][2].x > 0.1f);
	CHECK(worst < 0.01f);
}

// 받치던 것이 어떤 식으로 사라져도 위의 잠든 박스는 떨어진다
TEST(Sleep, LosingSupportWakes)
{
	for (const BodyType type : { BodyType::Static, BodyType::Kinematic, BodyType::Dynamic })
	{
		for (int way = 0; way < 4; ++way)
		{
			World world;
			(void)AddFloor(world);
			BodyDesc desc;
			desc.type = type;
			desc.position = Vector3(0.0f, 0.5f, 0.0f);
			const BodyId support = world.CreateBody(desc);
			ShapeDesc shape;
			shape.shape = Shape::MakeBox(HalfBox);
			const ShapeId supportShape = world.AddShape(support, shape);
			const BodyId box = AddBox(world, Vector3(0.0f, 1.5f, 0.0f));
			const BodyId top = AddBox(world, Vector3(0.0f, 2.5f, 0.0f));
			StepSeconds(world, 3.0f);
			CHECK(world.GetAwakeBodyCount() == 0);

			switch (way)
			{
			case 0:  world.DestroyBody(support); break;
			case 1:  world.RemoveShape(supportShape); break;
			case 2:  world.SetTransform(support, Vector3(30.0f, 0.5f, 0.0f), Quaternion()); break;      // 상자도 겹치지 않는 먼 곳으로
			default: world.SetTransform(support, Vector3(1.05f, 0.5f, 0.0f), Quaternion()); break;      // 바로 옆으로
			}
			StepSeconds(world, 2.0f);
			CHECK(IsNear(world.GetPosition(box).y, 0.5f, 0.02f));
			CHECK(IsNear(world.GetPosition(top).y, 1.5f, 0.02f));
		}
	}
}

TEST(Sleep, IslandSleepsTogether)
{
	// 하나라도 못 자면 닿은 것은 모두 깨어 있다. 같은 바닥에 있어도 떨어져 있으면 상관없다
	for (int sleepless = 0; sleepless < 3; ++sleepless)
	{
		World world;
		(void)AddFloor(world);
		for (int i = 0; i < 3; ++i)
			(void)AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.5f + i, 0.0f), i != sleepless);
		const BodyId alone = AddBox(world, Vector3(5.0f, 0.5f, 0.0f));
		StepSeconds(world, 3.0f);
		CHECK(!world.IsAwake(alone));
		CHECK(world.GetAwakeBodyCount() == 3);
	}

	// 하나를 깨워도 따로 잠든 묶음은 그대로다
	World pairs;
	(void)AddFloor(pairs);
	BodyId boxes[6];
	for (int i = 0; i < 6; ++i)
		boxes[i] = AddBox(pairs, Vector3((i / 2) * 3.0f, 0.5f + i % 2, 0.0f));
	StepSeconds(pairs, 3.0f);
	CHECK(pairs.GetAwakeBodyCount() == 0);
	pairs.WakeUp(boxes[3]);
	pairs.Step(DeltaTime);
	for (int i = 0; i < 6; ++i)
		CHECK(pairs.IsAwake(boxes[i]) == (i / 2 == 1));
}

TEST(Sleep, EveryChangeWakes)
{
	JointId hinge;
	BodyId box, other, anchor;
	ShapeId shape;
	const std::function<void(World&)> changes[] = {
		[&](World& _world) { _world.ApplyForce(box, Vector3(1.0f, 0.0f, 0.0f)); },
		[&](World& _world) { _world.ApplyForceAt(box, Vector3(1.0f, 0.0f, 0.0f), Vector3()); },
		[&](World& _world) { _world.ApplyTorque(box, Vector3(1.0f, 0.0f, 0.0f)); },
		[&](World& _world) { _world.ApplyImpulse(box, Vector3(1.0f, 0.0f, 0.0f)); },
		[&](World& _world) { _world.ApplyImpulseAt(box, Vector3(1.0f, 0.0f, 0.0f), Vector3()); },
		[&](World& _world) { _world.ApplyAngularImpulse(box, Vector3(1.0f, 0.0f, 0.0f)); },
		[&](World& _world) { _world.SetLinearVelocity(box, Vector3(0.0f, 1.0f, 0.0f)); },
		[&](World& _world) { _world.SetAngularVelocity(box, Vector3(0.0f, 1.0f, 0.0f)); },
		[&](World& _world) { _world.SetTransform(box, Vector3(0.0f, 3.0f, 0.0f), Quaternion()); },
		[&](World& _world) { _world.SetMassData(box, _world.GetMassData(other)); },
		[&](World& _world) { (void)_world.AddShape(box, ShapeDesc{ Shape::MakeSphere(0.1f) }); },
		[&](World& _world) { (void)_world.RemoveShape(shape); },
		[&](World& _world) { _world.SetHingeMotor(hinge, 1.0f, 10.0f); },
		[&](World& _world) { (void)_world.DestroyJoint(hinge); },
		[&](World& _world) { (void)_world.CreateJoint(JointDesc{ .type = JointType::Ball, .bodyA = box, .bodyB = anchor }); },
		[&](World& _world) { _world.DestroyBody(other); },          // 조인트로 이은 상대
		[&](World& _world) { _world.SetLinearVelocity(anchor, Vector3(0.0f, 1.0f, 0.0f)); _world.Step(DeltaTime); },
		[&](World& _world) { _world.SetTransform(anchor, Vector3(0.0f, 0.1f, 0.0f), Quaternion()); _world.Step(DeltaTime); },
	};
	int index = 0;
	for (const auto& change : changes)
	{
		WorldDesc desc;
		desc.gravity = Vector3();
		World world(desc);
		BodyDesc anchorDesc;
		anchorDesc.type = BodyType::Kinematic;
		anchor = world.CreateBody(anchorDesc);
		BodyDesc boxDesc;
		boxDesc.position = Vector3(1.0f, 0.0f, 0.0f);
		box = world.CreateBody(boxDesc);
		shape = world.AddShape(box, ShapeDesc{ Shape::MakeBox(HalfBox) });
		boxDesc.position = Vector3(2.5f, 0.0f, 0.0f);
		other = world.CreateBody(boxDesc);
		(void)world.AddShape(other, ShapeDesc{ Shape::MakeBox(HalfBox) });
		hinge = world.CreateJoint(JointDesc{ .type = JointType::Hinge, .bodyA = box, .bodyB = other, .anchor = Vector3(1.75f, 0.0f, 0.0f) });
		(void)world.CreateJoint(JointDesc{ .type = JointType::Ball, .bodyA = anchor, .bodyB = other });
		StepSeconds(world, 1.0f);
		CHECK(world.GetAwakeBodyCount() == 0);
		change(world);
		if (!world.IsAwake(box))
			std::printf("    change %d does not wake\n", index);
		CHECK(world.IsAwake(box));
		++index;
	}
}

TEST(Sleep, HingeToStaticWakes)
{
	// 어느 쪽이 Static이어도 깨운다
	for (const bool isFlipped : { false, true })
	{
		for (int way = 0; way < 3; ++way)
		{
			WorldDesc desc;
			desc.gravity = Vector3();
			World world(desc);
			const BodyId wall = AddBody(world, BodyType::Static, Shape::MakeBox(HalfBox), Vector3());
			const BodyId door = AddBox(world, Vector3(1.1f, 0.0f, 0.0f));
			JointDesc joint{ .type = JointType::Hinge, .bodyA = isFlipped ? door : wall, .bodyB = isFlipped ? wall : door };
			const JointId id = world.CreateJoint(joint);
			StepSeconds(world, 1.0f);
			CHECK(!world.IsAwake(door));
			switch (way)
			{
			case 0:  world.SetHingeMotor(id, 1.0f, 100.0f); break;
			case 1:  world.DestroyJoint(id); break;
			default: (void)world.CreateJoint(joint); break;
			}
			CHECK(world.IsAwake(door));
		}
	}
}

TEST(Sleep, DoesNotSleepWhileComingBack)
{
	// 멀리 떼어 놓은 조인트가 천천히 돌아온다. 되돌리는 움직임은 속도에 남지 않지만 다 돌아올 때까지 잠들면 안 된다
	WorldDesc desc;
	desc.gravity = Vector3();
	World world(desc);
	const BodyId anchor = AddBody(world, BodyType::Static, Shape::MakeSphere(0.1f), Vector3());
	const BodyId box = AddBox(world, Vector3());
	(void)world.CreateJoint(JointDesc{ .type = JointType::Ball, .bodyA = anchor, .bodyB = box });
	world.SetTransform(box, Vector3(10.0f, 0.0f, 0.0f), Quaternion());
	CHECK(StepUntilAsleep(world, 60.0f) < 60.0f);
	CHECK(world.GetPosition(box).Length() < 0.02f);
}

TEST(Sleep, PlatformThatJustStoppedWakes)
{
	// 마지막 한 Step에 박스 속으로 들어와서 멈췄다. 지금 속도가 0이어도 움직인 것으로 본다
	WorldDesc desc;
	desc.gravity = Vector3();
	World world(desc);
	const BodyId box = AddBox(world, Vector3());
	const BodyId platform = AddBody(world, BodyType::Kinematic, Shape::MakeBox(HalfBox), Vector3(-1.2f, 0.0f, 0.0f));
	StepSeconds(world, 1.0f);
	CHECK(!world.IsAwake(box));
	world.SetLinearVelocity(platform, Vector3(18.0f, 0.0f, 0.0f));
	world.Step(DeltaTime);
	CHECK(!world.IsAwake(box));
	world.SetLinearVelocity(platform, Vector3());
	world.Step(DeltaTime);
	CHECK(world.IsAwake(box));
}

TEST(Sleep, MovingPlatformKeepsRiderAwake)
{
	World world;
	const BodyId platform = AddBody(world, BodyType::Kinematic, Shape::MakeBox(Vector3(5.0f, 0.5f, 5.0f)), Vector3(0.0f, -0.5f, 0.0f));
	const BodyId box = AddBox(world, Vector3(0.0f, 0.5f, 0.0f));
	StepSeconds(world, 2.0f);
	CHECK(!world.IsAwake(box));

	// 잠들 만큼 느리게 움직여도 함께 간다
	world.SetLinearVelocity(platform, Vector3(0.0f, 0.03f, 0.0f));
	StepSeconds(world, 10.0f);
	CHECK(world.IsAwake(box));
	CHECK(IsNear(world.GetPosition(box).y, 0.8f, 0.01f));

	// 내려가도 두고 가지 않는다
	world.SetLinearVelocity(platform, Vector3());
	StepSeconds(world, 2.0f);
	CHECK(!world.IsAwake(box));
	world.SetLinearVelocity(platform, Vector3(0.0f, -0.5f, 0.0f));
	StepSeconds(world, 1.0f);
	CHECK(IsNear(world.GetPosition(box).y, 0.3f, 0.01f));
}

TEST(Sleep, NewStaticShapeWakesWhatItTouches)
{
	World world;
	const BodyId floor = AddFloor(world);
	const BodyId box = AddBox(world, Vector3(0.0f, 0.5f, 0.0f));
	const BodyId far = AddBox(world, Vector3(9.0f, 0.5f, 0.0f));
	StepSeconds(world, 2.0f);
	CHECK(world.GetAwakeBodyCount() == 0);
	ShapeDesc bump;
	bump.shape = Shape::MakeBox(Vector3(0.5f, 0.3f, 0.5f));
	bump.localPose.position = Vector3(0.8f, 1.0f, 0.0f);
	(void)world.AddShape(floor, bump);
	world.Step(DeltaTime);
	CHECK(world.IsAwake(box));
	StepSeconds(world, 3.0f);
	CHECK(world.GetPosition(box).x < -0.15f);       // 겹친 만큼 밀려났다
	CHECK(IsNear(world.GetPosition(far), Vector3(9.0f, 0.5f, 0.0f), 0.01f));
}

// 아무 일이나 시켜도 이어진 것끼리는 함께 자고 깨고, 잠든 것 사이의 접촉이 빠지지 않는다
TEST(Sleep, RandomChangesKeepIslandsTogether)
{
	std::mt19937 random(5);
	World world;
	const BodyId floor = AddFloor(world);
	DreamTL::Array<BodyId> bodies;
	UInt32 asleep = 0, checkedPairs = 0;
	for (int step = 0; step < 1500; ++step)
	{
		if (step % 25 == 0 && bodies.Size() < 40)
			bodies.Add(AddBody(world, BodyType::Dynamic, RandomShape(random, random() % 2 == 0 ? ShapeType::Box : ShapeType::Hull),
				RandomVector(random, -4.0f, 4.0f) + Vector3(0.0f, 6.0f, 0.0f)));
		if (step % 90 == 89)
		{
			const UInt32 index = random() % bodies.Size();
			switch (random() % 4)
			{
			case 0:  world.DestroyBody(bodies[index]); bodies.RemoveAt(index); break;
			case 1:  world.ApplyImpulse(bodies[index], Vector3(0.0f, world.GetMassData(bodies[index]).mass * 3.0f, 0.0f)); break;
			case 2:  world.SetTransform(bodies[index], Vector3(0.0f, 5.0f, 0.0f), Quaternion()); break;
			default: world.WakeUp(bodies[index]); break;
			}
		}
		world.Step(DeltaTime);

		for (const Contact& contact : world.GetContacts())
		{
			const BodyId a = world.GetBody(contact.shapeA);
			const BodyId b = world.GetBody(contact.shapeB);
			CHECK(a == floor || b == floor || world.IsAwake(a) == world.IsAwake(b));
		}
		asleep += static_cast<UInt32>(bodies.Size()) - world.GetAwakeBodyCount();
	}

	// 하나도 떠 있지 않다. 다 잠든 뒤에 깨워도 거의 움직이지 않는다
	StepSeconds(world, 30.0f);
	DreamTL::Array<Vector3> positions;
	for (const BodyId id : bodies)
	{
		positions.Add(world.GetPosition(id));
		if (!world.IsAwake(id))
			++checkedPairs;
	}
	for (const BodyId id : bodies)
		world.WakeUp(id);
	StepSeconds(world, 0.3f);
	Float32 worst = 0.0f;
	for (UInt32 i = 0; i < bodies.Size(); ++i)
		worst = std::fmax(worst, Vector3::Distance(world.GetPosition(bodies[i]), positions[i]));
	std::printf("    %u of %u asleep at the end, moved %g m when woken\n", checkedPairs, static_cast<UInt32>(bodies.Size()), worst);
	CHECK(asleep > 1000);
	CHECK(checkedPairs * 10 >= bodies.Size() * 8);
	CHECK(worst < 0.05f);
}
