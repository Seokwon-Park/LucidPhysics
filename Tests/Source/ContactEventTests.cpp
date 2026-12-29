#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;

	struct Added
	{
		BodyId body;
		ShapeId shape;
	};

	Added Add(World& _world, BodyType _type, const Vector3& _position, const ShapeDesc& _shape)
	{
		BodyDesc desc;
		desc.type = _type;
		desc.position = _position;
		Added result;
		result.body = _world.CreateBody(desc);
		result.shape = _world.AddShape(result.body, _shape);
		return result;
	}

	ShapeDesc MakeBox(const Vector3& _halfExtents)
	{
		ShapeDesc desc;
		desc.shape = Shape::MakeBox(_halfExtents);
		return desc;
	}

	ShapeDesc MakeBall(Float32 _restitution = 0.0f)
	{
		ShapeDesc desc;
		desc.shape = Shape::MakeSphere(0.5f);
		desc.restitution = _restitution;
		return desc;
	}

	Added AddFloor(World& _world)
	{
		return Add(_world, BodyType::Static, Vector3(0.0f, -1.0f, 0.0f), MakeBox(Vector3(20.0f, 1.0f, 20.0f)));
	}

	DreamTL::Array<ContactEvent> CollectEvents(World& _world, int _steps)
	{
		DreamTL::Array<ContactEvent> events;
		for (int i = 0; i < _steps; ++i)
		{
			_world.Step(DeltaTime);
			for (const ContactEvent& event : _world.GetContactEvents())
				events.Add(event);
		}
		return events;
	}
}

TEST(ContactEvent, LandingBeginsOnce)
{
	World world;
	const Added floor = AddFloor(world);
	const Added ball = Add(world, BodyType::Dynamic, Vector3(0.0f, 5.5f, 0.0f), MakeBall());
	auto events = CollectEvents(world, 300);            // 멈춰서 잠들 때까지
	CHECK(world.GetAwakeBodyCount() == 0);
	REQUIRE(events.Size() == 1);
	CHECK(events[0].type == ContactEventType::Begin);
	CHECK(events[0].shapeA == floor.shape && events[0].bodyA == floor.body);
	CHECK(events[0].shapeB == ball.shape && events[0].bodyB == ball.body);
	CHECK(IsNear(events[0].approachSpeed, std::sqrt(2.0f * 9.81f * 5.0f), 0.3f));
	REQUIRE(world.GetContacts().Size() == 1);
	CHECK(world.GetContacts()[0].isTouching);
	CHECK(world.GetContacts()[0].approachSpeed == events[0].approachSpeed);

	world.SetLinearVelocity(ball.body, Vector3(0.0f, 5.0f, 0.0f));
	events = CollectEvents(world, 20);
	REQUIRE(events.Size() == 1);
	CHECK(events[0].type == ContactEventType::End);
	CHECK(events[0].bodyB == ball.body);
}

TEST(ContactEvent, BounceBeginsAndEndsEachTime)
{
	World world;
	(void)AddFloor(world);
	(void)Add(world, BodyType::Dynamic, Vector3(0.0f, 2.5f, 0.0f), MakeBall(1.0f));
	const auto events = CollectEvents(world, 300);
	CHECK(events.Size() >= 7);
	for (UInt32 i = 0; i < events.Size(); ++i)
		CHECK(events[i].type == (i % 2 == 0 ? ContactEventType::Begin : ContactEventType::End));
}

TEST(ContactEvent, NearMissIsNotTouch)
{
	WorldDesc desc;
	desc.gravity = Vector3();
	World world(desc);
	(void)AddFloor(world);
	const Added ball = Add(world, BodyType::Dynamic, Vector3(-3.0f, 0.51f, 0.0f), MakeBall());
	world.SetLinearVelocity(ball.body, Vector3(4.0f, 0.0f, 0.0f));
	CHECK(CollectEvents(world, 60).IsEmpty());
	REQUIRE(world.GetContacts().Size() == 1);
	CHECK(!world.GetContacts()[0].isTouching);

	// 닿은 적이 없으므로 떠날 때도 조용하다
	world.SetTransform(ball.body, Vector3(0.0f, 5.0f, 0.0f), Quaternion());
	CHECK(CollectEvents(world, 5).IsEmpty());
	CHECK(world.GetContacts().IsEmpty());
}

TEST(ContactEvent, TeleportEnds)
{
	World world;
	(void)AddFloor(world);
	const Added ball = Add(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f), MakeBall());
	(void)CollectEvents(world, 10);
	world.SetTransform(ball.body, Vector3(0.0f, 100.0f, 0.0f), Quaternion());
	const auto events = CollectEvents(world, 1);
	REQUIRE(events.Size() == 1);
	CHECK(events[0].type == ContactEventType::End);
}

TEST(ContactEvent, SensorUsesShapeNotBox)
{
	WorldDesc desc;
	desc.gravity = Vector3();
	World world(desc);
	ShapeDesc sensor = MakeBall();
	sensor.isSensor = true;
	(void)Add(world, BodyType::Static, Vector3(), sensor);
	const Added ball = Add(world, BodyType::Dynamic, Vector3(0.75f, 0.75f, 0.0f), MakeBall());      // 상자는 겹치고 구는 떨어져 있다
	CHECK(CollectEvents(world, 5).IsEmpty());
	world.SetTransform(ball.body, Vector3(0.7f, 0.7f, 0.0f), Quaternion());
	CHECK(CollectEvents(world, 5).Size() == 1);
}

TEST(ContactEvent, DestroyingEndsInNextStep)
{
	for (int way = 0; way < 3; ++way)
	{
		World world;
		const Added floor = AddFloor(world);
		ShapeDesc sensor = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
		sensor.isSensor = true;
		(void)Add(world, BodyType::Static, Vector3(), sensor);
		const Added ball = Add(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f), MakeBall());
		(void)CollectEvents(world, 10);
		const auto count = world.GetContactEvents().Size();
		if (way == 0)
			world.DestroyBody(ball.body);
		else if (way == 1)
			world.RemoveShape(ball.shape);
		else
			(void)world.CreateJoint(JointDesc{ .type = JointType::Ball, .bodyA = floor.body, .bodyB = ball.body });
		CHECK(world.GetContactEvents().Size() == count);        // 읽는 동안 지워도 목록은 그대로다

		const auto events = CollectEvents(world, 3);
		REQUIRE(events.Size() == (way == 2 ? 1u : 2u));
		CHECK(events[0].type == ContactEventType::End);
		CHECK(events[0].bodyA == floor.body && events[0].bodyB == ball.body);
		CHECK(events[0].shapeB == ball.shape);
		if (way < 2)
			CHECK(events[1].type == ContactEventType::SensorEnd);
	}
}

TEST(ContactEvent, SensorSeesButDoesNotPush)
{
	for (const bool isSensorFirst : { true, false })
	{
		World world;
		ShapeDesc sensorShape = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
		sensorShape.isSensor = true;
		Added sensor, ball;
		if (isSensorFirst)
			sensor = Add(world, BodyType::Static, Vector3(), sensorShape);
		ball = Add(world, BodyType::Dynamic, Vector3(0.0f, 3.0f, 0.0f), MakeBall());
		if (!isSensorFirst)
			sensor = Add(world, BodyType::Static, Vector3(), sensorShape);
		Float32 enter = 0.0f, leave = 0.0f;
		UInt32 count = 0;
		for (int i = 0; i < 90; ++i)
		{
			const Float32 before = world.GetPosition(ball.body).y;          // 겹침은 Step이 시작할 때의 자세에서 본다
			world.Step(DeltaTime);
			for (const ContactEvent& event : world.GetContactEvents())
			{
				CHECK(event.shapeA == sensor.shape && event.shapeB == ball.shape && event.bodyB == ball.body);
				(event.type == ContactEventType::SensorBegin ? enter : leave) = before;
				++count;
			}
		}
		CHECK(count == 2);
		CHECK(enter < 1.5f && enter > 1.3f);
		CHECK(leave < -1.5f && leave > -1.75f);
		CHECK(world.GetContacts().IsEmpty());
		CHECK(IsNear(world.GetLinearVelocity(ball.body).y, -9.81f * 1.5f, 0.01f));
	}
}

TEST(ContactEvent, SensorKeepsSleepingBody)
{
	// 센서 안에서 잠들어도 나간 것이 아니다. 센서는 자는 것을 깨우지 않는다
	World world;
	(void)AddFloor(world);
	ShapeDesc sensorShape = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
	sensorShape.isSensor = true;
	const Added sensor = Add(world, BodyType::Kinematic, Vector3(0.0f, 0.5f, 0.0f), sensorShape);
	const Added ball = Add(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f), MakeBall());
	auto events = CollectEvents(world, 120);
	CHECK(!world.IsAwake(ball.body));
	CHECK(events.Size() == 3);              // 공이 바닥과 Begin, 공과 바닥이 센서와 SensorBegin

	world.SetLinearVelocity(sensor.body, Vector3(2.0f, 0.0f, 0.0f));
	events = CollectEvents(world, 120);
	REQUIRE(events.Size() == 1);
	CHECK(events[0].type == ContactEventType::SensorEnd);
	CHECK(!world.IsAwake(ball.body));
}

TEST(ContactEvent, SensorHasNoMassAndIgnoresSensors)
{
	World world;
	const Added ball = Add(world, BodyType::Dynamic, Vector3(), MakeBall());
	const Float32 mass = world.GetMassData(ball.body).mass;
	ShapeDesc sensor = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
	sensor.isSensor = true;
	sensor.localPose.position = Vector3(1.0f, 0.0f, 0.0f);
	(void)world.AddShape(ball.body, sensor);
	CHECK(IsNear(world.GetMassData(ball.body).mass, mass, mass * 1e-5f));
	CHECK(IsNear(world.GetCenterOfMass(ball.body), Vector3()));
	(void)Add(world, BodyType::Static, Vector3(0.8f, 0.0f, 0.0f), sensor);
	CHECK(CollectEvents(world, 5).IsEmpty());
}

TEST(ContactEvent, FilterDecidesWhoCollides)
{
	// 서로의 maskBits에 상대가 있어야 한다. 한쪽만 허락하면 지나간다
	const struct { UInt32 category, mask; bool lands; } cases[] = {
		{ 1, ~0u, true }, { 2, ~0u, false }, { 1, 4, true }, { 1, 2, false }, { 3, 6, true } };
	for (const auto& [category, mask, lands] : cases)
	{
		World world;
		ShapeDesc floor = MakeBox(Vector3(20.0f, 1.0f, 20.0f));
		floor.categoryBits = 4;
		floor.maskBits = 1;
		(void)Add(world, BodyType::Static, Vector3(0.0f, -1.0f, 0.0f), floor);
		ShapeDesc shape = MakeBall();
		shape.categoryBits = category;
		shape.maskBits = mask;
		const Added ball = Add(world, BodyType::Dynamic, Vector3(0.0f, 1.0f, 0.0f), shape);
		CHECK(CollectEvents(world, 120).Size() == (lands ? 1u : 0u));
		CHECK((world.GetPosition(ball.body).y > 0.4f) == lands);
	}
}

TEST(ContactEvent, SensorPairsByBodyType)
{
	// 센서가 붙은 바디와 들어오는 바디. 둘 다 Static일 때만 모른다
	for (const BodyType sensorType : { BodyType::Static, BodyType::Kinematic, BodyType::Dynamic })
	{
		for (const BodyType otherType : { BodyType::Static, BodyType::Kinematic, BodyType::Dynamic })
		{
			for (const bool isSensorFirst : { true, false })
			{
				WorldDesc desc;
				desc.gravity = Vector3();
				World world(desc);
				ShapeDesc sensorShape = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
				sensorShape.isSensor = true;
				Added sensor, other;
				if (isSensorFirst)
					sensor = Add(world, sensorType, Vector3(), sensorShape);
				other = Add(world, otherType, Vector3(5.0f, 0.0f, 0.0f), MakeBall());
				if (!isSensorFirst)
					sensor = Add(world, sensorType, Vector3(), sensorShape);
				CHECK(CollectEvents(world, 3).IsEmpty());

				const bool isSeen = sensorType != BodyType::Static || otherType != BodyType::Static;
				world.SetTransform(other.body, Vector3(1.2f, 0.0f, 0.0f), Quaternion());
				auto events = CollectEvents(world, 3);
				REQUIRE(events.Size() == (isSeen ? 1u : 0u));
				if (isSeen)
					CHECK(events[0].type == ContactEventType::SensorBegin && events[0].shapeA == sensor.shape && events[0].shapeB == other.shape);
				world.SetTransform(sensor.body, Vector3(-5.0f, 0.0f, 0.0f), Quaternion());
				events = CollectEvents(world, 3);
				REQUIRE(events.Size() == (isSeen ? 1u : 0u));
				if (isSeen)
					CHECK(events[0].type == ContactEventType::SensorEnd);
			}
		}
	}
}

TEST(ContactEvent, KinematicWalksThroughTrigger)
{
	// 속도로 움직이는 캐릭터가 구역에 들어갔다가 나온다. 바닥, 벽과는 여전히 아무 일도 없다
	World world;
	(void)AddFloor(world);
	(void)Add(world, BodyType::Static, Vector3(2.0f, 1.0f, 0.0f), MakeBox(Vector3(0.1f, 1.0f, 1.0f)));
	ShapeDesc sensorShape = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
	sensorShape.isSensor = true;
	const Added trigger = Add(world, BodyType::Static, Vector3(0.0f, 1.0f, 0.0f), sensorShape);
	const Added player = Add(world, BodyType::Kinematic, Vector3(-4.0f, 0.4f, 0.0f), MakeBall());
	world.SetLinearVelocity(player.body, Vector3(2.0f, 0.0f, 0.0f));
	const auto events = CollectEvents(world, 240);
	REQUIRE(events.Size() == 2);
	CHECK(events[0].type == ContactEventType::SensorBegin && events[0].bodyA == trigger.body && events[0].bodyB == player.body);
	CHECK(events[1].type == ContactEventType::SensorEnd);
	CHECK(world.GetContacts().IsEmpty());
}

TEST(ContactEvent, SensorFollowsBodyTypeAndFilter)
{
	World world;
	ShapeDesc sensorShape = MakeBox(Vector3(1.0f, 1.0f, 1.0f));
	sensorShape.isSensor = true;
	const Added trigger = Add(world, BodyType::Static, Vector3(), sensorShape);
	const Added player = Add(world, BodyType::Kinematic, Vector3(), MakeBall());
	CHECK(CollectEvents(world, 3).Size() == 1);

	const auto expect = [&](ContactEventType _type)
	{
		const auto events = CollectEvents(world, 3);
		REQUIRE(events.Size() == 1);
		CHECK(events[0].type == _type);
	};
	world.SetBodyType(player.body, BodyType::Static);
	expect(ContactEventType::SensorEnd);
	world.SetBodyType(player.body, BodyType::Kinematic);
	expect(ContactEventType::SensorBegin);
	world.SetBodyType(trigger.body, BodyType::Kinematic);       // 여전히 겹쳐 있으므로 알릴 것이 없다
	CHECK(CollectEvents(world, 3).IsEmpty());
	world.SetFilter(trigger.shape, 1, 0);
	expect(ContactEventType::SensorEnd);
	world.SetFilter(trigger.shape, 1, ~0u);
	expect(ContactEventType::SensorBegin);
}
