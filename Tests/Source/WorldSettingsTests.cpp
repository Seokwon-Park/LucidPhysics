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

	Added AddBox(World& _world, BodyType _type, const Vector3& _position, const Vector3& _halfExtents = Vector3(0.5f, 0.5f, 0.5f),
		const Quaternion& _orientation = Quaternion())
	{
		BodyDesc desc;
		desc.type = _type;
		desc.position = _position;
		desc.orientation = _orientation;
		ShapeDesc shape;
		shape.shape = Shape::MakeBox(_halfExtents);
		Added result;
		result.body = _world.CreateBody(desc);
		result.shape = _world.AddShape(result.body, shape);
		return result;
	}

	Added AddFloor(World& _world)
	{
		return AddBox(_world, BodyType::Static, Vector3(0.0f, -1.0f, 0.0f), Vector3(20.0f, 1.0f, 20.0f));
	}

	UInt32 Run(World& _world, int _steps, ContactEventType _type = ContactEventType::Begin)
	{
		UInt32 count = 0;
		for (int i = 0; i < _steps; ++i)
		{
			_world.Step(DeltaTime);
			for (const ContactEvent& event : _world.GetContactEvents())
				count += event.type == _type ? 1 : 0;
		}
		return count;
	}
}

TEST(WorldSettings, GravityWakesEveryone)
{
	World world;
	(void)AddFloor(world);
	const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f));
	(void)Run(world, 120);
	REQUIRE(!world.IsAwake(box.body));
	world.SetGravity(world.GetGravity());
	CHECK(!world.IsAwake(box.body));
	world.SetGravity(Vector3(0.0f, 5.0f, 0.0f));
	CHECK(world.GetGravity() == Vector3(0.0f, 5.0f, 0.0f));
	CHECK(world.IsAwake(box.body));
	(void)Run(world, 60);
	CHECK(IsNear(world.GetPosition(box.body).y, 3.0f, 0.1f));
}

TEST(WorldSettings, BodyValuesTakeEffect)
{
	World world;
	const Added box = AddBox(world, BodyType::Dynamic, Vector3());
	world.SetGravityScale(box.body, 0.0f);
	world.SetDamping(box.body, 2.0f, 3.0f);
	world.SetLinearVelocity(box.body, Vector3(1.0f, 0.0f, 0.0f));
	world.SetAngularVelocity(box.body, Vector3(0.0f, 1.0f, 0.0f));
	(void)Run(world, 30);
	CHECK(IsNear(world.GetLinearVelocity(box.body), Vector3(std::exp(-1.0f), 0.0f, 0.0f), 0.01f));
	CHECK(IsNear(world.GetAngularVelocity(box.body), Vector3(0.0f, std::exp(-1.5f), 0.0f), 0.01f));

	(void)Run(world, 300);
	CHECK(!world.IsAwake(box.body));
	world.SetGravityScale(box.body, 0.0f);
	CHECK(!world.IsAwake(box.body));
	world.SetGravityScale(box.body, 1.0f);
	CHECK(world.IsAwake(box.body));
}

TEST(WorldSettings, DescReadsBackWhatWasSet)
{
	World world;
	const Added box = AddBox(world, BodyType::Dynamic, Vector3(1.0f, 2.0f, 3.0f));
	world.SetDamping(box.body, 0.1f, 0.2f);
	world.SetGravityScale(box.body, 0.5f);
	world.SetAllowSleep(box.body, false);
	world.SetBullet(box.body, true);
	world.SetGyroscopic(box.body, true);
	world.SetAxisLocks(box.body, { true, false, false }, { false, true, true });
	const BodyDesc desc = world.GetBodyDesc(box.body);
	CHECK(desc.type == BodyType::Dynamic && desc.position == Vector3(1.0f, 2.0f, 3.0f));
	CHECK(desc.linearDamping == 0.1f && desc.angularDamping == 0.2f && desc.gravityScale == 0.5f);
	CHECK(!desc.allowSleep && desc.isBullet && desc.enableGyroscopic);
	CHECK(desc.linearLock == (AxisLock{ true, false, false }) && desc.angularLock == (AxisLock{ false, true, true }));

	world.SetFriction(box.shape, 0.3f);
	world.SetRestitution(box.shape, 0.4f);
	world.SetFilter(box.shape, 2, 6);
	const ShapeDesc& shape = world.GetShapeDesc(box.shape);
	CHECK(shape.friction == 0.3f && shape.restitution == 0.4f && shape.categoryBits == 2 && shape.maskBits == 6);
}

TEST(WorldSettings, AllowSleepAndBulletWork)
{
	World world;
	(void)AddFloor(world);
	const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f));
	(void)Run(world, 120);
	CHECK(!world.IsAwake(box.body));
	world.SetAllowSleep(box.body, false);
	(void)Run(world, 120);
	CHECK(world.IsAwake(box.body));
	world.SetAllowSleep(box.body, true);
	(void)Run(world, 120);
	CHECK(!world.IsAwake(box.body));

	for (const bool isBullet : { false, true })
	{
		WorldDesc desc;
		desc.gravity = Vector3();
		World range(desc);
		const Added plate = AddBox(range, BodyType::Kinematic, Vector3(5.0f, 0.0f, 0.0f), Vector3(0.02f, 1.0f, 1.0f));
		const Added bullet = AddBox(range, BodyType::Dynamic, Vector3(0.1f, 0.0f, 0.0f), Vector3(0.05f, 0.05f, 0.05f));
		range.SetBullet(bullet.body, isBullet);
		range.SetLinearVelocity(bullet.body, Vector3(200.0f, 0.0f, 0.0f));
		(void)Run(range, 10);
		CHECK((range.GetPosition(bullet.body).x < range.GetPosition(plate.body).x) == isBullet);
	}
}

TEST(WorldSettings, LoweringFrictionSlidesSleepingBox)
{
	// 비탈의 마찰을 바꿔도, 상자의 마찰을 바꿔도 자던 상자가 미끄러진다
	for (const bool changesSlope : { true, false })
	{
		World world;
		const Quaternion tilt = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), 0.3f);
		const Added slope = AddBox(world, BodyType::Static, Vector3(), Vector3(20.0f, 0.5f, 5.0f), tilt);
		const Added box = AddBox(world, BodyType::Dynamic, Quaternion::RotateVector(tilt, Vector3(0.0f, 1.0f, 0.0f)),
			Vector3(0.5f, 0.5f, 0.5f), tilt);
		(void)Run(world, 120);
		REQUIRE(!world.IsAwake(box.body));
		const Vector3 start = world.GetPosition(box.body);
		const ShapeId changed = changesSlope ? slope.shape : box.shape;
		world.SetFriction(changed, world.GetShapeDesc(changed).friction);
		(void)Run(world, 1);
		CHECK(!world.IsAwake(box.body));
		world.SetFriction(changed, 0.0f);
		(void)Run(world, 60);
		CHECK((world.GetPosition(box.body) - start).Length() > 1.0f);
	}
}

TEST(WorldSettings, RestitutionBounces)
{
	World world;
	const Added floor = AddFloor(world);
	const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 3.0f, 0.0f));
	world.SetRestitution(floor.shape, 1.0f);
	(void)Run(world, 60);
	CHECK(world.GetLinearVelocity(box.body).y > 1.0f);
}

TEST(WorldSettings, DensityChangesMass)
{
	World world;
	const Added box = AddBox(world, BodyType::Dynamic, Vector3());
	CHECK(IsNear(world.GetMassData(box.body).mass, 1000.0f, 0.01f));
	world.SetDensity(box.shape, 10.0f);
	CHECK(IsNear(world.GetMassData(box.body).mass, 10.0f, 0.001f));
	world.ApplyImpulse(box.body, Vector3(20.0f, 0.0f, 0.0f));
	CHECK(IsNear(world.GetLinearVelocity(box.body).x, 2.0f, 1e-3f));
}

TEST(WorldSettings, FilterDropsAndCatches)
{
	for (const bool changesFloor : { true, false })
	{
		World world;
		const Added floor = AddFloor(world);
		const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f));
		(void)Run(world, 120);
		REQUIRE(!world.IsAwake(box.body));
		const ShapeId changed = changesFloor ? floor.shape : box.shape;
		world.SetFilter(changed, 1, 0);
		CHECK(Run(world, 5, ContactEventType::End) == 1);
		CHECK(world.IsAwake(box.body));
		world.SetFilter(changed, 1, ~0u);       // 조금 파고든 채로 다시 부딪힌다
		(void)Run(world, 120);
		CHECK(IsNear(world.GetPosition(box.body).y, 0.5f, 0.02f));
	}
}

TEST(WorldSettings, FilterWakesSleeperInsideWall)
{
	// 부딪히지 않아서 벽 안에서 자던 것이, 벽을 켜면 밀려난다
	World world;
	(void)AddFloor(world);
	const Added wall = AddBox(world, BodyType::Static, Vector3(0.6f, 0.5f, 0.0f));
	world.SetFilter(wall.shape, 2, 0);
	const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.5f, 0.0f));
	(void)Run(world, 120);
	REQUIRE(!world.IsAwake(box.body));
	world.SetFilter(wall.shape, 2, ~0u);
	(void)Run(world, 120);
	CHECK(world.GetPosition(box.body).x < -0.35f);
}

TEST(WorldSettings, DynamicFreezesAndFallsAgain)
{
	for (const BodyType type : { BodyType::Static, BodyType::Kinematic })
	{
		World world;
		(void)AddFloor(world);
		const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 10.0f, 0.0f));
		(void)Run(world, 30);
		world.ApplyForce(box.body, Vector3(1e6f, 0.0f, 0.0f));
		world.SetAngularVelocity(box.body, Vector3(0.0f, 1.0f, 0.0f));
		world.SetBodyType(box.body, type);
		CHECK(world.GetBodyType(box.body) == type);
		CHECK(world.GetLinearVelocity(box.body) == Vector3() && world.GetAngularVelocity(box.body) == Vector3());
		const Vector3 position = world.GetPosition(box.body);
		(void)Run(world, 60);
		CHECK(world.GetPosition(box.body) == position);

		world.SetBodyType(box.body, BodyType::Dynamic);
		CHECK(world.IsAwake(box.body));
		CHECK(Run(world, 240) == 1);
		CHECK(IsNear(world.GetPosition(box.body).x, 0.0f, 0.05f));
		CHECK(IsNear(world.GetPosition(box.body).y, 0.5f, 0.01f));
	}
}

TEST(WorldSettings, KinematicKeepsSpeedWhenReleased)
{
	WorldDesc desc;
	desc.gravity = Vector3();
	World world(desc);
	const Added box = AddBox(world, BodyType::Kinematic, Vector3());
	world.SetLinearVelocity(box.body, Vector3(3.0f, 0.0f, 0.0f));
	(void)Run(world, 10);
	world.SetBodyType(box.body, BodyType::Dynamic);
	(void)Run(world, 60);
	CHECK(IsNear(world.GetPosition(box.body).x, 3.5f, 0.01f));
}

TEST(WorldSettings, TypeChangeWakesSleepingStack)
{
	// 맨 아래를 고정했다가 치우면 위가 내려온다. 바닥이 Dynamic이 되면 위에서 자던 것도 함께 떨어진다
	World world;
	const Added floor = AddFloor(world);
	Added boxes[3];
	for (int i = 0; i < 3; ++i)
		boxes[i] = AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.5f + static_cast<Float32>(i), 0.0f));
	(void)Run(world, 180);
	REQUIRE(world.GetAwakeBodyCount() == 0);

	world.SetBodyType(boxes[0].body, BodyType::Static);
	CHECK(world.IsAwake(boxes[1].body) && world.IsAwake(boxes[2].body) && !world.IsAwake(boxes[0].body));
	(void)Run(world, 180);
	CHECK(world.GetAwakeBodyCount() == 0);
	CHECK(IsNear(world.GetPosition(boxes[2].body).y, 2.5f, 0.02f));

	world.SetBodyType(floor.body, BodyType::Dynamic);
	(void)Run(world, 60);
	CHECK(world.GetPosition(floor.body).y < -4.0f);
	CHECK(IsNear(world.GetPosition(boxes[0].body).y, 0.5f, 0.02f));
	CHECK(IsNear(world.GetPosition(boxes[1].body).y, 1.5f, 0.02f));

	world.SetBodyType(boxes[0].body, BodyType::Dynamic);
	(void)Run(world, 60);
	CHECK(world.GetPosition(boxes[0].body).y < -3.0f && world.GetPosition(boxes[2].body).y < -1.0f);
}

TEST(WorldSettings, JointRestsUntilDynamicAgain)
{
	World world;
	const Added anchor = AddBox(world, BodyType::Static, Vector3());
	const Added box = AddBox(world, BodyType::Dynamic, Vector3(0.0f, -2.0f, 0.0f));
	const JointId joint = world.CreateJoint(JointDesc{ .type = JointType::Ball, .bodyA = anchor.body, .bodyB = box.body });
	(void)Run(world, 60);
	CHECK(IsNear(world.GetJointForce(joint).y, 9810.0f, 100.0f));
	world.SetBodyType(box.body, BodyType::Kinematic);
	(void)Run(world, 10);
	CHECK(world.IsValid(joint));
	CHECK(world.GetJointForce(joint) == Vector3());
	world.SetBodyType(box.body, BodyType::Dynamic);
	world.SetLinearVelocity(box.body, Vector3(2.0f, 0.0f, 0.0f));
	(void)Run(world, 60);
	CHECK(IsNear(world.GetPosition(box.body).Length(), 2.0f, 0.02f));
}

TEST(WorldSettings, MasslessKinematicBecomesDynamic)
{
	// Dynamic이 아니면 SetMassData에 질량중심만 넣어도 된다. 그 뒤에 종류를 바꾸면 모양에서 다시 계산한다
	World world;
	const Added box = AddBox(world, BodyType::Kinematic, Vector3());
	world.SetMassData(box.body, MassData{});
	world.SetBodyType(box.body, BodyType::Dynamic);
	CHECK(IsNear(world.GetMassData(box.body).mass, 1000.0f, 0.01f));
	(void)Run(world, 60);
	CHECK(IsNear(world.GetPosition(box.body).y, -4.9f, 0.1f));
}

TEST(WorldSettings, OldForcesAreForgotten)
{
	for (const BodyType type : { BodyType::Static, BodyType::Kinematic })
	{
		WorldDesc desc;
		desc.gravity = Vector3();
		World world(desc);
		const Added box = AddBox(world, type, Vector3());
		for (int i = 0; i < 60; ++i)
		{
			world.ApplyForceAt(box.body, Vector3(1e5f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f));
			world.Step(DeltaTime);
		}
		world.ApplyForce(box.body, Vector3(1e5f, 0.0f, 0.0f));
		world.SetBodyType(box.body, BodyType::Dynamic);
		(void)Run(world, 1);
		CHECK(world.GetLinearVelocity(box.body) == Vector3() && world.GetAngularVelocity(box.body) == Vector3());
	}
}
