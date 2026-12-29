#include <random>

#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;
	constexpr AxisLock None;
	constexpr AxisLock All{ true, true, true };

	WorldDesc NoGravity()
	{
		WorldDesc desc;
		desc.gravity = Vector3();
		return desc;
	}

	BodyId AddBox(World& _world, const BodyDesc& _desc, const Vector3& _halfExtents, Float32 _friction = 0.6f)
	{
		const BodyId body = _world.CreateBody(_desc);
		ShapeDesc shape;
		shape.shape = Shape::MakeBox(_halfExtents);
		shape.friction = _friction;
		(void)_world.AddShape(body, shape);
		return body;
	}

	BodyId AddFloor(World& _world)
	{
		BodyDesc desc;
		desc.type = BodyType::Static;
		desc.position = Vector3(0.0f, -1.0f, 0.0f);
		return AddBox(_world, desc, Vector3(20.0f, 1.0f, 20.0f));
	}

	void Run(World& _world, int _steps)
	{
		for (int i = 0; i < _steps; ++i)
			_world.Step(DeltaTime);
	}

	bool IsFinite(const Vector3& _v)
	{
		return std::isfinite(_v.x + _v.y + _v.z);
	}
}

TEST(AxisLock, IgnoresEveryPush)
{
	// 중력, 처음 속도, 힘, 충격량, 정한 속도 어느 것도 잠근 축으로는 움직이지 못한다
	World world;
	BodyDesc desc;
	desc.position = Vector3(1.0f, 2.0f, 3.0f);
	desc.linearVelocity = Vector3(1.0f, 1.0f, 1.0f);
	desc.angularVelocity = Vector3(1.0f, 1.0f, 1.0f);
	desc.linearLock = { false, true, true };
	desc.angularLock = { true, false, true };
	const BodyId body = AddBox(world, desc, Vector3(0.5f, 1.0f, 0.3f));
	CHECK(world.GetLinearVelocity(body) == Vector3(1.0f, 0.0f, 0.0f));
	CHECK(world.GetAngularVelocity(body) == Vector3(0.0f, 1.0f, 0.0f));

	world.ApplyImpulseAt(body, Vector3(100.0f, 200.0f, 300.0f), Vector3(2.0f, 3.0f, 5.0f));
	CHECK(world.GetLinearVelocity(body).y == 0.0f && world.GetLinearVelocity(body).z == 0.0f);
	world.ApplyImpulse(body, Vector3(100.0f, 200.0f, 300.0f));
	CHECK(world.GetLinearVelocity(body).y == 0.0f && world.GetLinearVelocity(body).z == 0.0f);
	world.ApplyAngularImpulse(body, Vector3(100.0f, 200.0f, 300.0f));
	for (int i = 0; i < 60; ++i)
	{
		world.ApplyForceAt(body, Vector3(100.0f, 2000.0f, 3000.0f), Vector3(2.0f, 3.0f, 5.0f));
		world.Step(DeltaTime);
	}
	CHECK(world.GetPosition(body).x > 1.5f);
	CHECK(world.GetPosition(body).y == 2.0f && world.GetPosition(body).z == 3.0f);
	CHECK(world.GetOrientation(body).x == 0.0f && world.GetOrientation(body).z == 0.0f);
	CHECK(world.GetAngularVelocity(body).y != 0.0f);

	world.SetLinearVelocity(body, Vector3(1.0f, 2.0f, 3.0f));
	CHECK(world.GetLinearVelocity(body) == Vector3(1.0f, 0.0f, 0.0f));
	world.SetAngularVelocity(body, Vector3(1.0f, 2.0f, 3.0f));
	CHECK(world.GetLinearVelocity(body) == Vector3(1.0f, 0.0f, 0.0f));
	CHECK(world.GetAngularVelocity(body) == Vector3(0.0f, 2.0f, 0.0f));
}

TEST(AxisLock, CapsuleStaysUpright)
{
	for (const bool isLocked : { true, false })
	{
		World world;
		(void)AddFloor(world);
		BodyDesc desc;
		desc.position = Vector3(0.0f, 1.0f, 0.0f);
		desc.angularLock = { isLocked, false, isLocked };
		const BodyId body = world.CreateBody(desc);
		ShapeDesc shape;
		shape.shape = Shape::MakeCapsule(0.5f, 0.5f);
		(void)world.AddShape(body, shape);
		const Float32 mass = world.GetMassData(body).mass;
		world.ApplyImpulseAt(body, Vector3(3.0f, 0.0f, 2.0f) * mass, Vector3(0.0f, 1.8f, 0.0f));
		Run(world, 180);
		const Vector3 up = Quaternion::RotateVector(world.GetOrientation(body), Vector3(0.0f, 1.0f, 0.0f));
		CHECK((up.y == 1.0f) == isLocked);
		if (isLocked)
			CHECK(IsNear(world.GetPosition(body).y, 1.0f, 0.01f));
	}
}

TEST(AxisLock, TiltedBodyTurnsWithRealInertia)
{
	// 세로 막대를 60도 기울여 두고 Y로만 돌게 하면 Y축 기준 관성으로 돌아야 한다
	World world(NoGravity());
	BodyDesc desc;
	desc.orientation = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), 60.0f * Daydream::Math::DegToRad);
	desc.angularLock = { true, false, true };
	const BodyId body = AddBox(world, desc, Vector3(0.1f, 1.0f, 0.2f));
	const Matrix3x3 rotation = Matrix3x3::CreateRotation(world.GetOrientation(body));
	const Matrix3x3 inertia = rotation.Transposed() * world.GetMassData(body).inertia * rotation;
	world.ApplyAngularImpulse(body, Vector3(5.0f, 7.0f, 11.0f));
	CHECK(IsNear(world.GetAngularVelocity(body).y, 7.0f / inertia[1][1], 1e-4f));

	// 한 축만 잠그면 남은 둘은 2×2 관성의 역행렬로 돈다
	World other(NoGravity());
	desc.orientation = TiltedRotation();
	desc.angularLock = { true, false, false };
	const BodyId second = AddBox(other, desc, Vector3(0.1f, 1.0f, 0.2f));
	const Matrix3x3 turn = Matrix3x3::CreateRotation(other.GetOrientation(second));
	const Matrix3x3 i = turn.Transposed() * other.GetMassData(second).inertia * turn;
	other.ApplyAngularImpulse(second, Vector3(5.0f, 7.0f, 11.0f));
	const Vector3 omega = other.GetAngularVelocity(second);
	CHECK(omega.x == 0.0f);
	CHECK(IsNear(omega.y * i[1][1] + omega.z * i[1][2], 7.0f, 1e-3f));
	CHECK(IsNear(omega.y * i[2][1] + omega.z * i[2][2], 11.0f, 1e-3f));
}

TEST(AxisLock, GyroscopicDoesNotTurnLockedBody)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.orientation = TiltedRotation();
	desc.angularVelocity = Vector3(0.0f, 10.0f, 0.0f);
	desc.angularDamping = 0.0f;
	desc.angularLock = { true, false, true };
	desc.enableGyroscopic = true;
	const BodyId body = AddBox(world, desc, Vector3(0.1f, 1.0f, 0.4f));
	Run(world, 120);
	CHECK(world.GetAngularVelocity(body) == Vector3(0.0f, 10.0f, 0.0f));
}

TEST(AxisLock, SideViewPileStaysInPlane)
{
	// 옆에서 보는 게임. 이동 Z와 회전 X, Y를 잠그면 쌓이고 굴러도 평면을 벗어나지 않는다
	World world(AlwaysAwake());
	(void)AddFloor(world);
	DreamTL::Array<BodyId> bodies;
	for (int i = 0; i < 30; ++i)
	{
		BodyDesc desc;
		desc.position = Vector3(static_cast<Float32>(i % 5) * 0.9f, 1.0f + static_cast<Float32>(i / 5) * 1.2f, 0.2f * static_cast<Float32>(i % 3));
		desc.linearLock = { false, false, true };
		desc.angularLock = { true, true, false };
		bodies.Add(AddBox(world, desc, Vector3(0.4f, 0.4f, 0.4f)));
	}
	Run(world, 600);
	for (UInt32 i = 0; i < bodies.Size(); ++i)
	{
		CHECK(world.GetPosition(bodies[i]).z == 0.2f * static_cast<Float32>(i % 3));
		CHECK(world.GetOrientation(bodies[i]).x == 0.0f && world.GetOrientation(bodies[i]).y == 0.0f);
		CHECK(world.GetPosition(bodies[i]).y > 0.35f && world.GetPosition(bodies[i]).y < 10.0f);
		CHECK(world.GetLinearVelocity(bodies[i]).Length() < 0.1f);
	}
}

TEST(AxisLock, UnsolvableContactDoesNotExplode)
{
	// 잠근 쪽으로만 밀어낼 수 있는 자리에 겹쳐 놓는다. 못 빠져나와도 되지만 튕겨 나가면 안 된다
	for (const Float32 tilt : { 0.0f, 0.001f, 0.02f, 0.08f, 0.2f })
	{
		World world(AlwaysAwake());
		BodyDesc desc;
		desc.type = BodyType::Static;
		desc.position = Vector3(0.0f, -1.0f, 0.0f);
		desc.orientation = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), tilt);
		(void)AddBox(world, desc, Vector3(20.0f, 1.0f, 20.0f));
		BodyDesc locked;
		locked.position = Vector3(0.0f, 0.2f, 0.0f);
		locked.linearLock = { false, true, false };
		locked.angularLock = All;
		const BodyId body = AddBox(world, locked, Vector3(0.5f, 0.5f, 0.5f));
		Float32 fastest = 0.0f;
		Vector3 last = world.GetPosition(body);
		for (int i = 0; i < 300; ++i)
		{
			world.Step(DeltaTime);
			fastest = std::fmax(fastest, (world.GetPosition(body) - last).Length() / DeltaTime);
			last = world.GetPosition(body);
		}
		CHECK(fastest < 35.0f);
		CHECK(last.y == 0.2f);
	}
}

TEST(AxisLock, WholeLockedBodyActsLikeWall)
{
	World world;
	BodyDesc desc;
	desc.linearLock = All;
	desc.angularLock = All;
	const BodyId wall = AddBox(world, desc, Vector3(2.0f, 0.5f, 2.0f));
	BodyDesc falling;
	falling.position = Vector3(0.0f, 3.0f, 0.0f);
	const BodyId box = AddBox(world, falling, Vector3(0.5f, 0.5f, 0.5f));
	Run(world, 300);
	CHECK(world.GetPosition(wall) == Vector3());
	CHECK(IsNear(world.GetPosition(box).y, 1.0f, 0.01f));
	CHECK(!world.IsAwake(box) && !world.IsAwake(wall));
}

TEST(AxisLock, FastBodyStillStops)
{
	World world(NoGravity());
	BodyDesc wall;
	wall.type = BodyType::Static;
	wall.position = Vector3(10.0f, 0.0f, 0.0f);
	wall.orientation = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), 0.4f);
	(void)AddBox(world, wall, Vector3(0.05f, 5.0f, 5.0f), 0.0f);
	BodyDesc desc;
	desc.linearVelocity = Vector3(300.0f, 0.0f, 0.0f);
	desc.linearLock = { false, true, true };
	desc.angularLock = All;
	const BodyId body = AddBox(world, desc, Vector3(0.2f, 0.2f, 0.2f), 0.0f);
	Run(world, 60);
	CHECK(world.GetPosition(body).x < 10.0f);
	CHECK(world.GetPosition(body).y == 0.0f && world.GetPosition(body).z == 0.0f);
}

TEST(AxisLock, JointsHoldWhatCanMove)
{
	// 옆에서 보는 게임의 진자. 잠근 축 때문에 역행렬이 없어도 나머지 방향은 잠그지 않은 것과 똑같이 푼다
	for (const JointType type : { JointType::Ball, JointType::Distance, JointType::Hinge })
	{
		Vector3 positions[2];
		for (int locked = 0; locked < 2; ++locked)
		{
			World world(AlwaysAwake());
			const BodyId floor = world.CreateBody(BodyDesc{ .type = BodyType::Static });
			BodyId previous = floor;
			BodyId body;
			for (int i = 0; i < 4; ++i)
			{
				BodyDesc desc;
				desc.position = Vector3(0.5f + static_cast<Float32>(i), 0.0f, 0.0f);
				desc.linearLock = { false, false, locked == 1 };
				desc.angularLock = { locked == 1, locked == 1, false };
				body = AddBox(world, desc, Vector3(0.4f, 0.1f, 0.1f));
				JointDesc joint;
				joint.type = type;
				joint.bodyA = previous;
				joint.bodyB = body;
				joint.axis = Vector3(0.0f, 0.0f, 1.0f);
				joint.anchor = Vector3(static_cast<Float32>(i), 0.0f, 0.0f);
				joint.anchorB = desc.position;
				(void)world.CreateJoint(joint);
				previous = body;
			}
			Run(world, 90);
			positions[locked] = world.GetPosition(body);
			CHECK(IsNear(positions[locked].z, 0.0f, 1e-3f));
		}
		CHECK(IsNear(positions[0], positions[1], 0.02f));
		CHECK(positions[1].y < -1.0f);
	}
}

TEST(AxisLock, EveryJointSurvivesEveryLock)
{
	// 잠금 64가지 × 조인트 5가지. 이은 자리가 맞지 않게 당겨도 숫자가 망가지거나 튕겨 나가지 않는다
	for (int bits = 0; bits < 64; ++bits)
	{
		const auto isOn = [&](int _bit) { return (bits >> _bit & 1) != 0; };
		for (const JointType type : { JointType::Ball, JointType::Hinge, JointType::Distance, JointType::Fixed, JointType::Slider })
		{
			World world(AlwaysAwake());
			const BodyId anchor = world.CreateBody(BodyDesc{ .type = BodyType::Kinematic });
			BodyDesc desc;
			desc.position = Vector3(1.0f, -0.5f, 0.3f);
			desc.orientation = TiltedRotation();
			desc.linearLock = { isOn(0), isOn(1), isOn(2) };
			desc.angularLock = { isOn(3), isOn(4), isOn(5) };
			const BodyId body = AddBox(world, desc, Vector3(0.5f, 0.2f, 0.3f));
			JointDesc joint;
			joint.type = type;
			joint.bodyA = anchor;
			joint.bodyB = body;
			joint.anchor = Vector3(0.3f, 0.0f, 0.0f);
			joint.anchorB = desc.position + Vector3(0.0f, 0.2f, 0.0f);
			joint.axis = Vector3(1.0f, 2.0f, 0.5f);
			joint.enableLimit = true;
			joint.lowerAngle = -0.5f;
			joint.upperAngle = 0.5f;
			joint.lowerDistance = -0.2f;
			joint.upperDistance = 0.2f;
			joint.maxMotorForce = 500.0f;
			joint.enableCone = true;
			joint.coneAngle = 0.3f;
			joint.motorSpeed = 2.0f;
			joint.maxMotorTorque = 50.0f;
			(void)world.CreateJoint(joint);
			world.SetLinearVelocity(anchor, Vector3(0.3f, 0.2f, 0.4f));
			world.SetAngularVelocity(anchor, Vector3(0.2f, 0.5f, 0.1f));

			Vector3 last = world.GetPosition(body);
			Float32 fastest = 0.0f;
			for (int i = 0; i < 120; ++i)
			{
				world.Step(DeltaTime);
				fastest = std::fmax(fastest, (world.GetPosition(body) - last).Length() / DeltaTime);
				last = world.GetPosition(body);
			}
			CHECK(IsFinite(last) && fastest < 25.0f);
			const Vector3 center = world.GetCenterOfMass(body);
			CHECK(!isOn(0) || IsNear(center.x, desc.position.x, 1e-5f));
			CHECK(!isOn(1) || IsNear(center.y, desc.position.y, 1e-5f));
			CHECK(!isOn(2) || IsNear(center.z, desc.position.z, 1e-5f));
		}
	}
}

TEST(AxisLock, ChainsDoNotExplode)
{
	// 축을 아무렇게나 잠근 바디가 섞인 긴 사슬. 거의 못 움직이는 방향이 계속 생겼다 사라진다
	std::mt19937 random(1);
	std::uniform_real_distribution<Float32> value(-1.0f, 1.0f);
	const auto next = [&] { return Vector3(value(random), value(random), value(random)); };
	Float32 fastest = 0.0f;
	for (int i = 0; i < 120; ++i)
	{
		WorldDesc settings = NoGravity();
		settings.enableSleep = false;
		World world(settings);
		BodyId bodies[6];
		for (int k = 0; k < 6; ++k)
		{
			BodyDesc desc;
			desc.position = next() * 5.0f;
			desc.orientation = Quaternion::FromAxisAngle(next(), 3.0f * value(random));
			desc.linearVelocity = next() * 4.0f;
			desc.angularVelocity = next() * 4.0f;
			const UInt32 bits = random() % 3 == 0 ? static_cast<UInt32>(random() % 64) : 0u;
			desc.linearLock = { (bits & 1) != 0, (bits & 2) != 0, (bits & 4) != 0 };
			desc.angularLock = { (bits & 8) != 0, (bits & 16) != 0, (bits & 32) != 0 };
			bodies[k] = AddBox(world, desc, Vector3(0.4f, 0.3f, 0.35f));
			if (k > 0)
			{
				JointDesc joint;
				joint.type = static_cast<JointType>((i + k * (i / 5)) % 5);
				joint.bodyA = bodies[k - 1];
				joint.bodyB = bodies[k];
				joint.anchor = (world.GetPosition(bodies[k - 1]) + desc.position) * 0.5f;
				joint.anchorB = desc.position;
				joint.axis = next();
				(void)world.CreateJoint(joint);
			}
		}
		for (int step = 0; step < 300; ++step)
		{
			world.Step(DeltaTime);
			for (const BodyId body : bodies)
			{
				const Float32 speed = world.GetLinearVelocity(body).Length();
				fastest = std::isfinite(speed) ? std::fmax(fastest, speed) : 1e30f;
			}
		}
	}
	std::printf("    fastest %g m/s\n", fastest);
	CHECK(fastest < 100.0f);
}

TEST(AxisLock, CanChangeWhileRunning)
{
	World world;
	(void)AddFloor(world);
	BodyDesc desc;
	desc.position = Vector3(0.0f, 5.0f, 0.0f);
	const BodyId body = AddBox(world, desc, Vector3(0.5f, 0.5f, 0.5f));
	Run(world, 10);
	world.SetAxisLocks(body, { false, true, false }, None);
	const Float32 height = world.GetPosition(body).y;
	CHECK(world.GetLinearVelocity(body).y == 0.0f);
	world.ApplyImpulse(body, Vector3(0.0f, 100.0f, 0.0f));
	CHECK(world.GetLinearVelocity(body).y == 0.0f);
	Run(world, 60);
	CHECK(world.GetPosition(body).y == height);
	CHECK(!world.IsAwake(body));            // 공중에서 멈춘 채로 잠들었다

	world.SetAxisLocks(body, { false, true, false }, None);     // 같은 값이면 깨우지 않는다
	CHECK(!world.IsAwake(body));
	world.SetAxisLocks(body, None, None);
	CHECK(world.IsAwake(body));
	Run(world, 120);
	CHECK(IsNear(world.GetPosition(body).y, 0.5f, 0.01f));
	CHECK(world.GetBodyDesc(body).linearLock == None);
}

TEST(AxisLock, AngularLockAloneCounts)
{
	World world(NoGravity());
	const BodyId body = AddBox(world, BodyDesc{}, Vector3(0.5f, 0.5f, 0.5f));
	world.SetAngularVelocity(body, Vector3(1.0f, 1.0f, 1.0f));
	world.SetAxisLocks(body, None, { true, false, false });
	CHECK(world.GetAngularVelocity(body) == Vector3(0.0f, 1.0f, 1.0f));
}

TEST(AxisLock, LockedDirectionForgetsImpulse)
{
	// 비탈에 서 있거나 매달려 있던 것을 다 잠그면, 버티던 충격량이 남아서 계속 보고되면 안 된다
	World world(AlwaysAwake());
	BodyDesc slope;
	slope.type = BodyType::Static;
	slope.orientation = Quaternion::FromAxisAngle(Vector3(1.0f, 0.0f, 1.0f), 0.3f);
	(void)AddBox(world, slope, Vector3(5.0f, 0.5f, 5.0f));
	BodyDesc desc;
	desc.orientation = slope.orientation;
	desc.position = Quaternion::RotateVector(slope.orientation, Vector3(0.0f, 1.0f, 0.0f));
	const BodyId standing = AddBox(world, desc, Vector3(0.5f, 0.5f, 0.5f));

	BodyDesc ceiling;
	ceiling.type = BodyType::Static;
	ceiling.position = Vector3(50.0f, 0.0f, 0.0f);
	const BodyId anchor = world.CreateBody(ceiling);
	BodyId hanging[5];
	JointId joints[5];
	for (int i = 0; i < 5; ++i)
	{
		BodyDesc below;
		below.position = ceiling.position + Vector3(static_cast<Float32>(i) * 3.0f + 0.5f, -2.0f, 0.0f);
		hanging[i] = AddBox(world, below, Vector3(0.5f, 0.5f, 0.5f));
		JointDesc joint;
		joint.type = static_cast<JointType>(i);
		joint.bodyA = anchor;
		joint.bodyB = hanging[i];
		joint.anchor = below.position + Vector3(0.0f, 1.5f, 0.0f);
		joint.anchorB = below.position + Vector3(0.0f, 0.5f, 0.0f);
		joint.axis = i == 4 ? Vector3(0.0f, 1.0f, 0.0f) : Vector3(0.0f, 0.0f, 1.0f);      // Slider는 한계로 매달려 있다
		joint.enableLimit = i == 4;
		joints[i] = world.CreateJoint(joint);
	}
	Run(world, 60);
	REQUIRE(!world.GetContacts().IsEmpty());
	CHECK(world.GetContacts()[0].manifold.points[0].normalImpulse > 0.0f);
	CHECK(world.GetContacts()[0].manifold.points[0].frictionImpulse.Length() > 0.0f);

	world.SetAxisLocks(standing, All, All);
	for (const BodyId body : hanging)
		world.SetAxisLocks(body, All, All);
	Run(world, 2);
	REQUIRE(!world.GetContacts().IsEmpty());
	for (UInt32 i = 0; i < world.GetContacts()[0].manifold.pointCount; ++i)
	{
		CHECK(world.GetContacts()[0].manifold.points[i].normalImpulse == 0.0f);
		CHECK(world.GetContacts()[0].manifold.points[i].frictionImpulse == Vector3());
	}
	for (const JointId joint : joints)
		CHECK(world.GetJointForce(joint) == Vector3());
}

TEST(AxisLock, FastBodyInWedgeKeepsItsHeight)
{
	// 완만한 비탈 속으로 빠르게 파고든다. 되돌릴 때도 잠근 축으로는 옮기지 않는다
	World world(NoGravity());
	BodyDesc slope;
	slope.type = BodyType::Static;
	slope.position = Vector3(0.0f, -1.5f, 0.0f);
	slope.orientation = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), 0.08f);
	(void)AddBox(world, slope, Vector3(60.0f, 1.0f, 5.0f), 0.0f);
	BodyDesc desc;
	desc.position = Vector3(-10.0f, 0.0f, 0.0f);
	desc.linearVelocity = Vector3(100.0f, 0.0f, 0.0f);
	desc.linearLock = { false, true, true };
	desc.angularLock = All;
	const BodyId body = AddBox(world, desc, Vector3(0.2f, 0.2f, 0.2f), 0.0f);
	for (int i = 0; i < 60; ++i)
	{
		world.Step(DeltaTime);
		CHECK(world.GetPosition(body).y == 0.0f && world.GetLinearVelocity(body).y == 0.0f);
		CHECK(world.GetLinearVelocity(body).Length() <= 101.0f);
	}
}

TEST(AxisLock, LockedSideForgetsFriction)
{
	// 옆으로 밀리는 것을 마찰로 버티다가 옆을 잠갔다. 바닥은 여전히 받치지만 마찰은 할 일이 없다
	World world(AlwaysAwake());
	(void)AddFloor(world);
	BodyDesc desc;
	desc.position = Vector3(0.0f, 0.5f, 0.0f);
	const BodyId body = AddBox(world, desc, Vector3(0.5f, 0.5f, 0.5f));
	const auto run = [&]
	{
		for (int i = 0; i < 60; ++i)
		{
			world.ApplyForce(body, Vector3(2000.0f, 0.0f, 0.0f));
			world.Step(DeltaTime);
		}
	};
	run();
	REQUIRE(world.GetContacts().Size() == 1);
	CHECK(world.GetContacts()[0].manifold.points[0].frictionImpulse.x != 0.0f);
	world.SetAxisLocks(body, { true, false, true }, All);
	run();
	REQUIRE(world.GetContacts().Size() == 1);
	CHECK(world.GetContacts()[0].manifold.points[0].normalImpulse > 0.0f);
	CHECK(world.GetContacts()[0].manifold.points[0].frictionImpulse == Vector3());
}
