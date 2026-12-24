#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;

	WorldDesc NoGravity()
	{
		WorldDesc desc;
		desc.gravity = Vector3();
		return desc;
	}

	void StepMany(World& _world, int _count)
	{
		for (int i = 0; i < _count; ++i)
			_world.Step(DeltaTime);
	}

	Float32 GetRotationEnergy(const World& _world, BodyId _id)
	{
		const Vector3 omega = Quaternion::RotateVector(_world.GetOrientation(_id).Conjugate(), _world.GetAngularVelocity(_id));
		return 0.5f * Vector3::Dot(omega, omega * _world.GetMassData(_id).inertia);
	}
}

TEST(World, DestroyedIdStaysInvalidAfterReuse)
{
	World world;
	CHECK(!world.IsValid(BodyId{}));

	BodyDesc desc;
	desc.userData = 7;
	const BodyId first = world.CreateBody(desc);
	CHECK(world.IsValid(first));
	CHECK(world.GetUserData(first) == 7);
	CHECK(world.DestroyBody(first));
	CHECK(!world.DestroyBody(first));
	CHECK(world.GetBodyCount() == 0);

	const BodyId second = world.CreateBody(BodyDesc{});
	CHECK(second.index == first.index);
	CHECK(second != first);
	CHECK(!world.IsValid(first));
	CHECK(world.IsValid(second));
	CHECK(world.GetUserData(second) == 0);
	CHECK(world.GetBodyCount() == 1);
}

TEST(World, FreeFallTimeMatchesFormula)
{
	World world;
	BodyDesc desc;
	desc.position = Vector3(0.0f, 10.0f, 0.0f);
	const BodyId body = world.CreateBody(desc);

	int steps = 0;
	while (world.GetPosition(body).y > 0.0f && steps < 1000)
	{
		world.Step(DeltaTime);
		++steps;
	}
	const Float32 expected = std::sqrt(2.0f * 10.0f / 9.81f);
	CHECK(IsNear(steps * DeltaTime, expected, expected * 0.01f));
}

TEST(World, StaticNeverMoves)
{
	World world;
	BodyDesc desc;
	desc.type = BodyType::Static;
	desc.position = Vector3(1.0f, 2.0f, 3.0f);
	desc.linearVelocity = Vector3(5.0f, 0.0f, 0.0f);
	const BodyId body = world.CreateBody(desc);
	world.SetMassData(body, ComputeMass(Shape::MakeBox(Vector3(1.0f, 1.0f, 1.0f)), 1000.0f));

	world.SetLinearVelocity(body, Vector3(1.0f, 1.0f, 1.0f));
	world.ApplyForce(body, Vector3(1e6f, 0.0f, 0.0f));
	world.ApplyImpulseAt(body, Vector3(1e6f, 0.0f, 0.0f), Vector3(1.0f, 3.0f, 3.0f));
	StepMany(world, 60);
	CHECK(IsNear(world.GetPosition(body), desc.position, 0.0f));
	CHECK(IsNear(world.GetAngularVelocity(body), Vector3(), 0.0f));
}

TEST(World, KinematicMovesOnlyByItsVelocity)
{
	World world;
	BodyDesc desc;
	desc.type = BodyType::Kinematic;
	desc.linearVelocity = Vector3(2.0f, 0.0f, 0.0f);
	const BodyId body = world.CreateBody(desc);
	world.ApplyForce(body, Vector3(0.0f, 1e6f, 0.0f));
	StepMany(world, 60);
	CHECK(IsNear(world.GetPosition(body), Vector3(2.0f, 0.0f, 0.0f)));
}

TEST(World, ForceLastsOneStep)
{
	World world(NoGravity());
	const BodyId body = world.CreateBody(BodyDesc{});
	world.ApplyForce(body, Vector3(60.0f, 0.0f, 0.0f));
	StepMany(world, 10);
	CHECK(IsNear(world.GetLinearVelocity(body), Vector3(1.0f, 0.0f, 0.0f)));
}

TEST(World, StrongDampingOnlySlowsDown)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.linearVelocity = Vector3(10.0f, 0.0f, 0.0f);
	desc.linearDamping = 1000.0f;
	const BodyId body = world.CreateBody(desc);
	for (int i = 0; i < 10; ++i)
	{
		const Float32 before = world.GetLinearVelocity(body).x;
		world.Step(DeltaTime);
		CHECK(world.GetLinearVelocity(body).x >= 0.0f);
		CHECK(world.GetLinearVelocity(body).x < before);
	}
}

// 기울어진 박스에 준 충격량을 바디 좌표에서 직접 계산한 값과 비교한다
TEST(World, InertiaFollowsOrientation)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.orientation = TiltedRotation();
	const BodyId body = world.CreateBody(desc);
	const MassData mass = ComputeMass(Shape::MakeBox(Vector3(0.1f, 1.0f, 0.3f)), 100.0f);
	world.SetMassData(body, mass);

	const Vector3 impulse(1.0f, 2.0f, -3.0f);
	const Vector3 local = Quaternion::RotateVector(desc.orientation.Conjugate(), impulse);
	const Vector3 localOmega(local.x / mass.inertia.m[0][0], local.y / mass.inertia.m[1][1], local.z / mass.inertia.m[2][2]);

	world.ApplyAngularImpulse(body, impulse);
	CHECK(IsNear(world.GetAngularVelocity(body), Quaternion::RotateVector(desc.orientation, localOmega)));
}

// 한 점을 밀었을 때 그 점의 속도 변화가 유효 질량 식과 같은지. 접촉 솔버가 같은 식을 쓴다
TEST(World, ImpulseAtPointMatchesEffectiveMass)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.position = Vector3(3.0f, 1.0f, 0.0f);
	const BodyId body = world.CreateBody(desc);
	const MassData mass = ComputeMass(Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f)), 10.0f);
	world.SetMassData(body, mass);

	const Vector3 arm(0.5f, -0.5f, 0.2f);
	const Vector3 normal(0.0f, 1.0f, 0.0f);
	const Vector3 armCross = Vector3::Cross(arm, normal);
	const Float32 k = 1.0f / mass.mass + Vector3::Dot(armCross, armCross * mass.inertia.Inversed());

	world.ApplyImpulseAt(body, normal * 2.0f, desc.position + arm);
	const Vector3 pointVelocity = world.GetLinearVelocity(body) + Vector3::Cross(world.GetAngularVelocity(body), arm);
	CHECK(IsNear(Vector3::Dot(pointVelocity, normal), 2.0f * k));
}

TEST(World, AngularVelocityIsInWorldSpace)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.orientation = TiltedRotation();
	desc.angularVelocity = Vector3(0.0f, Daydream::Math::HalfPI, 0.0f);
	desc.angularDamping = 0.0f;
	const BodyId body = world.CreateBody(desc);
	StepMany(world, 60);

	const Quaternion expected = Quaternion::FromAxisAngle(Vector3(0.0f, 1.0f, 0.0f), Daydream::Math::HalfPI) * desc.orientation;
	const Vector3 v(1.0f, 2.0f, 3.0f);
	CHECK(IsNear(Quaternion::RotateVector(world.GetOrientation(body), v), Quaternion::RotateVector(expected, v), 1e-3f));
}

TEST(World, FastSpinKeepsUnitQuaternion)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.angularVelocity = Vector3(12.0f, 0.0f, 16.0f);
	desc.angularDamping = 0.0f;
	const BodyId body = world.CreateBody(desc);
	StepMany(world, 10000);
	CHECK(IsNear(world.GetOrientation(body).Length(), 1.0f, 1e-6f));
	CHECK(IsNear(world.GetAngularVelocity(body), desc.angularVelocity, 0.0f));
}

TEST(World, SpinsAroundCenterOfMass)
{
	World world(NoGravity());
	BodyDesc desc;
	desc.angularVelocity = Vector3(0.0f, 0.0f, Daydream::Math::PI);
	desc.angularDamping = 0.0f;
	const BodyId body = world.CreateBody(desc);

	MassData mass = ComputeMass(Shape::MakeSphere(0.5f), 10.0f);
	mass.localCenter = Vector3(1.0f, 0.0f, 0.0f);
	world.SetMassData(body, mass);
	CHECK(IsNear(world.GetPosition(body), Vector3()));
	CHECK(IsNear(world.GetLinearVelocity(body), Vector3(0.0f, Daydream::Math::PI, 0.0f)));

	world.SetLinearVelocity(body, Vector3());
	StepMany(world, 60);        // 반 바퀴
	CHECK(IsNear(world.GetCenterOfMass(body), Vector3(1.0f, 0.0f, 0.0f)));
	CHECK(IsNear(world.GetPosition(body), Vector3(2.0f, 0.0f, 0.0f), 1e-3f));
}

// 관성이 중간인 축으로 돌리면 저절로 뒤집힌다 (자니베코프 효과)
TEST(World, GyroscopicFlipsMiddleAxis)
{
	for (const bool isEnabled : { false, true })
	{
		World world(NoGravity());
		BodyDesc desc;
		desc.angularVelocity = Vector3(0.01f, 10.0f, 0.0f);
		desc.angularDamping = 0.0f;
		desc.enableGyroscopic = isEnabled;
		const BodyId body = world.CreateBody(desc);
		world.SetMassData(body, ComputeMass(Shape::MakeBox(Vector3(1.0f, 0.5f, 0.1f)), 10.0f));

		const Float32 startEnergy = GetRotationEnergy(world, body);
		Float32 lowest = 1.0f;
		Float32 highestEnergy = startEnergy;
		for (int i = 0; i < 600; ++i)
		{
			world.Step(DeltaTime);
			lowest = std::fmin(lowest, Quaternion::RotateVector(world.GetOrientation(body), Vector3(0.0f, 1.0f, 0.0f)).y);
			highestEnergy = std::fmax(highestEnergy, GetRotationEnergy(world, body));
		}

		if (isEnabled)
		{
			CHECK(lowest < -0.9f);
			CHECK(highestEnergy < startEnergy * 1.01f);
			CHECK(GetRotationEnergy(world, body) > startEnergy * 0.1f);
		}
		else
		{
			CHECK(lowest > 0.99f);
		}
	}
}

TEST(World, SameInputGivesSameResult)
{
	Vector3 positions[2];
	Quaternion orientations[2];
	for (int run = 0; run < 2; ++run)
	{
		World world;
		BodyDesc desc;
		desc.angularVelocity = Vector3(1.0f, 2.0f, 3.0f);
		desc.enableGyroscopic = true;
		const BodyId body = world.CreateBody(desc);
		world.SetMassData(body, ComputeMass(Shape::MakeBox(Vector3(0.2f, 1.0f, 0.4f)), 50.0f));
		for (int i = 0; i < 500; ++i)
		{
			world.ApplyForceAt(body, Vector3(0.0f, 100.0f, 5.0f), world.GetPosition(body) + Vector3(0.1f, 0.0f, 0.0f));
			world.Step(DeltaTime);
		}
		positions[run] = world.GetPosition(body);
		orientations[run] = world.GetOrientation(body);
	}
	CHECK(positions[0] == positions[1]);
	CHECK(orientations[0] == orientations[1]);
}
