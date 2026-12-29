#include <random>

#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

// 슬라이더, 그리고 볼 조인트의 각도 한계
namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;
	constexpr Float32 Gravity = 9.81f;
	constexpr Float32 Pi = Daydream::Math::PI;
	const Vector3 X(1.0f, 0.0f, 0.0f);
	const Vector3 Y(0.0f, 1.0f, 0.0f);
	const Vector3 Z(0.0f, 0.0f, 1.0f);

	BodyId AddBody(World& _world, BodyType _type, const Shape& _shape, const Vector3& _position, const Quaternion& _orientation = Quaternion())
	{
		BodyDesc body;
		body.type = _type;
		body.position = _position;
		body.orientation = _orientation;
		body.angularDamping = 0.0f;
		const BodyId id = _world.CreateBody(body);
		ShapeDesc shape;
		shape.shape = _shape;
		(void)_world.AddShape(id, shape);
		return id;
	}

	BodyId AddBox(World& _world, const Vector3& _position, const Vector3& _halfExtents = Vector3(0.3f, 0.2f, 0.1f))
	{
		return AddBody(_world, BodyType::Dynamic, Shape::MakeBox(_halfExtents), _position);
	}

	BodyId AddAnchor(World& _world, BodyType _type = BodyType::Static)
	{
		BodyDesc desc;
		desc.type = _type;
		return _world.CreateBody(desc);
	}

	JointDesc MakeDesc(JointType _type, BodyId _a, BodyId _b, const Vector3& _anchor, const Vector3& _axis)
	{
		JointDesc desc;
		desc.type = _type;
		desc.bodyA = _a;
		desc.bodyB = _b;
		desc.anchor = _anchor;
		desc.axis = _axis;
		return desc;
	}

	void Run(World& _world, int _steps)
	{
		for (int i = 0; i < _steps; ++i)
			_world.Step(DeltaTime);
	}

	WorldDesc NoGravity()
	{
		WorldDesc desc = AlwaysAwake();
		desc.gravity = Vector3();
		return desc;
	}

	Vector3 Rotate(const World& _world, BodyId _id, const Vector3& _vector)
	{
		return Quaternion::RotateVector(_world.GetOrientation(_id), _vector);
	}

	Float32 GetAngle(const Vector3& _a, const Vector3& _b)
	{
		return std::atan2(Vector3::Cross(_a, _b).Length(), Vector3::Dot(_a, _b));
	}

	// 조인트의 식을 쓰지 않고 잰 비틀림. B의 축을 가장 짧은 길로 A의 축에 눕힌 뒤, 옆을 보는 화살표가 얼마나 돌아갔는지 본다
	// 처음 자세가 같은 두 바디만 잴 수 있다
	Float32 MeasureTwist(const World& _world, BodyId _a, BodyId _b, const Vector3& _axis)
	{
		const Vector3 side = Vector3::Cross(_axis, std::abs(_axis.x) < 0.5f ? X : Y).Normalized();
		const Vector3 axisA = Rotate(_world, _a, _axis);
		const Vector3 axisB = Rotate(_world, _b, _axis);
		const Quaternion back = Quaternion::FromAxisAngle(Vector3::Cross(axisB, axisA), GetAngle(axisB, axisA));
		const Vector3 sideA = Rotate(_world, _a, side);
		const Vector3 sideB = Quaternion::RotateVector(back, Rotate(_world, _b, side));
		return std::atan2(Vector3::Dot(Vector3::Cross(sideA, sideB), axisA), Vector3::Dot(sideA, sideB));
	}

	struct Momentum
	{
		Vector3 linear;
		Vector3 angular;
	};

	Momentum Measure(const World& _world, BodyId _a, BodyId _b)
	{
		Momentum total;
		for (const BodyId id : { _a, _b })
		{
			const MassData& mass = _world.GetMassData(id);
			const Matrix3x3 rotation = Matrix3x3::CreateRotation(_world.GetOrientation(id));
			const Vector3 linear = _world.GetLinearVelocity(id) * mass.mass;
			total.linear += linear;
			total.angular += _world.GetAngularVelocity(id) * (rotation.Transposed() * mass.inertia * rotation)
				+ Vector3::Cross(_world.GetCenterOfMass(id), linear);
		}
		return total;
	}
}

TEST(Slider, SlidesOnlyAlongAxis)
{
	// 30도 기운 레일. 이은 점이 질량중심에서 벗어나 있어도 비탈의 빠르기로 내려가고, 옆으로 벌어지거나 돌지 않는다
	World world(AlwaysAwake());
	const Vector3 axis(std::cos(Pi / 6.0f), -std::sin(Pi / 6.0f), 0.0f);
	const BodyId rail = AddAnchor(world);
	const Vector3 start(0.5f, 0.7f, 0.4f);
	const BodyId box = AddBox(world, start);
	const JointId slider = world.CreateJoint(MakeDesc(JointType::Slider, rail, box, Vector3(), axis * 3.0f));
	CHECK(world.GetSliderDistance(slider) == 0.0f);
	Run(world, 60);
	const Vector3 moved = world.GetPosition(box) - start;
	CHECK(IsNear(world.GetLinearVelocity(box), axis * (Gravity * 0.5f), 0.01f));
	CHECK(IsNear(world.GetSliderDistance(slider), Gravity * 0.25f, 0.05f));
	CHECK(IsNear(moved, axis * world.GetSliderDistance(slider), 1e-3f));
	CHECK(GetAngle(Rotate(world, box, X), X) < 1e-3f && GetAngle(Rotate(world, box, Y), Y) < 1e-3f);

	world.ApplyAngularImpulse(box, Vector3(3.0f, 5.0f, 7.0f));
	Run(world, 1);
	CHECK(world.GetAngularVelocity(box).Length() < 1e-3f);
}

TEST(Slider, StopsAtLimits)
{
	// 옆으로 튀어나온 무거운 승강기가 떨어지고 솟구쳐도 두 끝을 넘지 않는다
	for (const bool isFlipped : { false, true })
	{
		World world(AlwaysAwake());
		const BodyId shaft = AddAnchor(world);
		const BodyId box = AddBox(world, Vector3(1.0f, 0.0f, 0.5f), Vector3(1.0f, 0.2f, 0.5f));
		JointDesc desc = MakeDesc(JointType::Slider, isFlipped ? box : shaft, isFlipped ? shaft : box, Vector3(), isFlipped ? Y * -1.0f : Y);
		desc.enableLimit = true;
		desc.lowerDistance = -2.0f;
		desc.upperDistance = 1.0f;
		const JointId slider = world.CreateJoint(desc);
		const Float32 weight = world.GetMassData(box).mass * Gravity;
		for (const bool isUp : { false, true, false })
		{
			Float32 low = 100.0f, high = -100.0f;
			for (int i = 0; i < 180; ++i)
			{
				if (isUp)
					world.ApplyForce(box, Y * (weight * 3.0f));
				world.Step(DeltaTime);
				low = std::fmin(low, world.GetSliderDistance(slider));
				high = std::fmax(high, world.GetSliderDistance(slider));
			}
			CHECK(low > -2.005f && high < 1.005f);
			CHECK(IsNear(world.GetSliderDistance(slider), isUp ? 1.0f : -2.0f, 1e-3f));
			CHECK(IsNear(world.GetPosition(box), Vector3(1.0f, isUp ? 1.0f : -2.0f, 0.5f), 2e-3f));
			CHECK(world.GetLinearVelocity(box).Length() < 1e-3f);
			CHECK(IsNear(world.GetJointForce(slider).y, (isUp ? -2.0f : 1.0f) * (isFlipped ? -weight : weight), weight * 1e-3f));
		}
	}
}

TEST(Slider, SolvesAtOnce)
{
	// 축을 밀 때 옆과 회전까지 묶어서 주므로, 질량중심이 멀리 있어도 한 번만 풀어서 다 맞는다
	std::mt19937 random(3);
	std::uniform_real_distribution<Float32> value(-1.0f, 1.0f);
	const auto next = [&] { return Vector3(value(random), value(random), value(random)); };
	Float32 worst = 0.0f, worstMomentum = 0.0f, worstForce = 0.0f;
	for (int i = 0; i < 200; ++i)
	{
		WorldDesc settings = NoGravity();
		settings.substeps = 1;
		settings.velocityIterations = 1;
		World world(settings);
		const BodyId a = i % 2 == 0 ? AddAnchor(world) : AddBox(world, next(), Vector3(0.5f, 0.1f, 0.3f));
		const BodyId b = AddBox(world, next() * 2.0f);
		JointDesc desc = MakeDesc(JointType::Slider, a, b, next(), next());
		desc.enableLimit = i % 4 < 2;               // 한 자리에 묶이거나, 모터로 정한 빠르기로 간다
		desc.motorSpeed = 0.7f;
		desc.maxMotorForce = i % 4 < 2 ? 0.0f : 1e9f;
		const JointId slider = world.CreateJoint(desc);
		for (const BodyId id : { a, b })
		{
			world.SetLinearVelocity(id, next() * 3.0f);
			world.SetAngularVelocity(id, next() * 3.0f);
		}
		const Momentum before = Measure(world, a, b);
		const Vector3 centers[2] = { world.GetCenterOfMass(a), world.GetCenterOfMass(b) };
		const Vector3 velocity = world.GetLinearVelocity(b);
		world.Step(1e-4f);
		const Vector3 force = (world.GetLinearVelocity(b) - velocity) * (world.GetMassData(b).mass / 1e-4f);
		worstForce = std::fmax(worstForce, (world.GetJointForce(slider) - force).Length() / force.Length());

		// B 쪽 점에서 잰 상대 속도. A가 도는 만큼은 뺀다
		const Vector3 speed = world.GetLinearVelocity(b) + Vector3::Cross(world.GetAngularVelocity(b), desc.anchor - centers[1])
			- world.GetLinearVelocity(a) - Vector3::Cross(world.GetAngularVelocity(a), desc.anchor - centers[0]);
		const Vector3 expected = desc.enableLimit ? Vector3() : desc.axis.Normalized() * 0.7f;
		worst = std::fmax(worst, (speed - expected).Length());
		worst = std::fmax(worst, (world.GetAngularVelocity(b) - world.GetAngularVelocity(a)).Length());
		if (i % 2 == 1)
		{
			const Momentum after = Measure(world, a, b);
			worstMomentum = std::fmax(worstMomentum, (after.linear - before.linear).Length() / before.linear.Length());
			worstMomentum = std::fmax(worstMomentum, (after.angular - before.angular).Length() / before.angular.Length());
		}
	}
	std::printf("    speed error %g m/s, momentum %g, force %g\n", worst, worstMomentum, worstForce);
	CHECK(worstForce < 1e-3f);
	CHECK(worst < 5e-3f);           // 그 사이에 조금 움직인 만큼. 처음 속도는 3m/s 안팎이다
	CHECK(worstMomentum < 2e-3f);
}

TEST(Slider, MotorMovesWithinForce)
{
	World world(NoGravity());
	const BodyId rail = AddAnchor(world);
	const BodyId box = AddBox(world, Vector3(0.0f, 1.0f, 0.0f));
	const Float32 mass = world.GetMassData(box).mass;
	JointDesc desc = MakeDesc(JointType::Slider, rail, box, Vector3(), X);
	desc.motorSpeed = 3.0f;
	desc.maxMotorForce = mass * 2.0f;
	const JointId slider = world.CreateJoint(desc);
	Run(world, 30);
	CHECK(IsNear(world.GetLinearVelocity(box).x, 1.0f, 1e-3f));         // 힘 ÷ 질량으로 빨라진다
	CHECK(IsNear(world.GetJointForce(slider).x, mass * 2.0f, mass * 0.01f));
	Run(world, 120);
	CHECK(IsNear(world.GetLinearVelocity(box).x, 3.0f, 1e-3f));
	world.SetSliderMotor(slider, 0.0f, 0.0f);
	Run(world, 60);
	CHECK(IsNear(world.GetLinearVelocity(box).x, 3.0f, 1e-3f));
}

TEST(Slider, ElevatorSleepsAndWakes)
{
	for (const Float32 strength : { 0.95f, 1.05f })
	{
		World world;
		const BodyId shaft = AddAnchor(world);
		const BodyId box = AddBox(world, Vector3(0.4f, 0.0f, 0.0f));
		JointDesc desc = MakeDesc(JointType::Slider, shaft, box, Vector3(), Y);
		desc.enableLimit = true;
		desc.upperDistance = 2.0f;
		const JointId slider = world.CreateJoint(desc);
		Run(world, 60);
		CHECK(!world.IsAwake(box));
		world.SetSliderMotor(slider, 1.0f, world.GetMassData(box).mass * Gravity * strength);
		CHECK(world.IsAwake(box));
		Run(world, 480);
		CHECK(IsNear(world.GetSliderDistance(slider), strength > 1.0f ? 2.0f : 0.0f, 1e-3f));
		CHECK(!world.IsAwake(box));
	}
}

TEST(Slider, RailCarriesAndTurnsBody)
{
	// 도는 팔에 달린 상자. 축도 함께 돌고, 풀어 두면 바깥으로 미끄러져 나간다
	for (const bool isHeld : { true, false })
	{
		World world(NoGravity());
		const BodyId arm = AddAnchor(world, BodyType::Kinematic);
		const BodyId box = AddBox(world, Vector3(1.0f, 0.0f, 0.0f));
		JointDesc desc = MakeDesc(JointType::Slider, arm, box, Vector3(1.0f, 0.0f, 0.0f), X);
		desc.enableLimit = isHeld;
		const JointId slider = world.CreateJoint(desc);
		world.SetAngularVelocity(arm, Y * 2.0f);
		world.SetLinearVelocity(box, Vector3(0.0f, 0.0f, -2.0f));
		world.SetAngularVelocity(box, Y * 2.0f);
		Run(world, 60);
		const Vector3 direction = Rotate(world, arm, X);
		const Float32 radius = Vector3::Dot(world.GetPosition(box), direction);
		CHECK(IsNear(world.GetPosition(box), direction * radius, 0.01f));
		CHECK(GetAngle(Rotate(world, box, X), direction) < 0.01f);
		CHECK(IsNear(world.GetSliderDistance(slider), radius - 1.0f, 1e-3f));
		CHECK(IsNear(radius, isHeld ? 1.0f : std::cosh(2.0f), isHeld ? 0.01f : 0.1f));      // r'' = ω²r
	}
}

TEST(Slider, PushedPastLimitComesBackSlowly)
{
	World world(NoGravity());
	const BodyId rail = AddAnchor(world);
	const BodyId box = AddBox(world, Vector3(0.0f, 0.5f, 0.0f));
	JointDesc desc = MakeDesc(JointType::Slider, rail, box, Vector3(), X);
	desc.enableLimit = true;
	desc.lowerDistance = -1.0f;
	desc.upperDistance = 1.0f;
	const JointId slider = world.CreateJoint(desc);
	for (const Float32 side : { 1.0f, -1.0f })
	{
		world.SetTransform(box, Vector3(3.0f * side, 0.5f, 0.0f), Quaternion());
		for (int i = 0; i < 120; ++i)
		{
			const Float32 before = world.GetSliderDistance(slider);
			world.Step(DeltaTime);
			CHECK(world.GetLinearVelocity(box).Length() < 1e-3f);
			CHECK(std::abs(world.GetSliderDistance(slider) - before) < 3.1f * DeltaTime);
			CHECK(GetAngle(Rotate(world, box, X), X) < 1e-4f);
		}
		CHECK(IsNear(world.GetSliderDistance(slider), side, 1e-3f));
	}
}

TEST(Slider, SpringSagsSidewaysButKeepsLimit)
{
	// 스프링이면 옆으로는 처지지만 축의 한계는 단단하다. 처지는 길이는 g / ω²
	World world(AlwaysAwake());
	const BodyId rail = AddAnchor(world);
	const BodyId box = AddBox(world, Vector3());
	JointDesc desc = MakeDesc(JointType::Slider, rail, box, Vector3(), X);
	desc.frequency = 2.0f;
	desc.enableLimit = true;
	desc.upperDistance = 1.0f;
	const JointId slider = world.CreateJoint(desc);
	for (int i = 0; i < 300; ++i)
	{
		world.ApplyForce(box, X * (world.GetMassData(box).mass * 5.0f));
		world.Step(DeltaTime);
		CHECK(world.GetSliderDistance(slider) < 1.005f);
	}
	const Float32 omega = 2.0f * Pi * 2.0f;
	CHECK(IsNear(world.GetSliderDistance(slider), 1.0f, 2e-3f));
	CHECK(IsNear(world.GetPosition(box).y, -Gravity / (omega * omega), 2e-3f));
}

TEST(BallLimit, AnglesMatchRotation)
{
	World world(NoGravity());
	const BodyId a = AddAnchor(world, BodyType::Kinematic);
	const BodyId b = AddBox(world, Vector3());
	const Vector3 axis = Vector3(1.0f, 2.0f, -0.5f).Normalized();
	const Vector3 side = Vector3::Cross(axis, X).Normalized();
	const JointId joint = world.CreateJoint(MakeDesc(JointType::Ball, a, b, Vector3(), axis * 2.0f));
	for (const Quaternion& base : { Quaternion(), TiltedRotation() })
	{
		world.SetTransform(a, Vector3(), base);
		for (const Float32 swing : { 0.0f, 0.5f, 1.5f, 2.8f })
		{
			for (const Float32 twist : { -3.0f, -1.0f, 0.0f, 0.4f, 2.5f })
			{
				const Quaternion turn = Quaternion::FromAxisAngle(side, swing) * Quaternion::FromAxisAngle(axis, twist);
				world.SetTransform(b, Vector3(), base * turn);
				CHECK(IsNear(world.GetConeAngle(joint), swing, 1e-3f));
				CHECK(IsNear(world.GetTwistAngle(joint), twist, 2e-3f));
				CHECK(IsNear(MeasureTwist(world, a, b, axis), twist, 2e-3f));
			}
		}
	}
}

TEST(BallLimit, ConeStopsEveryDirection)
{
	// 아래로 뻗은 팔을 여덟 방향으로 민다. 어느 쪽으로든 같은 각도에서 멈추고, 제 축으로는 자유롭게 돈다
	for (int i = 0; i < 8; ++i)
	{
		for (const Float32 cone : { 0.2f, 1.0f, 2.0f })
		{
			World world(NoGravity());
			const BodyId anchor = AddAnchor(world);
			const BodyId arm = AddBox(world, Vector3(0.0f, -0.6f, 0.0f), Vector3(0.1f, 0.5f, 0.1f));
			JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), Y);
			desc.enableCone = true;
			desc.coneAngle = cone;
			const JointId joint = world.CreateJoint(desc);
			const Float32 angle = static_cast<Float32>(i) * Pi / 4.0f;
			const Vector3 torqueAxis(std::cos(angle), 0.0f, std::sin(angle));
			Float32 largest = 0.0f;
			for (int k = 0; k < 240; ++k)
			{
				world.ApplyTorque(arm, torqueAxis * 100.0f);
				world.Step(DeltaTime);
				largest = std::fmax(largest, world.GetConeAngle(joint));
			}
			CHECK(largest < cone + 0.01f);
			CHECK(IsNear(GetAngle(Rotate(world, arm, Y), Y), cone, 0.005f));
			CHECK(world.GetAngularVelocity(arm).Length() < 0.05f);
			CHECK(IsNear(Quaternion::RotateVector(world.GetOrientation(arm).Conjugate(), Vector3() - world.GetPosition(arm)),
				Vector3(0.0f, 0.6f, 0.0f), 2e-3f));

			const Vector3 bone = Rotate(world, arm, Y);
			world.ApplyAngularImpulse(arm, bone * 5.0f);
			world.Step(DeltaTime);
			CHECK(Vector3::Dot(world.GetAngularVelocity(arm), bone) > 0.5f);
		}
	}
}

TEST(BallLimit, TwistStopsWhileBent)
{
	// 꺾인 채로 제 축으로 비튼다. 기운 각도와 상관없이 같은 만큼에서 멈춘다
	for (const Float32 bend : { 0.0f, 0.6f, 1.5f, 2.4f })
	{
		for (const Float32 side : { 1.0f, -1.0f })
		{
			World world(NoGravity());
			const BodyId anchor = AddAnchor(world);
			const BodyId arm = AddBox(world, Vector3(), Vector3(0.1f, 0.5f, 0.1f));
			JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), Y);
			desc.enableLimit = true;
			desc.lowerAngle = -0.4f;
			desc.upperAngle = 0.7f;
			const JointId joint = world.CreateJoint(desc);
			world.SetTransform(arm, Vector3(), Quaternion::FromAxisAngle(Vector3(1.0f, 0.0f, 1.0f), bend));
			Float32 low = 0.0f, high = 0.0f;
			for (int i = 0; i < 180; ++i)
			{
				world.SetAngularVelocity(arm, world.GetAngularVelocity(arm) * 0.9f);
				world.ApplyTorque(arm, Rotate(world, arm, Y) * (side * 5.0f));
				world.Step(DeltaTime);
				low = std::fmin(low, world.GetTwistAngle(joint));
				high = std::fmax(high, world.GetTwistAngle(joint));
			}
			CHECK(low > -0.41f && high < 0.71f);
			CHECK(IsNear(MeasureTwist(world, anchor, arm, Y), side > 0.0f ? 0.7f : -0.4f, 0.01f));
		}
	}
}

TEST(BallLimit, FreeInsideLimits)
{
	// 한계에 닿지 않는 동안은 한계가 없는 것과 비트까지 같다
	Vector3 positions[2];
	Quaternion orientations[2];
	for (int limited = 0; limited < 2; ++limited)
	{
		World world(AlwaysAwake());
		const BodyId anchor = AddAnchor(world);
		const BodyId arm = AddBox(world, Vector3(0.5f, -0.5f, 0.0f));
		JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), Vector3(1.0f, -1.0f, 0.0f));
		desc.enableLimit = limited == 1;
		desc.lowerAngle = -3.1f;
		desc.upperAngle = 3.1f;
		desc.enableCone = limited == 1;
		desc.coneAngle = 2.9f;
		(void)world.CreateJoint(desc);
		world.SetAngularVelocity(arm, Vector3(0.5f, 0.3f, 0.2f));
		Run(world, 120);
		positions[limited] = world.GetPosition(arm);
		orientations[limited] = world.GetOrientation(arm);
	}
	CHECK(positions[0] == positions[1]);
	CHECK(orientations[0].x == orientations[1].x && orientations[0].y == orientations[1].y
		&& orientations[0].z == orientations[1].z && orientations[0].w == orientations[1].w);
}

TEST(BallLimit, PushedPastLimitComesBackSlowly)
{
	World world(NoGravity());
	const BodyId anchor = AddAnchor(world);
	const BodyId arm = AddBox(world, Vector3(0.0f, -0.6f, 0.0f), Vector3(0.1f, 0.5f, 0.1f));
	JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), Y);
	desc.enableLimit = true;
	desc.lowerAngle = -0.3f;
	desc.upperAngle = 0.3f;
	desc.enableCone = true;
	desc.coneAngle = 0.5f;
	const JointId joint = world.CreateJoint(desc);
	const Quaternion turn = Quaternion::FromAxisAngle(Vector3(1.0f, 0.0f, 0.4f), 2.0f) * Quaternion::FromAxisAngle(Y, 1.5f);
	world.SetTransform(arm, Quaternion::RotateVector(turn, Vector3(0.0f, -0.6f, 0.0f)), turn);
	for (int i = 0; i < 180; ++i)
	{
		const Quaternion before = world.GetOrientation(arm);
		world.Step(DeltaTime);
		CHECK(world.GetAngularVelocity(arm).Length() < 0.01f);
		const Quaternion change = world.GetOrientation(arm) * before.Conjugate();
		CHECK(2.0f * Vector3(change.x, change.y, change.z).Length() < 8.0f * DeltaTime);
	}
	CHECK(world.GetConeAngle(joint) < 0.505f);
	CHECK(std::abs(world.GetTwistAngle(joint)) < 0.305f);
}

TEST(BallLimit, ClosedLimitsActLikeFixed)
{
	World world(AlwaysAwake());
	const BodyId anchor = AddAnchor(world);
	const BodyId arm = AddBox(world, Vector3(0.6f, 0.0f, 0.0f), Vector3(0.5f, 0.1f, 0.1f));
	JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), X);
	desc.enableLimit = true;
	desc.enableCone = true;
	const JointId joint = world.CreateJoint(desc);
	Float32 worst = 0.0f;
	for (int i = 0; i < 300; ++i)
	{
		world.ApplyTorque(arm, Vector3(20.0f, 0.0f, 0.0f) * std::sin(i * 0.1f));
		world.Step(DeltaTime);
		worst = std::fmax(worst, std::fmax(world.GetConeAngle(joint), std::abs(world.GetTwistAngle(joint))));
	}
	std::printf("    worst %g rad\n", worst);
	CHECK(worst < 0.01f);
}

TEST(BallLimit, KeepsMomentum)
{
	// 우주에서 서로 비트는 두 팔이 한계에 계속 부딪혀도 전체 운동량은 그대로다
	World world(NoGravity());
	const BodyId a = AddBox(world, Vector3(0.0f, 0.5f, 0.0f), Vector3(0.1f, 0.5f, 0.2f));
	const BodyId b = AddBox(world, Vector3(0.0f, -0.5f, 0.0f), Vector3(0.2f, 0.5f, 0.1f));
	JointDesc desc = MakeDesc(JointType::Ball, a, b, Vector3(), Y);
	desc.enableLimit = true;
	desc.lowerAngle = -0.5f;
	desc.upperAngle = 0.5f;
	desc.enableCone = true;
	desc.coneAngle = 0.8f;
	const JointId joint = world.CreateJoint(desc);
	world.SetAngularVelocity(a, Vector3(2.0f, 3.0f, 1.0f));
	world.SetAngularVelocity(b, Vector3(-3.0f, -4.0f, 2.0f));
	const Momentum before = Measure(world, a, b);
	Float32 cone = 0.0f, twist = 0.0f;
	world.Step(DeltaTime);
	for (int i = 0; i < 60; ++i)
	{
		world.Step(DeltaTime);
		cone = std::fmax(cone, world.GetConeAngle(joint));
		twist = std::fmax(twist, std::abs(world.GetTwistAngle(joint)));
	}
	const Momentum after = Measure(world, a, b);
	CHECK(cone > 0.7f || twist > 0.45f);
	CHECK(cone < 0.82f && twist < 0.52f);
	CHECK(IsNear(after.linear, before.linear, 0.05f));
	// 자이로 효과를 끄면 방향이 바뀌는 만큼 각운동량이 조금 달라진다. 크게 벗어나지만 않으면 된다
	CHECK((after.angular - before.angular).Length() < before.angular.Length() * 0.5f);
}

TEST(BallLimit, FoldedBackDoesNotExplode)
{
	// 벌어짐을 막지 않고 비틀림만 막은 팔이 정반대로 접힌다. 비틀림이 정해지지 않는 자리다
	World world(NoGravity());
	const BodyId anchor = AddAnchor(world);
	const BodyId arm = AddBox(world, Vector3(0.0f, -0.6f, 0.0f), Vector3(0.1f, 0.5f, 0.2f));
	JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), Y);
	desc.enableLimit = true;
	desc.lowerAngle = -0.1f;
	desc.upperAngle = 0.1f;
	(void)world.CreateJoint(desc);
	world.SetAngularVelocity(arm, Vector3(3.0f, 0.02f, 0.1f));
	Float32 fastest = 0.0f;
	for (int i = 0; i < 600; ++i)
	{
		const Quaternion before = world.GetOrientation(arm);
		world.Step(DeltaTime);
		const Quaternion change = world.GetOrientation(arm) * before.Conjugate();
		fastest = std::fmax(fastest, 2.0f * Vector3(change.x, change.y, change.z).Length() / DeltaTime);
	}
	std::printf("    fastest %g rad/s\n", fastest);
	CHECK(fastest < 30.0f);
	CHECK(world.GetAngularVelocity(arm).Length() < 6.0f);
}

TEST(BallLimit, ExactlyBackwardIsHandled)
{
	// 정반대를 보면 비틀림도, 어느 쪽으로 벌어졌는지도 정해지지 않는다. 그래도 숫자가 망가지지 않고 원뿔 안으로 돌아온다
	for (const bool hasCone : { true, false })
	{
		World world(NoGravity());
		const BodyId anchor = AddAnchor(world);
		const BodyId arm = AddBox(world, Vector3());
		JointDesc desc = MakeDesc(JointType::Ball, anchor, arm, Vector3(), Y);
		desc.enableLimit = true;
		desc.enableCone = hasCone;
		desc.coneAngle = 1.0f;
		const JointId joint = world.CreateJoint(desc);
		world.SetTransform(arm, Vector3(), Quaternion(0.0f, 0.0f, 1.0f, 0.0f));
		CHECK(Rotate(world, arm, Y) == Y * -1.0f);
		Run(world, 180);
		CHECK(hasCone ? world.GetConeAngle(joint) < 1.005f : world.GetConeAngle(joint) > 3.1f);
		CHECK(world.GetAngularVelocity(arm).Length() < 0.01f);
	}
}

TEST(BallLimit, RagdollsSettle)
{
	// 몸통에 머리와 팔다리를 두 마디씩 단 인형 여덟을 떨어뜨린다. 한계를 넘지 않고 모두 잠든다
	World world;
	(void)AddBody(world, BodyType::Static, Shape::MakeBox(Vector3(20.0f, 1.0f, 20.0f)), Vector3(0.0f, -1.0f, 0.0f));
	DreamTL::Array<JointId> joints;
	const auto attach = [&](BodyId _parent, BodyId _child, const Vector3& _anchor, const Vector3& _axis)
	{
		JointDesc desc = MakeDesc(JointType::Ball, _parent, _child, _anchor, _axis);
		desc.enableLimit = true;
		desc.lowerAngle = -0.4f;
		desc.upperAngle = 0.4f;
		desc.enableCone = true;
		desc.coneAngle = 0.8f;
		world.SetDamping(_child, 0.1f, 2.0f);           // 관절의 뻑뻑함. 없으면 공중에 뜬 팔이 진자처럼 끝없이 흔들린다
		joints.Add(world.CreateJoint(desc));
	};
	for (int i = 0; i < 8; ++i)
	{
		const Vector3 base(static_cast<Float32>(i % 2) * 0.5f, 2.0f + static_cast<Float32>(i) * 1.8f, static_cast<Float32>(i % 3) * 0.3f);
		const BodyId torso = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.2f, 0.3f, 0.12f)), base);
		const BodyId head = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.13f), base + Vector3(0.0f, 0.5f, 0.0f));
		attach(torso, head, base + Vector3(0.0f, 0.34f, 0.0f), Y);
		for (const Vector3& offset : { Vector3(0.32f, 0.2f, 0.0f), Vector3(-0.32f, 0.2f, 0.0f), Vector3(0.12f, -0.36f, 0.0f), Vector3(-0.12f, -0.36f, 0.0f) })
		{
			BodyId parent = torso;
			for (int k = 0; k < 2; ++k)
			{
				const Vector3 top = base + offset - Y * (static_cast<Float32>(k) * 0.4f);
				const BodyId bone = AddBody(world, BodyType::Dynamic, Shape::MakeCapsule(0.12f, 0.07f), top - Y * 0.2f);
				attach(parent, bone, top, Y * -1.0f);
				parent = bone;
			}
		}
		world.SetAngularVelocity(torso, Vector3(1.0f, 0.5f, static_cast<Float32>(i) - 3.5f));
	}
	Float32 cone = 0.0f, twist = 0.0f;
	for (int i = 0; i < 900; ++i)
	{
		world.Step(DeltaTime);
		if (i >= 600)
		{
			for (const JointId joint : joints)
			{
				cone = std::fmax(cone, world.GetConeAngle(joint));
				twist = std::fmax(twist, std::abs(world.GetTwistAngle(joint)));
			}
		}
	}
	std::printf("    cone %g, twist %g, awake %u\n", cone, twist, world.GetAwakeBodyCount());
	CHECK(cone < 0.85f);
	CHECK(twist < 0.45f);
	CHECK(world.GetAwakeBodyCount() == 0);
}
