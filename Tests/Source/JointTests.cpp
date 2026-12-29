#include "RandomShapes.h"
#include "TestFramework.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;
	constexpr Float32 Gravity = 9.81f;
	constexpr Float32 Pi = Daydream::Math::PI;
	const Vector3 X(1.0f, 0.0f, 0.0f);
	const Vector3 Y(0.0f, 1.0f, 0.0f);
	const Vector3 Z(0.0f, 0.0f, 1.0f);

	BodyId AddBody(World& _world, BodyType _type, const Shape& _shape, const Vector3& _position,
		const Quaternion& _orientation = Quaternion(), Float32 _density = 1000.0f)
	{
		BodyDesc body;
		body.type = _type;
		body.position = _position;
		body.orientation = _orientation;
		body.angularDamping = 0.0f;
		const BodyId id = _world.CreateBody(body);
		ShapeDesc shape;
		shape.shape = _shape;
		shape.density = _density;
		(void)_world.AddShape(id, shape);
		return id;
	}

	// 모양이 없는 고정된 바디. 매달 곳으로 쓴다
	BodyId AddAnchor(World& _world, const Vector3& _position = Vector3())
	{
		BodyDesc desc;
		desc.type = BodyType::Static;
		desc.position = _position;
		return _world.CreateBody(desc);
	}

	JointDesc MakeDesc(JointType _type, BodyId _a, BodyId _b, const Vector3& _anchor, const Vector3& _axis = Vector3(0.0f, 1.0f, 0.0f))
	{
		JointDesc desc;
		desc.type = _type;
		desc.bodyA = _a;
		desc.bodyB = _b;
		desc.anchor = _anchor;
		desc.axis = _axis;
		return desc;
	}

	Pose GetPose(const World& _world, BodyId _id)
	{
		return Pose{ _world.GetPosition(_id), _world.GetOrientation(_id) };
	}

	// 조인트의 식을 쓰지 않고 바디의 자세만으로 벌어진 정도를 잰다
	struct Link
	{
		BodyId a;
		BodyId b;
		Vector3 anchorA, anchorB;
		Vector3 axisA, axisB;
		Pose relative;
		bool isSlider = false;

		Link(const World& _world, const JointDesc& _desc)
			: a(_desc.bodyA), b(_desc.bodyB)
		{
			const Pose poseA = GetPose(_world, a);
			const Pose poseB = GetPose(_world, b);
			anchorA = poseA.InverseTransformPoint(_desc.anchor);
			anchorB = poseB.InverseTransformPoint(_desc.type == JointType::Distance ? _desc.anchorB : _desc.anchor);
			axisA = Quaternion::RotateVector(poseA.orientation.Conjugate(), _desc.axis.Normalized());
			axisB = Quaternion::RotateVector(poseB.orientation.Conjugate(), _desc.axis.Normalized());
			relative = poseA.InverseTransformPose(poseB);
			isSlider = _desc.type == JointType::Slider;
		}

		Float32 GetGap(const World& _world) const
		{
			const Vector3 gap = GetPose(_world, b).TransformPoint(anchorB) - GetPose(_world, a).TransformPoint(anchorA);
			const Vector3 axis = Quaternion::RotateVector(_world.GetOrientation(a), axisA);
			return (isSlider ? gap - axis * Vector3::Dot(gap, axis) : gap).Length();
		}

		Float32 GetAxisGap(const World& _world) const
		{
			return (Quaternion::RotateVector(_world.GetOrientation(b), axisB) - Quaternion::RotateVector(_world.GetOrientation(a), axisA)).Length();
		}

		Float32 GetTurnGap(const World& _world) const
		{
			const Quaternion now = GetPose(_world, a).InverseTransformPose(GetPose(_world, b)).orientation;
			const Quaternion turn = now * relative.orientation.Conjugate();
			return 2.0f * Vector3(turn.x, turn.y, turn.z).Length();
		}
	};

	void StepSeconds(World& _world, Float32 _seconds)
	{
		const int count = static_cast<int>(_seconds / DeltaTime + 0.5f);
		for (int i = 0; i < count; ++i)
			_world.Step(DeltaTime);
	}

	WorldDesc NoGravity()
	{
		WorldDesc desc = AlwaysAwake();
		desc.gravity = Vector3();
		return desc;
	}
}

TEST(Joint, StopsOnlyTheForbiddenMotion)
{
	// 제멋대로 움직이던 두 바디를 이으면 이은 점이 벌어지는 속도만 사라진다. 운동량은 그대로이고 에너지는 늘지 않는다
	constexpr Float32 SmallTime = 0.001f;
	std::mt19937 random(1);
	Float32 worstGap = 0.0f, worstTurn = 0.0f, worstMomentum = 0.0f, worstSpin = 0.0f, worstEnergy = 0.0f, freeSpeed = 0.0f;
	for (int i = 0; i < 500; ++i)
	{
		WorldDesc settings = NoGravity();
		settings.substeps = 1;
		settings.velocityIterations = 3;
		World world(settings);
		const JointType type = static_cast<JointType>(i % 5);
		const bool isHanging = i % 10 >= 5;
		const BodyId a = AddBody(world, isHanging ? BodyType::Static : BodyType::Dynamic, RandomShape(random, ShapeType::Box),
			RandomVector(random, -1.0f, 1.0f), RandomRotation(random));
		const BodyId b = AddBody(world, BodyType::Dynamic, RandomShape(random, ShapeType::Hull),
			RandomVector(random, -1.0f, 1.0f), RandomRotation(random));
		JointDesc desc = MakeDesc(type, a, b, RandomVector(random, -1.0f, 1.0f), RandomVector(random, -1.0f, 1.0f));
		desc.anchorB = RandomVector(random, -1.0f, 1.0f);
		(void)world.CreateJoint(desc);
		for (const BodyId id : { a, b })
		{
			world.SetLinearVelocity(id, RandomVector(random, -2.0f, 2.0f));
			world.SetAngularVelocity(id, RandomVector(random, -2.0f, 2.0f));
		}

		struct Total
		{
			Vector3 momentum;
			Vector3 spin;
			Float32 energy = 0.0f;
		};
		const Vector3 centers[2] = { world.GetCenterOfMass(a), world.GetCenterOfMass(b) };
		const Matrix3x3 rotations[2] = { Matrix3x3::CreateRotation(world.GetOrientation(a)), Matrix3x3::CreateRotation(world.GetOrientation(b)) };
		const auto measure = [&]
		{
			Total total;
			for (int k = isHanging ? 1 : 0; k < 2; ++k)
			{
				const BodyId id = k == 0 ? a : b;
				const MassData& mass = world.GetMassData(id);
				const Vector3 momentum = world.GetLinearVelocity(id) * mass.mass;
				const Vector3 spin = world.GetAngularVelocity(id) * (rotations[k].Transposed() * mass.inertia * rotations[k]);
				total.momentum += momentum;
				total.spin += spin + Vector3::Cross(centers[k], momentum);
				total.energy += 0.5f * (Vector3::Dot(momentum, world.GetLinearVelocity(id)) + Vector3::Dot(spin, world.GetAngularVelocity(id)));
			}
			return total;
		};
		const Total before = measure();
		const Link link(world, desc);
		const Float32 length = link.GetGap(world);
		const Vector3 spinBefore = world.GetAngularVelocity(b) - world.GetAngularVelocity(a);
		world.Step(SmallTime);
		const Total after = measure();

		// 잇지 않았다면 SmallTime 동안 벌어졌을 거리는 0.002 안팎이다
		worstGap = std::fmax(worstGap, std::abs(link.GetGap(world) - length));
		if (type == JointType::Hinge)
			worstTurn = std::fmax(worstTurn, link.GetAxisGap(world));
		if (type == JointType::Fixed || type == JointType::Slider)
			worstTurn = std::fmax(worstTurn, link.GetTurnGap(world));
		if (!isHanging)
		{
			worstMomentum = std::fmax(worstMomentum, (after.momentum - before.momentum).Length() / before.momentum.Length());
			worstSpin = std::fmax(worstSpin, (after.spin - before.spin).Length() / before.spin.Length());
		}
		worstEnergy = std::fmax(worstEnergy, after.energy / before.energy);
		freeSpeed += (spinBefore - (world.GetAngularVelocity(b) - world.GetAngularVelocity(a))).Length() / 500.0f;
	}
	std::printf("    gap %g m, turn %g rad, momentum %g, spin %g, energy %g, spin change %g\n",
		worstGap, worstTurn, worstMomentum, worstSpin, worstEnergy, freeSpeed);
	CHECK(worstGap < 1e-4f);
	CHECK(worstTurn < 5e-5f);
	CHECK(worstMomentum < 1e-3f);
	CHECK(worstSpin < 1e-3f);
	CHECK(worstEnergy < 1.0001f);
}

TEST(Joint, PendulumKeepsTime)
{
	World world(AlwaysAwake());
	const BodyId anchor = AddAnchor(world);
	const Float32 start = 10.0f * Daydream::Math::DegToRad;
	const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.05f), Vector3(std::sin(start), -std::cos(start), 0.0f));
	(void)world.CreateJoint(MakeDesc(JointType::Ball, anchor, ball, Vector3()));

	// 가운데를 같은 쪽으로 지나는 순간들의 간격
	Float32 first = 0.0f, last = 0.0f;
	int swings = -1;
	Float32 previous = world.GetPosition(ball).x;
	Float32 highest = 0.0f;
	for (int i = 1; i <= 60 * 60; ++i)
	{
		world.Step(DeltaTime);
		const Float32 x = world.GetPosition(ball).x;
		if (previous < 0.0f && x >= 0.0f)
		{
			last = (i - x / (x - previous)) * DeltaTime;
			first = swings < 0 ? last : first;
			++swings;
		}
		highest = i > 60 * 55 ? std::fmax(highest, std::abs(x)) : highest;
		previous = x;
	}
	const Float32 period = (last - first) / swings;
	std::printf("    period %g s (2.006), swing after a minute %g m (%g)\n", period, highest, std::sin(start));
	CHECK(IsNear(period, 2.0f * Pi * std::sqrt(1.0f / Gravity), 0.02f));
	CHECK(highest < std::sin(start) * 1.02f);
	CHECK(highest > std::sin(start) * 0.8f);
}

TEST(Joint, ChainKeepsLength)
{
	World world(AlwaysAwake());
	const BodyId anchor = AddAnchor(world);
	const auto link = Shape::MakeCapsule(0.2f, 0.05f);
	DreamTL::Array<Link> links;
	DreamTL::Array<JointId> joints;
	BodyId previous = anchor;
	for (int i = 0; i < 20; ++i)
	{
		const BodyId body = AddBody(world, BodyType::Dynamic, link, Vector3(0.25f + i * 0.5f, 0.0f, 0.0f), Turn(Z, 90.0f));
		const JointDesc desc = MakeDesc(JointType::Ball, previous, body, Vector3(i * 0.5f, 0.0f, 0.0f));
		joints.Add(world.CreateJoint(desc));
		links.Add(Link(world, desc));
		previous = body;
	}
	world.SetLinearVelocity(previous, Vector3(0.0f, 0.0f, 5.0f));

	Float32 worst = 0.0f, worstTotal = 0.0f, fastest = 0.0f;
	for (int i = 0; i < 60 * 60; ++i)
	{
		world.Step(DeltaTime);
		Float32 total = 0.0f;
		for (const Link& item : links)
		{
			const Float32 gap = item.GetGap(world);
			total += gap;
			worst = std::fmax(worst, gap);
		}
		worstTotal = std::fmax(worstTotal, total);
		fastest = std::fmax(fastest, world.GetLinearVelocity(previous).Length());
	}
	std::printf("    worst gap %g m, chain grew %g of 10 m, tip up to %g m/s\n", worst, worstTotal, fastest);
	CHECK(worstTotal < 0.1f);

	// 흔들림을 없애고 늘어뜨리면 이음매마다 그 아래의 무게를 버틴다
	for (int i = 0; i < 60 * 20; ++i)
	{
		for (const Link& item : links)
		{
			world.SetLinearVelocity(item.b, world.GetLinearVelocity(item.b) * 0.95f);
			world.SetAngularVelocity(item.b, world.GetAngularVelocity(item.b) * 0.95f);
		}
		world.Step(DeltaTime);
	}
	StepSeconds(world, 2.0f);
	const Float32 weight = world.GetMassData(previous).mass * Gravity;
	std::printf("    tip hangs at %g m, top carries %g of %g N\n", world.GetPosition(previous).y,
		world.GetJointForce(joints[0]).y, weight * 20.0f);
	CHECK(IsNear(world.GetPosition(previous).y, -9.75f, 0.02f));
	CHECK(IsNear(world.GetJointForce(joints[0]).y, weight * 20.0f, weight * 0.2f));
	CHECK(IsNear(world.GetJointForce(joints[19]).y, weight, weight * 0.05f));
}

TEST(Joint, ChainHoldsHeavyBall)
{
	// 1.7kg짜리 고리 10개에 그 100배인 공을 매단다. 늘어나지만 끊어지거나 튀지 않아야 한다
	World world(AlwaysAwake());
	BodyId previous = AddAnchor(world);
	DreamTL::Array<Link> links;
	for (int i = 0; i < 10; ++i)
	{
		const BodyId body = AddBody(world, BodyType::Dynamic, Shape::MakeCapsule(0.2f, 0.03f), Vector3(0.0f, -0.25f - i * 0.5f, 0.0f));
		const JointDesc desc = MakeDesc(JointType::Ball, previous, body, Vector3(0.0f, i * -0.5f, 0.0f));
		(void)world.CreateJoint(desc);
		links.Add(Link(world, desc));
		previous = body;
	}
	const Float32 linkMass = world.GetMassData(previous).mass;
	const Float32 radius = 0.3f;
	const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(radius), Vector3(0.0f, -5.3f, 0.0f), Quaternion(),
		linkMass * 100.0f / (4.0f / 3.0f * Pi * radius * radius * radius));
	const JointDesc desc = MakeDesc(JointType::Ball, previous, ball, Vector3(0.0f, -5.0f, 0.0f));
	(void)world.CreateJoint(desc);
	links.Add(Link(world, desc));
	world.SetLinearVelocity(ball, Vector3(3.0f, 0.0f, 0.0f));

	Float32 worst = 0.0f, final = 0.0f;
	for (int i = 0; i < 60 * 30; ++i)
	{
		world.Step(DeltaTime);
		final = 0.0f;
		for (const Link& item : links)
			final += item.GetGap(world);
		worst = std::fmax(worst, final);
	}
	std::printf("    chain grew up to %g of 5 m, %g at the end\n", worst, final);
	CHECK(worst < 0.25f);
	CHECK(world.GetLinearVelocity(ball).Length() < 3.5f);
}

TEST(Joint, HingeTurnsOnlyAroundAxis)
{
	World world(NoGravity());
	const Vector3 axis = Vector3(1.0f, 2.0f, 0.5f).Normalized();
	const BodyId anchor = AddAnchor(world);
	const BodyId wheel = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.5f, 0.1f, 0.3f)), Vector3(), TiltedRotation());
	const JointDesc desc = MakeDesc(JointType::Hinge, anchor, wheel, Vector3(), axis);
	(void)world.CreateJoint(desc);
	const Link link(world, desc);

	// 축으로 도는 것은 막지 않는다. 옆으로 비트는 힘은 버틴다
	world.SetAngularVelocity(wheel, axis * 5.0f);
	Float32 worstGap = 0.0f, worstAxis = 0.0f;
	const Vector3 side = Vector3::Cross(axis, Z).Normalized();
	for (int i = 0; i < 600; ++i)
	{
		world.ApplyTorque(wheel, side * 100.0f);
		world.Step(DeltaTime);
		worstGap = std::fmax(worstGap, link.GetGap(world));
		worstAxis = std::fmax(worstAxis, link.GetAxisGap(world));
	}
	std::printf("    gap %g m, axis off by %g, speed %g\n", worstGap, worstAxis, Vector3::Dot(world.GetAngularVelocity(wheel), axis));
	CHECK(worstGap < 1e-3f);
	CHECK(worstAxis < 5e-3f);
	CHECK(IsNear(Vector3::Dot(world.GetAngularVelocity(wheel), axis), 5.0f, 0.1f));
}

TEST(Joint, HingeAngleMatchesRotation)
{
	World world(NoGravity());
	const Vector3 axis = Vector3(1.0f, -2.0f, 0.5f).Normalized();
	const Quaternion startB = Turn(Vector3(3.0f, 1.0f, -1.0f), 50.0f);
	const BodyId a = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(), TiltedRotation());
	const BodyId b = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(2.0f, 0.0f, 0.0f), startB);
	JointDesc desc = MakeDesc(JointType::Hinge, a, b, Vector3(1.0f, 0.0f, 0.0f), axis * 7.0f);
	const JointId hinge = world.CreateJoint(desc);
	desc.enableLimit = true;
	desc.upperAngle = 1.5f * Pi;
	const JointId wide = world.CreateJoint(desc);
	CHECK(IsNear(world.GetHingeAngle(hinge), 0.0f));

	const Quaternion together = Turn(Vector3(-1.0f, 1.0f, 4.0f), 130.0f);
	for (const Float32 angle : { -3.0f, -1.0f, 0.2f, 1.0f, 3.0f })
	{
		// 두 바디를 함께 돌려도 각도는 그대로다
		world.SetTransform(a, Vector3(), together * TiltedRotation());
		world.SetTransform(b, Vector3(), together * Quaternion::FromAxisAngle(axis, angle) * startB);
		CHECK(IsNear(world.GetHingeAngle(hinge), angle, 1e-3f));
		// 한계의 가운데(135도)에서 가장 가까운 값으로 읽는다. -45도까지는 그대로, 그 아래는 한 바퀴 더한 값이다
		CHECK(IsNear(world.GetHingeAngle(wide), angle < -0.25f * Pi ? angle + 2.0f * Pi : angle, 1e-3f));
	}
}

TEST(Joint, DoorStopsAtLimits)
{
	const Float32 limits[][2] = { { -0.5f * Pi, 0.5f * Pi }, { 0.0f, 1.5f * Pi }, { -0.3f, -0.3f } };
	for (const auto& limit : limits)
	{
		for (const Float32 push : { 100.0f, -100.0f, 1000.0f, -5000.0f })
		{
			World world(AlwaysAwake());
			const BodyId frame = AddAnchor(world);
			const BodyId door = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.45f, 1.0f, 0.03f)), Vector3(0.45f, 1.0f, 0.0f),
				Quaternion(), 700.0f);
			JointDesc desc = MakeDesc(JointType::Hinge, frame, door, Vector3());
			desc.enableLimit = true;
			desc.lowerAngle = limit[0];
			desc.upperAngle = limit[1];
			const JointId hinge = world.CreateJoint(desc);

			// 0에서 시작해 한계 안에 들어온 뒤로는 벗어나지 않는다. 있는 힘껏 닫아도 1도 남짓 넘었다가 돌아올 뿐 반대쪽으로 가지 않는다
			StepSeconds(world, 1.0f);
			Float32 low = 100.0f, high = -100.0f;
			const Float32 slack = std::abs(push) < 2000.0f ? 0.01f : 0.03f;
			for (int i = 0; i < 240; ++i)
			{
				world.ApplyTorque(door, Y * push);
				world.Step(DeltaTime);
				low = std::fmin(low, world.GetHingeAngle(hinge));
				high = std::fmax(high, world.GetHingeAngle(hinge));
			}
			const Float32 target = push > 0.0f ? limit[1] : limit[0];
			CHECK(low > limit[0] - slack);
			CHECK(high < limit[1] + slack);
			CHECK(IsNear(world.GetHingeAngle(hinge), target, 0.005f));
			CHECK(world.GetAngularVelocity(door).Length() < 0.01f);
		}
	}
}

TEST(Joint, PushedPastLimitComesBackSlowly)
{
	// 한계를 넘은 자리에 갖다 놓아도 한계까지만 돌아온다. 되돌리는 움직임이 속도로 남으면 반대쪽까지 날아간다
	World world(NoGravity());
	const BodyId frame = AddAnchor(world);
	const BodyId door = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.45f, 1.0f, 0.03f)), Vector3(0.45f, 0.0f, 0.0f));
	JointDesc desc = MakeDesc(JointType::Hinge, frame, door, Vector3());
	desc.enableLimit = true;
	desc.lowerAngle = -1.0f;
	desc.upperAngle = 1.0f;
	const JointId hinge = world.CreateJoint(desc);
	for (const Float32 side : { 1.0f, -1.0f })
	{
		const Quaternion rotation = Quaternion::FromAxisAngle(Y, 1.5f * side);
		world.SetTransform(door, Quaternion::RotateVector(rotation, Vector3(0.45f, 0.0f, 0.0f)), rotation);
		for (int i = 0; i < 120; ++i)
		{
			const Float32 before = world.GetHingeAngle(hinge);
			world.Step(DeltaTime);
			CHECK(world.GetAngularVelocity(door).Length() < 1e-3f);
			CHECK(std::abs(world.GetHingeAngle(hinge) - before) < 3.1f * DeltaTime);
		}
		CHECK(IsNear(world.GetHingeAngle(hinge), side, 1e-3f));
	}
}

TEST(Joint, ForceExplainsMotion)
{
	// 바디가 받은 운동량은 중력, 밖에서 준 힘, 조인트의 힘을 더한 것과 매 순간 같다
	for (const JointType type : { JointType::Ball, JointType::Hinge, JointType::Distance, JointType::Fixed, JointType::Slider })
	{
		World world(AlwaysAwake());
		const BodyId anchor = AddAnchor(world);
		const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.4f, 0.2f, 0.1f)), Vector3(0.6f, 0.0f, 0.0f));
		JointDesc desc = MakeDesc(type, anchor, box, Vector3(), Z);
		desc.enableLimit = type == JointType::Slider;           // 양쪽 끝에 부딪히면서 모터도 돈다
		desc.lowerDistance = -0.3f;
		desc.upperDistance = 0.2f;
		desc.motorSpeed = 1.0f;
		desc.maxMotorForce = 3000.0f;
		desc.anchorB = Vector3(0.6f, 0.2f, 0.0f);
		const JointId joint = world.CreateJoint(desc);
		const Float32 mass = world.GetMassData(box).mass;
		Float32 worst = 0.0f, largest = 0.0f;
		Vector3 previous;
		for (int i = 0; i < 120; ++i)
		{
			const Vector3 push = Vector3(20.0f, -5.0f, 30.0f) * std::sin(i * 0.3f) * mass;
			world.ApplyForce(box, push);
			world.ApplyTorque(box, push * 0.2f);
			world.Step(DeltaTime);
			const Vector3 velocity = world.GetLinearVelocity(box);
			const Vector3 expected = (velocity - previous) * (mass / DeltaTime) - push + Y * (mass * Gravity);
			worst = std::fmax(worst, (world.GetJointForce(joint) - expected).Length());
			largest = std::fmax(largest, expected.Length());
			previous = velocity;
		}
		CHECK(largest > mass * 10.0f);
		CHECK(worst < largest * 1e-3f);
	}
}

TEST(Joint, MotorTurnsAtSpeedWithinTorque)
{
	World world(NoGravity());
	const BodyId anchor = AddAnchor(world);
	const BodyId wheel = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.5f, 0.5f, 0.1f)), Vector3());
	JointDesc desc = MakeDesc(JointType::Hinge, anchor, wheel, Vector3(), Z);
	desc.motorSpeed = 4.0f;
	desc.maxMotorTorque = 50.0f;
	const JointId hinge = world.CreateJoint(desc);

	// 토크가 모자라는 동안은 토크 ÷ 관성만큼만 빨라진다
	const Float32 inertia = world.GetMassData(wheel).inertia[2][2];
	StepSeconds(world, 0.5f);
	std::printf("    after 0.5 s %g rad/s (%g)\n", world.GetAngularVelocity(wheel).z, 0.5f * 50.0f / inertia);
	CHECK(IsNear(world.GetAngularVelocity(wheel).z, 0.5f * 50.0f / inertia, 0.01f));
	StepSeconds(world, 10.0f);
	CHECK(IsNear(world.GetAngularVelocity(wheel).z, 4.0f, 1e-3f));

	world.SetHingeMotor(hinge, -2.0f, 1000.0f);
	StepSeconds(world, 2.0f);
	CHECK(IsNear(world.GetAngularVelocity(wheel).z, -2.0f, 1e-3f));

	// 한창 빨라지는 중에 꺼도 그때 속도로 계속 돈다
	world.SetHingeMotor(hinge, 100.0f, 50.0f);
	StepSeconds(world, 0.5f);
	const Float32 speed = world.GetAngularVelocity(wheel).z;
	world.SetHingeMotor(hinge, 0.0f, 0.0f);
	StepSeconds(world, 2.0f);
	CHECK(IsNear(world.GetAngularVelocity(wheel).z, speed, 0.01f));
}

TEST(Joint, MotorLiftsOnlyWhatItCan)
{
	// 옆으로 뻗은 1m 팔을 드는 데는 무게 × 0.5m의 토크가 든다
	for (const Float32 strength : { 0.95f, 1.05f })
	{
		World world(AlwaysAwake());
		const BodyId anchor = AddAnchor(world);
		const BodyId arm = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.5f, 0.05f, 0.05f)), Vector3(0.5f, 0.0f, 0.0f));
		JointDesc desc = MakeDesc(JointType::Hinge, anchor, arm, Vector3(), Z);
		desc.motorSpeed = 1.0f;
		desc.maxMotorTorque = world.GetMassData(arm).mass * Gravity * 0.5f * strength;
		const JointId hinge = world.CreateJoint(desc);
		StepSeconds(world, 0.5f);
		CHECK(world.GetHingeAngle(hinge) * (strength - 1.0f) > 0.0f);
	}
}

TEST(Joint, DistanceIsRodNotRope)
{
	World world(AlwaysAwake());
	const BodyId anchor = AddAnchor(world);
	const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.1f), Vector3(1.0f, 0.0f, 0.0f));
	JointDesc desc = MakeDesc(JointType::Distance, anchor, ball, Vector3());
	desc.anchorB = Vector3(1.0f, 0.1f, 0.0f);           // 공의 꼭대기
	(void)world.CreateJoint(desc);
	const Link link(world, desc);
	const Float32 length = link.GetGap(world);
	Float32 shortest = length, longest = length;
	for (int i = 0; i < 1200; ++i)
	{
		world.Step(DeltaTime);
		shortest = std::fmin(shortest, link.GetGap(world));
		longest = std::fmax(longest, link.GetGap(world));
	}
	std::printf("    length %g, stayed within %g..%g\n", length, shortest, longest);
	CHECK(shortest > length - 0.005f);
	CHECK(longest < length + 0.005f);

	// 가운데로 밀어도 버틴다
	World pushed(NoGravity());
	const BodyId wall = AddAnchor(pushed);
	const BodyId box = AddBody(pushed, BodyType::Dynamic, Shape::MakeSphere(0.1f), Vector3(1.0f, 0.0f, 0.0f));
	desc = MakeDesc(JointType::Distance, wall, box, Vector3());
	desc.anchorB = Vector3(1.0f, 0.0f, 0.0f);
	const JointId rod = pushed.CreateJoint(desc);
	for (int i = 0; i < 120; ++i)
	{
		pushed.ApplyForce(box, Vector3(-500.0f, 0.0f, 0.0f));
		pushed.Step(DeltaTime);
	}
	CHECK(IsNear(pushed.GetPosition(box), Vector3(1.0f, 0.0f, 0.0f), 1e-3f));
	CHECK(IsNear(pushed.GetJointForce(rod), Vector3(500.0f, 0.0f, 0.0f), 1.0f));

	// 짧아졌으면 도로 늘어난다
	pushed.SetTransform(box, Vector3(0.5f, 0.0f, 0.0f), Quaternion());
	StepSeconds(pushed, 1.0f);
	CHECK(IsNear(pushed.GetPosition(box), Vector3(1.0f, 0.0f, 0.0f), 1e-3f));
}

TEST(Joint, FixedBodiesMoveAsOne)
{
	World world(NoGravity());
	const BodyId a = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.5f, 0.2f, 0.3f)), Vector3(), TiltedRotation());
	const BodyId b = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.2f, 0.6f, 0.2f)), Vector3(0.9f, 0.3f, 0.0f), Turn(X, 40.0f));
	const JointDesc desc = MakeDesc(JointType::Fixed, a, b, Vector3(0.5f, 0.0f, 0.0f));
	(void)world.CreateJoint(desc);
	const Link link(world, desc);
	world.SetAngularVelocity(a, Vector3(3.0f, 1.0f, -2.0f));
	world.SetLinearVelocity(b, Vector3(0.0f, 2.0f, 1.0f));
	Float32 worstGap = 0.0f, worstTurn = 0.0f;
	for (int i = 0; i < 1200; ++i)
	{
		world.Step(DeltaTime);
		worstGap = std::fmax(worstGap, link.GetGap(world));
		worstTurn = std::fmax(worstTurn, link.GetTurnGap(world));
	}
	std::printf("    gap %g m, turn %g rad\n", worstGap, worstTurn);
	CHECK(worstGap < 0.005f);
	CHECK(worstTurn < 0.005f);
	CHECK(world.GetAngularVelocity(a).Length() > 0.5f);

	// 벽에 박은 선반은 처지지 않는다
	World shelfWorld(AlwaysAwake());
	const BodyId wall = AddAnchor(shelfWorld);
	const BodyId shelf = AddBody(shelfWorld, BodyType::Dynamic, Shape::MakeBox(Vector3(0.5f, 0.05f, 0.3f)), Vector3(0.5f, 0.0f, 0.0f));
	(void)shelfWorld.CreateJoint(MakeDesc(JointType::Fixed, wall, shelf, Vector3()));
	StepSeconds(shelfWorld, 10.0f);
	CHECK(IsNear(shelfWorld.GetPosition(shelf), Vector3(0.5f, 0.0f, 0.0f), 0.002f));

	// q와 -q는 같은 방향이다. 부호가 뒤집혀도 살짝 틀어진 것을 제자리로 되돌린다
	const Quaternion tilt = Turn(Z, 5.0f);
	shelfWorld.SetTransform(shelf, Vector3(0.5f, 0.0f, 0.0f), Quaternion(-tilt.x, -tilt.y, -tilt.z, -tilt.w));
	StepSeconds(shelfWorld, 1.0f);
	CHECK(IsNear(Quaternion::RotateVector(shelfWorld.GetOrientation(shelf), X), X, 0.002f));
}

TEST(Joint, SpringBouncesAtFrequency)
{
	// 매단 물체는 g / (2πf)²만큼 처지고, 그 둘레를 f로 출렁이다 멈춘다. 무게와 시간 간격이 달라도 같다
	constexpr Float32 Frequency = 2.0f;
	const Float32 omega = 2.0f * Pi * Frequency;
	const Float32 sag = Gravity / (omega * omega);
	for (const JointType type : { JointType::Ball, JointType::Distance, JointType::Fixed })
	{
		for (const Float32 density : { 10.0f, 10000.0f })
		{
			for (const Float32 time : { 1.0f / 60.0f, 1.0f / 144.0f })
			{
				World world(AlwaysAwake());
				const BodyId anchor = AddAnchor(world);
				const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.2f, 0.2f, 0.2f)), Vector3(0.0f, -1.0f, 0.0f),
					Quaternion(), density);
				JointDesc desc = MakeDesc(type, anchor, box, Vector3(0.0f, type == JointType::Distance ? 0.0f : -1.0f, 0.0f));
				desc.anchorB = Vector3(0.0f, -1.0f, 0.0f);
				desc.frequency = Frequency;
				desc.dampingRatio = 0.1f;
				(void)world.CreateJoint(desc);

				// 처진 자리를 아래로 지나는 순간들의 간격과 출렁이는 폭
				Float32 first = 0.0f, last = 0.0f, previous = 0.0f, lowest = 0.0f, late = 0.0f;
				int count = -1;
				for (int i = 1; i * time < 10.0f; ++i)
				{
					world.Step(time);
					const Float32 y = world.GetPosition(box).y + 1.0f + sag;
					lowest = std::fmin(lowest, y);
					late = i * time > 1.0f && i * time < 1.5f ? std::fmin(late, y) : late;
					if (previous > 0.0f && y <= 0.0f && count < 3)
					{
						last = (i - y / (y - previous)) * time;
						first = count < 0 ? last : first;
						++count;
					}
					previous = y;
				}
				CHECK(IsNear(world.GetPosition(box).y, -1.0f - sag, 1e-3f));
				CHECK(IsNear(count / (last - first), Frequency, 0.05f));
				CHECK(lowest < sag * -0.6f);            // 감쇠비 0.1이면 처음에 처진 만큼의 73%를 더 내려간다
				CHECK(lowest > sag * -0.8f);
				CHECK(late < sag * -0.1f);              // 1초 뒤에는 22% 남짓 남는다
				CHECK(late > sag * -0.3f);
			}
		}
	}
}

TEST(Joint, SpringTwistsAtFrequency)
{
	// 비틀어 놓은 상자는 같은 진동수로 좌우로 돈다
	World world(NoGravity());
	const BodyId anchor = AddAnchor(world);
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.4f, 0.2f, 0.1f)), Vector3());
	JointDesc desc = MakeDesc(JointType::Fixed, anchor, box, Vector3());
	desc.frequency = 2.0f;
	desc.dampingRatio = 0.0f;
	(void)world.CreateJoint(desc);
	world.SetTransform(box, Vector3(), Turn(Z, 20.0f));
	Float32 previous = 0.0f, first = 0.0f, last = 0.0f;
	int count = -1;
	for (int i = 1; i <= 120; ++i)
	{
		world.Step(DeltaTime);
		const Float32 angle = world.GetOrientation(box).z;
		if (previous > 0.0f && angle <= 0.0f)
		{
			last = (i - angle / (angle - previous)) * DeltaTime;
			first = count < 0 ? last : first;
			++count;
		}
		previous = angle;
	}
	CHECK(count == 3);
	CHECK(IsNear(count / (last - first), 2.0f, 0.05f));
}

TEST(Joint, StiffSpringDoesNotExplode)
{
	World world(AlwaysAwake());
	const BodyId anchor = AddAnchor(world);
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.2f, 0.2f, 0.2f)), Vector3(1.0f, 0.0f, 0.0f));
	JointDesc desc = MakeDesc(JointType::Fixed, anchor, box, Vector3());
	desc.frequency = 1000.0f;
	desc.dampingRatio = 0.0f;
	(void)world.CreateJoint(desc);
	StepSeconds(world, 5.0f);
	CHECK(IsNear(world.GetPosition(box), Vector3(1.0f, 0.0f, 0.0f), 0.01f));
}

TEST(Joint, PulledApartComesBackSlowly)
{
	World world(NoGravity());
	const BodyId anchor = AddAnchor(world);
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(Vector3(0.2f, 0.2f, 0.2f)), Vector3());
	const JointDesc desc = MakeDesc(JointType::Fixed, anchor, box, Vector3());
	(void)world.CreateJoint(desc);
	const Link link(world, desc);
	world.SetTransform(box, Vector3(2.0f, 1.0f, 0.0f), Turn(Vector3(1.0f, 1.0f, 0.0f), 120.0f));

	Float32 previous = link.GetGap(world), fastest = 0.0f;
	for (int i = 0; i < 180; ++i)
	{
		world.Step(DeltaTime);
		const Float32 gap = link.GetGap(world);
		fastest = std::fmax(fastest, (previous - gap) / DeltaTime);
		previous = gap;
		CHECK(world.GetLinearVelocity(box).Length() < 1e-3f);           // 되돌리는 움직임이 속도로 남으면 튕겨 나간다
	}
	CHECK(fastest < 3.1f);
	CHECK(link.GetGap(world) < 1e-3f);
	CHECK(link.GetTurnGap(world) < 1e-3f);
}

TEST(Joint, JoinedBodiesPassThroughEachOther)
{
	for (const bool collide : { false, true })
	{
		World world(NoGravity());
		const BodyId a = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3());
		const BodyId b = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(0.9f, 0.0f, 0.0f));
		const BodyId other = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(0.0f, 0.9f, 0.0f));
		JointDesc desc = MakeDesc(JointType::Ball, b, a, Vector3(0.45f, 0.0f, 0.0f));
		desc.collideConnected = collide;
		const JointId joint = world.CreateJoint(desc);
		world.Step(DeltaTime);
		CHECK(world.GetContacts().Size() == (collide ? 2u : 1u));

		CHECK(world.DestroyJoint(joint));
		world.Step(DeltaTime);
		CHECK(world.GetContacts().Size() == 2);
		CHECK(world.IsValid(other));
	}
}

TEST(Joint, CreateAndDestroy)
{
	World world(AlwaysAwake());
	const BodyId floor = AddAnchor(world);
	const BodyId wall = AddAnchor(world);
	const BodyId a = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3());
	const BodyId b = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(3.0f, 0.0f, 0.0f));

	CHECK(world.CreateJoint(MakeDesc(JointType::Ball, floor, wall, Vector3())).IsNull());
	CHECK(world.CreateJoint(MakeDesc(JointType::Ball, a, a, Vector3())).IsNull());
	CHECK(world.GetJointCount() == 0);
	CHECK(!world.DestroyJoint(JointId()));

	const JointId first = world.CreateJoint(MakeDesc(JointType::Ball, floor, a, Vector3()));
	const JointId second = world.CreateJoint(MakeDesc(JointType::Ball, a, b, Vector3()));
	const JointId third = world.CreateJoint(MakeDesc(JointType::Ball, b, wall, Vector3()));
	CHECK(world.GetJointCount() == 3);
	CHECK(IsNear(world.GetJointForce(first), Vector3()));
	world.Step(DeltaTime);

	CHECK(world.DestroyJoint(first));
	CHECK(!world.DestroyJoint(first));
	const JointId reused = world.CreateJoint(MakeDesc(JointType::Ball, floor, a, Vector3()));
	CHECK(!world.IsValid(first));
	CHECK(world.IsValid(reused));

	// 바디를 지우면 이은 조인트만 함께 사라진다
	CHECK(world.DestroyBody(a));
	CHECK(!world.IsValid(reused));
	CHECK(!world.IsValid(second));
	CHECK(world.IsValid(third));
	CHECK(world.GetJointCount() == 1);
	StepSeconds(world, 0.5f);
	CHECK(world.DestroyBody(wall));
	CHECK(world.GetJointCount() == 0);
	world.Step(DeltaTime);
}

TEST(Joint, AnchorStaysWhenMassChanges)
{
	// 모양을 더 붙이면 질량중심이 옮겨 가지만 이은 점은 바디의 같은 자리에 있어야 한다
	World world(AlwaysAwake());
	const BodyId anchor = AddAnchor(world);
	const BodyId body = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.2f), Vector3(0.0f, -1.0f, 0.0f));
	const JointDesc desc = MakeDesc(JointType::Ball, anchor, body, Vector3());
	(void)world.CreateJoint(desc);
	const Link link(world, desc);
	ShapeDesc extra;
	extra.shape = Shape::MakeBox(Vector3(0.3f, 0.1f, 0.1f));
	extra.localPose.position = Vector3(0.6f, 0.0f, 0.0f);
	(void)world.AddShape(body, extra);
	Float32 worst = 0.0f;
	for (int i = 0; i < 300; ++i)
	{
		world.Step(DeltaTime);
		worst = std::fmax(worst, link.GetGap(world));
	}
	CHECK(worst < 0.005f);
}

TEST(Joint, BridgeCarriesBoxes)
{
	// 판자 12장을 경첩으로 이은 다리를 조금 늘어뜨리고 상자를 올린다. 조인트와 접촉을 함께 풀어야 버틴다
	World world(AlwaysAwake());
	const BodyId left = AddAnchor(world);
	const BodyId right = AddAnchor(world);
	const auto addDamped = [&](const Vector3& _halfExtents, const Vector3& _position)
	{
		BodyDesc desc;
		desc.position = _position;
		desc.linearDamping = 0.5f;
		const BodyId id = world.CreateBody(desc);
		ShapeDesc shape;
		shape.shape = Shape::MakeBox(_halfExtents);
		(void)world.AddShape(id, shape);
		return id;
	};
	DreamTL::Array<Link> links;
	DreamTL::Array<JointId> joints;
	Float32 weight = 0.0f;
	BodyId previous = left;
	for (int i = 0; i <= 12; ++i)
	{
		const BodyId plank = i == 12 ? right : addDamped(Vector3(0.24f, 0.05f, 0.6f), Vector3(0.25f + i * 0.5f, 0.0f, 0.0f));
		const JointDesc desc = MakeDesc(JointType::Hinge, previous, plank, Vector3(i * 0.5f, 0.0f, 0.0f), Z);
		joints.Add(world.CreateJoint(desc));
		links.Add(Link(world, desc));
		weight += i == 12 ? 0.0f : world.GetMassData(plank).mass * Gravity;
		previous = plank;
	}
	world.SetTransform(right, Vector3(-0.2f, 0.0f, 0.0f), Quaternion());
	DreamTL::Array<BodyId> boxes;
	for (int i = 0; i < 5; ++i)
	{
		boxes.Add(addDamped(Vector3(0.2f, 0.2f, 0.2f), Vector3(1.4f + i * 0.75f, 0.6f, 0.0f)));
		weight += world.GetMassData(boxes.Last()).mass * Gravity;
	}

	StepSeconds(world, 20.0f);
	Float32 worst = 0.0f;
	for (const Link& link : links)
		worst = std::fmax(worst, std::fmax(link.GetGap(world), link.GetAxisGap(world)));
	Float32 speed = 0.0f, lowest = 1.0f;
	for (const BodyId box : boxes)
	{
		speed = std::fmax(speed, world.GetLinearVelocity(box).Length());
		lowest = std::fmin(lowest, world.GetPosition(box).y);
	}
	const Float32 carried = world.GetJointForce(joints[0]).y - world.GetJointForce(joints[12]).y;
	std::printf("    worst gap %g, boxes down to %g m, speed %g, ends carry %g of %g N\n", worst, lowest, speed, carried, weight);
	CHECK(worst < 0.002f);
	CHECK(lowest > -0.7f);
	CHECK(speed < 0.02f);
	CHECK(IsNear(carried, weight, weight * 0.01f));
}
