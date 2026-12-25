#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;
	constexpr Float32 Gravity = 9.81f;
	const Vector3 Up(0.0f, 1.0f, 0.0f);
	const Vector3 HalfBox(0.5f, 0.5f, 0.5f);

	struct Material
	{
		Float32 friction = 0.6f;
		Float32 restitution = 0.0f;
	};

	BodyId AddBody(World& _world, BodyType _type, const Shape& _shape, const Vector3& _position,
		const Material& _material = {}, const Quaternion& _orientation = Quaternion(), Float32 _density = 1000.0f)
	{
		BodyDesc body;
		body.type = _type;
		body.position = _position;
		body.orientation = _orientation;
		const BodyId id = _world.CreateBody(body);
		ShapeDesc shape;
		shape.shape = _shape;
		shape.density = _density;
		shape.friction = _material.friction;
		shape.restitution = _material.restitution;
		(void)_world.AddShape(id, shape);
		return id;
	}

	// 윗면의 높이가 0인 바닥
	BodyId AddFloor(World& _world, const Material& _material = {})
	{
		return AddBody(_world, BodyType::Static, Shape::MakeBox(Vector3(50.0f, 1.0f, 50.0f)), Vector3(0.0f, -1.0f, 0.0f), _material);
	}

	void StepSeconds(World& _world, Float32 _seconds)
	{
		const int count = static_cast<int>(_seconds / DeltaTime + 0.5f);
		for (int i = 0; i < count; ++i)
			_world.Step(DeltaTime);
	}

	// 박스의 면 하나가 바로 위를 보는 정도. 1이면 똑바로 누웠다
	Float32 GetFlatness(const World& _world, BodyId _id)
	{
		const Vector3 up = Quaternion::RotateVector(_world.GetOrientation(_id).Conjugate(), Up);
		return std::fmax(std::abs(up.x), std::fmax(std::abs(up.y), std::abs(up.z)));
	}
}

TEST(Stacking, TumblingBoxComesToRest)
{
	World world;
	(void)AddFloor(world);
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 3.0f, 0.0f), {}, TiltedRotation());
	StepSeconds(world, 6.0f);
	CHECK(GetFlatness(world, box) > 0.9999f);
	CHECK(IsNear(world.GetPosition(box).y, 0.5f, 0.01f));

	const Vector3 position = world.GetPosition(box);
	StepSeconds(world, 5.0f);
	CHECK(IsNear(world.GetPosition(box), position, 1e-3f));
	CHECK(world.GetLinearVelocity(box).Length() < 1e-3f);
	CHECK(world.GetAngularVelocity(box).Length() < 1e-3f);
}

TEST(Stacking, FloorCarriesWeight)
{
	World world;
	(void)AddFloor(world);
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.5f, 0.0f));
	StepSeconds(world, 2.0f);
	REQUIRE(world.GetContacts().Size() == 1);
	Float32 total = 0.0f;
	const Manifold& manifold = world.GetContacts()[0].manifold;
	for (UInt32 i = 0; i < manifold.pointCount; ++i)
		total += manifold.points[i].normalImpulse;
	const Float32 weight = world.GetMassData(box).mass * Gravity * DeltaTime;
	CHECK(IsNear(total, weight, weight * 0.001f));
}

// 30도 경사는 마찰 계수가 tan 30° = 0.577보다 크면 버티고, 작으면 g (sin - μ cos)로 미끄러진다
TEST(Stacking, FrictionHoldsOrSlidesOnSlope)
{
	constexpr Float32 Angle = Daydream::Math::PI / 6.0f;
	const Quaternion slope = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), Angle);
	const Vector3 normal = Quaternion::RotateVector(slope, Up);
	for (const Float32 friction : { 1.0f, 0.65f, 0.3f, 0.0f })
	{
		World world;
		(void)AddBody(world, BodyType::Static, Shape::MakeBox(Vector3(50.0f, 1.0f, 5.0f)), normal * -1.0f, { friction }, slope);
		const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), normal * 0.5f, { friction }, slope);
		StepSeconds(world, 0.5f);
		const Vector3 position = world.GetPosition(box);
		const Float32 speed = world.GetLinearVelocity(box).Length();
		StepSeconds(world, 2.0f);

		if (friction > 0.577f)
		{
			CHECK(IsNear(world.GetPosition(box), position, 1e-3f));
		}
		else
		{
			const Float32 expected = Gravity * (std::sin(Angle) - friction * std::cos(Angle));
			CHECK(IsNear((world.GetLinearVelocity(box).Length() - speed) / 2.0f, expected, expected * 0.02f));
		}
	}
}

TEST(Stacking, BallBounces)
{
	for (const Float32 restitution : { 0.0f, 0.5f, 1.0f })
	{
		World world;
		(void)AddFloor(world);
		const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(0.0f, 5.5f, 0.0f), { 0.6f, restitution });
		StepSeconds(world, 1.1f);       // 바닥에 닿는 것은 1.01초쯤

		Float32 highest = 0.0f;
		for (int i = 0; i < 65; ++i)
		{
			world.Step(DeltaTime);
			highest = std::fmax(highest, world.GetPosition(ball).y - 0.5f);
		}
		const Float32 expected = 5.0f * restitution * restitution;
		CHECK(IsNear(highest, expected, 0.05f + expected * 0.08f));

		// 여러 번 튀어도 처음보다 높아지지 않고, 덜 튀는 공은 결국 멈춘다
		for (int i = 0; i < 1200; ++i)
		{
			world.Step(DeltaTime);
			highest = std::fmax(highest, world.GetPosition(ball).y - 0.5f);
		}
		CHECK(highest < 5.005f);
		if (restitution < 1.0f)
		{
			CHECK(world.GetLinearVelocity(ball).Length() < 1e-3f);
			CHECK(IsNear(world.GetPosition(ball).y, 0.5f, 0.01f));
		}
	}
}

// 다 튀는 공도 살짝 놓으면 튀지 않고 멈춘다
TEST(Stacking, SlowHitDoesNotBounce)
{
	World world;
	(void)AddFloor(world);
	const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(0.0f, 0.53f, 0.0f), { 0.6f, 1.0f });
	StepSeconds(world, 1.0f);
	CHECK(world.GetLinearVelocity(ball).Length() < 1e-3f);
	CHECK(IsNear(world.GetPosition(ball).y, 0.5f, 0.01f));
}

// 닿기 직전에 접촉을 찾았으면 그 Step에서 파고들지 않고 표면에 딱 멈춘다
TEST(Stacking, ApproachStopsAtSurface)
{
	World world;
	(void)AddFloor(world);
	const BodyId ball = AddBody(world, BodyType::Dynamic, Shape::MakeSphere(0.5f), Vector3(0.0f, 0.515f, 0.0f));
	world.SetLinearVelocity(ball, Vector3(0.0f, -4.0f, 0.0f));
	world.Step(DeltaTime);
	CHECK(IsNear(world.GetPosition(ball).y, 0.5f, 1e-3f));
}

// 한쪽만 거칠면 두 값의 곱의 제곱근인 0.3으로 미끄러진다
TEST(Stacking, FrictionMixesBothSides)
{
	World world;
	(void)AddFloor(world, { 0.9f });
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.5f, 0.0f), { 0.1f });
	StepSeconds(world, 0.5f);
	world.SetLinearVelocity(box, Vector3(5.0f, 0.0f, 0.0f));
	StepSeconds(world, 1.0f);
	CHECK(IsNear(world.GetLinearVelocity(box).x, 5.0f - 0.3f * Gravity, 0.05f));
}

// 바깥에서 주는 힘이 없으면 부딪혀도 운동량과 각운동량의 합은 그대로다
TEST(Stacking, CollisionKeepsMomentum)
{
	WorldDesc desc;
	desc.gravity = Vector3();
	World world(desc);
	BodyId bodies[2];
	for (int i = 0; i < 2; ++i)
	{
		BodyDesc body;
		body.angularDamping = 0.0f;
		body.position = Vector3(i * 3.0f, i * 0.4f, i * 0.3f);
		body.orientation = i == 0 ? TiltedRotation() : Quaternion();
		bodies[i] = world.CreateBody(body);
		ShapeDesc shape;
		shape.shape = Shape::MakeBox(i == 0 ? HalfBox : Vector3(0.3f, 0.8f, 0.5f));
		shape.density = 10.0f;
		shape.restitution = 0.5f;
		(void)world.AddShape(bodies[i], shape);
	}
	world.SetLinearVelocity(bodies[0], Vector3(4.0f, 0.0f, 0.0f));

	const auto momentum = [&](Vector3& _outAngular)
	{
		Vector3 linear;
		_outAngular = Vector3();
		for (const BodyId id : bodies)
		{
			const MassData& mass = world.GetMassData(id);
			const Matrix3 rotation = Matrix3::Rotation(world.GetOrientation(id));
			const Vector3 p = world.GetLinearVelocity(id) * mass.mass;
			linear += p;
			_outAngular += Vector3::Cross(world.GetCenterOfMass(id), p)
				+ world.GetAngularVelocity(id) * (rotation.Transposed() * mass.inertia * rotation);
		}
		return linear;
	};

	Vector3 angularBefore, angularAfter;
	const Vector3 linearBefore = momentum(angularBefore);
	bool hasCollided = false;
	for (int i = 0; i < 120 && !hasCollided; ++i)
	{
		world.Step(DeltaTime);
		hasCollided = world.GetLinearVelocity(bodies[1]).Length() > 0.1f;
	}
	CHECK(hasCollided);
	CHECK(IsNear(momentum(angularAfter), linearBefore, 0.01f));

	// 접촉점은 Step이 시작할 때의 자리라, 한 Step 움직인 거리만큼은 각운동량이 어긋날 수 있다
	CHECK(IsNear(angularAfter, angularBefore, 0.05f * linearBefore.Length()));
}

// 바닥에 반쯤 파묻힌 채 만들어도 튀어 오르지 않고 올라온다
TEST(Stacking, BuriedBoxRisesWithoutPopping)
{
	World world;
	(void)AddFloor(world);
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.1f, 0.0f));
	Float32 highest = 0.0f;
	Float32 fastest = 0.0f;
	for (int i = 0; i < 180; ++i)
	{
		world.Step(DeltaTime);
		highest = std::fmax(highest, world.GetPosition(box).y);
		fastest = std::fmax(fastest, world.GetLinearVelocity(box).y);
	}
	CHECK(IsNear(world.GetPosition(box).y, 0.495f, 0.005f));
	CHECK(highest < 0.505f);
	CHECK(fastest < 0.05f);
}

TEST(Stacking, MovingPlatformCarriesBox)
{
	World world;
	const BodyId platform = AddBody(world, BodyType::Kinematic, Shape::MakeBox(Vector3(5.0f, 0.5f, 5.0f)), Vector3(0.0f, -0.5f, 0.0f));
	const BodyId box = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.5f, 0.0f));
	world.SetLinearVelocity(platform, Vector3(1.0f, 0.0f, 0.0f));
	StepSeconds(world, 1.0f);
	CHECK(IsNear(world.GetLinearVelocity(box), Vector3(1.0f, 0.0f, 0.0f), 0.01f));
}

TEST(Stacking, TowerOfTenStandsForOneMinute)
{
	World world;
	(void)AddFloor(world);
	BodyId boxes[10];
	for (int i = 0; i < 10; ++i)
		boxes[i] = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.5f + i, 0.0f));

	// 처음 놓일 때 생긴 흔들림은 천천히 잦아든다. 1분 내내 제자리를 벗어나지 않고, 끝에는 거의 멈춰야 한다
	Float32 farthest = 0.0f;
	Float32 fastest = 0.0f;
	for (int i = 0; i < 60 * 60; ++i)
	{
		world.Step(DeltaTime);
		const Vector3 top = world.GetPosition(boxes[9]);
		farthest = std::fmax(farthest, std::sqrt(top.x * top.x + top.z * top.z));
		if (i >= 50 * 60)
			fastest = std::fmax(fastest, world.GetLinearVelocity(boxes[9]).Length());
	}
	std::printf("    farthest %g, fastest at the end %g\n", farthest, fastest);
	CHECK(farthest < 0.03f);
	CHECK(fastest < 0.01f);
	for (int i = 0; i < 10; ++i)
	{
		CHECK(IsNear(world.GetPosition(boxes[i]), Vector3(0.0f, 0.5f + i, 0.0f), 0.03f));
		CHECK(GetFlatness(world, boxes[i]) > 0.9999f);
	}
}

TEST(Stacking, PyramidStands)
{
	constexpr int Base = 20;
	World world;
	(void)AddFloor(world);
	DreamSTL::Array<BodyId> boxes;
	DreamSTL::Array<Vector3> starts;
	for (int row = 0; row < Base; ++row)
		for (int i = 0; i < Base - row; ++i)
		{
			const Vector3 position((i - (Base - row - 1) * 0.5f) * 1.1f, 0.5f + row, 0.0f);
			starts.Add(position);
			boxes.Add(AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), position));
		}
	StepSeconds(world, 5.0f);

	Float32 farthest = 0.0f;
	Float32 fastest = 0.0f;
	for (UInt32 i = 0; i < boxes.Size(); ++i)
	{
		farthest = std::fmax(farthest, Vector3::Distance(world.GetPosition(boxes[i]), starts[i]));
		fastest = std::fmax(fastest, world.GetLinearVelocity(boxes[i]).Length());
	}
	std::printf("    farthest %g, fastest %g\n", farthest, fastest);
	CHECK(farthest < 0.3f);
	CHECK(fastest < 0.05f);
}

TEST(Stacking, HeavyBoxOnLightBox)
{
	World world;
	(void)AddFloor(world);
	const BodyId light = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 0.5f, 0.0f), {}, Quaternion(), 100.0f);
	const BodyId heavy = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(0.0f, 1.5f, 0.0f), {}, Quaternion(), 1000.0f);
	StepSeconds(world, 10.0f);
	CHECK(IsNear(world.GetPosition(light), Vector3(0.0f, 0.5f, 0.0f), 0.02f));
	CHECK(IsNear(world.GetPosition(heavy), Vector3(0.0f, 1.5f, 0.0f), 0.03f));
}

TEST(Stacking, SameInputGivesSameResult)
{
	Vector3 positions[2][5];
	for (auto& run : positions)
	{
		World world;
		(void)AddFloor(world);
		BodyId boxes[5];
		for (int i = 0; i < 5; ++i)
			boxes[i] = AddBody(world, BodyType::Dynamic, Shape::MakeBox(HalfBox), Vector3(i * 0.3f, 1.0f + i * 1.2f, i * 0.1f), {}, TiltedRotation());
		StepSeconds(world, 5.0f);
		for (int i = 0; i < 5; ++i)
			run[i] = world.GetPosition(boxes[i]);
	}
	for (int i = 0; i < 5; ++i)
		CHECK(positions[0][i] == positions[1][i]);
}
