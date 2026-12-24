#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	ShapeDesc MakeDesc(const Shape& _shape, const Vector3& _position = Vector3(), Float32 _density = 10.0f)
	{
		ShapeDesc desc;
		desc.shape = _shape;
		desc.localPose.position = _position;
		desc.density = _density;
		return desc;
	}
}

TEST(WorldShape, MassFollowsShapes)
{
	World world;
	const BodyId body = world.CreateBody(BodyDesc{});
	CHECK(world.GetMassData(body).mass == 1.0f);

	const Shape ball = Shape::MakeSphere(0.5f);
	const Float32 ballMass = ComputeMass(ball, 10.0f).mass;
	const ShapeId left = world.AddShape(body, MakeDesc(ball, Vector3(-1.0f, 0.0f, 0.0f)));
	const ShapeId right = world.AddShape(body, MakeDesc(ball, Vector3(1.0f, 0.0f, 0.0f)));
	CHECK(IsNear(world.GetMassData(body).mass, 2.0f * ballMass));
	CHECK(IsNear(world.GetMassData(body).localCenter, Vector3()));
	CHECK(IsNear(world.GetPosition(body), Vector3()));

	CHECK(world.RemoveShape(left));
	CHECK(!world.RemoveShape(left));
	CHECK(!world.IsValid(left));
	CHECK(IsNear(world.GetMassData(body).mass, ballMass));
	CHECK(IsNear(world.GetCenterOfMass(body), Vector3(1.0f, 0.0f, 0.0f)));
	CHECK(IsNear(world.GetPosition(body), Vector3()));

	CHECK(world.RemoveShape(right));
	CHECK(world.GetMassData(body).mass == 1.0f);
	CHECK(IsNear(world.GetCenterOfMass(body), Vector3()));
}

TEST(WorldShape, ZeroDensityAddsNoMass)
{
	World world;
	const BodyId body = world.CreateBody(BodyDesc{});
	(void)world.AddShape(body, MakeDesc(Shape::MakeSphere(0.5f)));
	const Float32 mass = world.GetMassData(body).mass;
	(void)world.AddShape(body, MakeDesc(Shape::MakeSphere(5.0f), Vector3(3.0f, 0.0f, 0.0f), 0.0f));
	CHECK(IsNear(world.GetMassData(body).mass, mass));
	CHECK(IsNear(world.GetMassData(body).localCenter, Vector3()));
}

TEST(WorldShape, DestroyBodyRemovesItsShapesOnly)
{
	World world;
	const BodyId first = world.CreateBody(BodyDesc{});
	const BodyId second = world.CreateBody(BodyDesc{});
	const ShapeId a = world.AddShape(first, MakeDesc(Shape::MakeSphere(1.0f)));
	const ShapeId b = world.AddShape(second, MakeDesc(Shape::MakeSphere(2.0f)));
	const ShapeId c = world.AddShape(first, MakeDesc(Shape::MakeSphere(3.0f)));

	CHECK(world.DestroyBody(first));
	CHECK(!world.IsValid(a));
	CHECK(world.IsValid(b));
	CHECK(!world.IsValid(c));
	CHECK(world.GetBody(b) == second);
	CHECK(world.GetShape(b).radius == 2.0f);

	// 다시 쓰인 자리에 옛 모양이 남아 있지 않다
	const BodyId third = world.CreateBody(BodyDesc{});
	CHECK(third.index == first.index);
	CHECK(world.GetMassData(third).mass == 1.0f);
}

TEST(WorldShape, PoseAndAABBFollowBody)
{
	World world;
	BodyDesc bodyDesc;
	bodyDesc.position = Vector3(10.0f, 0.0f, 0.0f);
	bodyDesc.orientation = Quaternion::FromAxisAngle(Vector3(0.0f, 0.0f, 1.0f), Daydream::Math::HalfPI);
	const BodyId body = world.CreateBody(bodyDesc);

	// Z축으로 90도 돌리면 바디의 +X가 월드의 +Y가 된다
	const ShapeId shape = world.AddShape(body, MakeDesc(Shape::MakeBox(Vector3(1.0f, 0.5f, 0.25f)), Vector3(2.0f, 0.0f, 0.0f)));
	CHECK(IsNear(world.GetPose(shape).position, Vector3(10.0f, 2.0f, 0.0f)));
	CHECK(IsNear(world.GetAABB(shape).min, Vector3(9.5f, 1.0f, -0.25f)));
	CHECK(IsNear(world.GetAABB(shape).max, Vector3(10.5f, 3.0f, 0.25f)));

	world.SetTransform(body, Vector3(), Quaternion());
	CHECK(IsNear(world.GetPose(shape).position, Vector3(2.0f, 0.0f, 0.0f)));
}

// 무게가 한쪽으로 쏠린 바디를 돌리며 던져도 질량중심은 점 하나처럼 떨어진다
TEST(WorldShape, ThrownBodyTurnsAroundCenterOfMass)
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;
	World world;
	BodyDesc desc;
	desc.linearDamping = 0.0f;
	const BodyId body = world.CreateBody(desc);
	(void)world.AddShape(body, MakeDesc(Shape::MakeSphere(0.5f), Vector3(2.0f, 0.0f, 0.0f)));
	(void)world.AddShape(body, MakeDesc(Shape::MakeBox(Vector3(1.0f, 0.1f, 0.1f))));
	world.SetLinearVelocity(body, Vector3(3.0f, 5.0f, 0.0f));
	world.SetAngularVelocity(body, Vector3(1.0f, 2.0f, 6.0f));

	BodyDesc pointDesc;
	pointDesc.position = world.GetCenterOfMass(body);
	pointDesc.linearVelocity = Vector3(3.0f, 5.0f, 0.0f);
	const BodyId point = world.CreateBody(pointDesc);

	for (int i = 0; i < 120; ++i)
	{
		world.Step(DeltaTime);
		CHECK(IsNear(world.GetCenterOfMass(body), world.GetPosition(point), 1e-4f));
	}
	CHECK(!IsNear(world.GetPosition(body), world.GetPosition(point), 0.5f));
}
