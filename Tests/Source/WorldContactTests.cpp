#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 DeltaTime = 1.0f / 60.0f;

	BodyId AddBox(World& _world, BodyType _type, const Vector3& _position, ShapeId* _outShape = nullptr)
	{
		BodyDesc desc;
		desc.type = _type;
		desc.position = _position;
		const BodyId body = _world.CreateBody(desc);
		ShapeDesc shape;
		shape.shape = Shape::MakeBox(Vector3(0.5f, 0.5f, 0.5f));
		const ShapeId id = _world.AddShape(body, shape);
		if (_outShape != nullptr)
			*_outShape = id;
		return body;
	}
}

TEST(WorldContact, FindsTouchingShapes)
{
	World world;
	ShapeId ground, box, far;
	(void)AddBox(world, BodyType::Static, Vector3(), &ground);
	(void)AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.99f, 0.0f), &box);
	(void)AddBox(world, BodyType::Dynamic, Vector3(5.0f, 0.0f, 0.0f), &far);
	CHECK(world.GetContacts().IsEmpty());

	world.Step(DeltaTime);
	REQUIRE(world.GetContacts().Size() == 1);
	const Contact& contact = world.GetContacts()[0];
	CHECK(contact.shapeA == ground);
	CHECK(contact.shapeB == box);
	CHECK(contact.manifold.pointCount == 4);
	CHECK(IsNear(contact.manifold.normal, Vector3(0.0f, 1.0f, 0.0f)));
	CHECK(IsNear(contact.manifold.points[0].separation, -0.01f));
}

TEST(WorldContact, SkipsPairsThatCannotPush)
{
	World world;
	(void)AddBox(world, BodyType::Static, Vector3());
	(void)AddBox(world, BodyType::Static, Vector3(0.0f, 0.9f, 0.0f));
	(void)AddBox(world, BodyType::Kinematic, Vector3(0.9f, 0.0f, 0.0f));

	// 한 바디에 겹쳐 붙은 두 모양
	const BodyId body = AddBox(world, BodyType::Dynamic, Vector3(50.0f, 0.0f, 0.0f));
	ShapeDesc shape;
	shape.shape = Shape::MakeSphere(0.5f);
	(void)world.AddShape(body, shape);

	world.Step(DeltaTime);
	CHECK(world.GetContacts().IsEmpty());
}

TEST(WorldContact, RemovedShapesLeaveNoContacts)
{
	World world;
	ShapeId middle;
	const BodyId bottom = AddBox(world, BodyType::Static, Vector3());
	(void)AddBox(world, BodyType::Dynamic, Vector3(0.0f, 0.99f, 0.0f), &middle);
	(void)AddBox(world, BodyType::Dynamic, Vector3(0.0f, 1.98f, 0.0f));
	(void)AddBox(world, BodyType::Dynamic, Vector3(0.0f, 2.97f, 0.0f));
	world.Step(DeltaTime);
	CHECK(world.GetContacts().Size() == 3);

	CHECK(world.DestroyBody(bottom));
	CHECK(world.GetContacts().Size() == 2);
	CHECK(world.RemoveShape(middle));
	REQUIRE(world.GetContacts().Size() == 1);
	CHECK(world.IsValid(world.GetContacts()[0].shapeA));
	CHECK(world.IsValid(world.GetContacts()[0].shapeB));
}
