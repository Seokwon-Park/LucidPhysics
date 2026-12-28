#include <limits>

#include "Collide.h"
#include "PairFinders.h"
#include "RandomShapes.h"
#include "TestFramework.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	constexpr Float32 Reach = 0.02f;

	AABB MakeBoxAt(const Vector3& _center, Float32 _halfSize = 0.5f)
	{
		return Expand(AABB{ _center, _center }, _halfSize);
	}

	ShapeId MakeShapeId(UInt32 _index, UInt32 _generation = 1) { return ShapeId{ _index, _generation }; }
	BodyId MakeBodyId(UInt32 _index) { return BodyId{ _index, 1 }; }

	void AddDynamic(BroadPhase& _broadPhase, UInt32 _index, const AABB& _box)
	{
		_broadPhase.Add(MakeShapeId(_index), MakeBodyId(_index), BodyType::Dynamic, _box);
	}

	bool IsSortedWithoutRepeats(const DreamTL::Array<ShapePair>& _pairs)
	{
		UInt64 last = 0;
		for (const ShapePair& pair : _pairs)
		{
			const UInt64 key = (static_cast<UInt64>(pair.a.index) << 32) | pair.b.index;
			if (pair.a.index >= pair.b.index || key <= last)
				return false;
			last = key;
		}
		return true;
	}

	// 상자들이 저마다 다른 속도로 움직이고, 가끔 순간이동하거나 사라졌다가 같은 자리 번호로 돌아온다
	// _checkEvery번째 Step마다 모든 쌍을 하나씩 본 것과 견준다
	void CompareWithEveryPair(UInt32 _count, Float32 _spread, int _steps, int _checkEvery)
	{
		struct Item
		{
			Vector3 center;
			Vector3 velocity;
			Vector3 half;
			BodyType type = BodyType::Dynamic;
			UInt32 generation = 1;
			UInt32 body = 0;
			bool isAlive = true;

			AABB GetBox() const { return AABB{ center - half, center + half }; }

			// 트리의 상자가 실제보다 이만큼까지 클 수 있다
			Vector3 GetSlack() const
			{
				const Vector3 slack(std::abs(velocity.x), std::abs(velocity.y), std::abs(velocity.z));
				return slack * 4.0f + Vector3(0.33f, 0.33f, 0.33f);
			}
		};
		std::mt19937 random(3);
		BroadPhase broadPhase(Reach);
		DreamTL::Array<Item> items;
		for (UInt32 i = 0; i < _count; ++i)
		{
			Item item;
			item.center = RandomVector(random, -_spread, _spread);
			item.velocity = RandomVector(random, -1.0f, 1.0f) * (i % 3 == 0 ? 0.001f : i % 3 == 1 ? 0.02f : 0.5f);
			item.half = RandomVector(random, 0.05f, 0.7f);
			item.type = i % 10 == 0 ? BodyType::Static : i % 10 == 1 ? BodyType::Kinematic : BodyType::Dynamic;
			item.body = i - i % 10 + (i % 10 == 9 ? 8 : i % 10);     // 끝자리 8과 9는 한 바디다
			if (item.type == BodyType::Static)
				item.velocity = Vector3();
			if (i % 10 == 9)
				item.center = items[i - 1].center;
			items.Add(item);
			broadPhase.Add(MakeShapeId(i), MakeBodyId(item.body), item.type, item.GetBox());
		}

		int missing = 0, wrong = 0, tooFar = 0, unsorted = 0, stale = 0;
		UInt64 pairCount = 0, moveCount = 0;
		for (int step = 0; step < _steps; ++step)
		{
			for (UInt32 i = 0; i < _count && step > 0; ++i)
			{
				Item& item = items[i];
				const UInt32 event = random() % 200;
				if (event == 0)
				{
					if (item.isAlive)
						broadPhase.Remove(MakeShapeId(i, item.generation++));
					else
						broadPhase.Add(MakeShapeId(i, item.generation), MakeBodyId(item.body), item.type, item.GetBox());
					item.isAlive = !item.isAlive;
				}
				if (!item.isAlive)
					continue;
				if (event == 1)
					item.center = RandomVector(random, -_spread, _spread);
				else if (item.type != BodyType::Static)
					item.center += item.velocity;
				moveCount += broadPhase.Move(MakeShapeId(i, item.generation), item.GetBox(), item.velocity) ? 1 : 0;
			}

			const auto& pairs = broadPhase.UpdatePairs();
			if (step % _checkEvery != 0)
				continue;
			pairCount += pairs.Size();
			unsorted += IsSortedWithoutRepeats(pairs) ? 0 : 1;
			UInt32 next = 0;
			for (UInt32 i = 0; i < _count; ++i)
			{
				for (UInt32 j = i + 1; j < _count; ++j)
				{
					const Item& a = items[i];
					const Item& b = items[j];
					const bool isFound = next < pairs.Size() && pairs[next].a.index == i && pairs[next].b.index == j;
					const bool canPush = a.isAlive && b.isAlive && a.body != b.body
						&& (a.type == BodyType::Dynamic || b.type == BodyType::Dynamic);
					if (isFound)
					{
						stale += pairs[next].a.generation != a.generation || pairs[next].b.generation != b.generation ? 1 : 0;
						wrong += canPush ? 0 : 1;
						const Vector3 slack = a.GetSlack() + b.GetSlack();
						const AABB box = a.GetBox();
						tooFar += Overlaps(AABB{ box.min - slack, box.max + slack }, b.GetBox()) ? 0 : 1;
						++next;
					}
					else if (canPush && Overlaps(Expand(a.GetBox(), Reach), b.GetBox()))
					{
						++missing;
					}
				}
			}
			wrong += next == pairs.Size() ? 0 : 1;
		}
		std::printf("    %g pairs, %g moved in the tree per step\n",
			static_cast<double>(pairCount) * _checkEvery / _steps, static_cast<double>(moveCount) / _steps);
		CHECK(missing == 0);
		CHECK(wrong == 0);
		CHECK(tooFar == 0);
		CHECK(unsorted == 0);
		CHECK(stale == 0);
		CHECK(broadPhase.GetStaticTree().IsConsistent());
		CHECK(broadPhase.GetMovingTree().IsConsistent());
	}
}

TEST(BroadPhase, MatchesCheckingEveryPair)
{
	CompareWithEveryPair(400, 7.0f, 100, 1);
	CompareWithEveryPair(2000, 12.0f, 60, 15);
}

TEST(BroadPhase, SmallMovesLeaveTreeAlone)
{
	BroadPhase broadPhase(Reach);
	AddDynamic(broadPhase, 0, MakeBoxAt(Vector3()));
	int moves = 0;
	for (int i = 0; i < 1000; ++i)
		moves += broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(i % 2 * 0.05f, 0.0f, 0.0f))) ? 1 : 0;
	CHECK(moves == 0);

	// 천천히 1m를 가면 여유만큼 갈 때마다 한 번씩 고친다. 여유가 쌓여 상자가 커지면 이보다 적다
	for (int i = 1; i <= 1000; ++i)
		moves += broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(i * 0.001f, 0.0f, 0.0f))) ? 1 : 0;
	CHECK(moves >= 8);
	CHECK(moves <= 11);
}

TEST(BroadPhase, FindsPairWhenBothLeanToTheEdge)
{
	// 둘 다 여유를 거의 다 쓰며 다가와 0.01m만 남았다. Reach보다 가까우므로 찾아야 한다
	BroadPhase broadPhase(Reach);
	AddDynamic(broadPhase, 0, MakeBoxAt(Vector3()));
	AddDynamic(broadPhase, 1, MakeBoxAt(Vector3(1.248f, 0.0f, 0.0f)));
	(void)broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(0.119f, 0.0f, 0.0f)));
	(void)broadPhase.Move(MakeShapeId(1), MakeBoxAt(Vector3(1.129f, 0.0f, 0.0f)));
	CHECK(broadPhase.UpdatePairs().Size() == 1);
}

TEST(BroadPhase, StretchesTowardMotionAndShrinksBack)
{
	BroadPhase broadPhase(Reach);
	AddDynamic(broadPhase, 0, MakeBoxAt(Vector3()));
	AddDynamic(broadPhase, 1, MakeBoxAt(Vector3(21.8f, 0.0f, 0.0f)));

	// 한 Step에 0.2m씩 20m. 늘리지 않으면 매번 고쳐야 한다
	int moves = 0;
	for (int i = 1; i <= 100; ++i)
		moves += broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(i * 0.2f, 0.0f, 0.0f)), Vector3(0.2f, 0.0f, 0.0f)) ? 1 : 0;
	CHECK(moves >= 10);
	CHECK(moves <= 30);

	// 달려오다가 0.8m 앞에서 멈추면 한 번 줄이고 그대로 있는다. 줄이지 않으면 닿지도 않을 쌍이 계속 남는다
	(void)broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3()));
	(void)broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(20.0f, 0.0f, 0.0f)), Vector3(0.2f, 0.0f, 0.0f));
	CHECK(broadPhase.UpdatePairs().Size() == 1);
	moves = 0;
	for (int i = 0; i < 10; ++i)
		moves += broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(20.0f, 0.0f, 0.0f))) ? 1 : 0;
	CHECK(moves == 1);
	CHECK(broadPhase.UpdatePairs().IsEmpty());

	// 터무니없이 빠르거나 망가진 속도도 상자를 끝없이 키우지 않는다
	for (const Float32 speed : { 1e6f, -std::numeric_limits<Float32>::infinity(), std::numeric_limits<Float32>::quiet_NaN() })
	{
		(void)broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(10.0f, 0.0f, 0.0f)), Vector3(speed, 0.0f, 0.0f));
		CHECK(broadPhase.UpdatePairs().IsEmpty());
		CHECK(broadPhase.GetMovingTree().IsConsistent());
		(void)broadPhase.Move(MakeShapeId(0), MakeBoxAt(Vector3(21.0f, 0.0f, 0.0f)), Vector3(speed, 0.0f, 0.0f));
		CHECK(broadPhase.UpdatePairs().Size() == 1);
	}
}

TEST(BroadPhase, PairsComeAndGo)
{
	BroadPhase broadPhase(Reach);
	AddDynamic(broadPhase, 0, MakeBoxAt(Vector3()));
	AddDynamic(broadPhase, 1, MakeBoxAt(Vector3(3.0f, 0.0f, 0.0f)));
	broadPhase.Add(MakeShapeId(2), MakeBodyId(2), BodyType::Static, MakeBoxAt(Vector3(0.0f, -1.0f, 0.0f)));
	broadPhase.Add(MakeShapeId(3), MakeBodyId(3), BodyType::Static, MakeBoxAt(Vector3(0.0f, -1.5f, 0.0f)));
	REQUIRE(broadPhase.UpdatePairs().Size() == 1);
	CHECK(broadPhase.UpdatePairs()[0].a == MakeShapeId(0));
	CHECK(broadPhase.UpdatePairs()[0].b == MakeShapeId(2));

	(void)broadPhase.Move(MakeShapeId(1), MakeBoxAt(Vector3(1.01f, 0.0f, 0.0f)));
	CHECK(broadPhase.UpdatePairs().Size() == 3);
	(void)broadPhase.Move(MakeShapeId(1), MakeBoxAt(Vector3(3.0f, 0.0f, 0.0f)));
	CHECK(broadPhase.UpdatePairs().Size() == 1);

	// Static을 옮겨도 닿을 것을 찾는다
	(void)broadPhase.Move(MakeShapeId(3), MakeBoxAt(Vector3(3.0f, -1.0f, 0.0f)));
	CHECK(broadPhase.UpdatePairs().Size() == 2);
	broadPhase.Remove(MakeShapeId(3));
	broadPhase.Remove(MakeShapeId(0));
	CHECK(broadPhase.UpdatePairs().IsEmpty());
}

TEST(BroadPhase, BrokenNumbersStayAlone)
{
	const Float32 nan = std::numeric_limits<Float32>::quiet_NaN();
	const Float32 infinity = std::numeric_limits<Float32>::infinity();
	BroadPhase broadPhase(Reach);
	AddDynamic(broadPhase, 100, MakeBoxAt(Vector3(0.0f, nan, 0.0f)));
	for (UInt32 i = 0; i < 100; ++i)
		AddDynamic(broadPhase, i, MakeBoxAt(Vector3(10.0f + i * 0.9f, 0.0f, 0.0f)));
	(void)broadPhase.Move(MakeShapeId(40), MakeBoxAt(Vector3(nan, nan, nan)));
	(void)broadPhase.Move(MakeShapeId(60), MakeBoxAt(Vector3(0.0f, infinity, 0.0f)));

	// 줄에서 두 개가 빠졌으므로 이웃한 쌍 99개에서 넷이 준다. 빠진 셋은 원점에서 자기들끼리 짝이 된다
	int neighbors = 0;
	for (const ShapePair& pair : broadPhase.UpdatePairs())
		neighbors += pair.b.index == pair.a.index + 1 && pair.b.index != 100 ? 1 : 0;
	CHECK(neighbors == 95);
	CHECK(broadPhase.GetMovingTree().IsConsistent());

	(void)broadPhase.Move(MakeShapeId(40), MakeBoxAt(Vector3(10.0f + 40 * 0.9f, 0.0f, 0.0f)));
	neighbors = 0;
	for (const ShapePair& pair : broadPhase.UpdatePairs())
		neighbors += pair.b.index == pair.a.index + 1 && pair.b.index != 100 ? 1 : 0;
	CHECK(neighbors == 97);
}

TEST(BroadPhase, SweepAndPruneFindsTheSame)
{
	std::mt19937 random(4);
	DreamTL::Array<AABB> boxes;
	for (int i = 0; i < 500; ++i)
	{
		const Vector3 center = RandomVector(random, -8.0f, 8.0f);
		const Vector3 half = RandomVector(random, 0.05f, 0.7f);
		boxes.Add(AABB{ center - half, center + half });
	}
	for (int axis = 0; axis < 3; ++axis)
	{
		SweepAndPrune sweep(axis);
		int different = 0;
		for (int step = 0; step < 20; ++step)
		{
			DreamTL::Array<UInt64> expected, found;
			FindPairsByAll(boxes, Reach, expected);
			sweep.FindPairs(boxes, Reach, found);
			DreamTL::Sort(found.begin(), found.end());
			different += found == expected ? 0 : 1;
			for (AABB& box : boxes)
			{
				const Vector3 move = RandomVector(random, -0.3f, 0.3f);
				box = AABB{ box.min + move, box.max + move };
			}
		}
		CHECK(different == 0);
	}
}

TEST(BroadPhase, WorldFindsEveryContact)
{
	// 모든 쌍을 Collide에 넣은 것과 World가 찾은 접촉이 순서까지 같아야 한다
	std::mt19937 random(5);
	World world;
	DreamTL::Array<ShapeId> shapes;
	DreamTL::Array<BodyId> bodies;
	const auto addBody = [&]()
	{
		BodyDesc desc;
		const UInt32 kind = random() % 8;
		desc.type = kind == 0 ? BodyType::Static : kind == 1 ? BodyType::Kinematic : BodyType::Dynamic;
		desc.position = RandomVector(random, -4.0f, 4.0f);
		desc.orientation = RandomRotation(random);
		desc.linearVelocity = RandomVector(random, -3.0f, 3.0f);
		desc.gravityScale = 0.1f;
		const BodyId body = world.CreateBody(desc);
		bodies.Add(body);
		for (UInt32 i = 0; i < 1 + random() % 2; ++i)
		{
			ShapeDesc shape;
			shape.shape = RandomShape(random, static_cast<ShapeType>(random() % 4));
			shape.localPose.position = RandomVector(random, -0.5f, 0.5f);
			shapes.Add(world.AddShape(body, shape));
		}
	};
	for (int i = 0; i < 60; ++i)
		addBody();

	int different = 0;
	UInt64 contactCount = 0;
	for (int step = 0; step < 120; ++step)
	{
		// 바디와 모양을 지우고, 만들고, Static까지 순간이동시킨다
		if (step % 3 == 0)
		{
			const UInt32 index = random() % static_cast<UInt32>(bodies.Size());
			(void)world.DestroyBody(bodies[index]);
			bodies.RemoveAtSwap(index);
			addBody();
		}
		if (step % 5 == 0)
			world.SetTransform(bodies[random() % static_cast<UInt32>(bodies.Size())], RandomVector(random, -4.0f, 4.0f), RandomRotation(random));
		if (step % 7 == 0)
			(void)world.RemoveShape(shapes[random() % static_cast<UInt32>(shapes.Size())]);

		// 자리 번호 순서로 줄 세운다. World가 접촉을 만드는 순서다
		for (auto i = shapes.Size(); i > 0; --i)
			if (!world.IsValid(shapes[i - 1]))
				shapes.RemoveAtSwap(i - 1);
		DreamTL::Sort(shapes.begin(), shapes.end(), [](ShapeId _a, ShapeId _b) { return _a.index < _b.index; });

		DreamTL::Array<Contact> expected;
		for (UInt32 i = 0; i < shapes.Size(); ++i)
		{
			for (UInt32 j = i + 1; j < shapes.Size(); ++j)
			{
				const BodyId a = world.GetBody(shapes[i]);
				const BodyId b = world.GetBody(shapes[j]);
				if (a == b || (world.GetBodyType(a) != BodyType::Dynamic && world.GetBodyType(b) != BodyType::Dynamic))
					continue;
				const Manifold manifold = Collide(world.GetShape(shapes[i]), world.GetPose(shapes[i]),
					world.GetShape(shapes[j]), world.GetPose(shapes[j]));
				if (manifold.pointCount > 0)
					expected.Add(Contact{ shapes[i], shapes[j], manifold });
			}
		}

		world.Step(1.0f / 60.0f);
		const auto& contacts = world.GetContacts();
		contactCount += contacts.Size();
		bool isSame = contacts.Size() == expected.Size();
		for (UInt32 i = 0; isSame && i < contacts.Size(); ++i)
			isSame = contacts[i].shapeA == expected[i].shapeA && contacts[i].shapeB == expected[i].shapeB
				&& HasSameIds(contacts[i].manifold, expected[i].manifold)
				&& contacts[i].manifold.points[0].separation == expected[i].manifold.points[0].separation;
		different += isSame ? 0 : 1;
	}
	std::printf("    %g contacts per step\n", static_cast<double>(contactCount) / 120);
	CHECK(different == 0);
	CHECK(contactCount > 1000);
}

TEST(BroadPhase, BrokenBodyLeavesOthersStanding)
{
	const auto addBox = [](World& _world, BodyType _type, const Vector3& _half, const Vector3& _position)
	{
		BodyDesc desc;
		desc.type = _type;
		desc.position = _position;
		const BodyId body = _world.CreateBody(desc);
		ShapeDesc shape;
		shape.shape = Shape::MakeBox(_half);
		(void)_world.AddShape(body, shape);
		return body;
	};
	World world;
	(void)addBox(world, BodyType::Static, Vector3(50.0f, 0.5f, 50.0f), Vector3(0.0f, -0.5f, 0.0f));
	DreamTL::Array<BodyId> boxes;
	for (int i = 0; i < 20; ++i)
		boxes.Add(addBox(world, BodyType::Dynamic, Vector3(0.5f, 0.5f, 0.5f), Vector3(i * 1.5f, 0.5f, 0.0f)));
	world.SetTransform(boxes[7], Vector3(std::numeric_limits<Float32>::quiet_NaN(), 0.0f, 0.0f), Quaternion());
	for (int i = 0; i < 120; ++i)
		world.Step(1.0f / 60.0f);

	for (int i = 0; i < 20; ++i)
		CHECK(i == 7 || IsNear(world.GetPosition(boxes[i]).y, 0.5f, 0.02f));
}
