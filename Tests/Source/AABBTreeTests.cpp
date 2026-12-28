#include "AABBTree.h"
#include "RandomShapes.h"
#include "TestFramework.h"

using namespace Lucid;
using namespace Lucid::Test;

namespace
{
	AABB MakeBoxAt(const Vector3& _center, Float32 _halfSize = 0.5f)
	{
		return Expand(AABB{ _center, _center }, _halfSize);
	}

	AABB RandomBox(std::mt19937& _random)
	{
		const Vector3 center = RandomVector(_random, -20.0f, 20.0f);
		const Vector3 half = RandomVector(_random, 0.05f, 2.0f);
		return AABB{ center - half, center + half };
	}

	struct Entry
	{
		UInt32 leaf = 0;
		UInt32 value = 0;
		AABB box;
	};

	// 트리의 답이 하나씩 다 본 것과 같은지. 같은 잎을 두 번 알려 줘도 false
	bool AnswersMatch(const AABBTree& _tree, const DreamTL::Array<Entry>& _entries, const AABB& _box)
	{
		DreamTL::Array<UInt32> found;
		_tree.Query(_box, [&](UInt32 _value) { found.Add(_value); });
		UInt32 expected = 0;
		for (const Entry& entry : _entries)
		{
			if (Overlaps(entry.box, _box))
			{
				++expected;
				if (!found.Contains(entry.value))
					return false;
			}
		}
		return found.Size() == expected;
	}
}

TEST(AABBTree, EmptyAndSingle)
{
	AABBTree tree;
	int count = 0;
	const auto add = [&](UInt32) { ++count; };
	tree.Query(MakeBoxAt(Vector3(), 100.0f), add);
	CHECK(count == 0);
	CHECK(tree.IsConsistent());
	CHECK(tree.GetHeight() == 0);

	const UInt32 leaf = tree.Add(MakeBoxAt(Vector3()), 7);
	tree.Query(MakeBoxAt(Vector3(0.9f, 0.0f, 0.0f)), add);
	CHECK(count == 1);
	tree.Query(MakeBoxAt(Vector3(1.1f, 0.0f, 0.0f)), add);
	CHECK(count == 1);
	CHECK(tree.IsConsistent());

	tree.Remove(leaf);
	tree.Query(MakeBoxAt(Vector3()), add);
	CHECK(count == 1);
	CHECK(tree.IsConsistent());
}

TEST(AABBTree, RandomChangesKeepItCorrect)
{
	std::mt19937 random(1);
	AABBTree tree;
	DreamTL::Array<Entry> entries;
	int broken = 0;
	int wrong = 0;
	for (UInt32 i = 0; i < 100000; ++i)
	{
		// 많아졌다가 다 없어지기를 되풀이한다
		const bool isGrowing = (i / 500) % 2 == 0;
		const UInt32 kind = random() % 10;
		if (kind < 4 || entries.IsEmpty())
		{
			Entry entry;
			entry.value = i;
			entry.box = RandomBox(random);
			if (isGrowing || entries.IsEmpty())
			{
				entry.leaf = tree.Add(entry.box, entry.value);
				entries.Add(entry);
			}
		}
		else
		{
			const UInt32 index = random() % static_cast<UInt32>(entries.Size());
			if (kind < 9 && !isGrowing)
			{
				tree.Remove(entries[index].leaf);
				entries.RemoveAtSwap(index);
			}
			else
			{
				entries[index].box = RandomBox(random);
				tree.Move(entries[index].leaf, entries[index].box);
			}
		}

		broken += tree.IsConsistent() ? 0 : 1;
		if (i % 10 == 0)
			wrong += AnswersMatch(tree, entries, RandomBox(random)) ? 0 : 1;
	}
	CHECK(broken == 0);
	CHECK(wrong == 0);
}

TEST(AABBTree, StaysLowForAnyOrder)
{
	const auto build = [](auto&& _makeBox)
	{
		AABBTree tree;
		for (UInt32 i = 0; i < 1000; ++i)
			(void)tree.Add(_makeBox(i), i);
		CHECK(tree.IsConsistent());
		std::printf("    height %u, area ratio %g\n", tree.GetHeight(), tree.GetAreaRatio());
		return tree.GetHeight();
	};

	// 겹겹이 감싸는 상자들은 한 줄로 길어지는 것이 넓이로는 가장 좋다. 그런 장면은 어차피 모두가 서로의 쌍이라 재지 않는다
	std::mt19937 random(2);
	CHECK(build([&](UInt32) { return RandomBox(random); }) <= 20);
	CHECK(build([](UInt32 _i) { return MakeBoxAt(Vector3(_i * 1.0f, 0.0f, 0.0f)); }) <= 20);            // 줄지어
	CHECK(build([](UInt32 _i) { return MakeBoxAt(Vector3(_i * 1.0f, 0.0f, _i * -3.0f)); }) <= 20);      // 비스듬히
	CHECK(build([](UInt32) { return MakeBoxAt(Vector3()); }) <= 20);                                    // 모두 같은 자리
	CHECK(build([](UInt32 _i) { return MakeBoxAt(Vector3(_i % 32 * 1.0f, 0.0f, _i / 32 * 1.0f)); }) <= 20);     // 바둑판
}
