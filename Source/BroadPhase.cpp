#include "BroadPhase.h"

#include <algorithm>
#include <cmath>

namespace Lucid
{
	namespace
	{
		// 트리에 넣는 상자의 여유. 크면 트리를 덜 고치지만 닿지도 않을 쌍이 늘어난다
		constexpr Float32 Margin = 0.1f;

		// 움직이는 쪽으로는 이만큼의 Step 동안 갈 거리를 더한다. 아주 빠른 것이 트리를 다 덮지 않도록 길이를 막는다
		constexpr Float32 StepsAhead = 4.0f;
		constexpr Float32 MaxAhead = 5.0f;

		bool IsBefore(const ShapePair& _a, const ShapePair& _b)
		{
			return _a.a.index != _b.a.index ? _a.a.index < _b.a.index : _a.b.index < _b.b.index;
		}

		// 망가진 숫자(NaN, 무한대)가 트리에 들어가면 조상들의 상자까지 망가져 멀쩡한 모양도 서로를 못 찾는다
		AABB MakeSafe(const AABB& _box)
		{
			const Vector3 sum = _box.min + _box.max;
			return std::isfinite(sum.x + sum.y + sum.z) ? _box : AABB{};
		}

		Float32 ComputeAhead(Float32 _displacement)
		{
			return std::fmax(-MaxAhead, std::fmin(_displacement * StepsAhead, MaxAhead));
		}

		AABB Translate(const AABB& _box, const Vector3& _move)
		{
			return AABB{ _box.min + _move, _box.max + _move };
		}
	}

	void BroadPhase::Add(ShapeId _id, BodyId _body, BodyType _type, const AABB& _box, bool _isSensor)
	{
		if (_id.index >= proxies.Size())
		{
			proxies.Resize(_id.index + 1);
		}
		Proxy& proxy = proxies[_id.index];
		LUCID_ASSERT(proxy.id.IsNull());
		proxy.id = _id;
		proxy.body = _body;
		proxy.type = _type;
		proxy.isSensor = _isSensor;
		proxy.leaf = GetTree(proxy).Add(Expand(MakeSafe(_box), reach + Margin), _id.index);
		Touch(_id.index);
	}

	void BroadPhase::Remove(ShapeId _id)
	{
		Proxy& proxy = proxies[_id.index];
		LUCID_ASSERT(proxy.id == _id);
		GetTree(proxy).Remove(proxy.leaf);
		proxy.id = ShapeId();
		Touch(_id.index);
	}

	bool BroadPhase::Move(ShapeId _id, const AABB& _box, const Vector3& _displacement)
	{
		const Proxy& proxy = proxies[_id.index];
		LUCID_ASSERT(proxy.id == _id);
		AABBTree& tree = GetTree(proxy);

		// 두 상자가 모두 _reach만큼 넉넉하므로, 트리에서 겹치지 않으면 실제로는 _reach보다 멀다
		const AABB needed = Expand(MakeSafe(_box), reach);
		const AABB fat = Expand(needed, Margin);
		const Vector3 ahead(ComputeAhead(_displacement.x), ComputeAhead(_displacement.y), ComputeAhead(_displacement.z));
		const AABB stretched = Combine(fat, Translate(fat, ahead));

		// 같은 빠르기로 가는 동안 뒤에 남는 길이까지는 봐준다. 그보다 크면 늘려 둔 뒤에 느려진 것이라 줄인다
		const AABB& current = tree.GetBox(proxy.leaf);
		const AABB allowed = Expand(Combine(stretched, Translate(fat, ahead * -1.0f)), Margin * 2.0f);
		if (Contains(current, needed) && Contains(allowed, current))
		{
			return false;
		}
		tree.Move(proxy.leaf, stretched);
		Touch(_id.index);
		return true;
	}

	const DreamTL::Array<ShapePair>& BroadPhase::UpdatePairs()
	{
		if (touched.IsEmpty())
		{
			return pairs;
		}

		// 바뀐 모양이 든 쌍은 모두 버리고 다시 찾는다. 나머지 쌍은 상자가 그대로이므로 볼 필요가 없다
		foundPairs.Clear();
		for (const UInt32 index : touched)
		{
			if (!proxies[index].id.IsNull())
			{
				FindPairs(index);
			}
		}
		DreamTL::Sort(foundPairs.begin(), foundPairs.end(), IsBefore);

		mergedPairs.Clear();
		UInt32 next = 0;
		for (const ShapePair& pair : pairs)
		{
			if (proxies[pair.a.index].isTouched || proxies[pair.b.index].isTouched)
			{
				continue;
			}
			while (next < foundPairs.Size() && IsBefore(foundPairs[next], pair))
			{
				mergedPairs.Add(foundPairs[next++]);
			}
			mergedPairs.Add(pair);
		}
		while (next < foundPairs.Size())
		{
			mergedPairs.Add(foundPairs[next++]);
		}
		pairs.Swap(mergedPairs);

		for (const UInt32 index : touched)
		{
			proxies[index].isTouched = false;
		}
		touched.Clear();
		return pairs;
	}

	bool BroadPhase::CanPair(const Proxy& _a, const Proxy& _b)
	{
		if (_a.body == _b.body)
		{
			return false;
		}
		if (_a.type == BodyType::Dynamic || _b.type == BodyType::Dynamic)
		{
			return true;
		}
		return _a.isSensor != _b.isSensor;      // Static끼리는 FindPairs가 찾지 않는다
	}

	void BroadPhase::Touch(UInt32 _index)
	{
		if (!proxies[_index].isTouched)
		{
			proxies[_index].isTouched = true;
			touched.Add(_index);
		}
	}

	void BroadPhase::FindPairs(UInt32 _index)
	{
		const Proxy& proxy = proxies[_index];
		const AABB& box = GetTree(proxy).GetBox(proxy.leaf);
		const auto addPair = [&](UInt32 _otherIndex)
		{
			// 둘 다 바뀌었으면 서로를 찾는다. 번호가 작은 쪽이 찾았을 때만 넣는다
			const Proxy& other = proxies[_otherIndex];
			if ((other.isTouched && _otherIndex < _index) || !CanPair(proxy, other))
			{
				return;
			}
			foundPairs.Add(_index < _otherIndex ? ShapePair{ proxy.id, other.id } : ShapePair{ other.id, proxy.id });
		};

		movingTree.Query(box, addPair);
		if (proxy.type != BodyType::Static)
		{
			staticTree.Query(box, addPair);
		}
	}
}
