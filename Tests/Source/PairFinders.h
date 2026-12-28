#pragma once
#include "BroadPhase.h"

// BroadPhase와 견주는 다른 방법들. 상자가 _reach보다 가까운 쌍을 (작은 번호 << 32 | 큰 번호)로 돌려준다
namespace Lucid::Test
{
	inline UInt64 MakePairKey(UInt32 _a, UInt32 _b)
	{
		return _a < _b ? (static_cast<UInt64>(_a) << 32) | _b : (static_cast<UInt64>(_b) << 32) | _a;
	}

	// 모든 쌍을 본다. 느리지만 틀릴 데가 없어 정답으로 쓴다
	inline void FindPairsByAll(const DreamTL::Array<AABB>& _boxes, Float32 _reach, DreamTL::Array<UInt64>& _outPairs)
	{
		_outPairs.Clear();
		for (UInt32 i = 0; i < _boxes.Size(); ++i)
		{
			const AABB box = Expand(_boxes[i], _reach);
			for (UInt32 j = i + 1; j < _boxes.Size(); ++j)
				if (Overlaps(box, _boxes[j]))
					_outPairs.Add(MakePairKey(i, j));
		}
	}

	// 한 축에서 시작하는 순서로 줄 세우고, 그 축에서 겹치는 동안만 나머지 두 축을 본다 (Sweep and Prune)
	// 지난번 순서에서 시작하는 삽입 정렬이라 조금씩만 움직이면 정렬이 거의 공짜다
	class SweepAndPrune
	{
	public:
		explicit SweepAndPrune(int _axis) : axis(_axis) {}

		void FindPairs(const DreamTL::Array<AABB>& _boxes, Float32 _reach, DreamTL::Array<UInt64>& _outPairs)
		{
			for (UInt32 i = static_cast<UInt32>(order.Size()); i < _boxes.Size(); ++i)
				order.Emplace().index = i;
			for (Entry& entry : order)
				entry.start = _boxes[entry.index].min[axis];
			for (UInt32 i = 1; i < order.Size(); ++i)
			{
				const Entry entry = order[i];
				UInt32 to = i;
				for (; to > 0 && order[to - 1].start > entry.start; --to)
					order[to] = order[to - 1];
				order[to] = entry;
			}

			_outPairs.Clear();
			for (UInt32 i = 0; i < order.Size(); ++i)
			{
				const AABB box = Expand(_boxes[order[i].index], _reach);
				for (UInt32 j = i + 1; j < order.Size() && order[j].start <= box.max[axis]; ++j)
					if (Overlaps(box, _boxes[order[j].index]))
						_outPairs.Add(MakePairKey(order[i].index, order[j].index));
			}
		}

	private:
		struct Entry
		{
			UInt32 index = 0;
			Float32 start = 0.0f;
		};

		int axis;
		DreamTL::Array<Entry> order;
	};
}
