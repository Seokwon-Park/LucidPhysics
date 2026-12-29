#pragma once
#include "DreamTL/Array.h"

#include "Lucid/Types.h"

namespace Lucid
{
	// 이어진 것끼리 묶는다 (Union-Find). 같은 묶음이면 Find가 같은 번호를 돌려준다
	class Islands
	{
	public:
		void Reset(UInt32 _count)
		{
			parents.Resize(_count);
			for (UInt32 i = 0; i < _count; ++i)
			{
				parents[i] = i;
			}
		}

		// 작은 번호가 대표가 된다. 잇는 순서가 달라도 대표가 같다
		void Join(UInt32 _a, UInt32 _b)
		{
			const UInt32 a = Find(_a);
			const UInt32 b = Find(_b);
			parents[a < b ? b : a] = a < b ? a : b;
		}

		[[nodiscard]] UInt32 Find(UInt32 _index)
		{
			// 64비트로 옮겨 놓고 쓴다. assert를 끄고 최적화하면 MSVC 19.52가 BodyId의 generation까지 배열 위치로 읽는 코드를 만든다
			UInt64 index = _index;
			UInt32* const data = parents.Data();
			while (data[index] != index)
			{
				data[index] = data[data[index]];        // 지나가면서 길을 반으로 줄인다
				index = data[index];
			}
			return static_cast<UInt32>(index);
		}

	private:
		DreamTL::Array<UInt32> parents;
	};
}
