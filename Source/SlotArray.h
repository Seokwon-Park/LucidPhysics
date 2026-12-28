#pragma once
#include "DreamTL/Array.h"
#include "DreamTL/Utility.h"

#include "Lucid/Types.h"

namespace Lucid
{
	// 번호로 찾는 보관함. BodyId와 ShapeId의 "자리 + 세대" 규칙이 여기 있다
	template<typename T, typename Id>
	class SlotArray
	{
	public:
		[[nodiscard]] Id Add(T&& _value)
		{
			UInt32 index = 0;
			if (!freeIndices.IsEmpty())
			{
				index = freeIndices.Last();
				freeIndices.Pop();
			}
			else
			{
				index = static_cast<UInt32>(slots.Size());
				slots.Emplace();
			}

			Slot& slot = slots[index];
			slot.value = DreamTL::Move(_value);
			slot.isAlive = true;
			++count;
			return Id{ index, slot.generation };
		}

		bool Remove(Id _id)
		{
			if (!IsValid(_id))
			{
				return false;
			}

			Slot& slot = slots[_id.index];
			slot.value = T{};
			slot.isAlive = false;
			--count;
			++slot.generation;
			if (slot.generation != 0)       // 세대를 다 쓴 자리는 버린다. 0으로 돌아가면 옛 번호가 되살아난다
			{
				freeIndices.Add(_id.index);
			}
			return true;
		}

		[[nodiscard]] bool IsValid(Id _id) const
		{
			return _id.index < slots.Size() && slots[_id.index].isAlive && slots[_id.index].generation == _id.generation;
		}

		[[nodiscard]] T& Get(Id _id)
		{
			LUCID_ASSERT(IsValid(_id));
			return slots[_id.index].value;
		}

		[[nodiscard]] UInt32 GetCount() const { return count; }
		[[nodiscard]] UInt32 GetSlotCount() const { return static_cast<UInt32>(slots.Size()); }        // 자리 번호는 이보다 작다

		// 자리 순서대로 _function(번호, 값)을 부른다. 도는 중에 추가하거나 지우지 말 것
		template<typename Function>
		void ForEach(Function&& _function)
		{
			for (UInt32 i = 0; i < slots.Size(); ++i)
			{
				if (slots[i].isAlive)
				{
					_function(Id{ i, slots[i].generation }, slots[i].value);
				}
			}
		}

	private:
		struct Slot
		{
			T value;
			UInt32 generation = 1;          // 비어 있으면 다음에 쓸 세대
			bool isAlive = false;
		};

		DreamTL::Array<Slot> slots;
		DreamTL::Array<UInt32> freeIndices;
		UInt32 count = 0;
	};
}
