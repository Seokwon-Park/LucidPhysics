#pragma once
#include "DreamTL/Array.h"

#include "Bounds.h"

namespace Lucid
{
	// 상자들을 가까운 것끼리 둘씩 묶어 올라간 트리. 묶음의 상자와 겹치지 않으면 그 안은 보지 않아도 된다
	//
	// 넣은 상자는 잎이 되고, 나머지 마디는 두 자식을 감싼다
	class AABBTree
	{
	public:
		static constexpr UInt32 None = 0xFFFFFFFF;

		// 돌려준 번호는 지울 때까지 바뀌지 않는다. _value는 Query가 알려 줄 값이다
		[[nodiscard]] UInt32 Add(const AABB& _box, UInt32 _value);
		void Remove(UInt32 _leaf);
		void Move(UInt32 _leaf, const AABB& _box);

		[[nodiscard]] const AABB& GetBox(UInt32 _leaf) const { return nodes[_leaf].box; }

		// 겹치는 잎마다 _function(값)을 부른다. 순서는 정해져 있지 않다. 도는 중에 트리를 바꾸지 말 것
		template<typename Function>
		void Query(const AABB& _box, Function&& _function) const
		{
			Visit([&](const AABB& _nodeBox) { return Overlaps(_nodeBox, _box); }, _function);
		}

		// _path가 _maxDistance 안에 지나가는 잎마다 _function(값)을 부른다
		// 도는 중에 _maxDistance를 줄이면 그보다 먼 마디는 건너뛴다. 0보다 작으면 바로 끝난다
		template<typename Function>
		void Cast(const BoxPath& _path, const Float32& _maxDistance, Function&& _function) const
		{
			Visit([&](const AABB& _nodeBox) { return Reaches(_path, _nodeBox, _maxDistance); }, _function);
		}

		[[nodiscard]] UInt32 GetHeight() const;                 // 잎 하나면 0. 비어 있어도 0
		[[nodiscard]] Float32 GetAreaRatio() const;             // 안쪽 마디 넓이의 합 ÷ 뿌리의 넓이. 작을수록 잘 묶였다
		[[nodiscard]] bool IsConsistent() const;                // 연결, 상자, 높이가 모두 맞는지. 느리므로 테스트에서만 쓴다

	private:
		struct Node
		{
			AABB box;
			UInt32 parent = None;                       // 빈 자리면 다음 빈 자리
			UInt32 children[2] = { None, None };        // 잎이면 둘 다 None
			UInt32 height = 0;                          // 잎은 0, 빈 자리는 None
			UInt32 value = 0;

			[[nodiscard]] bool IsLeaf() const { return children[0] == None; }
		};

		// _isNeeded(상자)가 false면 그 안은 보지 않는다
		template<typename Predicate, typename Function>
		void Visit(Predicate&& _isNeeded, Function&& _function) const
		{
			// 왼쪽으로 내려가고, 끝나면 부모를 따라 올라와 오른쪽으로 간다. 방문할 마디를 따로 쌓아 두지 않아도 된다
			UInt32 index = root;
			while (index != None)
			{
				const Node& node = nodes[index];
				if (_isNeeded(node.box))
				{
					if (!node.IsLeaf())
					{
						index = node.children[0];
						continue;
					}
					_function(node.value);
				}
				index = FindNextBranch(index);
			}
		}

		[[nodiscard]] UInt32 AllocateNode();                    // nodes의 주소가 바뀔 수 있다. 참조를 들고 부르지 말 것
		void FreeNode(UInt32 _index);

		void Attach(UInt32 _leaf);
		void Detach(UInt32 _leaf);
		void ReplaceChild(UInt32 _parent, UInt32 _old, UInt32 _new);

		[[nodiscard]] UInt32 FindBestSibling(const AABB& _box) const;
		[[nodiscard]] UInt32 FindNextBranch(UInt32 _index) const
		{
			while (nodes[_index].parent != None)
			{
				const UInt32 parent = nodes[_index].parent;
				if (nodes[parent].children[0] == _index)
				{
					return nodes[parent].children[1];
				}
				_index = parent;
			}
			return None;
		}

		void UpdateAncestors(UInt32 _index);
		void UpdateNode(UInt32 _index);
		void Rotate(UInt32 _index);

	private:
		DreamTL::Array<Node> nodes;
		UInt32 root = None;
		UInt32 firstFree = None;
	};
}
