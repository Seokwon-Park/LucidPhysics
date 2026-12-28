#include "AABBTree.h"

namespace Lucid
{
	UInt32 AABBTree::Add(const AABB& _box, UInt32 _value)
	{
		const UInt32 leaf = AllocateNode();
		nodes[leaf].box = _box;
		nodes[leaf].value = _value;
		Attach(leaf);
		return leaf;
	}

	void AABBTree::Remove(UInt32 _leaf)
	{
		LUCID_ASSERT(nodes[_leaf].height == 0);
		Detach(_leaf);
		FreeNode(_leaf);
	}

	void AABBTree::Move(UInt32 _leaf, const AABB& _box)
	{
		LUCID_ASSERT(nodes[_leaf].height == 0);
		Detach(_leaf);
		nodes[_leaf].box = _box;
		Attach(_leaf);
	}

	UInt32 AABBTree::AllocateNode()
	{
		if (firstFree == None)
		{
			nodes.Emplace();
			return static_cast<UInt32>(nodes.Size() - 1);
		}

		const UInt32 index = firstFree;
		firstFree = nodes[index].parent;
		nodes[index] = Node();
		return index;
	}

	void AABBTree::FreeNode(UInt32 _index)
	{
		nodes[_index].height = None;
		nodes[_index].parent = firstFree;
		firstFree = _index;
	}

	void AABBTree::Attach(UInt32 _leaf)
	{
		if (root == None)
		{
			root = _leaf;
			nodes[_leaf].parent = None;
			return;
		}

		// 가장 알맞은 마디의 자리에 새 부모를 끼우고, 그 마디와 잎을 자식으로 둔다
		const UInt32 sibling = FindBestSibling(nodes[_leaf].box);
		const UInt32 oldParent = nodes[sibling].parent;
		const UInt32 parent = AllocateNode();
		ReplaceChild(oldParent, sibling, parent);
		nodes[parent].children[0] = sibling;
		nodes[parent].children[1] = _leaf;
		nodes[sibling].parent = parent;
		nodes[_leaf].parent = parent;
		UpdateAncestors(parent);
	}

	void AABBTree::Detach(UInt32 _leaf)
	{
		if (root == _leaf)
		{
			root = None;
			return;
		}

		// 부모는 자식이 하나만 남으므로 없애고, 남은 자식이 그 자리로 올라간다
		const UInt32 parent = nodes[_leaf].parent;
		const UInt32 sibling = nodes[parent].children[nodes[parent].children[0] == _leaf ? 1 : 0];
		const UInt32 grandparent = nodes[parent].parent;
		ReplaceChild(grandparent, parent, sibling);
		FreeNode(parent);
		UpdateAncestors(grandparent);
	}

	void AABBTree::ReplaceChild(UInt32 _parent, UInt32 _old, UInt32 _new)
	{
		nodes[_new].parent = _parent;
		if (_parent == None)
		{
			root = _new;
			return;
		}
		nodes[_parent].children[nodes[_parent].children[0] == _old ? 0 : 1] = _new;
	}

	UInt32 AABBTree::FindBestSibling(const AABB& _box) const
	{
		// 비용은 새로 생기거나 커지는 넓이의 합이다 (SAH)
		//   새 부모의 넓이 + 그 위의 조상들이 커지는 만큼
		// 두 자식 중 더 싸질 수 있는 쪽으로만 내려가므로 가장 좋은 자리가 아닐 수 있다. 남는 차이는 Rotate가 줄인다
		const Float32 leafArea = GetHalfArea(_box);

		UInt32 best = root;
		Float32 bestCost = GetHalfArea(Combine(nodes[root].box, _box));

		UInt32 index = root;
		Float32 joinedArea = bestCost;
		Float32 ancestorGrowth = 0.0f;
		while (!nodes[index].IsLeaf())
		{
			ancestorGrowth += joinedArea - GetHalfArea(nodes[index].box);

			UInt32 next = None;
			Float32 nextJoinedArea = 0.0f;
			Float32 nextBound = 0.0f;
			for (const UInt32 child : nodes[index].children)
			{
				const Float32 joined = GetHalfArea(Combine(nodes[child].box, _box));
				if (ancestorGrowth + joined < bestCost)
				{
					best = child;
					bestCost = ancestorGrowth + joined;
				}

				// 더 내려가면 아무리 좋아도 이만큼은 든다. 같으면 낮은 쪽으로 간다
				const Float32 bound = ancestorGrowth + joined - GetHalfArea(nodes[child].box) + leafArea;
				if (next == None || bound < nextBound || (bound == nextBound && nodes[child].height < nodes[next].height))
				{
					next = child;
					nextJoinedArea = joined;
					nextBound = bound;
				}
			}
			if (nextBound > bestCost)
			{
				break;
			}

			// 비용이 같으면 더 깊은 자리를 고른다. 같은 자리에 겹친 상자들은 어디에 넣어도 비용이 같아서,
			// 이렇게 하지 않으면 뿌리에만 붙어 한 줄로 길어진다
			if (ancestorGrowth + nextJoinedArea <= bestCost)
			{
				best = next;
			}
			index = next;
			joinedArea = nextJoinedArea;
		}
		return best;
	}

	void AABBTree::UpdateAncestors(UInt32 _index)
	{
		for (UInt32 index = _index; index != None; index = nodes[index].parent)
		{
			UpdateNode(index);
			Rotate(index);
		}
	}

	void AABBTree::UpdateNode(UInt32 _index)
	{
		Node& node = nodes[_index];
		const Node& a = nodes[node.children[0]];
		const Node& b = nodes[node.children[1]];
		node.box = Combine(a.box, b.box);
		node.height = 1 + (a.height > b.height ? a.height : b.height);
	}

	// 자식 하나와 반대쪽 손자 하나를 맞바꿔서 넓이가 줄면 바꾼다. 줄지어 넣어도 트리가 한쪽으로 길어지지 않는다
	void AABBTree::Rotate(UInt32 _index)
	{
		UInt32 bestSide = None;
		UInt32 bestGrandchild = 0;
		Float32 bestGain = 0.0f;
		for (UInt32 side = 0; side < 2; ++side)
		{
			const Node& child = nodes[nodes[_index].children[side]];
			const Node& other = nodes[nodes[_index].children[1 - side]];
			if (other.IsLeaf())
			{
				continue;
			}

			const Float32 area = GetHalfArea(other.box);
			for (UInt32 i = 0; i < 2; ++i)
			{
				// i번째 손자가 올라오고 child가 내려가면 other에는 child와 나머지 손자가 남는다
				const Float32 gain = area - GetHalfArea(Combine(child.box, nodes[other.children[1 - i]].box));
				if (gain > bestGain)
				{
					bestSide = side;
					bestGrandchild = i;
					bestGain = gain;
				}
			}
		}
		if (bestSide == None)
		{
			return;
		}

		const UInt32 child = nodes[_index].children[bestSide];
		const UInt32 other = nodes[_index].children[1 - bestSide];
		const UInt32 grandchild = nodes[other].children[bestGrandchild];
		nodes[_index].children[bestSide] = grandchild;
		nodes[grandchild].parent = _index;
		nodes[other].children[bestGrandchild] = child;
		nodes[child].parent = other;
		UpdateNode(other);
		UpdateNode(_index);
	}

	UInt32 AABBTree::GetHeight() const
	{
		return root == None ? 0 : nodes[root].height;
	}

	Float32 AABBTree::GetAreaRatio() const
	{
		if (GetHeight() == 0)
		{
			return 0.0f;
		}

		Float32 sum = 0.0f;
		for (const Node& node : nodes)
		{
			sum += node.height != None && !node.IsLeaf() ? GetHalfArea(node.box) : 0.0f;
		}
		return sum / GetHalfArea(nodes[root].box);
	}

	bool AABBTree::IsConsistent() const
	{
		UInt32 leafCount = 0;
		UInt32 branchCount = 0;
		for (UInt32 i = 0; i < nodes.Size(); ++i)
		{
			const Node& node = nodes[i];
			if (node.height == None)
			{
				continue;
			}

			// 부모가 이 마디를 자식으로 알고 있어야 한다. 높이가 위로 갈수록 커지므로 모두 뿌리로 이어진다
			if (node.parent == None ? i != root
				: nodes[node.parent].height == None || (nodes[node.parent].children[0] == i) == (nodes[node.parent].children[1] == i))
			{
				return false;
			}
			if (node.IsLeaf())
			{
				++leafCount;
				if (node.height != 0)
				{
					return false;
				}
				continue;
			}

			++branchCount;
			const Node& a = nodes[node.children[0]];
			const Node& b = nodes[node.children[1]];
			const AABB box = Combine(a.box, b.box);
			if (a.height == None || b.height == None || node.height != 1 + (a.height > b.height ? a.height : b.height)
				|| !Contains(node.box, box) || !Contains(box, node.box))
			{
				return false;
			}
		}

		UInt32 freeCount = 0;
		for (UInt32 i = firstFree; i != None && freeCount <= nodes.Size(); i = nodes[i].parent)
		{
			++freeCount;
		}
		return leafCount + branchCount + freeCount == nodes.Size() && branchCount == (leafCount == 0 ? 0 : leafCount - 1);
	}
}
