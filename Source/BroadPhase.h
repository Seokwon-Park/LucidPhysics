#pragma once
#include "DreamTL/Array.h"

#include "AABBTree.h"
#include "Lucid/World.h"

namespace Lucid
{
	struct ShapePair
	{
		ShapeId a;      // 자리 번호가 작은 쪽
		ShapeId b;
	};

	// 부딪힐 수 있는 쌍만 빠르게 골라낸다. 고른 쌍이 정말 닿았는지는 Collide가 본다
	//
	// 모양마다 실제보다 조금 크고 움직이는 쪽으로 늘린 상자를 트리에 넣어 둔다. 모양이 그 상자를 벗어날 때만 트리와 쌍을 고친다
	class BroadPhase
	{
	public:
		explicit BroadPhase(Float32 _reach) : reach(_reach) {}

		void Add(ShapeId _id, BodyId _body, BodyType _type, const AABB& _box, bool _isSensor = false);
		void Remove(ShapeId _id);

		// _displacement는 다음 Step에 움직일 만큼이다. 틀려도 느려질 뿐 쌍을 놓치지는 않는다. 트리를 고쳤으면 true
		bool Move(ShapeId _id, const AABB& _box, const Vector3& _displacement = Vector3());

		// 상자가 _reach보다 가까운 쌍은 빠짐없이 들어 있고, 조금 더 먼 쌍도 섞여 있다. 자리 번호 순서다
		// 같은 바디에 붙은 것은 넣지 않는다. 둘 중 하나는 Dynamic이어야 하는데, 하나만 센서면 Kinematic이어도 된다
		[[nodiscard]] const DreamTL::Array<ShapePair>& UpdatePairs();

		// 모양의 번호를 받는 _function을 부른다. 규칙은 AABBTree의 Query, Cast와 같다
		template<typename Function>
		void QueryStatic(const AABB& _box, Function&& _function) const
		{
			staticTree.Query(_box, [&](UInt32 _index) { _function(proxies[_index].id); });
		}

		template<typename Function>
		void QueryMoving(const AABB& _box, Function&& _function) const
		{
			movingTree.Query(_box, [&](UInt32 _index) { _function(proxies[_index].id); });
		}

		template<typename Function>
		void Cast(const BoxPath& _path, const Float32& _maxDistance, Function&& _function) const
		{
			const auto call = [&](UInt32 _index) { _function(proxies[_index].id); };
			staticTree.Cast(_path, _maxDistance, call);
			movingTree.Cast(_path, _maxDistance, call);
		}

		[[nodiscard]] const AABBTree& GetStaticTree() const { return staticTree; }
		[[nodiscard]] const AABBTree& GetMovingTree() const { return movingTree; }

	private:
		struct Proxy
		{
			ShapeId id;                 // 비어 있으면 지운 자리
			BodyId body;
			BodyType type = BodyType::Static;
			bool isSensor = false;
			bool isTouched = false;     // 지난 UpdatePairs 뒤에 넣거나 빼거나 트리에서 옮겼다
			UInt32 leaf = 0;
		};

		[[nodiscard]] AABBTree& GetTree(const Proxy& _proxy) { return _proxy.type == BodyType::Static ? staticTree : movingTree; }
		[[nodiscard]] static bool CanPair(const Proxy& _a, const Proxy& _b);
		void Touch(UInt32 _index);
		void FindPairs(UInt32 _index);

	private:
		Float32 reach;
		DreamTL::Array<Proxy> proxies;          // ShapeId의 자리 번호로 찾는다

		// 땅처럼 큰 Static을 따로 두면 움직이는 것들의 묶음이 커지지 않고, Static 트리는 거의 바뀌지 않는다
		AABBTree staticTree;
		AABBTree movingTree;

		DreamTL::Array<ShapePair> pairs;
		DreamTL::Array<UInt32> touched;

		// UpdatePairs 안에서만 쓴다. 매번 할당하지 않으려고 남겨 둔다
		DreamTL::Array<ShapePair> foundPairs;
		DreamTL::Array<ShapePair> mergedPairs;
	};
}
