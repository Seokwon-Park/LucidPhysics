#pragma once
#include "DreamTL/Array.h"

#include "BroadPhase.h"
#include "ContactSolver.h"
#include "Continuous.h"
#include "Islands.h"
#include "JointSolver.h"
#include "Lucid/World.h"
#include "RigidBody.h"
#include "SlotArray.h"

namespace Lucid
{
	struct AttachedShape
	{
		ShapeDesc desc;
		BodyId body;

		// 바디가 움직일 때마다 PlaceShapes가 고친다
		Pose pose;                      // 월드 좌표
		AABB box;

		InnerShape inner;
		Float32 farthest = 0.0f;        // 바디의 질량중심에서 가장 먼 점까지의 거리
	};

	// World의 속. 바깥에서 부르는 함수는 World.cpp와 WorldQuery.cpp에, Step 안에서 하는 일은 WorldState.cpp에 있다
	//
	// Step 밖에서는 모양의 자리와 트리가 늘 바디의 자세와 맞다. 그래서 질의는 읽기만 한다
	struct World::State
	{
		WorldDesc settings;
		SlotArray<RigidBody, BodyId> bodies;
		SlotArray<AttachedShape, ShapeId> shapes;
		SlotArray<Joint, JointId> joints;
		BroadPhase broadPhase;

		// 모두 자리 번호 순서다. 같은 상황이면 푸는 순서도 같다
		DreamTL::Array<Contact> contacts;
		DreamTL::Array<ShapePair> overlaps;             // 센서와 겹친 모양
		DreamTL::Array<ContactEvent> events;
		DreamTL::Array<ContactEvent> nextEvents;        // Step 밖에서 생긴 것. 다음 Step에 내보낸다
		Float32 lastDeltaTime = 0.0f;

		State();

		void Step(Float32 _deltaTime);

		void PlaceShapes(const RigidBody& _body);
		void UpdateMass(RigidBody& _body);              // 붙은 모양들에서 다시 계산한다
		void ChangeMass(RigidBody& _body, const MassData& _massData);
		void DetachShape(ShapeId _id);                  // 바디의 모양 목록에서 빼는 것은 부르는 쪽이 한다
		void WakeUp(BodyId _id);
		void Recheck(BodyId _id);                       // 닿은 것이 자고 있어도 다음 Step에 다시 본다

	private:
		void ActivateBodies();
		void WakeJoined();

		void FindContacts();
		void UpdateContact(const ShapePair& _pair, UInt32& _next);
		void UpdateOverlap(const ShapePair& _pair, UInt32& _next);

		// 메시와의 접촉은 한 쌍이 여러 개일 수 있고 나란히 놓인다. _first부터 같은 쌍을 모두 잃고, 다음 쌍의 자리를 돌려준다
		UInt32 LosePair(const DreamTL::Array<Contact>& _contacts, UInt32 _first, DreamTL::Array<ContactEvent>& _outEvents);
		void AddEvent(ContactEventType _type, ShapeId _a, ShapeId _b, Float32 _approachSpeed, DreamTL::Array<ContactEvent>& _outEvents);

		void PrepareSolvers();
		void SolveConstraints();
		void SolveVelocities();
		void FindTouches();

		void StopFastBodies();
		void StopFastBody(BodyId _id, RigidBody& _body);

		void PutToSleep(Float32 _deltaTime);

		[[nodiscard]] bool IsAnyActive(BodyId _a, BodyId _b);
		[[nodiscard]] bool IsAnyActive(ShapeId _a, ShapeId _b);
		[[nodiscard]] bool AreJoined(BodyId _a, BodyId _b);

	private:
		ContactSolver contactSolver;
		JointSolver jointSolver;

		// 아래는 Step 안에서만 쓴다. 매번 할당하지 않으려고 남겨 둔다
		DreamTL::Array<Contact> previousContacts;
		DreamTL::Array<ShapePair> previousOverlaps;
		DreamTL::Array<Manifold> manifolds;
		Islands islands;
		DreamTL::Array<Float32> islandSleepTimes;
		DreamTL::Array<BodyId> islandBodies;
	};
}
