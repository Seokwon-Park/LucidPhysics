#include "Lucid/World.h"

#include "DreamSTL/Array.h"

#include "RigidBody.h"

namespace Lucid
{
	struct World::State
	{
		struct Slot
		{
			RigidBody body;
			UInt32 generation = 1;      // 비어 있으면 다음에 쓸 세대
			bool isAlive = false;
		};

		Vector3 gravity;
		DreamSTL::Array<Slot> slots;
		DreamSTL::Array<UInt32> freeIndices;

		[[nodiscard]] bool IsValid(BodyId _id) const
		{
			return _id.index < slots.Size() && slots[_id.index].isAlive && slots[_id.index].generation == _id.generation;
		}

		[[nodiscard]] RigidBody& Get(BodyId _id)
		{
			LUCID_ASSERT(IsValid(_id));
			return slots[_id.index].body;
		}
	};

	World::World(const WorldDesc& _desc)
		: state(DreamSTL::MakeUnique<State>())
	{
		state->gravity = _desc.gravity;
	}

	World::~World() = default;

	BodyId World::CreateBody(const BodyDesc& _desc)
	{
		LUCID_ASSERT(_desc.linearDamping >= 0.0f && _desc.angularDamping >= 0.0f);

		UInt32 index = 0;
		if (!state->freeIndices.IsEmpty())
		{
			index = state->freeIndices.Last();
			state->freeIndices.Pop();
		}
		else
		{
			index = static_cast<UInt32>(state->slots.Size());
			state->slots.Emplace();
		}

		RigidBody body;
		body.type = _desc.type;
		body.enableGyroscopic = _desc.enableGyroscopic;
		body.linearDamping = _desc.linearDamping;
		body.angularDamping = _desc.angularDamping;
		body.gravityScale = _desc.gravityScale;
		body.userData = _desc.userData;
		if (_desc.type != BodyType::Static)
		{
			body.linearVelocity = _desc.linearVelocity;
			body.angularVelocity = _desc.angularVelocity;
		}

		MassData massData;
		massData.mass = 1.0f;
		SetMass(body, massData);
		SetPose(body, _desc.position, _desc.orientation);

		State::Slot& slot = state->slots[index];
		slot.body = body;
		slot.isAlive = true;
		return BodyId{ index, slot.generation };
	}

	bool World::DestroyBody(BodyId _id)
	{
		if (!IsValid(_id))
		{
			return false;
		}

		State::Slot& slot = state->slots[_id.index];
		slot.isAlive = false;
		++slot.generation;
		if (slot.generation != 0)       // 세대를 다 쓴 자리는 버린다. 0으로 돌아가면 옛 번호가 되살아난다
		{
			state->freeIndices.Add(_id.index);
		}
		return true;
	}

	bool World::IsValid(BodyId _id) const
	{
		return state->IsValid(_id);
	}

	UInt32 World::GetBodyCount() const
	{
		UInt32 count = 0;
		for (const State::Slot& slot : state->slots)
		{
			count += slot.isAlive ? 1 : 0;
		}
		return count;
	}

	void World::Step(Float32 _deltaTime)
	{
		LUCID_ASSERT(_deltaTime > 0.0f);

		// 속도를 먼저 바꾸고 그 속도로 위치를 옮긴다. 순서를 바꾸면 에너지가 계속 늘어난다
		// 접촉과 조인트는 두 반복 사이에서 속도를 고친다
		for (State::Slot& slot : state->slots)
		{
			if (slot.isAlive)
			{
				IntegrateVelocity(slot.body, state->gravity, _deltaTime);
			}
		}

		for (State::Slot& slot : state->slots)
		{
			if (slot.isAlive)
			{
				IntegratePosition(slot.body, _deltaTime);
			}
		}
	}

	void World::SetMassData(BodyId _id, const MassData& _massData)
	{
		SetMass(state->Get(_id), _massData);
	}

	const MassData& World::GetMassData(BodyId _id) const
	{
		return state->Get(_id).massData;
	}

	void World::SetTransform(BodyId _id, const Vector3& _position, const Quaternion& _orientation)
	{
		SetPose(state->Get(_id), _position, _orientation);
	}

	Vector3 World::GetPosition(BodyId _id) const
	{
		return GetOrigin(state->Get(_id));
	}

	Vector3 World::GetCenterOfMass(BodyId _id) const
	{
		return state->Get(_id).centerOfMass;
	}

	Quaternion World::GetOrientation(BodyId _id) const
	{
		return state->Get(_id).orientation;
	}

	void World::SetLinearVelocity(BodyId _id, const Vector3& _velocity)
	{
		RigidBody& body = state->Get(_id);
		if (body.type != BodyType::Static)
		{
			body.linearVelocity = _velocity;
		}
	}

	void World::SetAngularVelocity(BodyId _id, const Vector3& _velocity)
	{
		RigidBody& body = state->Get(_id);
		if (body.type != BodyType::Static)
		{
			body.angularVelocity = _velocity;
		}
	}

	Vector3 World::GetLinearVelocity(BodyId _id) const
	{
		return state->Get(_id).linearVelocity;
	}

	Vector3 World::GetAngularVelocity(BodyId _id) const
	{
		return state->Get(_id).angularVelocity;
	}

	void World::ApplyForce(BodyId _id, const Vector3& _force)
	{
		state->Get(_id).force += _force;
	}

	void World::ApplyForceAt(BodyId _id, const Vector3& _force, const Vector3& _worldPoint)
	{
		RigidBody& body = state->Get(_id);
		body.force += _force;
		body.torque += Vector3::Cross(_worldPoint - body.centerOfMass, _force);
	}

	void World::ApplyTorque(BodyId _id, const Vector3& _torque)
	{
		state->Get(_id).torque += _torque;
	}

	void World::ApplyImpulse(BodyId _id, const Vector3& _impulse)
	{
		RigidBody& body = state->Get(_id);
		body.linearVelocity += _impulse * body.inverseMass;
	}

	void World::ApplyImpulseAt(BodyId _id, const Vector3& _impulse, const Vector3& _worldPoint)
	{
		RigidBody& body = state->Get(_id);
		body.linearVelocity += _impulse * body.inverseMass;
		body.angularVelocity += Vector3::Cross(_worldPoint - body.centerOfMass, _impulse) * body.inverseInertiaWorld;
	}

	void World::ApplyAngularImpulse(BodyId _id, const Vector3& _impulse)
	{
		RigidBody& body = state->Get(_id);
		body.angularVelocity += _impulse * body.inverseInertiaWorld;
	}

	BodyType World::GetBodyType(BodyId _id) const
	{
		return state->Get(_id).type;
	}

	UInt64 World::GetUserData(BodyId _id) const
	{
		return state->Get(_id).userData;
	}
}
