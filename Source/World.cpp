#include "Lucid/World.h"

#include <cmath>

#include "DreamSTL/Utility.h"

#include "Collide.h"
#include "ContactSolver.h"
#include "RigidBody.h"
#include "SlotArray.h"

namespace Lucid
{
	namespace
	{
		struct AttachedShape
		{
			ShapeDesc desc;
			BodyId body;
		};

		// 접촉을 찾는 동안 쓰는 모양 하나의 월드 자세
		struct PlacedShape
		{
			ShapeId id;
			BodyId body;
			bool isDynamic = false;
			const Shape* shape = nullptr;
			Pose pose;
			AABB box;
		};

		// FindContacts가 만드는 순서
		bool IsBefore(const Contact& _a, const Contact& _b)
		{
			return _a.shapeA.index != _b.shapeA.index ? _a.shapeA.index < _b.shapeA.index : _a.shapeB.index < _b.shapeB.index;
		}

		void CopyImpulses(const Manifold& _from, Manifold& _to)
		{
			for (UInt32 i = 0; i < _to.pointCount; ++i)
			{
				for (UInt32 j = 0; j < _from.pointCount; ++j)
				{
					if (_to.points[i].featureId == _from.points[j].featureId)
					{
						_to.points[i].startImpulse = _from.points[j].startImpulse;
						break;
					}
				}
			}
		}

		bool IsCloserThan(const AABB& _a, const AABB& _b, Float32 _distance)
		{
			return _a.min.x <= _b.max.x + _distance && _b.min.x <= _a.max.x + _distance
				&& _a.min.y <= _b.max.y + _distance && _b.min.y <= _a.max.y + _distance
				&& _a.min.z <= _b.max.z + _distance && _b.min.z <= _a.max.z + _distance;
		}
	}

	struct World::State
	{
		WorldDesc settings;
		SlotArray<RigidBody, BodyId> bodies;
		SlotArray<AttachedShape, ShapeId> shapes;
		DreamSTL::Array<Contact> contacts;

		// 아래는 Step 안에서만 쓴다. 매번 할당하지 않으려고 남겨 둔다
		DreamSTL::Array<Contact> previousContacts;
		DreamSTL::Array<PlacedShape> placedShapes;
		ContactSolver solver;

		[[nodiscard]] Pose GetWorldPose(const AttachedShape& _shape)
		{
			const RigidBody& body = bodies.Get(_shape.body);
			return Pose{ GetOrigin(body), body.orientation }.TransformPose(_shape.desc.localPose);
		}

		// 모든 쌍을 본다. 자리 순서대로 보므로 같은 상황이면 접촉의 순서도 같다
		void FindContacts()
		{
			placedShapes.Clear();
			shapes.ForEach([&](ShapeId _id, AttachedShape& _shape)
			{
				PlacedShape placed;
				placed.id = _id;
				placed.body = _shape.body;
				placed.isDynamic = bodies.Get(_shape.body).type == BodyType::Dynamic;
				placed.shape = &_shape.desc.shape;
				placed.pose = GetWorldPose(_shape);
				placed.box = ComputeAABB(*placed.shape, placed.pose);
				placedShapes.Add(placed);
			});

			previousContacts.Swap(contacts);
			contacts.Clear();
			for (UInt32 i = 0; i < placedShapes.Size(); ++i)
			{
				for (UInt32 j = i + 1; j < placedShapes.Size(); ++j)
				{
					const PlacedShape& a = placedShapes[i];
					const PlacedShape& b = placedShapes[j];
					if (a.body == b.body || !(a.isDynamic || b.isDynamic) || !IsCloserThan(a.box, b.box, ContactMargin))
					{
						continue;
					}

					const Manifold manifold = Collide(*a.shape, a.pose, *b.shape, b.pose);
					if (manifold.pointCount > 0)
					{
						contacts.Add(Contact{ a.id, b.id, manifold });
					}
				}
			}
		}

		// 같은 두 모양의 같은 점이면 지난 Step의 충격량에서 시작한다. 두 목록의 순서가 같으므로 나란히 훑는다
		void KeepImpulses()
		{
			UInt32 old = 0;
			for (Contact& contact : contacts)
			{
				while (old < previousContacts.Size() && IsBefore(previousContacts[old], contact))
				{
					++old;
				}
				if (old < previousContacts.Size() && previousContacts[old].shapeA == contact.shapeA
					&& previousContacts[old].shapeB == contact.shapeB)
				{
					CopyImpulses(previousContacts[old].manifold, contact.manifold);
				}
			}
		}

		void PrepareSolver()
		{
			solver.Clear();
			for (Contact& contact : contacts)
			{
				const AttachedShape& a = shapes.Get(contact.shapeA);
				const AttachedShape& b = shapes.Get(contact.shapeB);
				solver.Add(contact.manifold, bodies.Get(a.body), bodies.Get(b.body),
					std::sqrt(a.desc.friction * b.desc.friction), std::fmax(a.desc.restitution, b.desc.restitution));
			}
		}

		// 바디의 모양 목록에서 빼는 것은 부르는 쪽이 한다
		void DetachShape(ShapeId _id)
		{
			for (auto i = contacts.Size(); i > 0; --i)
			{
				if (contacts[i - 1].shapeA == _id || contacts[i - 1].shapeB == _id)
				{
					contacts.RemoveAt(i - 1);
				}
			}
			shapes.Remove(_id);
		}

		void UpdateMass(RigidBody& _body)
		{
			MassData total;
			for (const ShapeId id : _body.shapes)
			{
				const ShapeDesc& desc = shapes.Get(id).desc;
				total = CombineMass(total, TransformMass(ComputeMass(desc.shape, desc.density), desc.localPose));
			}
			if (total.mass <= 0.0f)
			{
				total.mass = 1.0f;
			}
			SetMass(_body, total);
		}
	};

	World::World(const WorldDesc& _desc)
		: state(DreamSTL::MakeUnique<State>())
	{
		LUCID_ASSERT(_desc.substeps > 0);
		state->settings = _desc;
	}

	World::~World() = default;

	BodyId World::CreateBody(const BodyDesc& _desc)
	{
		LUCID_ASSERT(_desc.linearDamping >= 0.0f && _desc.angularDamping >= 0.0f);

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
		state->UpdateMass(body);
		SetPose(body, _desc.position, _desc.orientation);
		return state->bodies.Add(DreamSTL::Move(body));
	}

	bool World::DestroyBody(BodyId _id)
	{
		if (!IsValid(_id))
		{
			return false;
		}

		for (const ShapeId shape : state->bodies.Get(_id).shapes)
		{
			state->DetachShape(shape);
		}
		return state->bodies.Remove(_id);
	}

	bool World::IsValid(BodyId _id) const
	{
		return state->bodies.IsValid(_id);
	}

	UInt32 World::GetBodyCount() const
	{
		return state->bodies.GetCount();
	}

	ShapeId World::AddShape(BodyId _id, const ShapeDesc& _desc)
	{
		LUCID_ASSERT(_desc.friction >= 0.0f && _desc.restitution >= 0.0f && _desc.restitution <= 1.0f);
		RigidBody& body = state->bodies.Get(_id);

		AttachedShape shape{ _desc, _id };
		shape.desc.localPose.orientation.Normalize();
		const ShapeId id = state->shapes.Add(DreamSTL::Move(shape));
		body.shapes.Add(id);
		state->UpdateMass(body);
		return id;
	}

	bool World::RemoveShape(ShapeId _id)
	{
		if (!IsValid(_id))
		{
			return false;
		}

		RigidBody& body = state->bodies.Get(state->shapes.Get(_id).body);
		body.shapes.RemoveAt(body.shapes.Find(_id));
		state->DetachShape(_id);
		state->UpdateMass(body);
		return true;
	}

	bool World::IsValid(ShapeId _id) const
	{
		return state->shapes.IsValid(_id);
	}

	BodyId World::GetBody(ShapeId _id) const
	{
		return state->shapes.Get(_id).body;
	}

	const Shape& World::GetShape(ShapeId _id) const
	{
		return state->shapes.Get(_id).desc.shape;
	}

	Pose World::GetPose(ShapeId _id) const
	{
		return state->GetWorldPose(state->shapes.Get(_id));
	}

	AABB World::GetAABB(ShapeId _id) const
	{
		return ComputeAABB(GetShape(_id), GetPose(_id));
	}

	UInt64 World::GetUserData(ShapeId _id) const
	{
		return state->shapes.Get(_id).desc.userData;
	}

	void World::Step(Float32 _deltaTime)
	{
		LUCID_ASSERT(_deltaTime > 0.0f);

		state->FindContacts();
		state->KeepImpulses();
		state->PrepareSolver();

		// 속도를 먼저 바꾸고 그 속도로 위치를 옮긴다. 순서를 바꾸면 에너지가 계속 늘어난다
		// 그 사이에 접촉이 속도를 고치므로 물체는 처음부터 파고들지 않는 쪽으로 움직인다
		const WorldDesc& settings = state->settings;
		const Float32 substepTime = _deltaTime / static_cast<Float32>(settings.substeps);
		for (UInt32 i = 0; i < settings.substeps; ++i)
		{
			state->solver.Prepare(substepTime);
			state->bodies.ForEach([&](BodyId, RigidBody& _body) { IntegrateVelocity(_body, settings.gravity, substepTime); });
			state->solver.Solve(settings.velocityIterations, settings.positionIterations);
			state->bodies.ForEach([&](BodyId, RigidBody& _body) { IntegratePosition(_body, substepTime); });
		}
		state->solver.StoreImpulses();

		state->bodies.ForEach([](BodyId, RigidBody& _body)
		{
			_body.force = Vector3();
			_body.torque = Vector3();
		});
	}

	const DreamSTL::Array<Contact>& World::GetContacts() const
	{
		return state->contacts;
	}

	void World::SetMassData(BodyId _id, const MassData& _massData)
	{
		SetMass(state->bodies.Get(_id), _massData);
	}

	const MassData& World::GetMassData(BodyId _id) const
	{
		return state->bodies.Get(_id).massData;
	}

	void World::SetTransform(BodyId _id, const Vector3& _position, const Quaternion& _orientation)
	{
		SetPose(state->bodies.Get(_id), _position, _orientation);
	}

	Vector3 World::GetPosition(BodyId _id) const
	{
		return GetOrigin(state->bodies.Get(_id));
	}

	Vector3 World::GetCenterOfMass(BodyId _id) const
	{
		return state->bodies.Get(_id).centerOfMass;
	}

	Quaternion World::GetOrientation(BodyId _id) const
	{
		return state->bodies.Get(_id).orientation;
	}

	void World::SetLinearVelocity(BodyId _id, const Vector3& _velocity)
	{
		RigidBody& body = state->bodies.Get(_id);
		if (body.type != BodyType::Static)
		{
			body.linearVelocity = _velocity;
		}
	}

	void World::SetAngularVelocity(BodyId _id, const Vector3& _velocity)
	{
		RigidBody& body = state->bodies.Get(_id);
		if (body.type != BodyType::Static)
		{
			body.angularVelocity = _velocity;
		}
	}

	Vector3 World::GetLinearVelocity(BodyId _id) const
	{
		return state->bodies.Get(_id).linearVelocity;
	}

	Vector3 World::GetAngularVelocity(BodyId _id) const
	{
		return state->bodies.Get(_id).angularVelocity;
	}

	void World::ApplyForce(BodyId _id, const Vector3& _force)
	{
		state->bodies.Get(_id).force += _force;
	}

	void World::ApplyForceAt(BodyId _id, const Vector3& _force, const Vector3& _worldPoint)
	{
		RigidBody& body = state->bodies.Get(_id);
		body.force += _force;
		body.torque += Vector3::Cross(_worldPoint - body.centerOfMass, _force);
	}

	void World::ApplyTorque(BodyId _id, const Vector3& _torque)
	{
		state->bodies.Get(_id).torque += _torque;
	}

	void World::ApplyImpulse(BodyId _id, const Vector3& _impulse)
	{
		RigidBody& body = state->bodies.Get(_id);
		body.linearVelocity += _impulse * body.inverseMass;
	}

	void World::ApplyImpulseAt(BodyId _id, const Vector3& _impulse, const Vector3& _worldPoint)
	{
		RigidBody& body = state->bodies.Get(_id);
		body.linearVelocity += _impulse * body.inverseMass;
		body.angularVelocity += Vector3::Cross(_worldPoint - body.centerOfMass, _impulse) * body.inverseInertiaWorld;
	}

	void World::ApplyAngularImpulse(BodyId _id, const Vector3& _impulse)
	{
		RigidBody& body = state->bodies.Get(_id);
		body.angularVelocity += _impulse * body.inverseInertiaWorld;
	}

	BodyType World::GetBodyType(BodyId _id) const
	{
		return state->bodies.Get(_id).type;
	}

	UInt64 World::GetUserData(BodyId _id) const
	{
		return state->bodies.Get(_id).userData;
	}
}
