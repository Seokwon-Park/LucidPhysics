#include "Lucid/World.h"

#include <cmath>

#include "DreamTL/Utility.h"

#include "BroadPhase.h"
#include "Collide.h"
#include "ContactSolver.h"
#include "JointSolver.h"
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

			// 마지막으로 접촉을 찾았을 때의 월드 자세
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
	}

	struct World::State
	{
		WorldDesc settings;
		SlotArray<RigidBody, BodyId> bodies;
		SlotArray<AttachedShape, ShapeId> shapes;
		SlotArray<Joint, JointId> joints;
		BroadPhase broadPhase{ ContactMargin };
		DreamTL::Array<Contact> contacts;
		Float32 lastDeltaTime = 0.0f;

		// 아래는 Step 안에서만 쓴다. 매번 할당하지 않으려고 남겨 둔다
		DreamTL::Array<Contact> previousContacts;
		ContactSolver contactSolver;
		JointSolver jointSolver;

		[[nodiscard]] Pose GetWorldPose(const AttachedShape& _shape)
		{
			const RigidBody& body = bodies.Get(_shape.body);
			return Pose{ GetOrigin(body), body.orientation }.TransformPose(_shape.desc.localPose);
		}

		// 움직인 모양의 자리를 broadPhase에 알린다
		void PlaceShapes(Float32 _deltaTime)
		{
			bodies.ForEach([&](BodyId, RigidBody& _body)
			{
				if (!_body.hasMoved)
				{
					return;
				}
				_body.hasMoved = false;
				for (const ShapeId id : _body.shapes)
				{
					AttachedShape& shape = shapes.Get(id);
					shape.pose = GetWorldPose(shape);
					shape.box = ComputeAABB(shape.desc.shape, shape.pose);
					broadPhase.Move(id, shape.box, _body.linearVelocity * _deltaTime);
				}
			});
		}

		// 서로 부딪히지 않기로 하고 이은 바디인지
		[[nodiscard]] bool AreJoined(BodyId _a, BodyId _b)
		{
			for (const JointId id : bodies.Get(_a).joints)
			{
				const JointDesc& joint = joints.Get(id).settings;
				if (!joint.collideConnected && (joint.bodyA == _b || joint.bodyB == _b))
				{
					return true;
				}
			}
			return false;
		}

		// 쌍이 자리 번호 순서로 나오므로 같은 상황이면 접촉의 순서도 같다
		void FindContacts(Float32 _deltaTime)
		{
			PlaceShapes(_deltaTime);

			previousContacts.Swap(contacts);
			contacts.Clear();
			for (const ShapePair& pair : broadPhase.UpdatePairs())
			{
				const AttachedShape& a = shapes.Get(pair.a);
				const AttachedShape& b = shapes.Get(pair.b);
				if (!Overlaps(Expand(a.box, ContactMargin), b.box) || AreJoined(a.body, b.body))
				{
					continue;
				}

				const Manifold manifold = Collide(a.desc.shape, a.pose, b.desc.shape, b.pose);
				if (manifold.pointCount > 0)
				{
					contacts.Add(Contact{ pair.a, pair.b, manifold });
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

		void PrepareSolvers()
		{
			jointSolver.Clear();
			joints.ForEach([&](JointId, Joint& _joint)
			{
				jointSolver.Add(_joint, bodies.Get(_joint.settings.bodyA), bodies.Get(_joint.settings.bodyB));
			});

			contactSolver.Clear();
			for (Contact& contact : contacts)
			{
				const AttachedShape& a = shapes.Get(contact.shapeA);
				const AttachedShape& b = shapes.Get(contact.shapeB);
				contactSolver.Add(contact.manifold, bodies.Get(a.body), bodies.Get(b.body),
					std::sqrt(a.desc.friction * b.desc.friction), std::fmax(a.desc.restitution, b.desc.restitution));
			}
		}

		// 조인트를 먼저 푼다. 뒤에 푼 것이 더 정확한데, 살짝 벌어지는 것보다 파고드는 것이 더 나쁘다
		void SolveConstraints()
		{
			jointSolver.WarmStart();
			contactSolver.WarmStart();
			SolveVelocities();
			if (contactSolver.StartBounces())
			{
				SolveVelocities();
			}

			contactSolver.StartCorrections();
			for (UInt32 i = 0; i < settings.positionIterations; ++i)
			{
				jointSolver.SolveCorrections();
				contactSolver.SolveCorrections();
			}
			jointSolver.AddTotals();
			contactSolver.AddTotals();
		}

		void SolveVelocities()
		{
			for (UInt32 i = 0; i < settings.velocityIterations; ++i)
			{
				jointSolver.SolveVelocities();
				contactSolver.SolveVelocities();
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
			broadPhase.Remove(_id);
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
		: state(DreamTL::MakeUnique<State>())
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
		return state->bodies.Add(DreamTL::Move(body));
	}

	bool World::DestroyBody(BodyId _id)
	{
		if (!IsValid(_id))
		{
			return false;
		}

		while (!state->bodies.Get(_id).joints.IsEmpty())
		{
			(void)DestroyJoint(state->bodies.Get(_id).joints.Last());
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

		AttachedShape shape;
		shape.desc = _desc;
		shape.body = _id;
		shape.desc.localPose.orientation.Normalize();
		const ShapeId id = state->shapes.Add(DreamTL::Move(shape));
		body.shapes.Add(id);
		state->UpdateMass(body);
		state->broadPhase.Add(id, _id, body.type, GetAABB(id));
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

	JointId World::CreateJoint(const JointDesc& _desc)
	{
		LUCID_ASSERT(_desc.type != JointType::Hinge || _desc.axis.Length() > 0.0f);
		LUCID_ASSERT(!_desc.enableLimit
			|| (_desc.lowerAngle <= _desc.upperAngle && _desc.upperAngle - _desc.lowerAngle <= 2.0f * Daydream::Math::PI));
		LUCID_ASSERT(_desc.maxMotorTorque >= 0.0f && _desc.frequency >= 0.0f && _desc.dampingRatio >= 0.0f);

		RigidBody& a = state->bodies.Get(_desc.bodyA);
		RigidBody& b = state->bodies.Get(_desc.bodyB);
		if (_desc.bodyA == _desc.bodyB || (a.type != BodyType::Dynamic && b.type != BodyType::Dynamic))
		{
			return JointId();
		}

		const JointId id = state->joints.Add(MakeJoint(_desc, a, b));
		a.joints.Add(id);
		b.joints.Add(id);
		return id;
	}

	bool World::DestroyJoint(JointId _id)
	{
		if (!IsValid(_id))
		{
			return false;
		}

		const JointDesc& settings = state->joints.Get(_id).settings;
		for (const BodyId body : { settings.bodyA, settings.bodyB })
		{
			DreamTL::Array<JointId>& joints = state->bodies.Get(body).joints;
			joints.RemoveAt(joints.Find(_id));
		}
		return state->joints.Remove(_id);
	}

	bool World::IsValid(JointId _id) const
	{
		return state->joints.IsValid(_id);
	}

	UInt32 World::GetJointCount() const
	{
		return state->joints.GetCount();
	}

	void World::SetHingeMotor(JointId _id, Float32 _speed, Float32 _maxTorque)
	{
		LUCID_ASSERT(_maxTorque >= 0.0f);
		JointDesc& settings = state->joints.Get(_id).settings;
		LUCID_ASSERT(settings.type == JointType::Hinge);
		settings.motorSpeed = _speed;
		settings.maxMotorTorque = _maxTorque;
	}

	Float32 World::GetHingeAngle(JointId _id) const
	{
		const Joint& joint = state->joints.Get(_id);
		LUCID_ASSERT(joint.settings.type == JointType::Hinge);
		return ComputeHingeAngle(joint, state->bodies.Get(joint.settings.bodyA), state->bodies.Get(joint.settings.bodyB));
	}

	Vector3 World::GetJointForce(JointId _id) const
	{
		return state->lastDeltaTime > 0.0f ? state->joints.Get(_id).totalLinearImpulse / state->lastDeltaTime : Vector3();
	}

	void World::Step(Float32 _deltaTime)
	{
		LUCID_ASSERT(_deltaTime > 0.0f);

		state->FindContacts(_deltaTime);
		state->KeepImpulses();
		state->PrepareSolvers();
		state->lastDeltaTime = _deltaTime;

		// 속도를 먼저 바꾸고 그 속도로 위치를 옮긴다. 순서를 바꾸면 에너지가 계속 늘어난다
		// 그 사이에 접촉과 조인트가 속도를 고치므로 물체는 처음부터 파고들거나 벌어지지 않는 쪽으로 움직인다
		const WorldDesc& settings = state->settings;
		const Float32 substepTime = _deltaTime / static_cast<Float32>(settings.substeps);
		for (UInt32 i = 0; i < settings.substeps; ++i)
		{
			state->jointSolver.Prepare(substepTime);
			state->contactSolver.Prepare(substepTime);
			state->bodies.ForEach([&](BodyId, RigidBody& _body) { IntegrateVelocity(_body, settings.gravity, substepTime); });
			state->SolveConstraints();
			state->bodies.ForEach([&](BodyId, RigidBody& _body) { IntegratePosition(_body, substepTime); });
		}
		state->contactSolver.StoreImpulses();

		state->bodies.ForEach([](BodyId, RigidBody& _body)
		{
			_body.force = Vector3();
			_body.torque = Vector3();
		});
	}

	const DreamTL::Array<Contact>& World::GetContacts() const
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
