#include "WorldState.h"

#include "DreamTL/Utility.h"

namespace Lucid
{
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
		body.allowSleep = _desc.allowSleep;
		body.isBullet = _desc.isBullet;
		body.isAwake = _desc.type == BodyType::Dynamic;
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

		state->WakeUp(_id);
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
		shape.inner = MakeInnerShape(_desc.shape);
		shape.desc.localPose.orientation.Normalize();
		const ShapeId id = state->shapes.Add(DreamTL::Move(shape));
		body.shapes.Add(id);
		state->broadPhase.Add(id, _id, body.type, AABB{});
		state->WakeUp(_id);
		state->UpdateMass(body);
		return id;
	}

	bool World::RemoveShape(ShapeId _id)
	{
		if (!IsValid(_id))
		{
			return false;
		}

		const BodyId bodyId = state->shapes.Get(_id).body;
		RigidBody& body = state->bodies.Get(bodyId);
		state->WakeUp(bodyId);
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
		return state->shapes.Get(_id).pose;
	}

	AABB World::GetAABB(ShapeId _id) const
	{
		return state->shapes.Get(_id).box;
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
		state->WakeUp(_desc.bodyA);
		state->WakeUp(_desc.bodyB);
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
			state->WakeUp(body);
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
		state->WakeUp(settings.bodyA);
		state->WakeUp(settings.bodyB);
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

	void World::WakeUp(BodyId _id)
	{
		state->WakeUp(_id);
	}

	bool World::IsAwake(BodyId _id) const
	{
		return state->bodies.Get(_id).isAwake;
	}

	UInt32 World::GetAwakeBodyCount() const
	{
		UInt32 count = 0;
		state->bodies.ForEach([&](BodyId, const RigidBody& _body) { count += _body.isAwake ? 1 : 0; });
		return count;
	}

	void World::Step(Float32 _deltaTime)
	{
		LUCID_ASSERT(_deltaTime > 0.0f);
		state->Step(_deltaTime);
	}

	const DreamTL::Array<Contact>& World::GetContacts() const
	{
		return state->contacts;
	}

	const DreamTL::Array<ContactEvent>& World::GetContactEvents() const
	{
		return state->events;
	}

	void World::SetMassData(BodyId _id, const MassData& _massData)
	{
		state->WakeUp(_id);
		state->ChangeMass(state->bodies.Get(_id), _massData);
	}

	const MassData& World::GetMassData(BodyId _id) const
	{
		return state->bodies.Get(_id).massData;
	}

	void World::SetTransform(BodyId _id, const Vector3& _position, const Quaternion& _orientation)
	{
		RigidBody& body = state->bodies.Get(_id);
		state->WakeUp(_id);
		SetPose(body, _position, _orientation);
		state->PlaceShapes(body);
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
			state->WakeUp(_id);
		}
	}

	void World::SetAngularVelocity(BodyId _id, const Vector3& _velocity)
	{
		RigidBody& body = state->bodies.Get(_id);
		if (body.type != BodyType::Static)
		{
			body.angularVelocity = _velocity;
			state->WakeUp(_id);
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
		state->WakeUp(_id);
		state->bodies.Get(_id).force += _force;
	}

	void World::ApplyForceAt(BodyId _id, const Vector3& _force, const Vector3& _worldPoint)
	{
		RigidBody& body = state->bodies.Get(_id);
		state->WakeUp(_id);
		body.force += _force;
		body.torque += Vector3::Cross(_worldPoint - body.centerOfMass, _force);
	}

	void World::ApplyTorque(BodyId _id, const Vector3& _torque)
	{
		state->WakeUp(_id);
		state->bodies.Get(_id).torque += _torque;
	}

	void World::ApplyImpulse(BodyId _id, const Vector3& _impulse)
	{
		RigidBody& body = state->bodies.Get(_id);
		state->WakeUp(_id);
		body.linearVelocity += _impulse * body.inverseMass;
	}

	void World::ApplyImpulseAt(BodyId _id, const Vector3& _impulse, const Vector3& _worldPoint)
	{
		RigidBody& body = state->bodies.Get(_id);
		state->WakeUp(_id);
		body.linearVelocity += _impulse * body.inverseMass;
		body.angularVelocity += Vector3::Cross(_worldPoint - body.centerOfMass, _impulse) * body.inverseInertiaWorld;
	}

	void World::ApplyAngularImpulse(BodyId _id, const Vector3& _impulse)
	{
		RigidBody& body = state->bodies.Get(_id);
		state->WakeUp(_id);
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
