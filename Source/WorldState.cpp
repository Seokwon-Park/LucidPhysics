#include "WorldState.h"

#include <cmath>
#include <limits>

#include "Collide.h"
#include "Gjk.h"
#include "SolverMath.h"
#include "TriangleMesh.h"

namespace Lucid
{
	namespace
	{
		// 이보다 느린 채로 이만큼 지나면 잠든다
		constexpr Float32 SleepLinearSpeed = 0.05f;
		constexpr Float32 SleepAngularSpeed = 2.0f * Daydream::Math::DegToRad;
		constexpr Float32 TimeToSleep = 0.5f;

		// 빠른 물체를 표면 이만큼 앞에 세운다. ContactMargin보다 작아서 다음 Step에 접촉이 생기고, 거기서 부딪힌다
		constexpr Float32 ImpactGap = 0.005f;

		// 메시에 닿은 방향이 지난 Step과 이만큼 나란하면 같은 면이다. cos 값, 약 25도
		constexpr Float32 SameSurface = 0.9f;

		UInt64 GetOrder(ShapeId _a, ShapeId _b)
		{
			return (static_cast<UInt64>(_a.index) << 32) | _b.index;
		}

		// _first번째와 같은 쌍이 끝나는 자리
		UInt32 GetPairEnd(const DreamTL::Array<Contact>& _contacts, UInt32 _first)
		{
			UInt32 end = _first + 1;
			while (end < _contacts.Size() && _contacts[end].shapeA == _contacts[_first].shapeA && _contacts[end].shapeB == _contacts[_first].shapeB)
			{
				++end;
			}
			return end;
		}

		bool CanCollide(const ShapeDesc& _a, const ShapeDesc& _b)
		{
			return (_a.categoryBits & _b.maskBits) != 0 && (_b.categoryBits & _a.maskBits) != 0;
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

		Float32 ComputeApproachSpeed(const Manifold& _manifold, const RigidBody& _a, const RigidBody& _b)
		{
			Float32 result = 0.0f;
			for (UInt32 i = 0; i < _manifold.pointCount; ++i)
			{
				const Vector3& position = _manifold.points[i].position;
				const Vector3 velocity = GetRelativeVelocity(_a, _b, position - _a.centerOfMass, position - _b.centerOfMass);
				result = std::fmax(result, -Vector3::Dot(velocity, _manifold.normal));
			}
			return result;
		}

		bool IsMoving(const RigidBody& _body)
		{
			return _body.linearVelocity != Vector3() || _body.angularVelocity != Vector3();
		}
	}

	World::State::State()
		: broadPhase(ContactMargin)
	{
	}

	void World::State::Step(Float32 _deltaTime)
	{
		lastDeltaTime = _deltaTime;
		events.Swap(nextEvents);
		nextEvents.Clear();

		ActivateBodies();
		WakeJoined();
		FindContacts();
		PrepareSolvers();

		// 속도를 먼저 바꾸고 그 속도로 위치를 옮긴다. 순서를 바꾸면 에너지가 계속 늘어난다
		// 그 사이에 접촉과 조인트가 속도를 고치므로 물체는 처음부터 파고들거나 벌어지지 않는 쪽으로 움직인다
		const auto forEachActive = [&](auto&& _function)
		{
			bodies.ForEach([&](BodyId, RigidBody& _body)
			{
				if (_body.isActive)
				{
					_function(_body);
				}
			});
		};
		const Float32 substepTime = _deltaTime / static_cast<Float32>(settings.substeps);
		for (UInt32 i = 0; i < settings.substeps; ++i)
		{
			jointSolver.Prepare(substepTime);
			contactSolver.Prepare(substepTime);
			forEachActive([&](RigidBody& _body) { IntegrateVelocity(_body, settings.gravity, substepTime); });
			SolveConstraints();
			forEachActive([&](RigidBody& _body) { IntegratePosition(_body, substepTime); });
		}
		contactSolver.StoreImpulses();
		FindTouches();

		if (settings.enableContinuous)
		{
			StopFastBodies();
		}
		if (settings.enableSleep)
		{
			PutToSleep(_deltaTime);
		}
		forEachActive([&](RigidBody& _body)
		{
			_body.force = Vector3();
			_body.torque = Vector3();
			_body.hasMoved = IsMoving(_body);
			PlaceShapes(_body);
		});
	}

	void World::State::PlaceShapes(const RigidBody& _body)
	{
		const Pose bodyPose{ GetOrigin(_body), _body.orientation };
		for (const ShapeId id : _body.shapes)
		{
			AttachedShape& shape = shapes.Get(id);
			shape.pose = bodyPose.TransformPose(shape.desc.localPose);
			shape.box = ComputeAABB(shape.desc.shape, shape.pose);
			broadPhase.Move(id, shape.box, _body.linearVelocity * lastDeltaTime);
		}
	}

	void World::State::UpdateMass(RigidBody& _body)
	{
		MassData total;
		for (const ShapeId id : _body.shapes)
		{
			const ShapeDesc& desc = shapes.Get(id).desc;
			if (!desc.isSensor)
			{
				total = CombineMass(total, TransformMass(ComputeMass(desc.shape, desc.density), desc.localPose));
			}
		}
		if (total.mass <= 0.0f)
		{
			total.mass = 1.0f;
		}
		ChangeMass(_body, total);
	}

	void World::State::ChangeMass(RigidBody& _body, const MassData& _massData)
	{
		SetMass(_body, _massData);
		for (const ShapeId id : _body.shapes)
		{
			AttachedShape& shape = shapes.Get(id);
			shape.farthest = GetFarthestDistance(shape.desc.shape, shape.desc.localPose, _massData.localCenter);
		}
		PlaceShapes(_body);
	}

	void World::State::DetachShape(ShapeId _id)
	{
		for (UInt32 i = 0; i < contacts.Size();)
		{
			if (contacts[i].shapeA == _id || contacts[i].shapeB == _id)
			{
				for (UInt32 count = LosePair(contacts, i, nextEvents) - i; count > 0; --count)
				{
					contacts.RemoveAt(i);
				}
				continue;
			}
			++i;
		}
		for (UInt32 i = 0; i < overlaps.Size();)
		{
			if (overlaps[i].a == _id || overlaps[i].b == _id)
			{
				AddEvent(ContactEventType::SensorEnd, overlaps[i].a, overlaps[i].b, 0.0f, nextEvents);
				overlaps.RemoveAt(i);
				continue;
			}
			++i;
		}
		broadPhase.Remove(_id);
		shapes.Remove(_id);
	}

	void World::State::WakeUp(BodyId _id)
	{
		if (const RigidBody& body = bodies.Get(_id); body.type != BodyType::Dynamic || body.isAwake)
		{
			return;
		}

		BodyId current = _id;
		do
		{
			RigidBody& body = bodies.Get(current);
			current = body.nextInIsland;
			body.nextInIsland = BodyId();
			body.isAwake = true;
			body.isActive = true;
			body.sleepTime = 0.0f;
		} while (current != _id);
	}

	// Dynamic이 아닌 것은 옮겨진 것으로 해 두면 닿은 바디가 깨어난다
	void World::State::Recheck(BodyId _id)
	{
		WakeUp(_id);
		bodies.Get(_id).hasMoved = true;
	}

	void World::State::ActivateBodies()
	{
		bodies.ForEach([&](BodyId, RigidBody& _body)
		{
			_body.isActive = _body.type == BodyType::Dynamic ? _body.isAwake : _body.hasMoved || IsMoving(_body);
			_body.hasMoved = false;
			_body.startCenter = _body.centerOfMass;
			_body.startOrientation = _body.orientation;
		});
	}

	// 조인트로 이어진 것이 움직이면 잠든 쪽도 따라가야 한다. Dynamic끼리는 늘 함께 자고 깨므로 Static과 Kinematic 때문이다
	void World::State::WakeJoined()
	{
		joints.ForEach([&](JointId, Joint& _joint)
		{
			if (IsAnyActive(_joint.settings.bodyA, _joint.settings.bodyB))
			{
				WakeUp(_joint.settings.bodyA);
				WakeUp(_joint.settings.bodyB);
			}
		});
	}

	// 쌍도 지난 접촉도 자리 번호 순서이므로 나란히 훑으면 같은 쌍을 바로 찾는다
	void World::State::FindContacts()
	{
		previousContacts.Swap(contacts);
		previousOverlaps.Swap(overlaps);
		contacts.Clear();
		overlaps.Clear();

		UInt32 nextContact = 0;
		UInt32 nextOverlap = 0;
		for (const ShapePair& pair : broadPhase.UpdatePairs())
		{
			const ShapeDesc& a = shapes.Get(pair.a).desc;
			const ShapeDesc& b = shapes.Get(pair.b).desc;
			if (!CanCollide(a, b))
			{
				continue;
			}
			if (!a.isSensor && !b.isSensor)
			{
				UpdateContact(pair, nextContact);
			}
			else if (a.isSensor != b.isSensor)
			{
				UpdateOverlap(pair, nextOverlap);
			}
		}

		while (nextContact < previousContacts.Size())
		{
			nextContact = LosePair(previousContacts, nextContact, events);
		}
		for (; nextOverlap < previousOverlaps.Size(); ++nextOverlap)
		{
			AddEvent(ContactEventType::SensorEnd, previousOverlaps[nextOverlap].a, previousOverlaps[nextOverlap].b, 0.0f, events);
		}
	}

	// _next는 previousContacts에서 아직 보지 않은 첫 자리
	void World::State::UpdateContact(const ShapePair& _pair, UInt32& _next)
	{
		const UInt64 order = GetOrder(_pair.a, _pair.b);
		while (_next < previousContacts.Size() && GetOrder(previousContacts[_next].shapeA, previousContacts[_next].shapeB) < order)
		{
			_next = LosePair(previousContacts, _next, events);
		}
		const UInt32 previousStart = _next;
		if (_next < previousContacts.Size() && GetOrder(previousContacts[_next].shapeA, previousContacts[_next].shapeB) == order)
		{
			_next = GetPairEnd(previousContacts, _next);
		}
		const UInt32 previousEnd = _next;

		const AttachedShape& a = shapes.Get(_pair.a);
		const AttachedShape& b = shapes.Get(_pair.b);
		if (!IsAnyActive(a.body, b.body))
		{
			for (UInt32 i = previousStart; i < previousEnd; ++i)
			{
				contacts.Add(previousContacts[i]);
			}
			return;
		}

		const bool isMesh = a.desc.shape.type == ShapeType::Mesh || b.desc.shape.type == ShapeType::Mesh;
		manifolds.Clear();
		if (Overlaps(Expand(a.box, ContactMargin), b.box) && !AreJoined(a.body, b.body))
		{
			// 메시의 depth는 0이다
			const Float32 sunkDepth = previousStart != previousEnd ? std::fmax(a.inner.depth, b.inner.depth) : 0.0f;
			CollideAll(a.desc.shape, a.pose, b.desc.shape, b.pose, manifolds, sunkDepth);
		}
		if (manifolds.IsEmpty())
		{
			if (previousStart != previousEnd)
			{
				(void)LosePair(previousContacts, previousStart, events);
			}
			return;
		}

		WakeUp(a.body);
		WakeUp(b.body);
		for (const Manifold& manifold : manifolds)
		{
			// 같은 두 모양의 같은 점이면 지난 Step의 충격량에서 시작한다
			// 메시의 바닥과 벽에 함께 닿은 꼭짓점은 양쪽의 번호가 같으므로 방향으로 가려낸다
			Contact contact{ _pair.a, _pair.b, manifold };
			for (UInt32 i = previousStart; i < previousEnd; ++i)
			{
				const Contact& previous = previousContacts[i];
				contact.isTouching = previous.isTouching;
				contact.approachSpeed = previous.approachSpeed;
				if (!isMesh || Vector3::Dot(previous.manifold.normal, manifold.normal) > SameSurface)
				{
					CopyImpulses(previous.manifold, contact.manifold);
				}
			}
			contacts.Add(contact);
		}
	}

	void World::State::UpdateOverlap(const ShapePair& _pair, UInt32& _next)
	{
		const UInt64 order = GetOrder(_pair.a, _pair.b);
		for (; _next < previousOverlaps.Size() && GetOrder(previousOverlaps[_next].a, previousOverlaps[_next].b) < order; ++_next)
		{
			AddEvent(ContactEventType::SensorEnd, previousOverlaps[_next].a, previousOverlaps[_next].b, 0.0f, events);
		}
		const bool wasOverlapping = _next < previousOverlaps.Size() && GetOrder(previousOverlaps[_next].a, previousOverlaps[_next].b) == order;
		_next += wasOverlapping ? 1 : 0;

		const AttachedShape& a = shapes.Get(_pair.a);
		const AttachedShape& b = shapes.Get(_pair.b);
		const bool isOverlapping = IsAnyActive(a.body, b.body)
			? Overlaps(a.box, b.box) && AreOverlapping(a.desc.shape, a.pose, b.desc.shape, b.pose) : wasOverlapping;
		if (isOverlapping)
		{
			overlaps.Add(_pair);
		}
		if (isOverlapping != wasOverlapping)
		{
			AddEvent(isOverlapping ? ContactEventType::SensorBegin : ContactEventType::SensorEnd, _pair.a, _pair.b, 0.0f, events);
		}
	}

	// 받치던 것이 사라졌을 수 있으므로 깨운다. 그러지 않으면 잠든 바디가 공중에 떠 있는다
	UInt32 World::State::LosePair(const DreamTL::Array<Contact>& _contacts, UInt32 _first, DreamTL::Array<ContactEvent>& _outEvents)
	{
		const Contact& contact = _contacts[_first];
		WakeUp(shapes.Get(contact.shapeA).body);
		WakeUp(shapes.Get(contact.shapeB).body);
		if (contact.isTouching)
		{
			AddEvent(ContactEventType::End, contact.shapeA, contact.shapeB, 0.0f, _outEvents);
		}
		return GetPairEnd(_contacts, _first);
	}

	void World::State::AddEvent(
		ContactEventType _type, ShapeId _a, ShapeId _b, Float32 _approachSpeed, DreamTL::Array<ContactEvent>& _outEvents)
	{
		// 센서를 늘 앞에 둔다
		const bool isFlipped = shapes.Get(_b).desc.isSensor;
		const ShapeId a = isFlipped ? _b : _a;
		const ShapeId b = isFlipped ? _a : _b;
		_outEvents.Add(ContactEvent{ _type, a, b, shapes.Get(a).body, shapes.Get(b).body, _approachSpeed });
	}

	void World::State::PrepareSolvers()
	{
		jointSolver.Clear();
		joints.ForEach([&](JointId, Joint& _joint)
		{
			RigidBody& a = bodies.Get(_joint.settings.bodyA);
			RigidBody& b = bodies.Get(_joint.settings.bodyB);
			if (a.type != BodyType::Dynamic && b.type != BodyType::Dynamic)
			{
				ClearImpulses(_joint);          // 만든 뒤에 바디 종류를 바꾼 것이다
			}
			else if (a.isActive || b.isActive)
			{
				jointSolver.Add(_joint, a, b);
			}
		});

		contactSolver.Clear();
		for (Contact& contact : contacts)
		{
			if (!IsAnyActive(contact.shapeA, contact.shapeB))
			{
				continue;
			}
			const AttachedShape& shapeA = shapes.Get(contact.shapeA);
			const AttachedShape& shapeB = shapes.Get(contact.shapeB);
			RigidBody& a = bodies.Get(shapeA.body);
			RigidBody& b = bodies.Get(shapeB.body);
			if (!contact.isTouching)
			{
				contact.approachSpeed = ComputeApproachSpeed(contact.manifold, a, b);
			}
			contactSolver.Add(contact.manifold, a, b, std::sqrt(shapeA.desc.friction * shapeB.desc.friction),
				std::fmax(shapeA.desc.restitution, shapeB.desc.restitution));
		}
	}

	// 조인트를 먼저 푼다. 뒤에 푼 것이 더 정확한데, 살짝 벌어지는 것보다 파고드는 것이 더 나쁘다
	void World::State::SolveConstraints()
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

	void World::State::SolveVelocities()
	{
		for (UInt32 i = 0; i < settings.velocityIterations; ++i)
		{
			jointSolver.SolveVelocities();
			contactSolver.SolveVelocities();
		}
	}

	void World::State::FindTouches()
	{
		for (UInt32 first = 0, end = 0; first < contacts.Size(); first = end)
		{
			// 쌍의 접촉이 여러 개여도 닿은 것은 한 번이다
			end = GetPairEnd(contacts, first);
			bool isTouching = false;
			Float32 approachSpeed = 0.0f;
			for (UInt32 i = first; i < end; ++i)
			{
				const Contact& contact = contacts[i];
				approachSpeed = std::fmax(approachSpeed, contact.approachSpeed);
				for (UInt32 k = 0; k < contact.manifold.pointCount; ++k)
				{
					isTouching |= contact.manifold.points[k].normalImpulse > 0.0f;
				}
			}
			if (contacts[first].isTouching || !isTouching)
			{
				continue;
			}
			for (UInt32 i = first; i < end; ++i)
			{
				contacts[i].isTouching = true;
				contacts[i].approachSpeed = approachSpeed;
			}
			AddEvent(ContactEventType::Begin, contacts[first].shapeA, contacts[first].shapeB, approachSpeed, events);
		}
	}

	// 접촉은 Step이 시작할 때 한 번만 찾으므로, 한 Step에 멀리 가는 물체는 얇은 벽을 한 번도 닿지 않고 지나친다
	// 다 움직인 뒤에 지나온 길을 살펴서, 건너뛴 것이 있으면 처음 닿은 순간으로 되돌린다. 속도는 그대로 두고 다음 Step에서 부딪힌다
	void World::State::StopFastBodies()
	{
		bodies.ForEach([&](BodyId _id, RigidBody& _body)
		{
			if (_body.type == BodyType::Dynamic && _body.isActive)
			{
				StopFastBody(_id, _body);
			}
		});
	}

	void World::State::StopFastBody(BodyId _id, RigidBody& _body)
	{
		const Sweep sweep = MakeSweep(_body);
		const Float32 distance = sweep.displacement.Length();
		const Float32 angle = sweep.turn.Length();
		Float32 earliest = 1.0f;
		Float32 deepest = 0.0f;         // 이미 닿아 있던 것을 뚫고 들어간 거리
		Vector3 deepestNormal;
		for (const ShapeId shapeId : _body.shapes)
		{
			// 안쪽 모양까지 닿기 전이면 다음 Step의 접촉이 제대로 밀어낸다
			const AttachedShape& shape = shapes.Get(shapeId);
			if (shape.desc.isSensor || distance + angle * shape.farthest <= shape.inner.depth)
			{
				continue;
			}

			// 돌면서 두 끝의 상자 밖으로 부풀 수 있는 만큼 넓힌다
			const Pose endPose = Pose{ GetOrigin(_body), _body.orientation }.TransformPose(shape.desc.localPose);
			const AABB path = Expand(Combine(shape.box, ComputeAABB(shape.desc.shape, endPose)),
				ContactMargin + shape.farthest * (1.0f - std::cos(angle * 0.5f)));

			const Pose innerPose = shape.desc.localPose.TransformPose(shape.inner.localPose);
			const auto stopAt = [&](const MovingShape& _target)
			{
				// 안쪽 모양까지 닿는 것만 막는다. 겉만 스친 것도 막으면 바닥을 이어 놓은 틈을 빠르게 지날 때 옆면에 걸린다
				// 작은 물체는 바닥에 놓여 있기만 해도 안쪽 모양이 바닥에 가까우므로 그만큼 바짝 본다
				const Impact inner = FindImpact(MovingShape{ shape.inner.shape, innerPose, sweep }, _target,
					std::fmin(ImpactGap, shape.inner.depth * 0.25f));
				if (!inner.isHit)
				{
					return;
				}
				if (inner.time == 0.0f)
				{
					// 안쪽까지 닿아 있던 것은 나가거나 미끄러지게 두고, 뚫고 들어간 만큼만 되돌린다
					const Vector3 move = sweep.GetPose(1.0f).TransformPoint(innerPose.position)
						- sweep.GetPose(0.0f).TransformPoint(innerPose.position) - _target.sweep.displacement;
					const Float32 depth = Vector3::Dot(move, inner.normal);
					if (depth > deepest)
					{
						deepest = depth;
						deepestNormal = inner.normal;
					}
					return;
				}

				// 처음부터 가까웠으면 접촉이 막고 있었는데도 돌면서 빠져나간 것이다. 겉은 이미 닿아 있으니 안쪽 모양으로 세운다
				const MovingShape outer{ shape.desc.shape, shape.desc.localPose, sweep };
				const bool wasNear = FindImpact(outer, _target, ContactMargin).time == 0.0f;
				const Float32 time = wasNear ? inner.time : FindImpact(outer, _target, ImpactGap).time;
				earliest = std::fmin(earliest, time);
			};

			const auto check = [&](ShapeId _otherId)
			{
				const AttachedShape& other = shapes.Get(_otherId);
				if (other.body == _id || other.desc.isSensor || !CanCollide(shape.desc, other.desc) || AreJoined(_id, other.body))
				{
					return;
				}

				// 총알끼리는 살피지 않는다
				const RigidBody& otherBody = bodies.Get(other.body);
				if (otherBody.type == BodyType::Dynamic && otherBody.isBullet)
				{
					return;
				}

				const Sweep otherSweep = MakeSweep(otherBody);
				if (other.desc.shape.type != ShapeType::Mesh)
				{
					stopAt(MovingShape{ other.desc.shape, other.desc.localPose, otherSweep });
					return;
				}

				// 가운데가 뒤에서 출발한 삼각형은 막지 않는다
				const TriangleMesh& mesh = *other.desc.shape.mesh;
				const Vector3 middle = other.pose.InverseTransformPoint(sweep.GetPose(0.0f).TransformPoint(innerPose.position));
				const Pose pathPose = other.pose.InverseTransformPose(Pose{ (path.min + path.max) * 0.5f });
				TriangleShape triangleShape;
				mesh.tree.Query(ComputeAABB(Shape::MakeBox((path.max - path.min) * 0.5f), pathPose), [&](UInt32 _index)
				{
					const MeshTriangle triangle(mesh, _index);
					if (triangle.GetHeight(middle) > 0.0f)
					{
						stopAt(MovingShape{ triangleShape.Set(triangle), other.desc.localPose, otherSweep });
					}
				});
			};

			broadPhase.QueryStatic(path, check);
			if (_body.isBullet)
			{
				broadPhase.QueryMoving(path, check);
			}
		}

		if (earliest < 1.0f || deepest > 0.0f)
		{
			const Pose pose = sweep.GetPose(earliest);
			SetPose(_body, pose.position - RemoveLocked(_body.linearLock, deepestNormal * (deepest * earliest)), pose.orientation);

			// 이쪽은 접촉이 막지 못한 것이다. 들어가는 속도를 남겨 두면 갇힌 채로 끝없이 빨라진다
			_body.linearVelocity -= deepestNormal * std::fmax(Vector3::Dot(_body.linearVelocity, deepestNormal), 0.0f);
			StopLockedAxes(_body);
		}
	}

	// 바디 하나만 재우면 아래가 조금 가라앉을 때 위가 공중에 뜬다. 닿거나 이어진 것들은 모두 멈췄을 때만 함께 재운다
	void World::State::PutToSleep(Float32 _deltaTime)
	{
		bodies.ForEach([&](BodyId, RigidBody& _body)
		{
			if (_body.type != BodyType::Dynamic || !_body.isAwake)
			{
				return;
			}

			// 파고들거나 벌어진 것을 되돌리는 움직임은 속도에 남지 않으므로 실제로 움직인 만큼도 본다
			const Sweep sweep = MakeSweep(_body);
			const bool isStill = _body.linearVelocity.Length() < SleepLinearSpeed && _body.angularVelocity.Length() < SleepAngularSpeed
				&& sweep.displacement.Length() < SleepLinearSpeed * _deltaTime && sweep.turn.Length() < SleepAngularSpeed * _deltaTime;
			_body.sleepTime = isStill && _body.allowSleep ? _body.sleepTime + _deltaTime : 0.0f;
		});

		// Static과 Kinematic으로는 묶지 않는다. 묶으면 한 바닥 위의 모든 것이 한 덩어리가 된다
		// 다만 그것이 움직이고 있으면 닿은 바디도 깨어 있어야 한다
		islands.Reset(bodies.GetSlotCount());
		const auto connect = [&](BodyId _a, BodyId _b)
		{
			RigidBody& a = bodies.Get(_a);
			RigidBody& b = bodies.Get(_b);
			if (a.type == BodyType::Dynamic && b.type == BodyType::Dynamic)
			{
				islands.Join(_a.index, _b.index);
			}
			else if (a.isActive && b.isActive)
			{
				a.sleepTime = 0.0f;
				b.sleepTime = 0.0f;
			}
		};
		for (const Contact& contact : contacts)
		{
			connect(shapes.Get(contact.shapeA).body, shapes.Get(contact.shapeB).body);
		}
		joints.ForEach([&](JointId, Joint& _joint) { connect(_joint.settings.bodyA, _joint.settings.bodyB); });

		islandSleepTimes.Clear();
		islandSleepTimes.Resize(bodies.GetSlotCount(), std::numeric_limits<Float32>::max());
		islandBodies.Clear();
		islandBodies.Resize(bodies.GetSlotCount());
		const auto forEachAwake = [&](auto&& _function)
		{
			bodies.ForEach([&](BodyId _id, RigidBody& _body)
			{
				if (_body.isAwake)
				{
					_function(_id, _body, islands.Find(_id.index));
				}
			});
		};
		forEachAwake([&](BodyId, RigidBody& _body, UInt32 _island)
		{
			islandSleepTimes[_island] = std::fmin(islandSleepTimes[_island], _body.sleepTime);
		});
		forEachAwake([&](BodyId _id, RigidBody& _body, UInt32 _island)
		{
			if (islandSleepTimes[_island] < TimeToSleep)
			{
				return;
			}
			_body.isAwake = false;
			_body.linearVelocity = Vector3();
			_body.angularVelocity = Vector3();

			// 묶음의 첫 바디 다음에 끼워 넣어 고리를 만든다
			BodyId& first = islandBodies[_island];
			if (first.IsNull())
			{
				first = _id;
				_body.nextInIsland = _id;
			}
			else
			{
				_body.nextInIsland = bodies.Get(first).nextInIsland;
				bodies.Get(first).nextInIsland = _id;
			}
		});
	}

	bool World::State::IsAnyActive(BodyId _a, BodyId _b)
	{
		return bodies.Get(_a).isActive || bodies.Get(_b).isActive;
	}

	bool World::State::IsAnyActive(ShapeId _a, ShapeId _b)
	{
		return IsAnyActive(shapes.Get(_a).body, shapes.Get(_b).body);
	}

	// 서로 부딪히지 않기로 하고 이은 바디인지
	bool World::State::AreJoined(BodyId _a, BodyId _b)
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
}
