#include "WorldState.h"

#include "Collide.h"
#include "Gjk.h"
#include "RayCast.h"

namespace Lucid
{
	namespace
	{
		// CastShape가 멈추는 거리
		constexpr Float32 CastGap = 0.001f;

		// 처음부터 닿아 있을 때, 표면을 따라 미는 것과 파고드는 것을 가르는 기울기
		constexpr Float32 MinCastSlope = 0.001f;

		bool Matches(const AttachedShape& _shape, const QueryFilter& _filter)
		{
			return (_shape.desc.categoryBits & _filter.maskBits) != 0 && _shape.body != _filter.ignoreBody
				&& (_filter.includeSensors || !_shape.desc.isSensor);
		}

		// 맞은 것마다 _function(RayHit)을 부르고, 돌려준 거리보다 먼 것은 더 찾지 않는다. 음수면 끝낸다
		template<typename Shapes, typename Function>
		void VisitRayHits(const BroadPhase& _broadPhase, Shapes& _shapes, const Ray& _ray, const QueryFilter& _filter, Function&& _function)
		{
			LUCID_ASSERT(_ray.direction.Length() > 0.0f && _ray.maxDistance >= 0.0f);
			const Vector3 direction = _ray.direction.Normalized();
			Float32 maxDistance = _ray.maxDistance;
			_broadPhase.Cast(BoxPath(_ray.origin, direction), maxDistance, [&](ShapeId _id)
			{
				const AttachedShape& shape = _shapes.Get(_id);
				if (!Matches(shape, _filter))
				{
					return;
				}
				const Vector3 localOrigin = shape.pose.InverseTransformPoint(_ray.origin);
				const Vector3 localDirection = Quaternion::RotateVector(shape.pose.orientation.Conjugate(), direction);
				RaySurface surface;
				if (RayCastShape(shape.desc.shape, localOrigin, localDirection, maxDistance, surface))
				{
					maxDistance = _function(RayHit{ shape.body, _id, _ray.origin + direction * surface.distance,
						Quaternion::RotateVector(shape.pose.orientation, surface.normal), surface.distance });
				}
			});
		}
	}

	bool World::RayCastClosest(const Ray& _ray, RayHit& _outHit, const QueryFilter& _filter) const
	{
		bool isHit = false;
		VisitRayHits(state->broadPhase, state->shapes, _ray, _filter, [&](const RayHit& _hit)
		{
			isHit = true;
			_outHit = _hit;
			return _hit.distance;
		});
		return isHit;
	}

	bool World::RayCastAny(const Ray& _ray, const QueryFilter& _filter) const
	{
		bool isHit = false;
		VisitRayHits(state->broadPhase, state->shapes, _ray, _filter, [&](const RayHit&)
		{
			isHit = true;
			return -1.0f;
		});
		return isHit;
	}

	void World::RayCastAll(const Ray& _ray, DreamTL::Array<RayHit>& _outHits, const QueryFilter& _filter) const
	{
		_outHits.Clear();
		VisitRayHits(state->broadPhase, state->shapes, _ray, _filter, [&](const RayHit& _hit)
		{
			_outHits.Add(_hit);
			return _ray.maxDistance;
		});
		DreamTL::Sort(_outHits.begin(), _outHits.end(), [](const RayHit& _a, const RayHit& _b)
		{
			return _a.distance != _b.distance ? _a.distance < _b.distance : _a.shape.index < _b.shape.index;
		});
	}

	bool World::CastShape(
		const Shape& _shape, const Quaternion& _orientation, const Ray& _ray, RayHit& _outHit, const QueryFilter& _filter) const
	{
		LUCID_ASSERT(_ray.direction.Length() > 0.0f && _ray.maxDistance >= 0.0f);
		const Vector3 direction = _ray.direction.Normalized();
		const Pose start{ _ray.origin, _orientation.Normalized() };
		Sweep sweep;
		sweep.startCenter = start.position;
		sweep.startOrientation = start.orientation;
		sweep.displacement = direction * _ray.maxDistance;

		const AABB box = Expand(ComputeAABB(_shape, start), CastGap);
		const BoxPath path((box.min + box.max) * 0.5f, direction, (box.max - box.min) * 0.5f);
		Float32 maxDistance = _ray.maxDistance;
		bool isHit = false;
		state->broadPhase.Cast(path, maxDistance, [&](ShapeId _id)
		{
			const AttachedShape& other = state->shapes.Get(_id);
			if (!Matches(other, _filter))
			{
				return;
			}
			Sweep still;
			still.startCenter = other.pose.position;
			still.startOrientation = other.pose.orientation;
			Impact impact = FindImpact(MovingShape{ _shape, Pose(), sweep }, MovingShape{ other.desc.shape, Pose(), still }, CastGap);
			if (!impact.isHit || (isHit && impact.time * _ray.maxDistance >= maxDistance))
			{
				return;
			}
			if (impact.time == 0.0f)
			{
				// 깊이 겹쳤으면 거리로는 방향을 알 수 없다. 접촉을 찾는 쪽에 물어본다
				if (impact.normal == Vector3())
				{
					const Manifold manifold = Collide(_shape, start, other.desc.shape, other.pose);
					impact.normal = manifold.normal;
					impact.point = manifold.points[0].position;
				}
				if (Vector3::Dot(direction, impact.normal) < MinCastSlope)
				{
					return;
				}
			}
			isHit = true;
			maxDistance = impact.time * _ray.maxDistance;
			_outHit = RayHit{ other.body, _id, impact.point, impact.normal * -1.0f, maxDistance };
		});
		return isHit;
	}

	void World::OverlapShape(
		const Shape& _shape, const Pose& _pose, DreamTL::Array<ShapeId>& _outShapes, const QueryFilter& _filter) const
	{
		_outShapes.Clear();
		const Pose pose{ _pose.position, _pose.orientation.Normalized() };
		const AABB box = ComputeAABB(_shape, pose);
		const auto check = [&](ShapeId _id)
		{
			const AttachedShape& other = state->shapes.Get(_id);
			if (Matches(other, _filter) && Overlaps(box, other.box) && AreOverlapping(_shape, pose, other.desc.shape, other.pose))
			{
				_outShapes.Add(_id);
			}
		};
		state->broadPhase.QueryStatic(box, check);
		state->broadPhase.QueryMoving(box, check);
		DreamTL::Sort(_outShapes.begin(), _outShapes.end(), [](ShapeId _a, ShapeId _b) { return _a.index < _b.index; });
	}
}
