#include "WorldState.h"

#include "Collide.h"
#include "Gjk.h"
#include "RayCast.h"
#include "TriangleMesh.h"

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

		// _shape를 _sweep을 따라 밀었을 때 메시의 삼각형마다 처음 닿는 것을 _function(Impact)에 넘긴다
		// _maxDistance는 _function이 줄일 수 있다. 그보다 먼 삼각형은 보지 않는다
		template<typename Function>
		void CastAtMesh(const Shape& _shape, const Pose& _start, const Sweep& _sweep, const Vector3& _direction,
			const AttachedShape& _mesh, const Sweep& _still, const Float32& _maxDistance, Function&& _function)
		{
			const TriangleMesh& mesh = *_mesh.desc.shape.mesh;
			const Pose start = _mesh.pose.InverseTransformPose(_start);
			const Vector3 direction = Quaternion::RotateVector(_mesh.pose.orientation.Conjugate(), _direction);
			const Vector3 middle = start.TransformPoint(GetMiddle(_shape));
			const AABB box = Expand(ComputeAABB(_shape, start), CastGap);
			const BoxPath path((box.min + box.max) * 0.5f, direction, (box.max - box.min) * 0.5f);
			TriangleShape triangleShape;
			mesh.tree.Cast(path, _maxDistance, [&](UInt32 _index)
			{
				// 뒤에 있거나 면에서 멀어지는 쪽으로 가면 막지 않는다
				const MeshTriangle triangle(mesh, _index);
				if (Vector3::Dot(direction, triangle.normal) > -MinCastSlope || triangle.GetHeight(middle) <= 0.0f)
				{
					return;
				}
				Impact impact = FindImpact(MovingShape{ _shape, Pose(), _sweep }, MovingShape{ triangleShape.Set(triangle), Pose(), _still }, CastGap);
				if (!impact.isHit)
				{
					return;
				}

				// 바닥 바로 위를 스치면 앞에 있는 이음매가 비스듬히 막는 것처럼 보인다. 이웃에 가린 방향이면 면의 법선으로 본다
				if (impact.normal == Vector3())
				{
					impact.point = _mesh.pose.TransformPoint(triangle.FindClosest(middle));     // 처음부터 깊이 겹쳐 있었다
				}
				const Vector3 outward = Quaternion::RotateVector(_mesh.pose.orientation.Conjugate(), impact.normal * -1.0f);
				if (impact.normal == Vector3() || !triangle.IsExposed(_mesh.pose.InverseTransformPoint(impact.point), outward))
				{
					impact.normal = Quaternion::RotateVector(_mesh.pose.orientation, triangle.normal * -1.0f);
				}
				if (impact.time == 0.0f && Vector3::Dot(_direction, impact.normal) < MinCastSlope)
				{
					return;
				}
				_function(impact);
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
		if (_shape.type == ShapeType::Mesh)
		{
			return false;
		}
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
			const auto accept = [&](const Impact& _impact)
			{
				isHit = true;
				maxDistance = _impact.time * _ray.maxDistance;
				_outHit = RayHit{ other.body, _id, _impact.point, _impact.normal * -1.0f, maxDistance };
			};
			const auto isFarther = [&](const Impact& _impact)
			{
				return !_impact.isHit || (isHit && _impact.time * _ray.maxDistance >= maxDistance);
			};

			if (other.desc.shape.type == ShapeType::Mesh)
			{
				CastAtMesh(_shape, start, sweep, direction, other, still, maxDistance, [&](const Impact& _impact)
				{
					if (!isFarther(_impact))
					{
						accept(_impact);
					}
				});
				return;
			}
			Impact impact = FindImpact(MovingShape{ _shape, Pose(), sweep }, MovingShape{ other.desc.shape, Pose(), still }, CastGap);
			if (isFarther(impact))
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
			accept(impact);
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
