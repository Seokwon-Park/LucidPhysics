#include "Continuous.h"

#include <cmath>

#include "Gjk.h"
#include "SolverMath.h"
#include "TriangleMesh.h"

namespace Lucid
{
	namespace
	{
		// 보통 몇 번이면 끝난다. 표면 바로 위에서 빠르게 돌면 조금씩밖에 나아가지 못한다
		constexpr int MaxIterations = 64;

		Quaternion MakeRotation(const Vector3& _turn)
		{
			return Quaternion::FromAxisAngle(_turn, _turn.Length());
		}
	}

	Pose Sweep::GetPose(Float32 _time) const
	{
		Pose pose;
		pose.orientation = (MakeRotation(turn * _time) * startOrientation).Normalized();
		pose.position = startCenter + displacement * _time - Quaternion::RotateVector(pose.orientation, localCenter);
		return pose;
	}

	Sweep MakeSweep(const RigidBody& _body)
	{
		Sweep sweep;
		sweep.localCenter = _body.massData.localCenter;
		sweep.startCenter = _body.startCenter;
		sweep.displacement = _body.centerOfMass - _body.startCenter;
		sweep.startOrientation = _body.startOrientation;
		sweep.turn = GetTurnVector(_body.orientation * _body.startOrientation.Conjugate());
		return sweep;
	}

	// 거리를 재고, 아무리 빨리 다가와도 그만큼은 걸릴 시간만 앞으로 간다 (Conservative Advancement)
	// 다가오는 속도를 늘 넉넉하게 잡으므로 표면을 건너뛸 수 없다
	Impact FindImpact(const MovingShape& _a, const MovingShape& _b, Float32 _gap)
	{
		const Float32 spinSpeed =
			_a.sweep.turn.Length() * GetFarthestDistance(_a.shape, _a.localPose, _a.sweep.localCenter)
			+ _b.sweep.turn.Length() * GetFarthestDistance(_b.shape, _b.localPose, _b.sweep.localCenter);
		const Vector3 velocity = _a.sweep.displacement - _b.sweep.displacement;

		Impact impact;
		impact.time = 0.0f;
		for (int i = 0; i < MaxIterations; ++i)
		{
			const Pose poseA = _a.sweep.GetPose(impact.time).TransformPose(_a.localPose);
			const Pose poseB = _b.sweep.GetPose(impact.time).TransformPose(_b.localPose);
			const GjkResult closest = GjkDistance(_a.shape, _b.shape, poseA.InverseTransformPose(poseB));
			if (closest.distance <= 0.0f)
			{
				impact.isHit = true;
				return impact;
			}

			const Float32 distance = closest.distance - _a.shape.radius - _b.shape.radius;
			impact.normal = Quaternion::RotateVector(poseA.orientation, (closest.pointB - closest.pointA) / closest.distance);
			impact.point = poseA.TransformPoint(closest.pointB) - impact.normal * _b.shape.radius;
			if (distance <= _gap)
			{
				impact.isHit = true;
				return impact;
			}

			const Float32 approach = Vector3::Dot(velocity, impact.normal) + spinSpeed;
			if (approach <= 0.0f)
			{
				return Impact{};
			}
			impact.time += (distance - _gap * 0.5f) / approach;
			if (impact.time >= 1.0f)
			{
				return Impact{};
			}
		}

		// 여기까지는 닿지 않은 것이 확실하다. 더 가도 되는지는 모르므로 멈춘다
		impact.isHit = true;
		return impact;
	}

	InnerShape MakeInnerShape(const Shape& _shape)
	{
		InnerShape inner;
		inner.shape = _shape;
		switch (_shape.type)
		{
		case ShapeType::Sphere:
		case ShapeType::Capsule:
			inner.depth = _shape.radius * 0.5f;
			inner.shape.radius -= inner.depth;
			return inner;

		case ShapeType::Box:
			inner.depth = std::fmin(_shape.halfExtents.x, std::fmin(_shape.halfExtents.y, _shape.halfExtents.z)) * 0.5f;
			inner.shape.halfExtents -= Vector3(inner.depth, inner.depth, inner.depth);
			return inner;

		case ShapeType::Hull:
		{
			// 다면체를 줄이려면 새로 만들어야 하므로 가운데의 구로 대신한다. 길쭉하면 끝부분은 살피지 못한다
			inner.localPose.position = ComputeMass(_shape, 1.0f).localCenter;
			Float32 radius = _shape.hull->faces[0].offset - Vector3::Dot(_shape.hull->faces[0].normal, inner.localPose.position);
			for (const ConvexHull::Face& face : _shape.hull->faces)
			{
				radius = std::fmin(radius, face.offset - Vector3::Dot(face.normal, inner.localPose.position));
			}
			inner.depth = radius * 0.5f;
			inner.shape = Shape::MakeSphere(radius - inner.depth);
			return inner;
		}

		case ShapeType::Mesh:
			return InnerShape{};
		}
		LUCID_ASSERT(false);
		return inner;
	}

	Float32 GetFarthestDistance(const Shape& _shape, const Pose& _pose, const Vector3& _center)
	{
		const Vector3 center = _pose.InverseTransformPoint(_center);
		if (_shape.type == ShapeType::Hull)
		{
			Float32 squared = 0.0f;
			for (const Vector3& vertex : _shape.hull->vertices)
			{
				const Vector3 offset = vertex - center;
				squared = std::fmax(squared, Vector3::Dot(offset, offset));
			}
			return std::sqrt(squared);
		}

		if (_shape.type == ShapeType::Mesh)
		{
			return Vector3::Max(_shape.mesh->bounds.max - center, center - _shape.mesh->bounds.min).Length();
		}

		// 원점에 대해 대칭이므로 _center의 반대쪽 끝이 가장 멀다
		const Vector3 half(_shape.halfExtents.x, _shape.halfExtents.y + _shape.halfHeight, _shape.halfExtents.z);
		return Vector3(std::abs(center.x) + half.x, std::abs(center.y) + half.y, std::abs(center.z) + half.z).Length() + _shape.radius;
	}
}
