#include "Collide.h"

#include <cmath>
#include <limits>

#include "ClipFace.h"
#include "Gjk.h"
#include "Polytope.h"

// 구와 캡슐이 들어간 접촉점. 뼈대(점, 선분)끼리의 거리를 재고 반지름은 마지막에 한 번만 뺀다
//
// 뼈대가 떨어져 있으면 GJK가 준 가장 가까운 두 점의 방향이 법선이다
// 뼈대까지 파고들었으면 방향이 없으므로 가장 얕게 겹친 방향을 찾는다 (CollidePolytopes.cpp와 같은 방법)
namespace Lucid
{
	namespace
	{
		// 뼈대가 이보다 가까우면 두 점의 방향을 믿을 수 없다
		constexpr Float32 MinCoreDistance = 0.001f;

		// 법선이 면과 이만큼 나란하면 캡슐이 면에 누운 것으로 본다 (약 2도)
		constexpr Float32 FaceAlignment = 0.9995f;

		// 두 선분의 각도가 이보다 작으면 나란하다고 보고 두 점을 만든다. sin 값, 약 3도
		constexpr Float32 ParallelTolerance = 0.05f;

		// 선분끼리 닿았을 때의 번호. 겹친 구간의 양 끝이거나, 가장 가까운 한 점
		enum SegmentFeature : UInt32
		{
			OverlapStart,
			OverlapEnd,
			ClosestPoint,
		};

		Vector3 GetPerpendicular(const Vector3& _v)
		{
			const Vector3 helper = std::abs(_v.x) < 0.57f * _v.Length() ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
			const Vector3 result = Vector3::Cross(_v, helper);
			const Float32 length = result.Length();
			return length > 0.0f ? result / length : Vector3(0.0f, 1.0f, 0.0f);
		}

		// 뼈대의 두 점 중 A 쪽에서 표면까지는 _radiusA, _coreSeparation은 뼈대 사이의 거리
		void AddPoint(Manifold& _manifold, const Vector3& _coreA, Float32 _radiusA, Float32 _radiusB, Float32 _coreSeparation, UInt32 _id)
		{
			const Float32 separation = _coreSeparation - _radiusA - _radiusB;
			if (separation <= ContactMargin)
			{
				_manifold.points[_manifold.pointCount++] = ContactPoint{
					_coreA + _manifold.normal * (_radiusA + separation * 0.5f), separation, _id };
			}
		}

		// 나란한 두 선분이 겹친 구간의 양 끝에 점을 만든다. 나란하지 않거나 겹친 구간이 없으면 비어 있다
		Manifold MakeParallelContact(const Vector3& _startA, const Vector3& _endA, Float32 _radiusA,
			const Vector3& _startB, const Vector3& _endB, Float32 _radiusB, const Vector3& _normal, UInt32 _idBase)
		{
			Manifold result;
			result.normal = _normal;

			const Vector3 a = _endA - _startA;
			const Vector3 b = _endB - _startB;
			const Float32 squaredLength = Vector3::Dot(a, a);
			const Float32 along = Vector3::Dot(a, b);
			if (squaredLength == 0.0f || along == 0.0f
				|| Vector3::Cross(a, b).Length() > ParallelTolerance * a.Length() * b.Length())
			{
				return result;
			}

			// A를 따라 0~1로 잰 자리
			const Float32 first = Vector3::Dot(_startB - _startA, a) / squaredLength;
			const Float32 second = first + along / squaredLength;
			const Float32 overlapStart = std::fmax(std::fmin(first, second), 0.0f);
			const Float32 overlapEnd = std::fmin(std::fmax(first, second), 1.0f);
			if ((overlapEnd - overlapStart) * std::sqrt(squaredLength) <= ClipTolerance)
			{
				return result;
			}

			for (const UInt32 feature : { OverlapStart, OverlapEnd })
			{
				const Float32 t = feature == OverlapStart ? overlapStart : overlapEnd;
				const Vector3 pointA = _startA + a * t;
				const Vector3 pointB = _startB + b * ((t - first) / (second - first));
				AddPoint(result, pointA, _radiusA, _radiusB, Vector3::Dot(pointB - pointA, _normal), _idBase + feature);
			}
			return result;
		}

		struct CoreContact
		{
			Vector3 normal;             // 다면체에서 바깥으로
			Vector3 point;              // 다면체 위의 점
			Float32 separation = 0.0f;  // 뼈대 사이의 거리. 음수면 파고들었다
		};

		// 다면체 안으로 들어온 선분이 가장 짧게 빠져나갈 방향. 구는 길이가 0인 선분이다
		CoreContact FindShallowest(const Polytope& _polytope, const Vector3& _start, const Vector3& _end)
		{
			CoreContact best;
			best.separation = -std::numeric_limits<Float32>::max();
			for (UInt32 i = 0; i < _polytope.faceCount; ++i)
			{
				const ConvexHull::Face& face = _polytope.faces[i];
				const Float32 start = Vector3::Dot(face.normal, _start) - face.offset;
				const Float32 end = Vector3::Dot(face.normal, _end) - face.offset;
				const Float32 separation = std::fmin(start, end);
				if (separation > best.separation)
				{
					best.separation = separation;
					best.normal = face.normal;
					best.point = (start < end ? _start : _end) - face.normal * separation;
				}
			}

			const Vector3 segment = _end - _start;
			Float32 edgeSeparation = best.separation + AxisTolerance;
			for (UInt32 i = 0; i < _polytope.edgeCount; ++i)
			{
				const auto& edge = _polytope.edges[i];
				const Vector3& normal1 = _polytope.faces[edge.face].normal;
				const Vector3& normal2 = _polytope.faces[_polytope.edges[edge.twin].face].normal;

				// 선분과 수직인 방향이 모서리의 두 면 사이에 있어야 그 모서리 쪽으로 빠져나갈 수 있다
				if (edge.twin < i || Vector3::Dot(normal1, segment) * Vector3::Dot(normal2, segment) >= 0.0f)
				{
					continue;
				}
				const Vector3 direction = _polytope.GetEnd(i) - _polytope.GetStart(i);
				Vector3 normal = Vector3::Cross(direction, segment);
				const Float32 length = normal.Length();
				if (length <= 0.01f * direction.Length() * segment.Length())
				{
					continue;
				}
				normal = normal / (Vector3::Dot(normal, normal1 + normal2) < 0.0f ? -length : length);
				const Float32 separation = Vector3::Dot(_start - _polytope.GetStart(i), normal);
				if (separation > edgeSeparation)
				{
					edgeSeparation = separation;
					best.separation = separation;
					best.normal = normal;
					best.point = FindClosestOnSegments(_polytope.GetStart(i), _polytope.GetEnd(i), _start, _end).pointA;
				}
			}
			return best;
		}

		CoreContact FindCoreContact(const Shape& _shape, const Polytope& _polytope, const Shape& _round, const Pose& _roundPose,
			const Vector3& _start, const Vector3& _end)
		{
			const GjkResult gjk = GjkDistance(_shape, _round, _roundPose);
			if (gjk.distance < MinCoreDistance)
			{
				return FindShallowest(_polytope, _start, _end);
			}
			return CoreContact{ (gjk.pointB - gjk.pointA) / gjk.distance, gjk.pointA, gjk.distance };
		}

		// 면의 테두리로 선분을 자르고 양 끝에 점을 만든다
		Manifold MakeFaceContact(const Polytope& _polytope, UInt32 _faceIndex, const Vector3& _start, const Vector3& _end, Float32 _radius)
		{
			const ConvexHull::Face& face = _polytope.faces[_faceIndex];
			Manifold result;
			result.normal = face.normal;

			Float32 enter = 0.0f;
			Float32 leave = 1.0f;
			UInt32 edge = face.firstEdge;
			do
			{
				const Vector3& corner = _polytope.GetStart(edge);
				const Vector3 outward = Vector3::Cross(_polytope.GetEnd(edge) - corner, face.normal).Normalized();
				const Float32 start = Vector3::Dot(outward, _start - corner) - ClipTolerance;
				const Float32 end = Vector3::Dot(outward, _end - corner) - ClipTolerance;
				if (start > 0.0f && end > 0.0f)
				{
					return result;
				}
				if (start > 0.0f || end > 0.0f)
				{
					const Float32 t = start / (start - end);
					if (start > 0.0f)
					{
						enter = std::fmax(enter, t);
					}
					else
					{
						leave = std::fmin(leave, t);
					}
				}
				edge = _polytope.edges[edge].next;
			} while (edge != face.firstEdge);

			if (enter > leave)
			{
				return result;
			}
			const UInt32 faceId = PackFaceId(FeatureKind::FaceA, _faceIndex, 0);
			const auto add = [&](Float32 _t, UInt32 _id)
			{
				const Vector3 point = _start + (_end - _start) * _t;
				const Float32 distance = Vector3::Dot(face.normal, point) - face.offset;
				AddPoint(result, point - face.normal * distance, 0.0f, _radius, distance, _id);
			};

			// 어느 평면에 잘렸는지는 번호에 넣지 않는다. 면의 꼭짓점을 지나는 선분은 두 평면이 번갈아 뽑힌다
			add(enter, faceId | OverlapStart);
			add(leave, faceId | OverlapEnd);
			return result;
		}

		// 법선 쪽 끝에 있는 모서리. 닿은 곳이 모서리면 그 모서리다
		UInt32 FindSupportEdge(const Polytope& _polytope, const Vector3& _normal)
		{
			const UInt32 vertex = _polytope.FindSupport(_normal);
			UInt32 best = 0;
			Float32 bestDrop = std::numeric_limits<Float32>::max();
			for (UInt32 i = 0; i < _polytope.edgeCount; ++i)
			{
				if (_polytope.edges[i].origin == vertex)
				{
					const Vector3 direction = _polytope.GetEnd(i) - _polytope.GetStart(i);
					const Float32 drop = -Vector3::Dot(direction, _normal) / direction.Length();
					if (drop < bestDrop)
					{
						best = i;
						bestDrop = drop;
					}
				}
			}
			const UInt32 twin = _polytope.edges[best].twin;
			return best < twin ? best : twin;       // 어느 쪽 꼭짓점이 뽑혀도 같은 번호가 되게 한다
		}
	}

	Manifold CollideSphereCapsule(const Shape& _sphere, const Pose& _spherePose, const Shape& _capsule, const Pose& _capsulePose)
	{
		const Vector3 center = _capsulePose.InverseTransformPoint(_spherePose.position);
		const Vector3 closest(0.0f, std::fmin(std::fmax(center.y, -_capsule.halfHeight), _capsule.halfHeight), 0.0f);
		const Vector3 offset = closest - center;
		const Float32 distance = offset.Length();

		Manifold result;
		result.normal = Quaternion::RotateVector(_capsulePose.orientation, distance > 0.0f ? offset / distance : Vector3(1.0f, 0.0f, 0.0f));
		AddPoint(result, _spherePose.position, _sphere.radius, _capsule.radius, distance, 0);
		return result;
	}

	Manifold CollideCapsules(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		const Pose bInA = _poseA.InverseTransformPose(_poseB);
		const Vector3 startA(0.0f, -_a.halfHeight, 0.0f);
		const Vector3 endA(0.0f, _a.halfHeight, 0.0f);
		const Vector3 startB = bInA.TransformPoint(Vector3(0.0f, -_b.halfHeight, 0.0f));
		const Vector3 endB = bInA.TransformPoint(Vector3(0.0f, _b.halfHeight, 0.0f));

		const SegmentPair closest = FindClosestOnSegments(startA, endA, startB, endB);
		const Vector3 offset = closest.pointB - closest.pointA;
		Float32 distance = offset.Length();
		Vector3 normal;
		if (distance >= MinCoreDistance)
		{
			normal = offset / distance;
		}
		else
		{
			// 두 선분이 만났으면 둘 다와 수직인 쪽으로 빠져나가는 것이 가장 짧다
			const Vector3 cross = Vector3::Cross(endA - startA, endB - startB);
			const Float32 length = cross.Length();
			const bool isParallel = length <= ParallelTolerance * (endA - startA).Length() * (endB - startB).Length();
			normal = isParallel ? GetPerpendicular(endA - startA) : cross / length;
			distance = Vector3::Dot(offset, normal);
		}

		Manifold result = MakeParallelContact(startA, endA, _a.radius, startB, endB, _b.radius, normal, 0);
		if (result.pointCount == 0)
		{
			AddPoint(result, closest.pointA, _a.radius, _b.radius, distance, ClosestPoint);
		}
		return TransformManifold(result, _poseA);
	}

	Manifold CollideSpherePolytope(const Shape& _sphere, const Pose& _spherePose, const Shape& _shape, const Pose& _pose)
	{
		const Polytope polytope(_shape);
		const Pose sphereInShape = _pose.InverseTransformPose(_spherePose);
		const CoreContact core = FindCoreContact(_shape, polytope, _sphere, sphereInShape, sphereInShape.position, sphereInShape.position);
		Manifold result;
		result.normal = core.normal;
		AddPoint(result, core.point, 0.0f, _sphere.radius, core.separation, 0);
		return FlipManifold(TransformManifold(result, _pose));
	}

	Manifold CollidePolytopeCapsule(const Shape& _shape, const Pose& _pose, const Shape& _capsule, const Pose& _capsulePose)
	{
		const Polytope polytope(_shape);
		const Pose capsuleInShape = _pose.InverseTransformPose(_capsulePose);
		const Vector3 start = capsuleInShape.TransformPoint(Vector3(0.0f, -_capsule.halfHeight, 0.0f));
		const Vector3 end = capsuleInShape.TransformPoint(Vector3(0.0f, _capsule.halfHeight, 0.0f));
		const CoreContact core = FindCoreContact(_shape, polytope, _capsule, capsuleInShape, start, end);
		if (core.separation > _capsule.radius + ContactMargin)
		{
			return Manifold{};
		}

		// 점 하나로는 시소처럼 흔들리므로, 면에 누웠거나 모서리와 나란하면 두 점을 만든다
		const UInt32 face = polytope.FindFaceAt(polytope.FindSupport(core.normal), core.normal);
		if (Vector3::Dot(polytope.faces[face].normal, core.normal) > FaceAlignment)
		{
			const Manifold result = MakeFaceContact(polytope, face, start, end, _capsule.radius);
			if (result.pointCount > 0)
			{
				return TransformManifold(result, _pose);
			}
		}

		const UInt32 edge = FindSupportEdge(polytope, core.normal);
		Manifold result = MakeParallelContact(polytope.GetStart(edge), polytope.GetEnd(edge), 0.0f,
			start, end, _capsule.radius, core.normal, PackEdgeId(edge, 0));
		if (result.pointCount == 0)
		{
			AddPoint(result, core.point, 0.0f, _capsule.radius, core.separation, PackEdgeId(0, ClosestPoint));
		}
		return TransformManifold(result, _pose);
	}

	Manifold CollideTriangleRound(const MeshTriangle& _triangle, const Shape& _round, const Pose& _roundPose, bool& _outIsBeside)
	{
		_outIsBeside = false;
		const Vector3 start = _roundPose.TransformPoint(Vector3(0.0f, -_round.halfHeight, 0.0f));
		const Vector3 end = _roundPose.TransformPoint(Vector3(0.0f, _round.halfHeight, 0.0f));

		// 뼈대의 양 끝에서 삼각형까지, 뼈대에서 세 변까지 중 가장 가까운 것
		SegmentPair closest{ _triangle.FindClosest(start), start };
		Float32 distance = (closest.pointB - closest.pointA).Length();
		const auto consider = [&](const SegmentPair& _pair)
		{
			const Float32 length = (_pair.pointB - _pair.pointA).Length();
			if (length < distance)
			{
				closest = _pair;
				distance = length;
			}
		};
		if (_round.halfHeight > 0.0f)
		{
			consider(SegmentPair{ _triangle.FindClosest(end), end });
			for (int i = 0; i < 3; ++i)
			{
				consider(FindClosestOnSegments(_triangle.corners[i], _triangle.corners[(i + 1) % 3], start, end));
			}

			// 뼈대가 삼각형을 꿰뚫었는지
			const Float32 startHeight = _triangle.GetHeight(start);
			const Float32 endHeight = _triangle.GetHeight(end);
			if (startHeight * endHeight < 0.0f)
			{
				const Vector3 crossing = start + (end - start) * (startHeight / (startHeight - endHeight));
				consider(SegmentPair{ _triangle.FindClosest(crossing), crossing });
			}
		}
		if (distance > _round.radius + ContactMargin)
		{
			return Manifold{};
		}

		const bool isPierced = distance < MinCoreDistance;
		const Vector3 normal = isPierced ? _triangle.normal : (closest.pointB - closest.pointA) / distance;
		const bool isExposed = !isPierced && _triangle.IsExposed(closest.pointA, normal);
		const Polytope polytope(_triangle);
		if (!isExposed || Vector3::Dot(normal, _triangle.normal) > FaceAlignment)
		{
			const Manifold result = MakeFaceContact(polytope, 0, start, end, _round.radius);
			Float32 separation = 0.0f;
			for (UInt32 i = 0; i < result.pointCount; ++i)
			{
				separation = std::fmin(separation, result.points[i].separation);
			}
			const bool isBeside = !isPierced && IsBesideTriangle(separation, distance - _round.radius);
			if (result.pointCount > 0 && (!isBeside || !isExposed))
			{
				_outIsBeside = isBeside;
				return result;
			}
		}
		if (!isExposed)
		{
			return Manifold{};
		}

		const UInt32 edge = FindSupportEdge(polytope, normal);
		Manifold result = MakeParallelContact(polytope.GetStart(edge), polytope.GetEnd(edge), 0.0f,
			start, end, _round.radius, normal, PackEdgeId(edge, 0));
		if (result.pointCount == 0)
		{
			AddPoint(result, closest.pointA, 0.0f, _round.radius, distance, PackEdgeId(0, ClosestPoint));
		}
		for (UInt32 i = 0; i < result.pointCount; ++i)
		{
			result.points[i].featureId = MixTriangle(result.points[i].featureId, _triangle.index);
		}
		return result;
	}

	Manifold CollideCapsuleHull(const Shape& _capsule, const Pose& _capsulePose, const Shape& _hull, const Pose& _hullPose)
	{
		return FlipManifold(CollidePolytopeCapsule(_hull, _hullPose, _capsule, _capsulePose));
	}
}
