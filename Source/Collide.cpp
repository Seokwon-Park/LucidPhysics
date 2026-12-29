#include "Collide.h"

#include <cmath>

namespace Lucid
{
	namespace
	{
		// _surfaceA에서 _normal 쪽으로 _separation만큼 가면 B의 표면이다
		Manifold MakeSinglePoint(const Vector3& _normal, const Vector3& _surfaceA, Float32 _separation)
		{
			Manifold result;
			if (_separation <= ContactMargin)
			{
				result.normal = _normal;
				result.points[0].position = _surfaceA + _normal * (_separation * 0.5f);
				result.points[0].separation = _separation;
				result.pointCount = 1;
			}
			return result;
		}

		Manifold CollideSpheres(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
		{
			const Vector3 offset = _poseB.position - _poseA.position;
			const Float32 distance = offset.Length();
			const Vector3 normal = distance > 0.0f ? offset / distance : Vector3(0.0f, 1.0f, 0.0f);
			return MakeSinglePoint(normal, _poseA.position + normal * _a.radius, distance - _a.radius - _b.radius);
		}

		Manifold CollideSphereBox(const Shape& _sphere, const Pose& _spherePose, const Shape& _box, const Pose& _boxPose)
		{
			// 박스 좌표에서 구의 중심과 가장 가까운 점을 찾는다
			const Vector3& half = _box.halfExtents;
			const Vector3 center = Quaternion::RotateVector(_boxPose.orientation.Conjugate(), _spherePose.position - _boxPose.position);
			const Vector3 offset = Vector3::Clamp(center, half * -1.0f, half) - center;
			Float32 distance = offset.Length();

			Vector3 normal;
			if (distance > 0.0f)
			{
				normal = offset / distance;
			}
			else
			{
				// 중심까지 들어왔으면 가장 가까운 면으로 밀어낸다
				int axis = 0;
				distance = std::abs(center.x) - half.x;
				for (int i = 1; i < 3; ++i)
				{
					const Float32 candidate = std::abs(center[i]) - half[i];
					if (candidate > distance)
					{
						axis = i;
						distance = candidate;
					}
				}
				normal[axis] = center[axis] < 0.0f ? 1.0f : -1.0f;
			}

			normal = Quaternion::RotateVector(_boxPose.orientation, normal);
			return MakeSinglePoint(normal, _spherePose.position + normal * _sphere.radius, distance - _sphere.radius);
		}

		using CollideFunction = Manifold (*)(const Shape&, const Pose&, const Shape&, const Pose&);

		// [A의 종류][B의 종류]. 종류 번호가 작은 쪽이 A인 칸만 채운다
		constexpr CollideFunction Functions[4][4] = {
			//            Sphere          Box               Capsule                 Hull
			/* Sphere  */ { CollideSpheres, CollideSphereBox, CollideSphereCapsule,   CollideSpherePolytope },
			/* Box     */ { nullptr,        CollideBoxes,     CollidePolytopeCapsule, CollidePolytopes },
			/* Capsule */ { nullptr,        nullptr,          CollideCapsules,        CollideCapsuleHull },
			/* Hull    */ { nullptr,        nullptr,          nullptr,                CollidePolytopes },
		};
	}

	Manifold Collide(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		LUCID_ASSERT(_a.type != ShapeType::Mesh && _b.type != ShapeType::Mesh);
		if (_a.type > _b.type)
		{
			return FlipManifold(Collide(_b, _poseB, _a, _poseA));
		}

		return Functions[static_cast<int>(_a.type)][static_cast<int>(_b.type)](_a, _poseA, _b, _poseB);
	}

	void CollideAll(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB,
		DreamTL::Array<Manifold>& _outManifolds, Float32 _sunkDepth)
	{
		_outManifolds.Clear();
		const bool isMeshA = _a.type == ShapeType::Mesh;
		const bool isMeshB = _b.type == ShapeType::Mesh;
		if (isMeshA && isMeshB)
		{
			return;
		}
		if (isMeshA)
		{
			CollideMesh(_a, _poseA, _b, _poseB, _sunkDepth, _outManifolds);
			return;
		}
		if (isMeshB)
		{
			CollideMesh(_b, _poseB, _a, _poseA, _sunkDepth, _outManifolds);
			for (Manifold& manifold : _outManifolds)
			{
				manifold = FlipManifold(manifold);
			}
			return;
		}
		const Manifold manifold = Collide(_a, _poseA, _b, _poseB);
		if (manifold.pointCount > 0)
		{
			_outManifolds.Add(manifold);
		}
	}

	Manifold TransformManifold(const Manifold& _manifold, const Pose& _pose)
	{
		Manifold result = _manifold;
		result.normal = Quaternion::RotateVector(_pose.orientation, _manifold.normal);
		for (UInt32 i = 0; i < _manifold.pointCount; ++i)
		{
			result.points[i].position = _pose.TransformPoint(_manifold.points[i].position);
		}
		return result;
	}

	Manifold FlipManifold(const Manifold& _manifold)
	{
		Manifold result = _manifold;
		result.normal = _manifold.normal * -1.0f;
		return result;
	}

	SegmentPair FindClosestOnSegments(const Vector3& _startA, const Vector3& _endA, const Vector3& _startB, const Vector3& _endB)
	{
		const auto clamp = [](Float32 _t) { return std::fmin(std::fmax(_t, 0.0f), 1.0f); };

		const Vector3 a = _endA - _startA;
		const Vector3 b = _endB - _startB;
		const Vector3 offset = _startB - _startA;
		const Float32 aa = Vector3::Dot(a, a);
		const Float32 bb = Vector3::Dot(b, b);
		const Float32 ab = Vector3::Dot(a, b);
		const Float32 ao = Vector3::Dot(a, offset);
		const Float32 bo = Vector3::Dot(b, offset);

		// 두 직선에서 가장 가까운 자리를 A 안으로 자르고, 거기서 가장 가까운 B의 자리를 찾는다
		// B를 벗어났으면 B의 끝에서 A의 자리를 다시 찾는다. 나란하면 어디든 같으므로 A의 시작점에서 출발한다
		const Float32 determinant = aa * bb - ab * ab;
		Float32 s = determinant > 1e-6f * aa * bb ? clamp((ao * bb - bo * ab) / determinant) : 0.0f;
		Float32 t = bb > 0.0f ? (ab * s - bo) / bb : 0.0f;
		if (t < 0.0f || t > 1.0f || bb == 0.0f)
		{
			t = clamp(t);
			s = aa > 0.0f ? clamp((ab * t + ao) / aa) : 0.0f;
		}
		return SegmentPair{ _startA + a * s, _startB + b * t };
	}
}
