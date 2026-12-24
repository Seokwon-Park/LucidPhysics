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
			//            Sphere          Box               Capsule  Hull
			/* Sphere  */ { CollideSpheres, CollideSphereBox, nullptr, nullptr },
			/* Box     */ { nullptr,        CollideBoxes,     nullptr, nullptr },
			/* Capsule */ { nullptr,        nullptr,          nullptr, nullptr },
			/* Hull    */ { nullptr,        nullptr,          nullptr, nullptr },
		};
	}

	Manifold Collide(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		if (_a.type > _b.type)
		{
			Manifold result = Collide(_b, _poseB, _a, _poseA);
			result.normal = result.normal * -1.0f;
			return result;
		}

		const CollideFunction function = Functions[static_cast<int>(_a.type)][static_cast<int>(_b.type)];
		return function != nullptr ? function(_a, _poseA, _b, _poseB) : Manifold{};
	}
}
