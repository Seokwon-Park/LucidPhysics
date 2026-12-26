#pragma once
#include "Types.h"

namespace Lucid
{
	// 위치와 방향. 크기는 없다. 방향은 길이가 1이어야 한다
	struct Pose
	{
		Vector3 position;
		Quaternion orientation;

		// 이 자세를 기준으로 적은 값을 바깥 좌표로 바꾼다
		[[nodiscard]] Vector3 TransformPoint(const Vector3& _point) const
		{
			return position + Quaternion::RotateVector(orientation, _point);
		}

		[[nodiscard]] Pose TransformPose(const Pose& _pose) const
		{
			return Pose{ TransformPoint(_pose.position), orientation * _pose.orientation };
		}

		// 바깥 좌표로 적은 값을 이 자세를 기준으로 바꾼다
		[[nodiscard]] Vector3 InverseTransformPoint(const Vector3& _point) const
		{
			return Quaternion::RotateVector(orientation.Conjugate(), _point - position);
		}

		[[nodiscard]] Pose InverseTransformPose(const Pose& _pose) const
		{
			return Pose{ InverseTransformPoint(_pose.position), orientation.Conjugate() * _pose.orientation };
		}
	};
}
