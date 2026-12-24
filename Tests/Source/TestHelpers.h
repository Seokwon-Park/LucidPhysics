#pragma once
#include <cmath>

#include "Lucid/Lucid.h"

namespace Lucid::Test
{
	inline bool IsNear(Float32 _a, Float32 _b, Float32 _tolerance = 1e-4f)
	{
		return std::abs(_a - _b) <= _tolerance;     // NaN이면 false
	}

	inline bool IsNear(const Vector3& _a, const Vector3& _b, Float32 _tolerance = 1e-4f)
	{
		return IsNear(_a.x, _b.x, _tolerance) && IsNear(_a.y, _b.y, _tolerance) && IsNear(_a.z, _b.z, _tolerance);
	}

	inline bool IsNear(const Matrix3& _a, const Matrix3& _b, Float32 _tolerance = 1e-4f)
	{
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				if (!IsNear(_a.m[row][column], _b.m[row][column], _tolerance))
					return false;
		return true;
	}

	// 어느 축과도 나란하지 않은 회전. 90도 회전은 곱하는 순서가 틀려도 맞는 답이 나올 수 있다
	inline Quaternion TiltedRotation()
	{
		return Quaternion::FromAxisAngle(Vector3(1.0f, 2.0f, 3.0f), 0.7f);
	}
}
