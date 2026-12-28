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

	inline bool IsNear(const Matrix3x3& _a, const Matrix3x3& _b, Float32 _tolerance = 1e-4f)
	{
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				if (!IsNear(_a[row][column], _b[row][column], _tolerance))
					return false;
		return true;
	}

	// 오래 버티는지 보는 테스트는 재우지 않는다. 잠들면 흔들리던 것도 멈춰 버린다
	inline WorldDesc AlwaysAwake()
	{
		WorldDesc desc;
		desc.enableSleep = false;
		return desc;
	}

	// 어느 축과도 나란하지 않은 회전. 90도 회전은 곱하는 순서가 틀려도 맞는 답이 나올 수 있다
	inline Quaternion TiltedRotation()
	{
		return Quaternion::FromAxisAngle(Vector3(1.0f, 2.0f, 3.0f), 0.7f);
	}

	// 꼭짓점 번호의 비트 0, 1, 2가 X, Y, Z의 + 쪽인지를 나타낸다
	inline DreamTL::Array<DreamTL::Array<UInt16>> BoxFaces()
	{
		return { { 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 }, { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 } };
	}

	inline DreamTL::Array<Vector3> BoxVertices(const Vector3& _halfExtents, const Vector3& _center = Vector3())
	{
		DreamTL::Array<Vector3> vertices;
		for (int i = 0; i < 8; ++i)
		{
			const Vector3 sign((i & 1) ? 1.0f : -1.0f, (i & 2) ? 1.0f : -1.0f, (i & 4) ? 1.0f : -1.0f);
			vertices.Add(_center + sign * _halfExtents);
		}
		return vertices;
	}

	// 면이 셋인 옆면과 삼각형 밑면. 대칭이 아니고 원점에서 벗어나 있다
	inline DreamTL::SharedPtr<const ConvexHull> MakeTetrahedron()
	{
		return BuildConvexHull(
			{ Vector3(1.0f, 0.0f, 0.0f), Vector3(3.0f, 0.0f, 0.0f), Vector3(1.0f, 1.0f, 0.0f), Vector3(1.0f, 0.0f, 1.5f) },
			{ { 0, 2, 1 }, { 0, 1, 3 }, { 0, 3, 2 }, { 1, 2, 3 } });
	}
}
