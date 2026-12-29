#pragma once
#include "Lucid/Shape.h"

namespace Lucid
{
	struct RaySurface
	{
		Float32 distance = 0.0f;
		Vector3 normal;                 // 바깥쪽, 길이 1
	};

	// 광선이 모양의 표면으로 처음 들어가는 자리. 모양의 좌표를 쓰고, _direction의 길이는 1이어야 한다
	// 모양 안에서 시작하거나 _maxDistance 안에 없으면 false
	// 메시는 앞면만 맞는다
	[[nodiscard]] bool RayCastShape(
		const Shape& _shape, const Vector3& _origin, const Vector3& _direction, Float32 _maxDistance, RaySurface& _outSurface);
}
