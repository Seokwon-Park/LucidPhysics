#pragma once
#include "Lucid/Shape.h"

namespace Lucid
{
	struct GjkResult
	{
		Float32 distance = 0.0f;        // 0이면 겹쳤고, 두 점은 뜻이 없다
		Vector3 pointA;                 // 서로 가장 가까운 자리. A의 좌표
		Vector3 pointB;
	};

	// 볼록한 두 뼈대 사이의 거리. 반지름은 부르는 쪽이 뺀다 (Shape.h)
	// _bInA는 A의 좌표로 적은 B의 자세
	[[nodiscard]] GjkResult GjkDistance(const Shape& _a, const Shape& _b, const Pose& _bInA);

	// 반지름까지 셈해서 닿거나 겹쳤는지. 메시는 껍데기에 닿은 것만 본다. 어느 쪽에서 닿았는지는 가리지 않는다
	[[nodiscard]] bool AreOverlapping(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
}
