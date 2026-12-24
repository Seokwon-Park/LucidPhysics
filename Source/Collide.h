#pragma once
#include "Lucid/Contact.h"
#include "Lucid/Shape.h"

namespace Lucid
{
	// 이만큼 떨어져 있어도 접촉점을 만든다. 닿을락 말락 하는 점이 매번 생겼다 사라지지 않게 한다
	inline constexpr Float32 ContactMargin = 0.02f;

	// 두 모양의 접촉점을 찾는다. 닿지 않으면 pointCount가 0이다
	// 지금은 구-구, 구-박스, 박스-박스만 안다. 나머지는 늘 0이다
	[[nodiscard]] Manifold Collide(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);

	[[nodiscard]] Manifold CollideBoxes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
}
