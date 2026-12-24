#pragma once
#include "Matrix3.h"
#include "Pose.h"

namespace Lucid
{
	struct MassData
	{
		Float32 mass = 0.0f;        // 킬로그램
		Vector3 localCenter;        // 바디 원점에서 본 질량중심
		Matrix3 inertia;            // 질량중심 기준, 바디 좌표. 영행렬이면 힘을 받아도 돌지 않는다
	};

	// _pose에 놓인 모양의 질량을 바디 좌표로 바꾼다
	[[nodiscard]] MassData TransformMass(const MassData& _massData, const Pose& _pose);

	// 같은 좌표로 적은 두 질량을 하나로 합친다
	[[nodiscard]] MassData CombineMass(const MassData& _a, const MassData& _b);
}
