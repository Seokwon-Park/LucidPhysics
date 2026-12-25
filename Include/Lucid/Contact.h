#pragma once
#include "Types.h"

namespace Lucid
{
	struct ContactPoint
	{
		Vector3 position;               // 월드 좌표. 두 표면의 가운데
		Float32 separation = 0.0f;      // 두 표면 사이의 거리. 음수면 그만큼 파고들었다
		UInt32 featureId = 0;           // 어느 꼭짓점이나 모서리에서 생긴 점인지. 조금 움직여도 같은 점이면 같다

		// 지난 Step에서 B를 민 충격량. A는 반대로 밀렸다
		Float32 normalImpulse = 0.0f;
		Vector3 frictionImpulse;

		Vector3 startImpulse;           // 다음 Step을 풀 때 시작할 값. LucidPhysics가 쓴다
	};

	// 두 모양이 닿은 자리. 면끼리 닿으면 점 하나로는 흔들리므로 네 개까지 둔다
	struct Manifold
	{
		static constexpr UInt32 MaxPoints = 4;

		Vector3 normal;                 // A에서 B로, 길이 1
		ContactPoint points[MaxPoints];
		UInt32 pointCount = 0;
	};

	struct Contact
	{
		ShapeId shapeA;
		ShapeId shapeB;
		Manifold manifold;
	};
}
