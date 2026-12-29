#pragma once
#include "Lucid/Shape.h"
#include "RigidBody.h"

namespace Lucid
{
	// 바디가 지나온 길. 질량중심은 곧게 가고 방향은 일정하게 돈다. 시간은 0에서 1까지다
	struct Sweep
	{
		Vector3 localCenter;
		Vector3 startCenter;
		Vector3 displacement;
		Quaternion startOrientation;
		Vector3 turn;                   // 회전축 × 각도

		[[nodiscard]] Pose GetPose(Float32 _time) const;        // 바디 원점의 자세
	};

	// 이번 Step에 지나온 길
	[[nodiscard]] Sweep MakeSweep(const RigidBody& _body);

	struct MovingShape
	{
		const Shape& shape;
		Pose localPose;
		const Sweep& sweep;
	};

	struct Impact
	{
		bool isHit = false;
		Float32 time = 1.0f;
		Vector3 normal;                 // A에서 B로. 처음부터 깊이 겹쳐 있었으면 0
		Vector3 point;                  // B의 표면
	};

	// 볼록한 두 모양이 _gap만큼 가까워지는 첫 순간
	[[nodiscard]] Impact FindImpact(const MovingShape& _a, const MovingShape& _b, Float32 _gap);

	// 모양 안쪽의 더 작은 모양. 메시는 속이 없어서 비어 있다
	// 이것까지 닿으면 건너뛸 수 있을 만큼 깊이 들어간 것이다
	struct InnerShape
	{
		Shape shape;
		Pose localPose;                 // 원래 모양의 좌표
		Float32 depth = 0.0f;           // 원래 표면에서 적어도 이만큼 안쪽이다
	};

	[[nodiscard]] InnerShape MakeInnerShape(const Shape& _shape);

	// _center에서 가장 먼 점까지의 거리. _center와 _pose는 같은 좌표다
	[[nodiscard]] Float32 GetFarthestDistance(const Shape& _shape, const Pose& _pose, const Vector3& _center);
}
