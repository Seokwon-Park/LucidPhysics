#pragma once
#include "Lucid/Contact.h"
#include "Lucid/Shape.h"

namespace Lucid
{
	// 이만큼 떨어져 있어도 접촉점을 만든다. 닿을락 말락 하는 점이 매번 생겼다 사라지지 않게 한다
	inline constexpr Float32 ContactMargin = 0.02f;

	// 두 모양의 접촉점을 찾는다. 닿지 않으면 pointCount가 0이다
	[[nodiscard]] Manifold Collide(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);

	// 아래는 모양의 종류가 정해진 것들이다. 이름의 순서대로 A와 B다. Polytope는 박스나 다면체
	[[nodiscard]] Manifold CollideBoxes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
	[[nodiscard]] Manifold CollidePolytopes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
	[[nodiscard]] Manifold CollideCapsules(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
	[[nodiscard]] Manifold CollideSphereCapsule(const Shape& _sphere, const Pose& _spherePose, const Shape& _capsule, const Pose& _capsulePose);
	[[nodiscard]] Manifold CollideSpherePolytope(const Shape& _sphere, const Pose& _spherePose, const Shape& _shape, const Pose& _pose);
	[[nodiscard]] Manifold CollidePolytopeCapsule(const Shape& _shape, const Pose& _pose, const Shape& _capsule, const Pose& _capsulePose);
	[[nodiscard]] Manifold CollideCapsuleHull(const Shape& _capsule, const Pose& _capsulePose, const Shape& _hull, const Pose& _hullPose);

	// _pose의 좌표로 적은 접촉점을 바깥 좌표로 바꾼다
	[[nodiscard]] Manifold TransformManifold(const Manifold& _manifold, const Pose& _pose);

	// A와 B를 바꾼다
	[[nodiscard]] Manifold FlipManifold(const Manifold& _manifold);

	struct SegmentPair
	{
		Vector3 pointA;
		Vector3 pointB;
	};

	// 두 선분에서 서로 가장 가까운 자리. 길이가 0이어도 된다
	[[nodiscard]] SegmentPair FindClosestOnSegments(
		const Vector3& _startA, const Vector3& _endA, const Vector3& _startB, const Vector3& _endB);
}
