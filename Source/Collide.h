#pragma once
#include "Lucid/Contact.h"
#include "Lucid/Shape.h"
#include "TriangleMesh.h"

namespace Lucid
{
	class Polytope;

	// 이만큼 떨어져 있어도 접촉점을 만든다. 닿을락 말락 하는 점이 매번 생겼다 사라지지 않게 한다
	inline constexpr Float32 ContactMargin = 0.02f;

	// 두 모양이 닿은 자리를 모두 _outManifolds에 담는다. 메시가 아니면 많아야 하나다
	// 메시는 바닥과 벽에 함께 닿을 수 있어서 방향마다 하나씩 나온다. 메시끼리는 부딪히지 않는다
	//
	// 메시에 닿은 모양의 가운데가 면 뒤로 _sunkDepth보다 넘어가면 뒤에서 온 것으로 보고 밀지 않는다
	// 이미 닿아 있던 것이면 조금 넉넉히 준다. 무거운 것에 눌려 파묻혔을 때 놓치면 그대로 빠진다
	void CollideAll(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB,
		DreamTL::Array<Manifold>& _outManifolds, Float32 _sunkDepth = 0.0f);

	// 볼록한 두 모양의 접촉점을 찾는다. 닿지 않으면 pointCount가 0이다
	[[nodiscard]] Manifold Collide(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);

	// 아래는 모양의 종류가 정해진 것들이다. 이름의 순서대로 A와 B다. Polytope는 박스나 다면체
	[[nodiscard]] Manifold CollideBoxes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
	[[nodiscard]] Manifold CollidePolytopes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
	[[nodiscard]] Manifold CollideCapsules(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB);
	[[nodiscard]] Manifold CollideSphereCapsule(const Shape& _sphere, const Pose& _spherePose, const Shape& _capsule, const Pose& _capsulePose);
	[[nodiscard]] Manifold CollideSpherePolytope(const Shape& _sphere, const Pose& _spherePose, const Shape& _shape, const Pose& _pose);
	[[nodiscard]] Manifold CollidePolytopeCapsule(const Shape& _shape, const Pose& _pose, const Shape& _capsule, const Pose& _capsulePose);
	[[nodiscard]] Manifold CollideCapsuleHull(const Shape& _capsule, const Pose& _capsulePose, const Shape& _hull, const Pose& _hullPose);

	// 삼각형 하나와의 접촉점. 메시의 좌표를 쓰고 법선은 삼각형에서 나간다
	// 옆의 삼각형에 닿으면서 끝만 스친 것 같으면 _outIsBeside가 true다. 다른 삼각형과 닿았으면 버려야 한다
	[[nodiscard]] Manifold CollideTriangleRound(const MeshTriangle& _triangle, const Shape& _round, const Pose& _roundPose, bool& _outIsBeside);
	[[nodiscard]] Manifold CollideTrianglePolytope(const MeshTriangle& _triangle, const Polytope& _other, const Pose& _pose, bool& _outIsBeside);

	// 메시와 닿은 자리들을 뒤에 더한다. 법선은 메시에서 나간다
	void CollideMesh(const Shape& _mesh, const Pose& _meshPose, const Shape& _shape, const Pose& _pose,
		Float32 _sunkDepth, DreamTL::Array<Manifold>& _outManifolds);

	// 모양의 가운데쯤. 삼각형의 앞에 있는지 볼 때 쓴다. 모양의 좌표다
	[[nodiscard]] Vector3 GetMiddle(const Shape& _shape);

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
