#pragma once
#include "Lucid/Contact.h"
#include "Lucid/ConvexHull.h"

// 면끼리 닿은 접촉점을 만드는 데 함께 쓰는 것들. 박스와 다면체의 점 번호 규칙이 같다
namespace Lucid
{
	// 더 좋은 축으로 바꾸려면 이만큼은 나아야 한다
	// 거의 같은 두 축이 번갈아 뽑히면 접촉점이 통째로 바뀌어 쌓인 물체가 떤다
	inline constexpr Float32 AxisTolerance = 0.005f;

	// 기준면보다 조금 넓게 자른다. 같은 크기의 박스를 쌓으면 꼭짓점이 경계에 정확히 놓이는데,
	// 오차 때문에 잘렸다 안 잘렸다 하면 같은 점의 번호가 계속 바뀐다
	inline constexpr Float32 ClipTolerance = 0.001f;

	// 접촉점 번호의 맨 위 두 비트
	enum class FeatureKind : UInt32
	{
		FaceA,      // A의 면이 기준
		FaceB,
		Edge,
	};

	// 기준면과 상대 면의 번호. 아래 12비트는 ClipPoint::id 자리다
	[[nodiscard]] inline UInt32 PackFaceId(FeatureKind _kind, UInt32 _reference, UInt32 _incident)
	{
		return static_cast<UInt32>(_kind) << 30 | _reference << 20 | _incident << 12;
	}

	[[nodiscard]] inline UInt32 PackEdgeId(UInt32 _edgeA, UInt32 _edgeB)
	{
		return static_cast<UInt32>(FeatureKind::Edge) << 30 | _edgeA << 13 | _edgeB;
	}

	// 삼각형마다 번호가 달라지게 섞는다. 번호의 비트가 모자라 드물게 겹칠 수 있지만, 지난 충격량을 잘못 고를 뿐이다
	[[nodiscard]] inline UInt32 MixTriangle(UInt32 _id, UInt32 _triangle)
	{
		return (_id ^ (_triangle + 1) * 0x9E3779B1u) * 0x85EBCA77u;
	}

	// 메시의 삼각형 하나만 보고 고른 방향이 믿을 만한지. _shallowest는 이음매에 가린 방향까지 모두 보았을 때의 가장 얕은 것이다
	//
	// 그보다 훨씬 깊은 방향만 남았으면 옆의 삼각형에 닿으면서 이쪽 끝을 스친 것이다. 밀어내면 튀어 오르므로 옆에 맡긴다
	// 바닥의 이음매를 뾰족하게 누른 꼭짓점은 옆으로도 비슷하게 겹치므로 버려지지 않는다
	[[nodiscard]] inline bool IsBesideTriangle(Float32 _separation, Float32 _shallowest)
	{
		constexpr Float32 AllowedDepth = 0.005f;
		constexpr Float32 AllowedRatio = 4.0f;
		return _separation < -AllowedDepth && _separation < _shallowest * AllowedRatio;
	}

	struct ClipPoint
	{
		Vector3 position;
		UInt32 id = 0;          // 처음 꼭짓점은 (번호, 0), 잘라서 생긴 점은 (잘린 변, 자른 평면 + 1). 6비트씩
		UInt32 edge = 0;        // 다음 점으로 가는 변. 처음 변은 0부터, 자른 평면을 따라 생긴 변은 MaxFaceVertices부터
	};

	// 다각형의 꼭짓점 하나. _index는 면 안에서의 순서
	[[nodiscard]] inline ClipPoint MakeClipPoint(const Vector3& _position, UInt32 _index)
	{
		return ClipPoint{ _position, _index << 6, _index };
	}

	// 볼록한 다각형에서 Dot(p, _normal) <= _offset인 쪽만 _out에 쓰고 개수를 돌려준다
	// 꼭짓점이 많아야 하나 늘어나므로 _out에는 _count + 1개의 자리가 있어야 한다
	[[nodiscard]] int Clip(const ClipPoint* _points, int _count, const Vector3& _normal, Float32 _offset, UInt32 _plane, ClipPoint* _out);

	// 많아야 네 점만 골라 _manifold에 넣는다. _points는 볼록한 다각형을 따라 순서대로 있어야 한다
	void AddReduced(Manifold& _manifold, const ContactPoint* _points, int _count);
}
