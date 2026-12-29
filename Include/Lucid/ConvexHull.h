#pragma once
#include "DreamTL/Array.h"
#include "DreamTL/SharedPtr.h"

#include "Types.h"

namespace Lucid
{
	// 볼록 다면체. 아래 두 함수로만 만들고, 만든 뒤에는 바꾸지 않는다
	//
	// 모서리 하나를 방향이 반대인 두 개로 나눠서 저장한다. 양쪽 면이 하나씩 갖는다
	// twin으로 이웃 면을, next로 같은 면의 다음 모서리를 바로 찾는다
	struct ConvexHull
	{
		// 접촉점 번호에 면과 꼭짓점의 번호를 담기 위한 한계
		// 충돌 검사는 모서리 수의 곱에 비례하므로, 실제로는 면을 수십 개 아래로 두는 것이 좋다
		static constexpr int MaxFaces = 256;
		static constexpr int MaxFaceVertices = 32;
		static constexpr int MaxVertices = MaxFaces / 2 + 2;    // 면이 모두 삼각형이어도 MaxFaces를 넘지 않는다. BuildConvexHullFromPoints만 지킨다

		struct HalfEdge
		{
			UInt16 origin = 0;      // 시작하는 꼭짓점
			UInt16 twin = 0;        // 이웃 면에 있는 반대 방향 모서리
			UInt16 next = 0;
			UInt16 face = 0;
		};

		struct Face
		{
			Vector3 normal;         // 바깥쪽, 길이 1
			Float32 offset = 0.0f;  // 면 위의 점 p는 Dot(normal, p) == offset
			UInt16 firstEdge = 0;
		};

		DreamTL::Array<Vector3> vertices;
		DreamTL::Array<HalfEdge> edges;
		DreamTL::Array<Face> faces;
	};

	// 꼭짓점과, 면마다 꼭짓점 번호를 순서대로 적은 목록으로 만든다
	// 순서는 Cross(둘째 - 첫째, 셋째 - 첫째)가 바깥을 향하는 쪽이다
	//
	// 볼록하지 않거나, 구멍이 있거나, 납작하거나, 면이 평평하지 않거나, 안 쓰는 꼭짓점이 있거나,
	// 면이나 면의 꼭짓점이 한계보다 많으면 비어 있는 포인터를 돌려준다
	[[nodiscard]] DreamTL::SharedPtr<const ConvexHull> BuildConvexHull(
		const DreamTL::Array<Vector3>& _vertices, const DreamTL::Array<DreamTL::Array<UInt16>>& _faces);

	// 점들을 감싸는 가장 작은 볼록 다면체를 만든다. 메시의 꼭짓점을 그대로 넘기면 된다
	// 꼭짓점은 모두 _points에 있던 점이고, 한 평면에 놓인 삼각형들은 면 하나로 합친다
	//
	// 꼭짓점이 _maxVertices개로 모자라면 많이 튀어나온 점부터 쓴다. 남은 점은 다면체 밖으로 나온다
	// MaxVertices보다 크게 줘도 MaxVertices까지만 쓰고, 한 면의 꼭짓점이 MaxFaceVertices를 넘어도 줄인다
	// 줄이지 않았으면 모든 점이 다면체 안에 있거나, 크기의 1/1000도 안 되게 나와 있다
	//
	// 점들이 한 평면이나 한 직선에 놓여 있거나, 무한대나 NaN이 있으면 비어 있는 포인터를 돌려준다
	// 점들이 크기의 수백 배 넘게 원점에서 떨어져 있으면 Float32가 모자라 실패할 수 있다. 원점 근처로 옮겨서 만들 것
	[[nodiscard]] DreamTL::SharedPtr<const ConvexHull> BuildConvexHullFromPoints(
		const DreamTL::Array<Vector3>& _points, UInt32 _maxVertices = 32);
}
