#pragma once
#include "DreamSTL/Array.h"
#include "DreamSTL/SharedPtr.h"

#include "Types.h"

namespace Lucid
{
	// 볼록 다면체. BuildConvexHull로만 만들고, 만든 뒤에는 바꾸지 않는다
	//
	// 모서리 하나를 방향이 반대인 두 개로 나눠서 저장한다. 양쪽 면이 하나씩 갖는다
	// twin으로 이웃 면을, next로 같은 면의 다음 모서리를 바로 찾는다
	struct ConvexHull
	{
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

		DreamSTL::Array<Vector3> vertices;
		DreamSTL::Array<HalfEdge> edges;
		DreamSTL::Array<Face> faces;
	};

	// 꼭짓점과, 면마다 꼭짓점 번호를 순서대로 적은 목록으로 만든다
	// 순서는 Cross(둘째 - 첫째, 셋째 - 첫째)가 바깥을 향하는 쪽이다
	//
	// 볼록하지 않거나, 구멍이 있거나, 납작하거나, 면이 평평하지 않거나, 안 쓰는 꼭짓점이 있으면 비어 있는 포인터를 돌려준다
	// 점만 가지고 면을 찾아 주지는 않는다
	[[nodiscard]] DreamSTL::SharedPtr<const ConvexHull> BuildConvexHull(
		const DreamSTL::Array<Vector3>& _vertices, const DreamSTL::Array<DreamSTL::Array<UInt16>>& _faces);
}
