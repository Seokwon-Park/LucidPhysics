#pragma once
#include "DreamTL/Array.h"
#include "DreamTL/SharedPtr.h"

#include "Types.h"

namespace Lucid
{
	// 삼각형을 이어 붙인 껍데기. 지형이나 건물처럼 오목해도 된다. BuildTriangleMesh로만 만들고, 만든 뒤에는 바꾸지 않는다
	class TriangleMesh;

	// _indices는 세 개씩 삼각형 하나다. 바깥에서 볼 때 시계 반대 방향으로 적는다
	//
	// 앞면만 막는다. 뒤에서 온 물체와 광선은 지나간다
	// 자리가 똑같은 꼭짓점은 하나로 합치고, 넓이가 없는 삼각형은 뺀다. 렌더링 메시를 그대로 넘겨도 된다
	// 변을 온전히 함께 쓰는 삼각형끼리만 이어진 것으로 본다. 변의 중간에 다른 삼각형의 꼭짓점이 닿아 있으면 그 틈에 걸릴 수 있다
	//
	// 번호가 세 개씩 떨어지지 않거나, 없는 꼭짓점을 가리키거나, 무한대나 NaN이 있거나, 남는 삼각형이 없으면 비어 있는 포인터를 돌려준다
	[[nodiscard]] DreamTL::SharedPtr<const TriangleMesh> BuildTriangleMesh(
		const DreamTL::Array<Vector3>& _vertices, const DreamTL::Array<UInt32>& _indices);
}
