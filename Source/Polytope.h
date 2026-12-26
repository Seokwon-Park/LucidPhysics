#pragma once
#include "Lucid/Shape.h"

namespace Lucid
{
	// 박스와 다면체를 같은 코드로 다루기 위한 것. 모양의 좌표를 쓴다
	// 다면체는 _shape의 것을 가리키기만 하므로 _shape보다 오래 두지 말 것
	class Polytope
	{
	public:
		explicit Polytope(const Shape& _shape);

		Polytope(const Polytope&) = delete;
		Polytope& operator=(const Polytope&) = delete;

		// _direction 쪽으로 가장 먼 꼭짓점의 번호
		[[nodiscard]] UInt32 FindSupport(const Vector3& _direction) const;

		// 그 꼭짓점에 닿은 면 중 _direction을 가장 똑바로 보는 면
		[[nodiscard]] UInt32 FindFaceAt(UInt32 _vertex, const Vector3& _direction) const;

		[[nodiscard]] const Vector3& GetStart(UInt32 _edge) const { return vertices[edges[_edge].origin]; }
		[[nodiscard]] const Vector3& GetEnd(UInt32 _edge) const { return vertices[edges[edges[_edge].next].origin]; }

	public:
		const Vector3* vertices = nullptr;
		const ConvexHull::HalfEdge* edges = nullptr;
		const ConvexHull::Face* faces = nullptr;
		UInt32 vertexCount = 0;
		UInt32 edgeCount = 0;
		UInt32 faceCount = 0;

	private:
		Vector3 boxVertices[8];
		ConvexHull::Face boxFaces[6];
	};
}
