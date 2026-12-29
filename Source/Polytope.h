#pragma once
#include "Lucid/Shape.h"
#include "TriangleMesh.h"

namespace Lucid
{
	// 박스와 다면체, 메시의 삼각형을 같은 코드로 다루기 위한 것. 모양의 좌표를 쓴다
	// 다면체와 삼각형은 받은 것을 가리키기만 하므로 그보다 오래 두지 말 것
	class Polytope
	{
	public:
		explicit Polytope(const Shape& _shape);

		// 앞면만 있는 다면체로 본다 (faceCount가 1). 변 너머의 면은 법선만 있어서 모서리의 방향을 따질 때 쓰인다
		explicit Polytope(const MeshTriangle& _triangle);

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
		ConvexHull::Face ownFaces[6];       // 박스와 삼각형
	};
}
