#include "Polytope.h"

#include <array>
#include <limits>

namespace Lucid
{
	namespace
	{
		// 꼭짓점 번호의 비트 0, 1, 2가 X, Y, Z의 + 쪽인지를 나타낸다. 면은 +X, -X, +Y, -Y, +Z, -Z
		constexpr UInt16 BoxFaceVertices[6][4] = {
			{ 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 }, { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 } };

		constexpr std::array<ConvexHull::HalfEdge, 24> MakeBoxEdges()
		{
			std::array<ConvexHull::HalfEdge, 24> result{};
			for (UInt16 i = 0; i < 24; ++i)
			{
				const UInt16 face = i / 4;
				const UInt16 start = BoxFaceVertices[face][i % 4];
				const UInt16 end = BoxFaceVertices[face][(i + 1) % 4];
				result[i].origin = start;
				result[i].next = static_cast<UInt16>(face * 4 + (i + 1) % 4);
				result[i].face = face;
				for (UInt16 j = 0; j < 24; ++j)
				{
					if (BoxFaceVertices[j / 4][j % 4] == end && BoxFaceVertices[j / 4][(j + 1) % 4] == start)
					{
						result[i].twin = j;
					}
				}
			}
			return result;
		}

		constexpr std::array<ConvexHull::HalfEdge, 24> BoxEdges = MakeBoxEdges();

		// 앞의 셋이 앞면의 변이고 뒤의 셋은 그 반대 방향이다. i번째 변의 반대쪽 면은 i + 1번이다
		constexpr ConvexHull::HalfEdge TriangleEdges[6] = {
			{ .origin = 0, .twin = 3, .next = 1, .face = 0 }, { .origin = 1, .twin = 4, .next = 2, .face = 0 },
			{ .origin = 2, .twin = 5, .next = 0, .face = 0 }, { .origin = 1, .twin = 0, .next = 5, .face = 1 },
			{ .origin = 2, .twin = 1, .next = 3, .face = 2 }, { .origin = 0, .twin = 2, .next = 4, .face = 3 } };
	}

	Polytope::Polytope(const Shape& _shape)
	{
		if (_shape.type == ShapeType::Hull)
		{
			const ConvexHull& hull = *_shape.hull;
			vertices = hull.vertices.Data();
			edges = hull.edges.Data();
			faces = hull.faces.Data();
			vertexCount = static_cast<UInt32>(hull.vertices.Size());
			edgeCount = static_cast<UInt32>(hull.edges.Size());
			faceCount = static_cast<UInt32>(hull.faces.Size());
			return;
		}

		LUCID_ASSERT(_shape.type == ShapeType::Box);
		const Vector3& half = _shape.halfExtents;
		for (int i = 0; i < 8; ++i)
		{
			boxVertices[i] = Vector3((i & 1) ? half.x : -half.x, (i & 2) ? half.y : -half.y, (i & 4) ? half.z : -half.z);
		}
		for (int i = 0; i < 6; ++i)
		{
			ownFaces[i].normal[i / 2] = i % 2 == 0 ? 1.0f : -1.0f;
			ownFaces[i].offset = half[i / 2];
			ownFaces[i].firstEdge = static_cast<UInt16>(i * 4);
		}
		vertices = boxVertices;
		edges = BoxEdges.data();
		faces = ownFaces;
		vertexCount = 8;
		edgeCount = 24;
		faceCount = 6;
	}

	Polytope::Polytope(const MeshTriangle& _triangle)
	{
		// 어느 면을 골라도 앞면의 테두리를 돌게 firstEdge는 모두 0으로 둔다
		ownFaces[0].normal = _triangle.normal;
		ownFaces[0].offset = Vector3::Dot(_triangle.normal, _triangle.corners[0]);
		for (int i = 0; i < 3; ++i)
		{
			ownFaces[i + 1].normal = _triangle.sideNormals[i];
			ownFaces[i + 1].offset = Vector3::Dot(_triangle.sideNormals[i], _triangle.corners[i]);
		}
		vertices = _triangle.corners;
		edges = TriangleEdges;
		faces = ownFaces;
		vertexCount = 3;
		edgeCount = 6;
		faceCount = 1;
	}

	UInt32 Polytope::FindSupport(const Vector3& _direction) const
	{
		UInt32 best = 0;
		Float32 bestDistance = Vector3::Dot(vertices[0], _direction);
		for (UInt32 i = 1; i < vertexCount; ++i)
		{
			const Float32 distance = Vector3::Dot(vertices[i], _direction);
			if (distance > bestDistance)
			{
				best = i;
				bestDistance = distance;
			}
		}
		return best;
	}

	UInt32 Polytope::FindFaceAt(UInt32 _vertex, const Vector3& _direction) const
	{
		UInt32 best = 0;
		Float32 bestAlignment = -std::numeric_limits<Float32>::max();
		for (UInt32 i = 0; i < edgeCount; ++i)
		{
			const Float32 alignment = Vector3::Dot(faces[edges[i].face].normal, _direction);
			if (edges[i].origin == _vertex && alignment > bestAlignment)
			{
				best = edges[i].face;
				bestAlignment = alignment;
			}
		}
		return best;
	}
}
