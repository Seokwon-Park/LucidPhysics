#include "TriangleMesh.h"

#include <cmath>

#include "DreamTL/Algorithm.h"

namespace Lucid
{
	namespace
	{
		// 두 면이 이만큼 꺾이지 않았으면 평평하게 이어진 것으로 본다. sin 값, 약 1도
		constexpr Float32 DirectionTolerance = 0.02f;

		// 방향이 이웃에 가렸는지 볼 때 봐주는 정도. 계산 오차만 봐준다
		constexpr Float32 ExactTolerance = 0.001f;

		// 방향이 법선과 이만큼 나란하면 면을 똑바로 민 것이다. cos 값, 약 1도
		constexpr Float32 NormalAlignment = 0.99985f;

		struct Edge
		{
			UInt32 low = 0;             // 꼭짓점 번호가 작은 쪽
			UInt32 high = 0;
			UInt32 triangle = 0;
			UInt32 side = 0;            // 삼각형의 몇 번째 변인지
		};

		// 자리가 같은 꼭짓점들을 하나로 합친다. 돌려준 배열은 원래 번호를 새 번호로 바꾼다
		DreamTL::Array<UInt32> WeldVertices(const DreamTL::Array<Vector3>& _vertices, DreamTL::Array<Vector3>& _outVertices)
		{
			DreamTL::Array<UInt32> order;
			order.Reserve(_vertices.Size());
			for (UInt32 i = 0; i < _vertices.Size(); ++i)
			{
				order.Add(i);
			}
			DreamTL::Sort(order.begin(), order.end(), [&](UInt32 _a, UInt32 _b)
			{
				const Vector3& a = _vertices[_a];
				const Vector3& b = _vertices[_b];
				return a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z != b.z ? a.z < b.z : _a < _b;
			});

			DreamTL::Array<UInt32> remap(_vertices.Size(), 0u);
			for (UInt32 i = 0; i < order.Size(); ++i)
			{
				const Vector3& vertex = _vertices[order[i]];
				if (_outVertices.IsEmpty() || _outVertices.Last() != vertex)
				{
					_outVertices.Add(vertex);
				}
				remap[order[i]] = static_cast<UInt32>(_outVertices.Size()) - 1;
			}
			return remap;
		}

		// 같은 변을 쓰는 것끼리 나란히 놓인다
		DreamTL::Array<Edge> CollectEdges(const TriangleMesh& _mesh)
		{
			DreamTL::Array<Edge> edges;
			edges.Reserve(_mesh.triangles.Size() * 3);
			for (UInt32 i = 0; i < _mesh.triangles.Size(); ++i)
			{
				for (UInt32 side = 0; side < 3; ++side)
				{
					const UInt32 start = _mesh.triangles[i].vertices[side];
					const UInt32 end = _mesh.triangles[i].vertices[(side + 1) % 3];
					edges.Add(start < end ? Edge{ start, end, i, side } : Edge{ end, start, i, side });
				}
			}
			DreamTL::Sort(edges.begin(), edges.end(), [](const Edge& _a, const Edge& _b)
			{
				return _a.low != _b.low ? _a.low < _b.low : _a.high != _b.high ? _a.high < _b.high : _a.triangle < _b.triangle;
			});
			return edges;
		}

		void Connect(TriangleMesh& _mesh)
		{
			const DreamTL::Array<Edge> edges = CollectEdges(_mesh);
			_mesh.linkStarts.Resize(_mesh.vertices.Size() + 1, 0u);
			DreamTL::Array<Edge> uniqueEdges;
			for (UInt32 i = 0; i < edges.Size();)
			{
				UInt32 end = i + 1;
				while (end < edges.Size() && edges[end].low == edges[i].low && edges[end].high == edges[i].high)
				{
					++end;
				}

				// 앞면이 이어지려면 두 삼각형이 변을 서로 반대로 지나가야 한다
				const Edge& a = edges[i];
				const Edge& b = edges[end - 1];
				if (end - i == 2 && _mesh.triangles[a.triangle].vertices[a.side] != _mesh.triangles[b.triangle].vertices[b.side])
				{
					_mesh.triangles[a.triangle].neighbors[a.side] = b.triangle;
					_mesh.triangles[b.triangle].neighbors[b.side] = a.triangle;
				}
				uniqueEdges.Add(a);
				++_mesh.linkStarts[a.low];
				++_mesh.linkStarts[a.high];
				i = end;
			}

			// 개수를 끝나는 자리로 바꾼 다음, 뒤에서부터 채우면 시작하는 자리가 된다
			for (UInt32 i = 1; i < _mesh.linkStarts.Size(); ++i)
			{
				_mesh.linkStarts[i] += _mesh.linkStarts[i - 1];
			}
			_mesh.links.Resize(uniqueEdges.Size() * 2, 0u);
			for (const Edge& edge : uniqueEdges)
			{
				_mesh.links[--_mesh.linkStarts[edge.low]] = edge.high;
				_mesh.links[--_mesh.linkStarts[edge.high]] = edge.low;
			}
		}
	}

	DreamTL::SharedPtr<const TriangleMesh> BuildTriangleMesh(const DreamTL::Array<Vector3>& _vertices, const DreamTL::Array<UInt32>& _indices)
	{
		if (_indices.IsEmpty() || _indices.Size() % 3 != 0)
		{
			return nullptr;
		}
		for (const Vector3& vertex : _vertices)
		{
			if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z))
			{
				return nullptr;
			}
		}
		for (const UInt32 index : _indices)
		{
			if (index >= _vertices.Size())
			{
				return nullptr;
			}
		}

		auto mesh = DreamTL::MakeShared<TriangleMesh>();
		const DreamTL::Array<UInt32> remap = WeldVertices(_vertices, mesh->vertices);
		mesh->triangles.Reserve(_indices.Size() / 3);
		for (UInt32 i = 0; i < _indices.Size(); i += 3)
		{
			TriangleMesh::Triangle triangle;
			for (UInt32 k = 0; k < 3; ++k)
			{
				triangle.vertices[k] = remap[_indices[i + k]];
			}

			// 세 점이 한 직선에 놓였으면 방향이 없다. 길이가 다른 메시에서도 같게 보도록 변의 길이와 견준다
			const Vector3 a = mesh->vertices[triangle.vertices[1]] - mesh->vertices[triangle.vertices[0]];
			const Vector3 b = mesh->vertices[triangle.vertices[2]] - mesh->vertices[triangle.vertices[0]];
			const Vector3 cross = Vector3::Cross(a, b);
			const Float32 area = cross.Length();
			if (!(area > 1e-6f * std::fmax(Vector3::Dot(a, a), Vector3::Dot(b, b))) || !std::isfinite(area))
			{
				continue;
			}
			triangle.normal = cross / area;
			mesh->triangles.Add(triangle);
		}
		if (mesh->triangles.IsEmpty())
		{
			return nullptr;
		}

		Connect(*mesh);
		for (UInt32 i = 0; i < mesh->triangles.Size(); ++i)
		{
			const UInt32* corners = mesh->triangles[i].vertices;
			AABB box{ mesh->vertices[corners[0]], mesh->vertices[corners[0]] };
			for (int k = 1; k < 3; ++k)
			{
				box.min = Vector3::Min(box.min, mesh->vertices[corners[k]]);
				box.max = Vector3::Max(box.max, mesh->vertices[corners[k]]);
			}
			mesh->bounds = i == 0 ? box : Combine(mesh->bounds, box);
			(void)mesh->tree.Add(box, i);
		}
		return mesh;
	}

	MeshTriangle::MeshTriangle(const TriangleMesh& _mesh, UInt32 _index)
		: mesh(_mesh), index(_index), normal(_mesh.triangles[_index].normal)
	{
		const TriangleMesh::Triangle& triangle = _mesh.triangles[_index];
		for (int i = 0; i < 3; ++i)
		{
			corners[i] = _mesh.vertices[triangle.vertices[i]];
		}
		for (int i = 0; i < 3; ++i)
		{
			const Vector3 edge = (corners[(i + 1) % 3] - corners[i]).Normalized();
			sideNormals[i] = Vector3::Cross(edge, normal);
			if (triangle.neighbors[i] != TriangleMesh::None)
			{
				// 종이를 접은 것처럼 맞붙어 있으면 볼록한지 알 수 없다. 이웃이 없는 것처럼 본다
				const Vector3& neighbor = _mesh.triangles[triangle.neighbors[i]].normal;
				const Float32 turn = Vector3::Dot(Vector3::Cross(normal, neighbor), edge);
				if (turn > DirectionTolerance)
				{
					sideNormals[i] = neighbor;
				}
				else if (turn < -DirectionTolerance || Vector3::Dot(normal, neighbor) > 0.0f)
				{
					sideNormals[i] = normal;
				}
			}
		}
	}

	bool MeshTriangle::IsEdgeExposed(int _edge, const Vector3& _direction, Float32 _tolerance) const
	{
		const UInt32 neighborIndex = mesh.triangles[index].neighbors[_edge];
		if (neighborIndex == TriangleMesh::None)
		{
			return Vector3::Dot(_direction, normal) >= -DirectionTolerance;
		}

		// 이웃의 면을 따라 변에서 멀어지는 쪽. 이쪽으로 기울었으면 변보다 이웃의 면이 먼저 닿는다
		const Vector3 edge = (corners[(_edge + 1) % 3] - corners[_edge]).Normalized();
		const Vector3 across = Vector3::Cross(edge, mesh.triangles[neighborIndex].normal);
		return Vector3::Dot(_direction, across) <= _tolerance;
	}

	bool MeshTriangle::IsCornerFacing(int _corner, const Vector3& _direction) const
	{
		// 이웃을 따라 한 바퀴 돈다. 끊긴 곳이 있으면 반대쪽으로도 간다
		const UInt32 vertex = mesh.triangles[index].vertices[_corner];
		for (const bool isForward : { true, false })
		{
			UInt32 current = index;
			do
			{
				const TriangleMesh::Triangle& triangle = mesh.triangles[current];
				if (Vector3::Dot(_direction, triangle.normal) >= -DirectionTolerance)
				{
					return true;
				}
				const int corner = triangle.vertices[0] == vertex ? 0 : triangle.vertices[1] == vertex ? 1 : 2;
				current = triangle.neighbors[isForward ? corner : (corner + 2) % 3];
			} while (current != index && current != TriangleMesh::None);
			if (current == index)
			{
				return false;
			}
		}
		return false;
	}

	bool MeshTriangle::IsCornerExposed(int _corner, const Vector3& _direction, Float32 _tolerance) const
	{
		if (!IsCornerFacing(_corner, _direction))
		{
			return false;
		}
		const UInt32 vertex = mesh.triangles[index].vertices[_corner];
		for (UInt32 i = mesh.linkStarts[vertex]; i < mesh.linkStarts[vertex + 1]; ++i)
		{
			const Vector3 link = mesh.vertices[mesh.links[i]] - corners[_corner];
			if (Vector3::Dot(_direction, link) > _tolerance * link.Length())
			{
				return false;
			}
		}
		return true;
	}

	bool MeshTriangle::IsExposed(const Vector3& _point, const Vector3& _direction) const
	{
		bool isNear[3] = {};
		int nearCount = 0;
		int nearEdge = 0;
		for (int i = 0; i < 3; ++i)
		{
			const Vector3 inward = Vector3::Cross(normal, (corners[(i + 1) % 3] - corners[i]).Normalized());
			const Float32 height = Vector3::Dot(inward, corners[(i + 2) % 3] - corners[i]);
			isNear[i] = Vector3::Dot(inward, _point - corners[i]) <= height * 1e-3f + 1e-4f;
			if (isNear[i])
			{
				++nearCount;
				nearEdge = i;
			}
		}
		if (nearCount == 0)
		{
			return Vector3::Dot(_direction, normal) >= NormalAlignment;
		}
		if (nearCount == 1)
		{
			return IsEdgeExposed(nearEdge, _direction, ExactTolerance);
		}

		// 두 변에 가까우면 그 사이의 꼭짓점이다
		return IsCornerExposed(isNear[0] && isNear[1] ? 1 : isNear[1] && isNear[2] ? 2 : 0, _direction, ExactTolerance);
	}

	bool MeshTriangle::IsExposedAlong(const Vector3& _direction) const
	{
		if (Vector3::Dot(_direction, normal) >= NormalAlignment)
		{
			return false;
		}

		int best = 0;
		for (int i = 1; i < 3; ++i)
		{
			best = Vector3::Dot(_direction, corners[i] - corners[best]) > 0.0f ? i : best;
		}
		for (const int start : { best, (best + 2) % 3 })
		{
			const Vector3 edge = corners[(start + 1) % 3] - corners[start];
			if (std::abs(Vector3::Dot(_direction, edge)) <= ExactTolerance * edge.Length())
			{
				return IsEdgeExposed(start, _direction, ExactTolerance);
			}
		}
		return IsCornerExposed(best, _direction, ExactTolerance);
	}

	// 꼭짓점, 변, 면 중 어느 쪽이 가까운지 차례로 본다 (Ericson, Real-Time Collision Detection 5.1.5)
	Vector3 MeshTriangle::FindClosest(const Vector3& _point) const
	{
		const Vector3 ab = corners[1] - corners[0];
		const Vector3 ac = corners[2] - corners[0];
		const Vector3 ap = _point - corners[0];
		const Float32 d1 = Vector3::Dot(ab, ap);
		const Float32 d2 = Vector3::Dot(ac, ap);
		if (d1 <= 0.0f && d2 <= 0.0f)
		{
			return corners[0];
		}

		const Vector3 bp = _point - corners[1];
		const Float32 d3 = Vector3::Dot(ab, bp);
		const Float32 d4 = Vector3::Dot(ac, bp);
		if (d3 >= 0.0f && d4 <= d3)
		{
			return corners[1];
		}
		const Float32 vc = d1 * d4 - d3 * d2;
		if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
		{
			return corners[0] + ab * (d1 / (d1 - d3));
		}

		const Vector3 cp = _point - corners[2];
		const Float32 d5 = Vector3::Dot(ab, cp);
		const Float32 d6 = Vector3::Dot(ac, cp);
		if (d6 >= 0.0f && d5 <= d6)
		{
			return corners[2];
		}
		const Float32 vb = d5 * d2 - d1 * d6;
		if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
		{
			return corners[0] + ac * (d2 / (d2 - d6));
		}
		const Float32 va = d3 * d6 - d5 * d4;
		if (va <= 0.0f && d4 >= d3 && d5 >= d6)
		{
			return corners[1] + (corners[2] - corners[1]) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
		}
		return _point - normal * GetHeight(_point);
	}

	TriangleShape::TriangleShape()
		: hull(DreamTL::MakeShared<ConvexHull>())
	{
		hull->vertices.Resize(3);
		shape = Shape::MakeHull(hull);
	}

	const Shape& TriangleShape::Set(const MeshTriangle& _triangle)
	{
		for (int i = 0; i < 3; ++i)
		{
			hull->vertices[i] = _triangle.corners[i];
		}
		return shape;
	}
}
