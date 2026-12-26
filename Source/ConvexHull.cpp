#include "Lucid/ConvexHull.h"

#include <cmath>
#include <limits>

namespace Lucid
{
	namespace
	{
		// 이 거리보다 가까우면 면 위에 있다고 본다. 다면체 크기에 비례한다
		Float32 GetTolerance(const DreamTL::Array<Vector3>& _vertices)
		{
			Vector3 min = _vertices[0];
			Vector3 max = _vertices[0];
			for (const Vector3& vertex : _vertices)
			{
				min = Vector3::Min(min, vertex);
				max = Vector3::Max(max, vertex);
			}
			return (max - min).Length() * 1e-4f;
		}

		// 면 하나를 추가한다. 번호가 잘못됐거나 면이 볼록한 다각형이 아니면 false
		bool AddFace(ConvexHull& _hull, const DreamTL::Array<UInt16>& _indices)
		{
			const auto count = _indices.Size();
			if (count < 3 || count > ConvexHull::MaxFaceVertices || _hull.edges.Size() + count > std::numeric_limits<UInt16>::max())
			{
				return false;
			}
			for (const UInt16 index : _indices)
			{
				if (index >= _hull.vertices.Size())
				{
					return false;
				}
			}

			const Vector3& first = _hull.vertices[_indices[0]];
			Vector3 areaNormal;
			Vector3 center;
			for (const UInt16 index : _indices)
			{
				center += _hull.vertices[index] / static_cast<Float32>(count);
			}
			for (decltype(_indices.Size()) i = 1; i + 1 < count; ++i)
			{
				areaNormal += Vector3::Cross(_hull.vertices[_indices[i]] - first, _hull.vertices[_indices[i + 1]] - first);
			}
			const Float32 length = areaNormal.Length();
			if (!(length > 0.0f))
			{
				return false;
			}

			ConvexHull::Face face;
			face.normal = areaNormal / length;
			face.offset = Vector3::Dot(face.normal, center);
			face.firstEdge = static_cast<UInt16>(_hull.edges.Size());

			for (decltype(_indices.Size()) i = 0; i < count; ++i)
			{
				const Vector3& a = _hull.vertices[_indices[i]];
				const Vector3& b = _hull.vertices[_indices[(i + 1) % count]];
				const Vector3& c = _hull.vertices[_indices[(i + 2) % count]];
				if (!(Vector3::Dot(Vector3::Cross(b - a, c - b), face.normal) > 0.0f))
				{
					return false;
				}

				ConvexHull::HalfEdge edge;
				edge.origin = _indices[i];
				edge.next = static_cast<UInt16>(face.firstEdge + (i + 1) % count);
				edge.face = static_cast<UInt16>(_hull.faces.Size());
				_hull.edges.Add(edge);
			}
			_hull.faces.Add(face);
			return true;
		}

		// 모서리마다 반대 방향 모서리가 정확히 하나씩 있어야 구멍 없이 닫힌 모양이다
		bool LinkTwins(ConvexHull& _hull)
		{
			for (auto& edge : _hull.edges)
			{
				const UInt16 end = _hull.edges[edge.next].origin;
				int twinCount = 0;
				for (decltype(_hull.edges.Size()) i = 0; i < _hull.edges.Size(); ++i)
				{
					const auto& other = _hull.edges[i];
					if (other.origin == end && _hull.edges[other.next].origin == edge.origin)
					{
						edge.twin = static_cast<UInt16>(i);
						++twinCount;
					}
				}
				if (twinCount != 1)
				{
					return false;
				}
			}
			return true;
		}

		// 모든 꼭짓점이 모든 면의 안쪽에 있으면 볼록하다
		// 면의 offset은 자기 꼭짓점들의 평균이다. 면이 휘어 있으면 평균보다 나온 꼭짓점이 있어서 여기서 걸린다
		bool IsConvex(const ConvexHull& _hull, Float32 _tolerance)
		{
			for (const auto& face : _hull.faces)
			{
				Float32 deepest = 0.0f;
				for (const Vector3& vertex : _hull.vertices)
				{
					const Float32 distance = Vector3::Dot(face.normal, vertex) - face.offset;
					if (!(distance <= _tolerance))
					{
						return false;
					}
					deepest = std::fmin(deepest, distance);
				}
				if (deepest > -_tolerance)
				{
					return false;       // 납작해서 부피가 없다
				}
			}
			return true;
		}
	}

	DreamTL::SharedPtr<const ConvexHull> BuildConvexHull(
		const DreamTL::Array<Vector3>& _vertices, const DreamTL::Array<DreamTL::Array<UInt16>>& _faces)
	{
		if (_vertices.Size() < 4 || _faces.Size() < 4 || _faces.Size() > ConvexHull::MaxFaces)
		{
			return nullptr;
		}

		auto hull = DreamTL::MakeShared<ConvexHull>();
		hull->vertices = _vertices;
		for (const auto& indices : _faces)
		{
			if (!AddFace(*hull, indices))
			{
				return nullptr;
			}
		}

		// 오일러 공식: 꼭짓점 - 모서리 + 면 = 2. 안 쓰는 꼭짓점이나 따로 떨어진 조각이 있으면 맞지 않는다
		if (hull->vertices.Size() + hull->faces.Size() != hull->edges.Size() / 2 + 2)
		{
			return nullptr;
		}
		if (!LinkTwins(*hull) || !IsConvex(*hull, GetTolerance(_vertices)))
		{
			return nullptr;
		}
		return hull;
	}
}
