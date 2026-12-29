#pragma once
#include "AABBTree.h"
#include "Lucid/Shape.h"
#include "Lucid/TriangleMesh.h"

namespace Lucid
{
	class TriangleMesh
	{
	public:
		static constexpr UInt32 None = 0xFFFFFFFF;

		// i번째 변은 vertices[i]에서 다음 꼭짓점으로 간다
		struct Triangle
		{
			UInt32 vertices[3] = {};
			UInt32 neighbors[3] = { None, None, None };     // 변 너머의 삼각형. 없거나 셋 이상이 만나면 None
			Vector3 normal;                                 // 앞쪽, 길이 1
		};

		DreamTL::Array<Vector3> vertices;
		DreamTL::Array<Triangle> triangles;

		// 꼭짓점 v와 변으로 이어진 꼭짓점들은 links[linkStarts[v]]부터 links[linkStarts[v + 1]] 앞까지
		DreamTL::Array<UInt32> linkStarts;
		DreamTL::Array<UInt32> links;

		AABBTree tree;                                      // 값은 삼각형 번호
		AABB bounds;
	};

	// 삼각형 하나와 그 둘레. 메시의 좌표를 쓴다. 메시보다 오래 두지 말 것
	//
	// 평평한 바닥도 삼각형 하나하나로 보면 변마다 옆면이 있는 얇은 판이다. 따로따로 부딪히면 미끄러지는 물체가 이음매마다 걸린다
	// 그래서 이웃에 가려 실제로는 닿을 수 없는 방향인지를 IsExposed로 가려낸다
	class MeshTriangle
	{
	public:
		MeshTriangle(const TriangleMesh& _mesh, UInt32 _index);

		[[nodiscard]] Float32 GetHeight(const Vector3& _point) const { return Vector3::Dot(normal, _point - corners[0]); }

		// 삼각형 위의 _point에서 _direction 쪽이 메시의 바깥인지. _direction의 길이는 1이어야 한다
		// _point가 상대와 가장 가까운 자리일 때 쓴다. 이웃이 조금이라도 더 가까우면 false
		[[nodiscard]] bool IsExposed(const Vector3& _point, const Vector3& _direction) const;

		// _direction 쪽 끝에 있는 꼭짓점이나 변에서 본다. 법선과 나란하면 법선을 쓰면 되므로 false
		[[nodiscard]] bool IsExposedAlong(const Vector3& _direction) const;

		[[nodiscard]] Vector3 FindClosest(const Vector3& _point) const;

	public:
		const TriangleMesh& mesh;
		UInt32 index;
		Vector3 corners[3];
		Vector3 normal;
		Vector3 sideNormals[3];         // 변 너머에 있는 면의 법선. 평평하거나 오목한 변이면 자기 법선, 이웃이 없으면 옆으로 나가는 방향

	private:
		[[nodiscard]] bool IsEdgeExposed(int _edge, const Vector3& _direction, Float32 _tolerance) const;
		[[nodiscard]] bool IsCornerExposed(int _corner, const Vector3& _direction, Float32 _tolerance) const;

		// 꼭짓점에 모인 삼각형 중 하나라도 _direction 쪽을 보고 있는지
		[[nodiscard]] bool IsCornerFacing(int _corner, const Vector3& _direction) const;
	};

	// 삼각형을 볼록한 모양을 받는 함수(GJK, FindImpact)에 넘길 수 있게 한다. 꼭짓점만 채우므로 면을 보는 함수에는 넘기지 말 것
	class TriangleShape
	{
	public:
		TriangleShape();

		// 돌려준 모양은 다음에 부를 때까지만 유효하다
		[[nodiscard]] const Shape& Set(const MeshTriangle& _triangle);

	private:
		DreamTL::SharedPtr<ConvexHull> hull;
		Shape shape;
	};
}
