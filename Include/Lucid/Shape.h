#pragma once
#include "ConvexHull.h"
#include "Mass.h"
#include "Pose.h"
#include "TriangleMesh.h"

namespace Lucid
{
	enum class ShapeType : UInt8
	{
		Sphere,
		Box,
		Capsule,
		Hull,
		Mesh,
	};

	// 충돌에 쓰는 모양. 원점에 놓여 있고, 캡슐은 Y축으로 서 있다
	// Mesh만 오목해도 된다. 그 대신 속이 없어서 질량이 0이고 Static 바디에만 붙일 수 있다
	//
	// 구와 캡슐은 "뼈대 + 반지름"이다. 구의 뼈대는 점, 캡슐의 뼈대는 선분이다
	// 뼈대끼리의 거리에서 반지름만 빼면 되므로 둥근 면을 잘게 나누지 않아도 된다
	struct Shape
	{
		ShapeType type = ShapeType::Sphere;
		Float32 radius = 0.0f;                          // Sphere, Capsule. 나머지는 0
		Float32 halfHeight = 0.0f;                      // Capsule. 선분 길이의 절반이라 양 끝의 반구는 들어가지 않는다
		Vector3 halfExtents;                            // Box
		DreamTL::SharedPtr<const ConvexHull> hull;     // Hull. 여러 모양이 같은 것을 함께 쓸 수 있다
		DreamTL::SharedPtr<const TriangleMesh> mesh;   // Mesh. 위와 같다

		[[nodiscard]] static Shape MakeSphere(Float32 _radius);
		[[nodiscard]] static Shape MakeBox(const Vector3& _halfExtents);
		[[nodiscard]] static Shape MakeCapsule(Float32 _halfHeight, Float32 _radius);
		[[nodiscard]] static Shape MakeHull(const DreamTL::SharedPtr<const ConvexHull>& _hull);
		[[nodiscard]] static Shape MakeMesh(const DreamTL::SharedPtr<const TriangleMesh>& _mesh);
	};

	// 축에 나란한 상자. 월드 좌표
	struct AABB
	{
		Vector3 min;
		Vector3 max;
	};

	// _direction 쪽으로 가장 먼 점. 모양의 좌표로 묻고 답한다. _direction의 길이는 1이 아니어도 된다. Mesh는 받지 않는다
	[[nodiscard]] Vector3 GetSupport(const Shape& _shape, const Vector3& _direction);
	[[nodiscard]] Vector3 GetCoreSupport(const Shape& _shape, const Vector3& _direction);       // 반지름을 뺀 뼈대에서

	[[nodiscard]] AABB ComputeAABB(const Shape& _shape, const Pose& _pose);
	[[nodiscard]] MassData ComputeMass(const Shape& _shape, Float32 _density);                  // 밀도는 kg/m³
}
