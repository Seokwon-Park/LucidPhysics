#include "Lucid/Shape.h"

#include <cmath>

#include "TriangleMesh.h"

namespace Lucid
{
	namespace
	{
		MassData ComputeSphereMass(Float32 _radius, Float32 _density)
		{
			MassData result;
			result.mass = 4.0f / 3.0f * Daydream::Math::PI * _radius * _radius * _radius * _density;
			const Float32 inertia = 0.4f * result.mass * _radius * _radius;
			result.inertia = Matrix3x3::CreateDiagonal(Vector3(inertia, inertia, inertia));
			return result;
		}

		MassData ComputeBoxMass(const Vector3& _halfExtents, Float32 _density)
		{
			MassData result;
			result.mass = 8.0f * _halfExtents.x * _halfExtents.y * _halfExtents.z * _density;
			const Vector3 squared = _halfExtents * _halfExtents;
			result.inertia = Matrix3x3::CreateDiagonal(
				Vector3(squared.y + squared.z, squared.x + squared.z, squared.x + squared.y) * (result.mass / 3.0f));
			return result;
		}

		// 원기둥 하나와 반구 둘을 더한다. 반구의 질량중심은 납작한 면에서 3r/8 떨어져 있다
		MassData ComputeCapsuleMass(Float32 _halfHeight, Float32 _radius, Float32 _density)
		{
			const Float32 height = 2.0f * _halfHeight;
			const Float32 squaredRadius = _radius * _radius;
			const Float32 cylinder = Daydream::Math::PI * squaredRadius * height * _density;
			const Float32 sphere = 4.0f / 3.0f * Daydream::Math::PI * squaredRadius * _radius * _density;

			const Float32 along = cylinder * squaredRadius * 0.5f + sphere * squaredRadius * 0.4f;
			const Float32 across = cylinder * (height * height / 12.0f + squaredRadius * 0.25f)
				+ sphere * (squaredRadius * 0.4f + height * height * 0.25f + height * _radius * 0.375f);

			MassData result;
			result.mass = cylinder + sphere;
			result.inertia = Matrix3x3::CreateDiagonal(Vector3(across, along, across));
			return result;
		}

		// 안쪽 한 점과 각 면의 삼각형으로 사면체를 만들어 더한다
		MassData ComputeHullMass(const ConvexHull& _hull, Float32 _density)
		{
			Vector3 inside;
			for (const Vector3& vertex : _hull.vertices)
			{
				inside += vertex / static_cast<Float32>(_hull.vertices.Size());
			}

			MassData result;
			for (const auto& face : _hull.faces)
			{
				const auto& firstEdge = _hull.edges[face.firstEdge];
				const Vector3 a = _hull.vertices[firstEdge.origin] - inside;

				for (UInt16 i = firstEdge.next; _hull.edges[i].next != face.firstEdge; i = _hull.edges[i].next)
				{
					const Vector3 b = _hull.vertices[_hull.edges[i].origin] - inside;
					const Vector3 c = _hull.vertices[_hull.edges[_hull.edges[i].next].origin] - inside;

					// 꼭짓점이 0, a, b, c인 사면체. 질량중심에서 본 네 꼭짓점 p마다 m/20 (|p|² E - p pᵀ)를 더하면 관성이다
					MassData tetrahedron;
					tetrahedron.mass = Vector3::Dot(a, Vector3::Cross(b, c)) / 6.0f * _density;
					tetrahedron.localCenter = (a + b + c) * 0.25f;
					for (const Vector3& corner : { Vector3(), a, b, c })
					{
						const Matrix3x3 skew = Matrix3x3::CreateSkew(corner - tetrahedron.localCenter);
						tetrahedron.inertia = tetrahedron.inertia - skew * skew * (tetrahedron.mass / 20.0f);
					}
					result = CombineMass(result, tetrahedron);
				}
			}
			result.localCenter += inside;
			return result;
		}

		Vector3 Abs(const Vector3& _v)
		{
			return Vector3(std::abs(_v.x), std::abs(_v.y), std::abs(_v.z));
		}
	}

	Shape Shape::MakeSphere(Float32 _radius)
	{
		LUCID_ASSERT(_radius > 0.0f);
		Shape shape;
		shape.type = ShapeType::Sphere;
		shape.radius = _radius;
		return shape;
	}

	Shape Shape::MakeBox(const Vector3& _halfExtents)
	{
		LUCID_ASSERT(_halfExtents.x > 0.0f && _halfExtents.y > 0.0f && _halfExtents.z > 0.0f);
		Shape shape;
		shape.type = ShapeType::Box;
		shape.halfExtents = _halfExtents;
		return shape;
	}

	Shape Shape::MakeCapsule(Float32 _halfHeight, Float32 _radius)
	{
		LUCID_ASSERT(_halfHeight >= 0.0f && _radius > 0.0f);
		Shape shape;
		shape.type = ShapeType::Capsule;
		shape.halfHeight = _halfHeight;
		shape.radius = _radius;
		return shape;
	}

	Shape Shape::MakeHull(const DreamTL::SharedPtr<const ConvexHull>& _hull)
	{
		LUCID_ASSERT(_hull != nullptr);
		Shape shape;
		shape.type = ShapeType::Hull;
		shape.hull = _hull;
		return shape;
	}

	Shape Shape::MakeMesh(const DreamTL::SharedPtr<const TriangleMesh>& _mesh)
	{
		LUCID_ASSERT(_mesh != nullptr);
		Shape shape;
		shape.type = ShapeType::Mesh;
		shape.mesh = _mesh;
		return shape;
	}

	Vector3 GetCoreSupport(const Shape& _shape, const Vector3& _direction)
	{
		switch (_shape.type)
		{
		case ShapeType::Sphere:
			return Vector3();

		case ShapeType::Box:
			// 0도 한쪽으로 정해서 면이나 모서리 가운데가 아니라 늘 꼭짓점을 돌려준다
			return Vector3(
				_direction.x < 0.0f ? -_shape.halfExtents.x : _shape.halfExtents.x,
				_direction.y < 0.0f ? -_shape.halfExtents.y : _shape.halfExtents.y,
				_direction.z < 0.0f ? -_shape.halfExtents.z : _shape.halfExtents.z);

		case ShapeType::Capsule:
			return Vector3(0.0f, _direction.y < 0.0f ? -_shape.halfHeight : _shape.halfHeight, 0.0f);

		case ShapeType::Hull:
		{
			const auto& vertices = _shape.hull->vertices;
			const Vector3* best = &vertices[0];
			Float32 bestDistance = Vector3::Dot(*best, _direction);
			for (const Vector3& vertex : vertices)
			{
				const Float32 distance = Vector3::Dot(vertex, _direction);
				if (distance > bestDistance)
				{
					best = &vertex;
					bestDistance = distance;
				}
			}
			return *best;
		}

		case ShapeType::Mesh:
			break;
		}
		LUCID_ASSERT(false);
		return Vector3();
	}

	Vector3 GetSupport(const Shape& _shape, const Vector3& _direction)
	{
		const Vector3 core = GetCoreSupport(_shape, _direction);
		if (_shape.radius == 0.0f)
		{
			return core;
		}

		const Float32 length = _direction.Length();
		const Vector3 unit = length > 0.0f ? _direction / length : Vector3(1.0f, 0.0f, 0.0f);
		return core + unit * _shape.radius;
	}

	AABB ComputeAABB(const Shape& _shape, const Pose& _pose)
	{
		if (_shape.type == ShapeType::Hull)
		{
			const auto& vertices = _shape.hull->vertices;
			AABB result;
			result.min = result.max = _pose.TransformPoint(vertices[0]);
			for (const Vector3& vertex : vertices)
			{
				const Vector3 point = _pose.TransformPoint(vertex);
				result.min = Vector3::Min(result.min, point);
				result.max = Vector3::Max(result.max, point);
			}
			return result;
		}

		// 메시는 꼭짓점이 많으므로 모두를 감싼 상자를 돌린다. 조금 헐렁하다
		// 나머지는 원점에 대해 대칭이라 한쪽으로 뻗은 길이만 구하면 된다
		// 로컬 축마다 월드 축으로 뻗는 길이를 부호 없이 더한다. 구는 뼈대가 점이라 반지름만 남는다
		Vector3 center = _pose.position;
		Vector3 half = _shape.type == ShapeType::Capsule ? Vector3(0.0f, _shape.halfHeight, 0.0f) : _shape.halfExtents;
		if (_shape.type == ShapeType::Mesh)
		{
			const AABB& bounds = _shape.mesh->bounds;
			center = _pose.TransformPoint((bounds.min + bounds.max) * 0.5f);
			half = (bounds.max - bounds.min) * 0.5f;
		}
		const Vector3 extent = Abs(Quaternion::RotateVector(_pose.orientation, Vector3(half.x, 0.0f, 0.0f)))
			+ Abs(Quaternion::RotateVector(_pose.orientation, Vector3(0.0f, half.y, 0.0f)))
			+ Abs(Quaternion::RotateVector(_pose.orientation, Vector3(0.0f, 0.0f, half.z)))
			+ Vector3(_shape.radius, _shape.radius, _shape.radius);
		return AABB{ center - extent, center + extent };
	}

	MassData ComputeMass(const Shape& _shape, Float32 _density)
	{
		LUCID_ASSERT(_density >= 0.0f);
		switch (_shape.type)
		{
		case ShapeType::Sphere:  return ComputeSphereMass(_shape.radius, _density);
		case ShapeType::Box:     return ComputeBoxMass(_shape.halfExtents, _density);
		case ShapeType::Capsule: return ComputeCapsuleMass(_shape.halfHeight, _shape.radius, _density);
		case ShapeType::Hull:    return ComputeHullMass(*_shape.hull, _density);
		case ShapeType::Mesh:    return MassData{};
		}
		LUCID_ASSERT(false);
		return MassData{};
	}
}
