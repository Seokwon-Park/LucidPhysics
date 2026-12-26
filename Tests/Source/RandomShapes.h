#pragma once
#include <random>

#include "TestHelpers.h"

namespace Lucid::Test
{
	inline Quaternion Turn(const Vector3& _axis, Float32 _degrees)
	{
		return Quaternion::FromAxisAngle(_axis, _degrees * Daydream::Math::DegToRad);
	}

	inline Float32 RandomRange(std::mt19937& _random, Float32 _min, Float32 _max)
	{
		return std::uniform_real_distribution<Float32>(_min, _max)(_random);
	}

	inline Vector3 RandomVector(std::mt19937& _random, Float32 _min, Float32 _max)
	{
		const Float32 x = RandomRange(_random, _min, _max);
		const Float32 y = RandomRange(_random, _min, _max);
		const Float32 z = RandomRange(_random, _min, _max);
		return Vector3(x, y, z);
	}

	inline Quaternion RandomRotation(std::mt19937& _random)
	{
		return Turn(RandomVector(_random, -1.0f, 1.0f), RandomRange(_random, 0.0f, 360.0f));
	}

	inline Vector3 GetWorldSupport(const Shape& _shape, const Pose& _pose, const Vector3& _direction)
	{
		return _pose.TransformPoint(GetSupport(_shape, Quaternion::RotateVector(_pose.orientation.Conjugate(), _direction)));
	}

	// _direction에서 봤을 때 B가 A보다 얼마나 앞에 있는지. 음수면 겹쳐 보인다
	inline Float32 GetSeparationAlong(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB, const Vector3& _direction)
	{
		return Vector3::Dot(GetWorldSupport(_b, _poseB, _direction * -1.0f) - GetWorldSupport(_a, _poseA, _direction), _direction);
	}

	inline bool HasSameIds(const Manifold& _a, const Manifold& _b)
	{
		if (_a.pointCount != _b.pointCount)
			return false;
		for (UInt32 i = 0; i < _a.pointCount; ++i)
			if (_a.points[i].featureId != _b.points[i].featureId)
				return false;
		return true;
	}

	inline bool HasUniqueIds(const Manifold& _manifold)
	{
		for (UInt32 i = 0; i < _manifold.pointCount; ++i)
			for (UInt32 j = i + 1; j < _manifold.pointCount; ++j)
				if (_manifold.points[i].featureId == _manifold.points[j].featureId)
					return false;
		return true;
	}

	// 위아래가 정다각형인 기둥. Y축으로 서 있다
	inline DreamTL::SharedPtr<const ConvexHull> MakePrism(int _sides, Float32 _radius, Float32 _halfHeight)
	{
		DreamTL::Array<Vector3> vertices;
		DreamTL::Array<UInt16> bottom, top;
		DreamTL::Array<DreamTL::Array<UInt16>> faces;
		for (int i = 0; i < _sides; ++i)
		{
			const Float32 angle = 2.0f * Daydream::Math::PI * i / _sides;
			const Vector3 side(std::cos(angle) * _radius, 0.0f, std::sin(angle) * _radius);
			vertices.Add(side - Vector3(0.0f, _halfHeight, 0.0f));
			vertices.Add(side + Vector3(0.0f, _halfHeight, 0.0f));
			const int next = (i + 1) % _sides;
			bottom.Add(static_cast<UInt16>(i * 2));
			top.Add(static_cast<UInt16>((_sides - 1 - i) * 2 + 1));
			faces.Add({ static_cast<UInt16>(i * 2), static_cast<UInt16>(i * 2 + 1),
				static_cast<UInt16>(next * 2 + 1), static_cast<UInt16>(next * 2) });
		}
		faces.Add(bottom);
		faces.Add(top);
		return BuildConvexHull(vertices, faces);
	}

	inline DreamTL::SharedPtr<const ConvexHull> MakeOctahedron(Float32 _radius)
	{
		return BuildConvexHull(
			{ Vector3(_radius, 0.0f, 0.0f), Vector3(-_radius, 0.0f, 0.0f), Vector3(0.0f, _radius, 0.0f),
				Vector3(0.0f, -_radius, 0.0f), Vector3(0.0f, 0.0f, _radius), Vector3(0.0f, 0.0f, -_radius) },
			{ { 0, 2, 4 }, { 2, 1, 4 }, { 1, 3, 4 }, { 3, 0, 4 }, { 2, 0, 5 }, { 1, 2, 5 }, { 3, 1, 5 }, { 0, 3, 5 } });
	}

	// 늘이고 비스듬히 민 다면체. 대칭이 아니고 원점도 가운데가 아니다
	inline DreamTL::SharedPtr<const ConvexHull> RandomHull(std::mt19937& _random)
	{
		const int kind = static_cast<int>(_random() % 4);
		const auto base = kind == 0 ? MakeTetrahedron() : kind == 1 ? MakeOctahedron(1.0f)
			: MakePrism(3 + static_cast<int>(_random() % 10), 1.0f, 1.0f);
		const Vector3 scale = RandomVector(_random, 0.15f, 1.0f);
		const Vector3 shear = RandomVector(_random, -0.7f, 0.7f);
		const Vector3 offset = RandomVector(_random, -0.5f, 0.5f);

		DreamTL::Array<Vector3> vertices;
		for (const Vector3& v : base->vertices)
			vertices.Add(Vector3(v.x + v.y * shear.x + v.z * shear.y, v.y + v.z * shear.z, v.z) * scale + offset);
		DreamTL::Array<DreamTL::Array<UInt16>> faces;
		for (const auto& face : base->faces)
		{
			DreamTL::Array<UInt16> indices;
			UInt16 edge = face.firstEdge;
			do
			{
				indices.Add(base->edges[edge].origin);
				edge = base->edges[edge].next;
			} while (edge != face.firstEdge);
			faces.Add(indices);
		}
		return BuildConvexHull(vertices, faces);
	}

	inline Shape RandomShape(std::mt19937& _random, ShapeType _type)
	{
		switch (_type)
		{
		case ShapeType::Sphere:  return Shape::MakeSphere(RandomRange(_random, 0.1f, 1.0f));
		case ShapeType::Box:     return Shape::MakeBox(RandomVector(_random, 0.1f, 1.0f));
		case ShapeType::Capsule:
		{
			const Float32 halfHeight = RandomRange(_random, 0.1f, 1.0f);
			return Shape::MakeCapsule(halfHeight, RandomRange(_random, 0.1f, 0.6f));
		}
		default:                 return Shape::MakeHull(RandomHull(_random));
		}
	}

	// 표면에서 바깥으로 나간 거리. 모서리와 꼭짓점 바깥에서는 실제보다 짧다
	inline Float32 GetDistanceOutside(const Shape& _shape, const Pose& _pose, const Vector3& _point)
	{
		const Vector3 local = _pose.InverseTransformPoint(_point);
		switch (_shape.type)
		{
		case ShapeType::Box:
			return std::fmax(std::abs(local.x) - _shape.halfExtents.x,
				std::fmax(std::abs(local.y) - _shape.halfExtents.y, std::abs(local.z) - _shape.halfExtents.z));
		case ShapeType::Hull:
		{
			Float32 result = -1e9f;
			for (const auto& face : _shape.hull->faces)
				result = std::fmax(result, Vector3::Dot(face.normal, local) - face.offset);
			return result;
		}
		default:
		{
			const Vector3 core(0.0f, std::fmin(std::fmax(local.y, -_shape.halfHeight), _shape.halfHeight), 0.0f);
			return (local - core).Length() - _shape.radius;
		}
		}
	}

	// 표면이 아니라 안쪽 어딘가의 점
	inline Vector3 RandomPointInside(std::mt19937& _random, const Shape& _shape)
	{
		Vector3 result;
		Float32 sum = 0.0f;
		for (int i = 0; i < 6; ++i)
		{
			const Float32 weight = RandomRange(_random, 0.0f, 1.0f);
			result += GetSupport(_shape, RandomVector(_random, -1.0f, 1.0f)) * weight;
			sum += weight;
		}
		return result / sum;
	}
}
