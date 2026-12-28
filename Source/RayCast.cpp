#include "RayCast.h"

#include <cmath>

namespace Lucid
{
	namespace
	{
		// _center가 중심인 구. 시작점에서 바로 풀면 먼 곳의 작은 구에서 오차가 커진다
		// 중심에 가장 가까운 자리로 먼저 옮겨 놓고, 거기서 되돌아온다
		bool RayCastSphere(const Vector3& _center, Float32 _radius, const Vector3& _origin, const Vector3& _direction, RaySurface& _outSurface)
		{
			const Vector3 offset = _origin - _center;
			const Float32 closest = -Vector3::Dot(offset, _direction);
			const Vector3 toRay = offset + _direction * closest;
			const Float32 squaredHalf = _radius * _radius - Vector3::Dot(toRay, toRay);
			if (squaredHalf < 0.0f)
			{
				return false;
			}
			const Float32 half = std::sqrt(squaredHalf);
			_outSurface.distance = closest - half;
			_outSurface.normal = (toRay - _direction * half).Normalized();
			return _outSurface.distance >= 0.0f;
		}

		bool RayCastCapsule(const Shape& _shape, const Vector3& _origin, const Vector3& _direction, RaySurface& _outSurface)
		{
			const Vector3 end(0.0f, _shape.halfHeight, 0.0f);
			const Vector3 core(0.0f, std::fmax(-_shape.halfHeight, std::fmin(_origin.y, _shape.halfHeight)), 0.0f);
			if ((_origin - core).Length() < _shape.radius)
			{
				return false;
			}

			// 옆면: 위에서 내려다보면 원이다. 들어간 높이가 선분을 벗어나면 끝의 반구로 들어간다
			const Vector3 flat(_direction.x, 0.0f, _direction.z);
			const Float32 squaredSpeed = Vector3::Dot(flat, flat);
			if (squaredSpeed > 0.0f)
			{
				const Vector3 offset(_origin.x, 0.0f, _origin.z);
				const Float32 closest = -Vector3::Dot(offset, flat) / squaredSpeed;
				const Vector3 toRay = offset + flat * closest;
				const Float32 squaredHalf = (_shape.radius * _shape.radius - Vector3::Dot(toRay, toRay)) / squaredSpeed;
				if (squaredHalf < 0.0f)
				{
					return false;
				}
				const Float32 distance = closest - std::sqrt(squaredHalf);
				if (distance >= 0.0f && std::abs(_origin.y + _direction.y * distance) <= _shape.halfHeight)
				{
					_outSurface.distance = distance;
					_outSurface.normal = (offset + flat * distance).Normalized();
					return true;
				}
			}

			RaySurface top;
			const bool hitsTop = RayCastSphere(end, _shape.radius, _origin, _direction, top);
			const bool hitsBottom = RayCastSphere(end * -1.0f, _shape.radius, _origin, _direction, _outSurface);
			if (hitsTop && (!hitsBottom || top.distance < _outSurface.distance))
			{
				_outSurface = top;
			}
			return hitsTop || hitsBottom;
		}

		// 면마다 광선이 안쪽으로 들어가거나 바깥쪽으로 나온다. 마지막으로 들어간 뒤에 처음 나오면 그 사이가 모양 안이다
		struct PlaneClipper
		{
			const Vector3& origin;
			const Vector3& direction;
			RaySurface entry{ -1.0f, Vector3() };
			Float32 exit;

			// false면 만나지 않는 것이 확실하다
			bool Clip(const Vector3& _normal, Float32 _offset)
			{
				const Float32 outside = Vector3::Dot(_normal, origin) - _offset;
				const Float32 speed = Vector3::Dot(_normal, direction);
				if (speed == 0.0f)
				{
					return outside <= 0.0f;
				}
				const Float32 distance = -outside / speed;
				if (speed < 0.0f && distance > entry.distance)
				{
					entry = RaySurface{ distance, _normal };
				}
				else if (speed > 0.0f)
				{
					exit = std::fmin(exit, distance);
				}
				return entry.distance <= exit;
			}
		};
	}

	bool RayCastShape(const Shape& _shape, const Vector3& _origin, const Vector3& _direction, Float32 _maxDistance, RaySurface& _outSurface)
	{
		switch (_shape.type)
		{
		case ShapeType::Sphere:
			return RayCastSphere(Vector3(), _shape.radius, _origin, _direction, _outSurface) && _outSurface.distance <= _maxDistance;

		case ShapeType::Capsule:
			return RayCastCapsule(_shape, _origin, _direction, _outSurface) && _outSurface.distance <= _maxDistance;

		case ShapeType::Box:
		case ShapeType::Hull:
		{
			PlaneClipper clipper{ .origin = _origin, .direction = _direction, .exit = _maxDistance };
			if (_shape.type == ShapeType::Hull)
			{
				for (const ConvexHull::Face& face : _shape.hull->faces)
				{
					if (!clipper.Clip(face.normal, face.offset))
					{
						return false;
					}
				}
			}
			else
			{
				for (int axis = 0; axis < 3; ++axis)
				{
					for (const Float32 side : { 1.0f, -1.0f })
					{
						Vector3 normal;
						normal[axis] = side;
						if (!clipper.Clip(normal, _shape.halfExtents[axis]))
						{
							return false;
						}
					}
				}
			}
			_outSurface = clipper.entry;
			return clipper.entry.distance >= 0.0f;
		}
		}
		LUCID_ASSERT(false);
		return false;
	}
}
