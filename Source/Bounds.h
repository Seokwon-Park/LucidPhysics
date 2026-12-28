#pragma once
#include "Lucid/Shape.h"

namespace Lucid
{
	[[nodiscard]] inline AABB Combine(const AABB& _a, const AABB& _b)
	{
		AABB result = _a;
		result.min.x = _b.min.x < result.min.x ? _b.min.x : result.min.x;
		result.min.y = _b.min.y < result.min.y ? _b.min.y : result.min.y;
		result.min.z = _b.min.z < result.min.z ? _b.min.z : result.min.z;
		result.max.x = _b.max.x > result.max.x ? _b.max.x : result.max.x;
		result.max.y = _b.max.y > result.max.y ? _b.max.y : result.max.y;
		result.max.z = _b.max.z > result.max.z ? _b.max.z : result.max.z;
		return result;
	}

	[[nodiscard]] inline AABB Expand(const AABB& _box, Float32 _distance)
	{
		const Vector3 distance(_distance, _distance, _distance);
		return AABB{ _box.min - distance, _box.max + distance };
	}

	[[nodiscard]] inline bool Overlaps(const AABB& _a, const AABB& _b)
	{
		return _a.min.x <= _b.max.x && _b.min.x <= _a.max.x
			&& _a.min.y <= _b.max.y && _b.min.y <= _a.max.y
			&& _a.min.z <= _b.max.z && _b.min.z <= _a.max.z;
	}

	[[nodiscard]] inline bool Contains(const AABB& _outer, const AABB& _inner)
	{
		return _outer.min.x <= _inner.min.x && _inner.max.x <= _outer.max.x
			&& _outer.min.y <= _inner.min.y && _inner.max.y <= _outer.max.y
			&& _outer.min.z <= _inner.min.z && _inner.max.z <= _outer.max.z;
	}

	// 표면적의 절반. 무작위로 던진 광선이나 작은 상자가 이 상자에 닿을 확률에 비례한다
	[[nodiscard]] inline Float32 GetHalfArea(const AABB& _box)
	{
		const Float32 x = _box.max.x - _box.min.x;
		const Float32 y = _box.max.y - _box.min.y;
		const Float32 z = _box.max.z - _box.min.z;
		return x * y + y * z + z * x;
	}

	// 곧게 나아가는 상자. _extent가 0이면 광선이다
	struct BoxPath
	{
		Vector3 origin;                 // 상자의 가운데
		Vector3 inverseDirection;       // 길이 1인 방향의 축마다의 역수
		Vector3 extent;

		BoxPath(const Vector3& _origin, const Vector3& _direction, const Vector3& _extent = Vector3())
			: origin(_origin), extent(_extent)
		{
			// 0으로 나누면 경계에 딱 걸쳤을 때 0 × 무한대가 된다. 아주 큰 수로 대신한다
			for (int i = 0; i < 3; ++i)
			{
				inverseDirection[i] = _direction[i] > 1e-20f || _direction[i] < -1e-20f ? 1.0f / _direction[i] : 1e20f;
			}
		}
	};

	// 축마다 상자의 두 면 사이에 있는 구간을 구하고, 세 구간이 겹치는지 본다 (Slab Test)
	[[nodiscard]] inline bool Reaches(const BoxPath& _path, const AABB& _box, Float32 _maxDistance)
	{
		Float32 enter = 0.0f;
		Float32 exit = _maxDistance;
		for (int i = 0; i < 3; ++i)
		{
			const Float32 a = (_box.min[i] - _path.extent[i] - _path.origin[i]) * _path.inverseDirection[i];
			const Float32 b = (_box.max[i] + _path.extent[i] - _path.origin[i]) * _path.inverseDirection[i];
			const Float32 entry = a < b ? a : b;
			const Float32 leave = a < b ? b : a;
			enter = entry > enter ? entry : enter;
			exit = leave < exit ? leave : exit;
		}
		return enter <= exit;
	}
}
