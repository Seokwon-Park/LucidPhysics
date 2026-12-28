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
}
