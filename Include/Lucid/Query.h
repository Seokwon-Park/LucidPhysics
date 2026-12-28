#pragma once
#include "Types.h"

namespace Lucid
{
	struct Ray
	{
		Vector3 origin;
		Vector3 direction;              // 길이는 1이 아니어도 된다
		Float32 maxDistance = 1000.0f;
	};

	struct QueryFilter
	{
		UInt32 maskBits = ~0u;          // 모양의 categoryBits와 겹치는 비트가 있어야 찾는다
		BodyId ignoreBody;
		bool includeSensors = false;
	};

	struct RayHit
	{
		BodyId body;
		ShapeId shape;
		Vector3 point;
		Vector3 normal;                 // 맞은 표면의 바깥쪽, 길이 1
		Float32 distance = 0.0f;
	};
}
