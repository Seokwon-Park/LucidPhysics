#pragma once
#include "DaydreamMath/DaydreamMath.h"

#include "Core.h"

namespace Lucid
{
	using Daydream::Float32;
	using Daydream::Matrix3x3;
	using Daydream::Quaternion;
	using Daydream::UInt8;
	using Daydream::UInt16;
	using Daydream::UInt32;
	using Daydream::UInt64;
	using Daydream::Vector3;

	// 바디를 가리키는 번호. 지운 자리는 다시 쓰이므로 세대로 옛 번호를 구별한다
	//
	// 세대는 1부터 시작한다. BodyId{}는 어떤 바디도 가리키지 않는다
	// 주의: 만든 World 안에서, 실행 중에만 뜻이 있다
	struct BodyId
	{
		UInt32 index = 0;
		UInt32 generation = 0;

		[[nodiscard]] constexpr bool IsNull() const noexcept { return generation == 0; }

		[[nodiscard]] friend constexpr bool operator==(BodyId, BodyId) noexcept = default;
	};

	// 두 바디를 잇는 조인트를 가리키는 번호. 규칙은 BodyId와 같다
	struct JointId
	{
		UInt32 index = 0;
		UInt32 generation = 0;

		[[nodiscard]] constexpr bool IsNull() const noexcept { return generation == 0; }

		[[nodiscard]] friend constexpr bool operator==(JointId, JointId) noexcept = default;
	};

	// 바디에 붙인 모양을 가리키는 번호. 규칙은 BodyId와 같다
	struct ShapeId
	{
		UInt32 index = 0;
		UInt32 generation = 0;

		[[nodiscard]] constexpr bool IsNull() const noexcept { return generation == 0; }

		[[nodiscard]] friend constexpr bool operator==(ShapeId, ShapeId) noexcept = default;
	};
}
