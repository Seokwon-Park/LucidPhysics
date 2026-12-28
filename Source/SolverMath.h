#pragma once
#include <cmath>

#include "RigidBody.h"

// 접촉과 조인트를 풀 때 함께 쓰는 계산. arm은 질량중심에서 힘이 닿는 점까지의 거리다
namespace Lucid
{
	// A에서 본 B의 속도
	[[nodiscard]] inline Vector3 GetRelativeVelocity(const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB)
	{
		return _b.linearVelocity + Vector3::Cross(_b.angularVelocity, _armB)
			- _a.linearVelocity - Vector3::Cross(_a.angularVelocity, _armA);
	}

	[[nodiscard]] inline Vector3 GetRelativeCorrection(const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB)
	{
		return _b.linearCorrection + Vector3::Cross(_b.angularCorrection, _armB)
			- _a.linearCorrection - Vector3::Cross(_a.angularCorrection, _armA);
	}

	// 상대 속도를 _direction으로 1 바꾸는 데 드는 충격량
	[[nodiscard]] inline Float32 ComputeMassAlong(
		const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _direction)
	{
		const Vector3 turnA = Vector3::Cross(_armA, _direction);
		const Vector3 turnB = Vector3::Cross(_armB, _direction);
		const Float32 k = _a.inverseMass + _b.inverseMass
			+ Vector3::Dot(turnA, turnA * _a.inverseInertiaWorld)
			+ Vector3::Dot(turnB, turnB * _b.inverseInertiaWorld);
		LUCID_ASSERT(k > 0.0f);     // 둘 다 움직일 수 없는 쌍은 접촉도 조인트도 만들지 않는다
		return 1.0f / k;
	}

	// B를 _impulse만큼, A를 그 반대로 민다
	inline void ApplyImpulse(RigidBody& _a, RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _impulse)
	{
		_a.linearVelocity -= _impulse * _a.inverseMass;
		_a.angularVelocity -= Vector3::Cross(_armA, _impulse) * _a.inverseInertiaWorld;
		_b.linearVelocity += _impulse * _b.inverseMass;
		_b.angularVelocity += Vector3::Cross(_armB, _impulse) * _b.inverseInertiaWorld;
	}

	inline void ApplyCorrection(RigidBody& _a, RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _impulse)
	{
		_a.linearCorrection -= _impulse * _a.inverseMass;
		_a.angularCorrection -= Vector3::Cross(_armA, _impulse) * _a.inverseInertiaWorld;
		_b.linearCorrection += _impulse * _b.inverseMass;
		_b.angularCorrection += Vector3::Cross(_armB, _impulse) * _b.inverseInertiaWorld;
	}

	// 회전축 × 각도
	[[nodiscard]] inline Vector3 GetTurnVector(const Quaternion& _turn)
	{
		// q와 -q는 같은 회전이다. 짧은 쪽으로 고른다
		const Vector3 axis(_turn.x, _turn.y, _turn.z);
		const Float32 length = axis.Length();
		return length > 0.0f ? axis * (2.0f * std::atan2(_turn.w < 0.0f ? -length : length, std::abs(_turn.w)) / length) : Vector3();
	}
}
