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

	// 잠근 축 때문에 원래보다 이만큼도 못 움직이는 방향은 풀지 않는다
	// 조금 움직여서 맞추려면 옆으로 아주 빠르게 가야 하므로 억지로 풀면 튕겨 나간다
	constexpr Float32 MinLinearFreedom = 0.01f;

	// 상대 속도를 _direction으로 1 바꾸는 데 드는 충격량. 그쪽으로 움직일 수 없으면 0
	[[nodiscard]] inline Float32 ComputeMassAlong(
		const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _direction)
	{
		const Vector3 turnA = Vector3::Cross(_armA, _direction);
		const Vector3 turnB = Vector3::Cross(_armB, _direction);
		const Float32 inverseMass = _a.inverseMass + _b.inverseMass;
		LUCID_ASSERT(inverseMass > 0.0f);       // 둘 다 Dynamic이 아닌 쌍은 풀지 않는다

		const Vector3 locked = Vector3(inverseMass, inverseMass, inverseMass) - (_a.axisInverseMass + _b.axisInverseMass);
		const Float32 k = inverseMass - Vector3::Dot(_direction * _direction, locked)
			+ Vector3::Dot(turnA, turnA * _a.inverseInertiaWorld)
			+ Vector3::Dot(turnB, turnB * _b.inverseInertiaWorld);
		return k > inverseMass * MinLinearFreedom ? 1.0f / k : 0.0f;
	}

	// B를 _impulse만큼, A를 그 반대로 민다
	inline void ApplyImpulse(RigidBody& _a, RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _impulse)
	{
		_a.linearVelocity -= _impulse * _a.axisInverseMass;
		_a.angularVelocity -= Vector3::Cross(_armA, _impulse) * _a.inverseInertiaWorld;
		_b.linearVelocity += _impulse * _b.axisInverseMass;
		_b.angularVelocity += Vector3::Cross(_armB, _impulse) * _b.inverseInertiaWorld;
	}

	inline void ApplyCorrection(RigidBody& _a, RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _impulse)
	{
		_a.linearCorrection -= _impulse * _a.axisInverseMass;
		_a.angularCorrection -= Vector3::Cross(_armA, _impulse) * _a.inverseInertiaWorld;
		_b.linearCorrection += _impulse * _b.axisInverseMass;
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
