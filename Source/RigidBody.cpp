#include "RigidBody.h"

namespace Lucid
{
	namespace
	{
		void UpdateWorldInertia(RigidBody& _body)
		{
			// 월드 → 로컬 → 역관성 → 월드. 열 벡터 식 R I⁻¹ Rᵀ와 같다
			const Matrix3x3 rotation = Matrix3x3::CreateRotation(_body.orientation);
			_body.inverseInertiaWorld = rotation.Transposed() * _body.inverseInertiaLocal * rotation;
		}

		// 토크가 없어도 관성이 축마다 다르면 각속도가 변한다: I dω/dt = -ω × Iω
		// 지금 값으로 바로 더하면 에너지가 늘어 폭주한다. 다음 각속도에 대한 식을 세우고 뉴턴법으로 한 번 푼다
		// (Catto, GDC 2015 "Numerical Methods"). 관성이 상수인 바디 좌표에서 계산한다
		void ApplyGyroscopic(RigidBody& _body, Float32 _deltaTime)
		{
			const Matrix3x3& inertia = _body.massData.inertia;
			const Vector3 omega = Quaternion::RotateVector(_body.orientation.Conjugate(), _body.angularVelocity);
			const Vector3 momentum = omega * inertia;

			const Vector3 error = Vector3::Cross(omega, momentum) * _deltaTime;
			const Matrix3x3 jacobian = inertia + (inertia * Matrix3x3::CreateSkew(omega) - Matrix3x3::CreateSkew(momentum)) * _deltaTime;

			_body.angularVelocity = Quaternion::RotateVector(_body.orientation, omega - error * jacobian.Inversed());
		}
	}

	Vector3 GetOrigin(const RigidBody& _body)
	{
		return _body.centerOfMass - Quaternion::RotateVector(_body.orientation, _body.massData.localCenter);
	}

	void SetPose(RigidBody& _body, const Vector3& _origin, const Quaternion& _orientation)
	{
		_body.orientation = _orientation.Normalized();
		_body.centerOfMass = _origin + Quaternion::RotateVector(_body.orientation, _body.massData.localCenter);
		_body.hasMoved = true;
		UpdateWorldInertia(_body);
	}

	void SetMass(RigidBody& _body, const MassData& _massData)
	{
		const Vector3 origin = GetOrigin(_body);
		const Vector3 oldCenter = _body.centerOfMass;

		_body.massData = _massData;
		if (_body.type == BodyType::Dynamic)
		{
			LUCID_ASSERT(_massData.mass > 0.0f);
			_body.inverseMass = 1.0f / _massData.mass;
			_body.inverseInertiaLocal = _massData.inertia.Inversed();
		}
		SetPose(_body, origin, _body.orientation);

		// 돌고 있는 바디는 점마다 속도가 다르다. 새 질량중심이 원래 갖고 있던 속도로 맞춘다
		_body.linearVelocity += Vector3::Cross(_body.angularVelocity, _body.centerOfMass - oldCenter);
	}

	void IntegrateVelocity(RigidBody& _body, const Vector3& _gravity, Float32 _deltaTime)
	{
		if (_body.type != BodyType::Dynamic)
		{
			return;
		}

		_body.linearVelocity += (_gravity * _body.gravityScale + _body.force * _body.inverseMass) * _deltaTime;
		_body.angularVelocity += _body.torque * _body.inverseInertiaWorld * _deltaTime;
		if (_body.enableGyroscopic)
		{
			ApplyGyroscopic(_body, _deltaTime);
		}

		// (1 - c * dt)를 곱하면 c가 클 때 부호가 뒤집힌다. 나누면 어떤 c에서도 0으로 줄기만 한다
		_body.linearVelocity *= 1.0f / (1.0f + _body.linearDamping * _deltaTime);
		_body.angularVelocity *= 1.0f / (1.0f + _body.angularDamping * _deltaTime);
	}

	void IntegratePosition(RigidBody& _body, Float32 _deltaTime)
	{
		if (_body.type == BodyType::Static)
		{
			return;
		}

		_body.centerOfMass += (_body.linearVelocity + _body.linearCorrection) * _deltaTime;
		_body.hasMoved = true;

		// 각속도가 월드 좌표이므로 이번에 돈 만큼을 왼쪽에 곱한다. 각속도가 0이면 FromAxisAngle이 회전 없음을 돌려준다
		const Vector3 angularVelocity = _body.angularVelocity + _body.angularCorrection;
		const Quaternion rotation = Quaternion::FromAxisAngle(angularVelocity, angularVelocity.Length() * _deltaTime);
		_body.orientation = (rotation * _body.orientation).Normalized();
		UpdateWorldInertia(_body);

		_body.linearCorrection = Vector3();
		_body.angularCorrection = Vector3();
	}
}
