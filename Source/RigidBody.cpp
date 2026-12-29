#include "RigidBody.h"

namespace Lucid
{
	namespace
	{
		// 어떤 토크를 받아도 이 축으로는 돌지 않게 막는 토크까지 더한 결과로 바꾼다
		// 행과 열만 0으로 지우면 기울어진 물체가 남은 축으로 실제보다 쉽게 돈다
		void LockAxis(Matrix3x3& _inverseInertia, int _axis, bool _isLocked)
		{
			if (!_isLocked)
			{
				return;
			}
			const Vector3 turn(_inverseInertia[_axis][0], _inverseInertia[_axis][1], _inverseInertia[_axis][2]);
			const Float32 scale = turn[_axis] > 0.0f ? 1.0f / turn[_axis] : 0.0f;
			for (int row = 0; row < 3; ++row)
			{
				for (int column = 0; column < 3; ++column)
				{
					const bool isLockedCell = row == _axis || column == _axis;
					_inverseInertia[row][column] = isLockedCell ? 0.0f
						: _inverseInertia[row][column] - turn[row] * turn[column] * scale;
				}
			}
		}

		// 축을 잠그면 남은 쪽으로만 맞추느라 밀어내는 속도가 끝없이 커질 수 있다. 조금 늦게 맞더라도 튀지 않는 쪽이 낫다
		constexpr Float32 MaxLockedCorrection = 5.0f;       // m/s, rad/s

		Vector3 LimitLength(const Vector3& _vector, Float32 _max)
		{
			const Float32 length = _vector.Length();
			return length > _max ? _vector * (_max / length) : _vector;
		}

		void UpdateWorldInertia(RigidBody& _body)
		{
			// 월드 → 로컬 → 역관성 → 월드. 열 벡터 식 R I⁻¹ Rᵀ와 같다
			const Matrix3x3 rotation = Matrix3x3::CreateRotation(_body.orientation);
			_body.inverseInertiaWorld = rotation.Transposed() * _body.inverseInertiaLocal * rotation;

			LockAxis(_body.inverseInertiaWorld, 0, _body.angularLock.x);
			LockAxis(_body.inverseInertiaWorld, 1, _body.angularLock.y);
			LockAxis(_body.inverseInertiaWorld, 2, _body.angularLock.z);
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
		UpdateInverseMass(_body);
		SetPose(_body, origin, _body.orientation);

		// 돌고 있는 바디는 점마다 속도가 다르다. 새 질량중심이 원래 갖고 있던 속도로 맞춘다
		_body.linearVelocity += Vector3::Cross(_body.angularVelocity, _body.centerOfMass - oldCenter);
		StopLockedAxes(_body);
	}

	void UpdateInverseMass(RigidBody& _body)
	{
		const bool isDynamic = _body.type == BodyType::Dynamic;
		LUCID_ASSERT(!isDynamic || _body.massData.mass > 0.0f);
		_body.inverseMass = isDynamic ? 1.0f / _body.massData.mass : 0.0f;
		_body.axisInverseMass = RemoveLocked(_body.linearLock, Vector3(_body.inverseMass, _body.inverseMass, _body.inverseMass));
		_body.inverseInertiaLocal = isDynamic ? _body.massData.inertia.Inversed() : Matrix3x3::Zero();
		UpdateWorldInertia(_body);
	}

	bool IsLocked(const AxisLock& _lock)
	{
		return _lock.x || _lock.y || _lock.z;
	}

	Vector3 RemoveLocked(const AxisLock& _lock, const Vector3& _vector)
	{
		return Vector3(_lock.x ? 0.0f : _vector.x, _lock.y ? 0.0f : _vector.y, _lock.z ? 0.0f : _vector.z);
	}

	void StopLockedAxes(RigidBody& _body)
	{
		if (_body.type == BodyType::Dynamic)
		{
			_body.linearVelocity = RemoveLocked(_body.linearLock, _body.linearVelocity);
			_body.angularVelocity = RemoveLocked(_body.angularLock, _body.angularVelocity);
		}
	}

	void IntegrateVelocity(RigidBody& _body, const Vector3& _gravity, Float32 _deltaTime)
	{
		if (_body.type != BodyType::Dynamic)
		{
			return;
		}

		_body.linearVelocity += (_gravity * _body.gravityScale + _body.force * _body.inverseMass) * _deltaTime;
		_body.angularVelocity += _body.torque * _body.inverseInertiaWorld * _deltaTime;
		if (_body.enableGyroscopic && !IsLocked(_body.angularLock))
		{
			ApplyGyroscopic(_body, _deltaTime);
		}

		// (1 - c * dt)를 곱하면 c가 클 때 부호가 뒤집힌다. 나누면 어떤 c에서도 0으로 줄기만 한다
		_body.linearVelocity *= 1.0f / (1.0f + _body.linearDamping * _deltaTime);
		_body.angularVelocity *= 1.0f / (1.0f + _body.angularDamping * _deltaTime);
		StopLockedAxes(_body);          // 중력은 질량과 상관없이 더해졌다
	}

	void IntegratePosition(RigidBody& _body, Float32 _deltaTime)
	{
		if (_body.type == BodyType::Static)
		{
			return;
		}

		if (IsLocked(_body.linearLock) || IsLocked(_body.angularLock))
		{
			_body.linearCorrection = LimitLength(_body.linearCorrection, MaxLockedCorrection);
			_body.angularCorrection = LimitLength(_body.angularCorrection, MaxLockedCorrection);
		}
		_body.centerOfMass += (_body.linearVelocity + _body.linearCorrection) * _deltaTime;

		// 각속도가 월드 좌표이므로 이번에 돈 만큼을 왼쪽에 곱한다. 각속도가 0이면 FromAxisAngle이 회전 없음을 돌려준다
		const Vector3 angularVelocity = _body.angularVelocity + _body.angularCorrection;
		const Quaternion rotation = Quaternion::FromAxisAngle(angularVelocity, angularVelocity.Length() * _deltaTime);
		_body.orientation = (rotation * _body.orientation).Normalized();
		UpdateWorldInertia(_body);

		_body.linearCorrection = Vector3();
		_body.angularCorrection = Vector3();
	}
}
