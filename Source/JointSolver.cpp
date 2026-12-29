#include "JointSolver.h"

#include <cmath>
#include <limits>

#include "SolverMath.h"

namespace Lucid
{
	namespace
	{
		constexpr Float32 Pi = Daydream::Math::PI;

		// 한 번에 벌어진 만큼의 이 비율을 되돌린다. 접촉과 달리 붙었다 떨어졌다 하지 않으므로 빨리 되돌려도 떨지 않는다
		// 빠르게 휘두르는 사슬은 접촉에서 쓰는 0.2로는 눈에 띄게 늘어난다. 두 번 푸는 것도 같은 까닭이다
		constexpr Float32 CorrectionRate = 0.8f;
		constexpr UInt32 CorrectionPasses = 2;
		constexpr Float32 MaxCorrectionSpeed = 3.0f;        // m/s, rad/s

		// 스프링은 한 번 출렁이는 동안 적어도 이만큼 나눠 계산해야 한다. 그보다 빠른 것은 이만큼으로 늦춘다
		constexpr Float32 MinStepsPerCycle = 4.0f;

		// v * Outer(a, b) == Dot(v, a) * b
		Matrix3x3 Outer(const Vector3& _a, const Vector3& _b)
		{
			Matrix3x3 result;
			for (int row = 0; row < 3; ++row)
				for (int column = 0; column < 3; ++column)
					result[row][column] = _a[row] * _b[column];
			return result;
		}

		bool HasLock(const RigidBody& _body)
		{
			return IsLocked(_body.linearLock) || IsLocked(_body.angularLock);
		}

		// 축을 잠그면 아무리 밀어도 움직이지 않는 방향이 생겨 역행렬이 없다. 움직일 수 있는 방향만 골라 역수를 구한다
		// _matrix는 대칭이고, 고유값이 _minimum보다 큰 방향만 남긴다. 버린 방향으로 쌓인 충격량도 지운다
		Matrix3x3 InvertFree(Matrix3x3 _matrix, Float32 _minimum, Vector3& _impulse)
		{
			// 야코비 회전. 대각선 밖의 가장 큰 값을 하나씩 지운다. 3x3은 몇 번이면 끝난다. axes의 행이 고유벡터다
			Matrix3x3 axes;
			for (int i = 0; i < 16; ++i)
			{
				int p = 0;
				int q = 1;
				if (std::abs(_matrix[0][2]) > std::abs(_matrix[p][q])) { p = 0; q = 2; }
				if (std::abs(_matrix[1][2]) > std::abs(_matrix[p][q])) { p = 1; q = 2; }
				const Float32 size = std::abs(_matrix[0][0]) + std::abs(_matrix[1][1]) + std::abs(_matrix[2][2]);
				if (std::abs(_matrix[p][q]) <= size * std::numeric_limits<Float32>::epsilon())
				{
					break;
				}
				const Float32 angle = 0.5f * std::atan2(2.0f * _matrix[p][q], _matrix[p][p] - _matrix[q][q]);
				Matrix3x3 rotation;
				rotation[p][p] = rotation[q][q] = std::cos(angle);
				rotation[p][q] = std::sin(angle);
				rotation[q][p] = -rotation[p][q];
				_matrix = rotation * _matrix * rotation.Transposed();
				axes = rotation * axes;
			}

			Matrix3x3 result = Matrix3x3::Zero();
			Vector3 kept;
			for (int i = 0; i < 3; ++i)
			{
				if (_matrix[i][i] > _minimum)
				{
					const Vector3 axis(axes[i][0], axes[i][1], axes[i][2]);
					result = result + Outer(axis, axis) * (1.0f / _matrix[i][i]);
					kept += axis * Vector3::Dot(_impulse, axis);
				}
			}
			_impulse = kept;
			return result;
		}

		// 회전의 MinLinearFreedom. 충격량이 이보다 덜 먹히는 방향은 풀지 않는다. 억지로 풀면 다른 축으로 아주 빠르게 돈다
		// 잠그지 않은 바디를 이은 점에 매달고 가장 돌리기 힘든 축으로 돌릴 때와 견준다
		Float32 GetMinTurn(const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB)
		{
			constexpr Float32 MinAngularFreedom = 0.01f;
			const auto getTurn = [](const RigidBody& _body, const Vector3& _arm)
			{
				const Matrix3x3& inertia = _body.massData.inertia;
				const Float32 most = inertia[0][0] + inertia[1][1] + inertia[2][2] + Vector3::Dot(_arm, _arm) * _body.massData.mass;
				return _body.type == BodyType::Dynamic && most > 0.0f ? 1.0f / most : 0.0f;
			};
			return (getTurn(_a, _armA) + getTurn(_b, _armB)) * MinAngularFreedom;
		}

		// 이은 점의 상대 속도를 세 방향 모두 없애는 질량
		Matrix3x3 ComputePointMass(
			const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB, Vector3& _impulse)
		{
			// 충격량 → 회전 → 그 점의 속도. x * Skew(arm) == arm × x이므로 두 번째 외적에서 부호가 뒤집힌다
			const Matrix3x3 skewA = Matrix3x3::CreateSkew(_armA);
			const Matrix3x3 skewB = Matrix3x3::CreateSkew(_armB);
			const Matrix3x3 k = Matrix3x3::CreateDiagonal(_a.axisInverseMass + _b.axisInverseMass)
				- skewA * _a.inverseInertiaWorld * skewA - skewB * _b.inverseInertiaWorld * skewB;
			return HasLock(_a) || HasLock(_b)
				? InvertFree(k, (_a.inverseMass + _b.inverseMass) * MinLinearFreedom, _impulse) : k.Inversed();
		}

		// _axis에 수직인 회전만 없애는 질량. _response는 회전 충격량을 상대 각속도로 바꾸는 행렬이다.
		// _axis로 도는 속도에는 0을 곱한다
		Matrix3x3 ComputeSwingMass(const Matrix3x3& _response, const Vector3& _axis)
		{
			const Vector3 helper = std::abs(_axis.x) < 0.57f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
			const Vector3 u = Vector3::Cross(_axis, helper).Normalized();
			const Vector3 v = Vector3::Cross(_axis, u);

			const Float32 uu = Vector3::Dot(u * _response, u);
			const Float32 uv = Vector3::Dot(u * _response, v);
			const Float32 vv = Vector3::Dot(v * _response, v);
			const Float32 determinant = uu * vv - uv * uv;
			if (determinant <= uu * vv * std::numeric_limits<Float32>::epsilon())
			{
				return Matrix3x3::Zero();       // 둘 다 돌 수 없다
			}
			return (Outer(u, u) * vv - (Outer(u, v) + Outer(v, u)) * uv + Outer(v, v) * uu) * (1.0f / determinant);
		}

		// 만들 때의 방향에서 틀어진 회전. 월드 좌표
		Quaternion GetTurn(const Joint& _joint, const RigidBody& _a, const RigidBody& _b)
		{
			return _b.orientation * (_a.orientation * _joint.startRotation).Conjugate();
		}

		Vector3 GetArm(const RigidBody& _body, const Vector3& _localAnchor)
		{
			return Quaternion::RotateVector(_body.orientation, _localAnchor - _body.massData.localCenter);
		}

		Vector3 ComputeCorrectionSpeed(const Vector3& _error, Float32 _deltaTime)
		{
			const Vector3 speed = _error * (-CorrectionRate / _deltaTime);
			const Float32 length = speed.Length();
			return length > MaxCorrectionSpeed ? speed * (MaxCorrectionSpeed / length) : speed;
		}

		void ApplyAngularImpulse(RigidBody& _a, RigidBody& _b, const Vector3& _impulse)
		{
			_a.angularVelocity -= _impulse * _a.inverseInertiaWorld;
			_b.angularVelocity += _impulse * _b.inverseInertiaWorld;
		}

		void ApplyAngularCorrection(RigidBody& _a, RigidBody& _b, const Vector3& _impulse)
		{
			_a.angularCorrection -= _impulse * _a.inverseInertiaWorld;
			_b.angularCorrection += _impulse * _b.inverseInertiaWorld;
		}
	}

	Joint MakeJoint(const JointDesc& _desc, const RigidBody& _a, const RigidBody& _b)
	{
		const Pose poseA{ GetOrigin(_a), _a.orientation };
		const Pose poseB{ GetOrigin(_b), _b.orientation };
		const Vector3 anchorB = _desc.type == JointType::Distance ? _desc.anchorB : _desc.anchor;

		Joint joint;
		joint.settings = _desc;
		joint.settings.axis = _desc.axis.Normalized();
		joint.localAnchorA = poseA.InverseTransformPoint(_desc.anchor);
		joint.localAnchorB = poseB.InverseTransformPoint(anchorB);
		joint.localAxisA = Quaternion::RotateVector(_a.orientation.Conjugate(), joint.settings.axis);
		joint.localAxisB = Quaternion::RotateVector(_b.orientation.Conjugate(), joint.settings.axis);
		joint.startRotation = _a.orientation.Conjugate() * _b.orientation;
		joint.length = (anchorB - _desc.anchor).Length();
		return joint;
	}

	void ClearImpulses(Joint& _joint)
	{
		_joint.linearImpulse = Vector3();
		_joint.angularImpulse = Vector3();
		_joint.motorImpulse = 0.0f;
		_joint.limitImpulses[0] = 0.0f;
		_joint.limitImpulses[1] = 0.0f;
		_joint.totalLinearImpulse = Vector3();
	}

	Float32 ComputeHingeAngle(const Joint& _joint, const RigidBody& _a, const RigidBody& _b)
	{
		const Quaternion turn = GetTurn(_joint, _a, _b);
		const Vector3 axis = Quaternion::RotateVector(_a.orientation, _joint.localAxisA);
		const Float32 angle = 2.0f * std::atan2(Vector3::Dot(Vector3(turn.x, turn.y, turn.z), axis), turn.w);

		// 한 바퀴를 넘으면 값이 끊긴다. 끊기는 곳을 허용 범위의 정반대에 두어 한계를 조금 넘어도 반대쪽 한계로 보이지 않게 한다
		const JointDesc& settings = _joint.settings;
		const Float32 middle = settings.enableLimit ? (settings.lowerAngle + settings.upperAngle) * 0.5f : 0.0f;
		return middle + std::remainder(angle - middle, 2.0f * Pi);
	}

	void JointSolver::Clear()
	{
		constraints.Clear();
	}

	void JointSolver::Add(Joint& _joint, RigidBody& _a, RigidBody& _b)
	{
		_joint.totalLinearImpulse = Vector3();
		Constraint& constraint = constraints.Emplace();
		constraint.joint = &_joint;
		constraint.a = &_a;
		constraint.b = &_b;
	}

	void JointSolver::Prepare(Float32 _deltaTime)
	{
		deltaTime = _deltaTime;
		for (Constraint& constraint : constraints)
		{
			Joint& joint = *constraint.joint;
			const RigidBody& a = *constraint.a;
			const RigidBody& b = *constraint.b;
			constraint.armA = GetArm(a, joint.localAnchorA);
			constraint.armB = GetArm(b, joint.localAnchorB);

			const Vector3 gap = (b.centerOfMass - a.centerOfMass) + (constraint.armB - constraint.armA);
			if (joint.settings.type == JointType::Distance)
			{
				// 두 점을 잇는 방향만 막는다. 방향이 달라졌으므로 지난 충격량도 그쪽만 남긴다
				const Float32 distance = gap.Length();
				const Vector3 direction = distance > 0.0f ? gap / distance : Vector3(0.0f, 1.0f, 0.0f);
				const Float32 mass = ComputeMassAlong(a, b, constraint.armA, constraint.armB, direction);
				constraint.linearMass = Outer(direction, direction) * mass;
				constraint.linearError = direction * (distance - joint.length);
				joint.linearImpulse = mass > 0.0f ? direction * Vector3::Dot(joint.linearImpulse, direction) : Vector3();
			}
			else
			{
				constraint.linearMass = ComputePointMass(a, b, constraint.armA, constraint.armB, joint.linearImpulse);
				constraint.linearError = gap;
			}

			// 스프링 상수 대신 진동수와 감쇠비로 정한다. 그러면 질량이나 시간 간격이 달라져도 같은 모습으로 출렁인다
			// (Catto, GDC 2011 "Soft Constraints"). 다음 속도에 대한 식이라 지금 속도로 푸는 스프링보다 훨씬 안정적이다
			constraint.isSpring = joint.settings.frequency > 0.0f;
			if (constraint.isSpring)
			{
				const Float32 frequency = std::fmin(joint.settings.frequency, 1.0f / (_deltaTime * MinStepsPerCycle));
				const Float32 omega = 2.0f * Pi * frequency;
				const Float32 stiffness = 2.0f * joint.settings.dampingRatio + _deltaTime * omega;
				const Float32 strength = _deltaTime * omega * stiffness;
				constraint.errorRate = omega / stiffness;
				constraint.impulseScale = 1.0f / (1.0f + strength);
				constraint.massScale = strength * constraint.impulseScale;
			}

			if (joint.settings.type == JointType::Hinge || joint.settings.type == JointType::Fixed)
			{
				PrepareRotation(constraint, _deltaTime);
			}
		}
	}

	void JointSolver::PrepareRotation(Constraint& _constraint, Float32 _deltaTime)
	{
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;

		// 이은 점이 질량중심에서 멀면 회전을 고칠 때마다 그 점이 벌어지고, 점을 붙이면 다시 회전이 틀어진다
		// 번갈아 풀면 수백 번을 되풀이해도 다 맞지 않으므로, 회전 충격량에 점을 붙들 충격량을 처음부터 묶어서 준다
		// 스프링은 점을 단단히 붙들지 않으므로 묶지 않는다
		Matrix3x3 response = a.inverseInertiaWorld + b.inverseInertiaWorld;
		if (!_constraint.isSpring)
		{
			const Matrix3x3 pointFromTurn = (a.inverseInertiaWorld * Matrix3x3::CreateSkew(_constraint.armA)
				+ b.inverseInertiaWorld * Matrix3x3::CreateSkew(_constraint.armB)) * -1.0f;
			_constraint.holdPoint = pointFromTurn * _constraint.linearMass * -1.0f;
			response = response + _constraint.holdPoint * pointFromTurn.Transposed();
		}

		if (_constraint.joint->settings.type == JointType::Hinge)
		{
			PrepareHinge(_constraint, response, _deltaTime);
		}
		else
		{
			_constraint.angularMass = HasLock(a) || HasLock(b)
				? InvertFree(response, GetMinTurn(a, b, _constraint.armA, _constraint.armB), _constraint.joint->angularImpulse) : response.Inversed();
			_constraint.angularError = GetTurnVector(GetTurn(*_constraint.joint, a, b));
		}
	}

	void JointSolver::PrepareHinge(Constraint& _constraint, const Matrix3x3& _response, Float32 _deltaTime)
	{
		Joint& joint = *_constraint.joint;
		const JointDesc& settings = joint.settings;
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;

		const Vector3 axis = Quaternion::RotateVector(a.orientation, joint.localAxisA);
		const Vector3 axisB = Quaternion::RotateVector(b.orientation, joint.localAxisB);
		_constraint.axis = axis;
		const bool hasLock = HasLock(a) || HasLock(b);
		const Float32 minTurn = hasLock ? GetMinTurn(a, b, _constraint.armA, _constraint.armB) : 0.0f;
		if (hasLock)
		{
			const Matrix3x3 removeAxis = Matrix3x3() - Outer(axis, axis);
			_constraint.angularMass = InvertFree(removeAxis * _response * removeAxis, minTurn, joint.angularImpulse);
		}
		else
		{
			_constraint.angularMass = ComputeSwingMass(_response, axis);
		}
		_constraint.angularError = Vector3::Cross(axis, axisB);
		joint.angularImpulse -= axis * Vector3::Dot(joint.angularImpulse, axis);

		const Float32 k = Vector3::Dot(axis * _response, axis);
		_constraint.axisMass = k > minTurn ? 1.0f / k : 0.0f;

		// 토크가 아니라 이번에 줄 수 있는 충격량으로 막는다. 모터를 줄이거나 끄면 쌓인 값도 바로 줄어든다
		_constraint.maxMotorImpulse = _constraint.axisMass > 0.0f ? settings.maxMotorTorque * _deltaTime : 0.0f;
		joint.motorImpulse = std::fmax(-_constraint.maxMotorImpulse, std::fmin(joint.motorImpulse, _constraint.maxMotorImpulse));

		if (settings.enableLimit && _constraint.axisMass > 0.0f)
		{
			const Float32 angle = ComputeHingeAngle(joint, a, b);
			_constraint.limitGaps[0] = angle - settings.lowerAngle;
			_constraint.limitGaps[1] = settings.upperAngle - angle;
		}
		else
		{
			joint.limitImpulses[0] = 0.0f;
			joint.limitImpulses[1] = 0.0f;
		}
		_constraint.limitCorrections[0] = 0.0f;
		_constraint.limitCorrections[1] = 0.0f;
	}

	void JointSolver::WarmStart()
	{
		for (Constraint& constraint : constraints)
		{
			const Joint& joint = *constraint.joint;
			ApplyImpulse(*constraint.a, *constraint.b, constraint.armA, constraint.armB, joint.linearImpulse);
			ApplyAngularImpulse(*constraint.a, *constraint.b, joint.angularImpulse
				+ constraint.axis * (joint.motorImpulse + joint.limitImpulses[0] - joint.limitImpulses[1]));
		}
	}

	void JointSolver::SolveVelocities()
	{
		for (Constraint& constraint : constraints)
		{
			SolveVelocity(constraint);
		}
	}

	void JointSolver::SolveVelocity(Constraint& _constraint)
	{
		Joint& joint = *_constraint.joint;
		RigidBody& a = *_constraint.a;
		RigidBody& b = *_constraint.b;

		// 점을 먼저 붙인다. 그 뒤의 회전은 ApplyTurn이 점을 붙들고 하므로 다시 벌어지지 않는다
		const Vector3 velocity = GetRelativeVelocity(a, b, _constraint.armA, _constraint.armB) + _constraint.linearError * _constraint.errorRate;
		const Vector3 impulse = velocity * _constraint.linearMass * -_constraint.massScale - joint.linearImpulse * _constraint.impulseScale;
		joint.linearImpulse += impulse;
		ApplyImpulse(a, b, _constraint.armA, _constraint.armB, impulse);

		if (joint.settings.type == JointType::Hinge)
		{
			SolveHinge(_constraint);
		}
		if (joint.settings.type == JointType::Hinge || joint.settings.type == JointType::Fixed)
		{
			const Vector3 speed = b.angularVelocity - a.angularVelocity + _constraint.angularError * _constraint.errorRate;
			const Vector3 turn = speed * _constraint.angularMass * -_constraint.massScale - joint.angularImpulse * _constraint.impulseScale;
			joint.angularImpulse += turn;
			ApplyTurn(_constraint, turn);
		}
	}

	void JointSolver::ApplyTurn(Constraint& _constraint, const Vector3& _impulse)
	{
		const Vector3 hold = _impulse * _constraint.holdPoint;
		_constraint.joint->linearImpulse += hold;
		ApplyAngularImpulse(*_constraint.a, *_constraint.b, _impulse);
		ApplyImpulse(*_constraint.a, *_constraint.b, _constraint.armA, _constraint.armB, hold);
	}

	void JointSolver::ApplyTurnCorrection(Constraint& _constraint, const Vector3& _impulse)
	{
		ApplyAngularCorrection(*_constraint.a, *_constraint.b, _impulse);
		ApplyCorrection(*_constraint.a, *_constraint.b, _constraint.armA, _constraint.armB, _impulse * _constraint.holdPoint);
	}

	void JointSolver::SolveHinge(Constraint& _constraint)
	{
		Joint& joint = *_constraint.joint;
		RigidBody& a = *_constraint.a;
		RigidBody& b = *_constraint.b;

		if (_constraint.maxMotorImpulse > 0.0f)
		{
			const Float32 speed = Vector3::Dot(b.angularVelocity - a.angularVelocity, _constraint.axis);
			const Float32 wanted = joint.motorImpulse + (joint.settings.motorSpeed - speed) * _constraint.axisMass;
			const Float32 total = std::fmax(-_constraint.maxMotorImpulse, std::fmin(wanted, _constraint.maxMotorImpulse));
			ApplyTurn(_constraint, _constraint.axis * (total - joint.motorImpulse));
			joint.motorImpulse = total;
		}

		// 접촉과 같다. 한계 안쪽으로 밀 수만 있고, 아직 남았으면 이번에 딱 닿을 만큼까지는 다가가도 된다
		for (int i = 0; joint.settings.enableLimit && i < 2; ++i)
		{
			const Vector3 inward = _constraint.axis * (i == 0 ? 1.0f : -1.0f);
			const Float32 speed = Vector3::Dot(b.angularVelocity - a.angularVelocity, inward);
			const Float32 targetSpeed = -std::fmax(_constraint.limitGaps[i], 0.0f) / deltaTime;
			const Float32 total = std::fmax(joint.limitImpulses[i] + (targetSpeed - speed) * _constraint.axisMass, 0.0f);
			ApplyTurn(_constraint, inward * (total - joint.limitImpulses[i]));
			joint.limitImpulses[i] = total;
		}
	}

	void JointSolver::SolveCorrections()
	{
		for (UInt32 pass = 0; pass < CorrectionPasses; ++pass)
		{
			for (Constraint& constraint : constraints)
			{
				SolveCorrection(constraint);
			}
		}
	}

	void JointSolver::SolveCorrection(Constraint& _constraint)
	{
		const JointDesc& settings = _constraint.joint->settings;
		RigidBody& a = *_constraint.a;
		RigidBody& b = *_constraint.b;

		if (!_constraint.isSpring)
		{
			const Vector3 velocity = GetRelativeCorrection(a, b, _constraint.armA, _constraint.armB);
			ApplyCorrection(a, b, _constraint.armA, _constraint.armB,
				(ComputeCorrectionSpeed(_constraint.linearError, deltaTime) - velocity) * _constraint.linearMass);
		}
		for (int i = 0; settings.type == JointType::Hinge && settings.enableLimit && i < 2; ++i)
		{
			const Vector3 inward = _constraint.axis * (i == 0 ? 1.0f : -1.0f);
			const Float32 speed = Vector3::Dot(b.angularCorrection - a.angularCorrection, inward);
			// 아직 닿지 않은 쪽은 남은 만큼 다가가도 된다. 0으로 막으면 반대쪽 한계로 되돌아가는 것을 방해한다
			const Float32 gap = _constraint.limitGaps[i];
			const Float32 targetSpeed = gap > 0.0f ? -gap / deltaTime : std::fmin(-gap * CorrectionRate / deltaTime, MaxCorrectionSpeed);
			const Float32 total = std::fmax(_constraint.limitCorrections[i] + (targetSpeed - speed) * _constraint.axisMass, 0.0f);
			ApplyTurnCorrection(_constraint, inward * (total - _constraint.limitCorrections[i]));
			_constraint.limitCorrections[i] = total;
		}
		if (!_constraint.isSpring && (settings.type == JointType::Hinge || settings.type == JointType::Fixed))
		{
			const Vector3 speed = b.angularCorrection - a.angularCorrection;
			ApplyTurnCorrection(_constraint, (ComputeCorrectionSpeed(_constraint.angularError, deltaTime) - speed) * _constraint.angularMass);
		}
	}

	void JointSolver::AddTotals()
	{
		for (Constraint& constraint : constraints)
		{
			constraint.joint->totalLinearImpulse += constraint.joint->linearImpulse;
		}
	}
}
