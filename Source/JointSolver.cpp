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

		constexpr Float32 NoLimit = 1e10f;

		// 축을 잠근 바디는 거의 못 움직이는 방향이 생긴다. 억지로 맞추면 충격량이 끝없이 커져 튕겨 나가므로 조금 무르게 푼다
		// 무르기(softness)는 충격량 1마다 봐주는 속도다. 팔이 길면 float으로 구한 작은 값을 믿을 수 없어, 행렬 크기의 이만큼은 늘 더한다
		constexpr Float32 MinFreedomRatio = 1e-3f;

		// 1 + cos(기운 각도)가 이보다 작으면 비틀림을 재지 않는다. 약 170도
		constexpr Float32 MinBend = 0.015f;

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

		// 대칭인 _matrix의 대각선에 _softness를 더한 역행렬. 음수인 고유값은 계산 오차이므로 0으로 본다
		Matrix3x3 InvertSoft(Matrix3x3 _matrix, Float32 _softness)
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
			for (int i = 0; i < 3; ++i)
			{
				const Vector3 axis(axes[i][0], axes[i][1], axes[i][2]);
				result = result + Outer(axis, axis) * (1.0f / (std::fmax(_matrix[i][i], 0.0f) + _softness));
			}
			return result;
		}

		// 회전의 MinLinearFreedom. 잠그지 않은 바디를 이은 점에 매달고 가장 돌리기 힘든 축으로 돌릴 때와 견준다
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

		// 이은 점에 준 충격량을 그 점의 상대 속도로 바꾸는 행렬
		Matrix3x3 ComputePointResponse(const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB)
		{
			// 충격량 → 회전 → 그 점의 속도. x * Skew(arm) == arm × x이므로 두 번째 외적에서 부호가 뒤집힌다
			const Matrix3x3 skewA = Matrix3x3::CreateSkew(_armA);
			const Matrix3x3 skewB = Matrix3x3::CreateSkew(_armB);
			return Matrix3x3::CreateDiagonal(_a.axisInverseMass + _b.axisInverseMass)
				- skewA * _a.inverseInertiaWorld * skewA - skewB * _b.inverseInertiaWorld * skewB;
		}

		Float32 GetSize(const Matrix3x3& _matrix)
		{
			return _matrix[0][0] + _matrix[1][1] + _matrix[2][2];
		}

		Float32 GetPointSoftness(const RigidBody& _a, const RigidBody& _b, const Matrix3x3& _response)
		{
			if (!HasLock(_a) && !HasLock(_b))
			{
				return 0.0f;
			}
			return std::fmax((_a.inverseMass + _b.inverseMass) * MinLinearFreedom, GetSize(_response) * MinFreedomRatio);
		}

		// 세 방향의 속도를 모두 없애는 질량
		Matrix3x3 ComputeMass(const Matrix3x3& _response, Float32 _softness)
		{
			return _softness > 0.0f ? InvertSoft(_response, _softness) : _response.Inversed();
		}

		// _axis에 수직인 속도만 없애는 질량. _response는 충격량을 상대 속도로 바꾸는 행렬이다. _axis 쪽 속도에는 0을 곱한다
		Matrix3x3 ComputeSideMass(const Matrix3x3& _response, const Vector3& _axis)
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
				return Matrix3x3::Zero();       // 둘 다 움직일 수 없다
			}
			return (Outer(u, u) * vv - (Outer(u, v) + Outer(v, u)) * uv + Outer(v, v) * uu) * (1.0f / determinant);
		}

		// 위와 같고 축을 잠근 바디도 받는다. _axis 쪽으로 쌓인 충격량은 지운다
		Matrix3x3 ComputeSideMass(const Matrix3x3& _response, const Vector3& _axis, Float32 _softness, Vector3& _impulse)
		{
			_impulse -= _axis * Vector3::Dot(_impulse, _axis);
			if (_softness <= 0.0f)
			{
				return ComputeSideMass(_response, _axis);
			}
			const Matrix3x3 removeAxis = Matrix3x3() - Outer(_axis, _axis);
			return removeAxis * InvertSoft(removeAxis * _response * removeAxis, _softness) * removeAxis;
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

		// A의 이은 점에서 B의 이은 점까지
		Vector3 GetGap(const Joint& _joint, const RigidBody& _a, const RigidBody& _b)
		{
			return (_b.centerOfMass - _a.centerOfMass) + (GetArm(_b, _joint.localAnchorB) - GetArm(_a, _joint.localAnchorA));
		}

		Vector3 GetAxisA(const Joint& _joint, const RigidBody& _a)
		{
			return Quaternion::RotateVector(_a.orientation, _joint.localAxisA);
		}

		Vector3 GetAxisB(const Joint& _joint, const RigidBody& _b)
		{
			return Quaternion::RotateVector(_b.orientation, _joint.localAxisB);
		}

		bool HoldsTurn(const JointDesc& _settings)
		{
			return _settings.type == JointType::Hinge || _settings.type == JointType::Fixed || _settings.type == JointType::Slider;
		}

		// 축의 + 쪽으로 준 충격량
		Float32 GetSum(const AxisImpulses& _impulses)
		{
			return _impulses.motor + _impulses.limits[0] - _impulses.limits[1];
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
		_joint.axisImpulses[0] = AxisImpulses();
		_joint.axisImpulses[1] = AxisImpulses();
		_joint.totalLinearImpulse = Vector3();
	}

	Float32 ComputeTwistAngle(const Joint& _joint, const RigidBody& _a, const RigidBody& _b)
	{
		const Quaternion turn = GetTurn(_joint, _a, _b);
		const Vector3 axis = GetAxisA(_joint, _a);
		const Float32 angle = 2.0f * std::atan2(Vector3::Dot(Vector3(turn.x, turn.y, turn.z), axis), turn.w);

		// 한 바퀴를 넘으면 값이 끊긴다. 끊기는 곳을 허용 범위의 정반대에 두어 한계를 조금 넘어도 반대쪽 한계로 보이지 않게 한다
		const JointDesc& settings = _joint.settings;
		const Float32 middle = settings.enableLimit ? (settings.lowerAngle + settings.upperAngle) * 0.5f : 0.0f;
		return middle + std::remainder(angle - middle, 2.0f * Pi);
	}

	Float32 ComputeConeAngle(const Joint& _joint, const RigidBody& _a, const RigidBody& _b)
	{
		// acos는 0과 π 근처에서 정확하지 않다
		const Vector3 axisA = GetAxisA(_joint, _a);
		const Vector3 axisB = GetAxisB(_joint, _b);
		return std::atan2(Vector3::Cross(axisA, axisB).Length(), Vector3::Dot(axisA, axisB));
	}

	Float32 ComputeSliderDistance(const Joint& _joint, const RigidBody& _a, const RigidBody& _b)
	{
		return Vector3::Dot(GetGap(_joint, _a, _b), GetAxisA(_joint, _a));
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
			constraint.linearSoftness = 0.0f;
			constraint.angularSoftness = 0.0f;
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
			else if (joint.settings.type == JointType::Slider)
			{
				// 축은 A에 붙어서 함께 돈다. A의 팔을 B 쪽 점까지 늘리면 그만큼이 식에 저절로 들어간다
				const Vector3 axis = GetAxisA(joint, a);
				constraint.armA += gap;
				const Matrix3x3 response = ComputePointResponse(a, b, constraint.armA, constraint.armB);
				constraint.linearSoftness = GetPointSoftness(a, b, response);
				constraint.linearMass = ComputeSideMass(response, axis, constraint.linearSoftness, joint.linearImpulse);
				constraint.linearError = gap - axis * Vector3::Dot(gap, axis);
			}
			else
			{
				const Matrix3x3 response = ComputePointResponse(a, b, constraint.armA, constraint.armB);
				constraint.linearSoftness = GetPointSoftness(a, b, response);
				constraint.linearMass = ComputeMass(response, constraint.linearSoftness);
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

			constraint.axisCount = 0;
			if (HoldsTurn(joint.settings)
				|| (joint.settings.type == JointType::Ball && (joint.settings.enableLimit || joint.settings.enableCone)))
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
		const bool hasLock = HasLock(a) || HasLock(b);
		_constraint.holdPoint = Matrix3x3::Zero();
		Matrix3x3 pointFromTurn = Matrix3x3::Zero();
		if (!_constraint.isSpring)
		{
			pointFromTurn = (a.inverseInertiaWorld * Matrix3x3::CreateSkew(_constraint.armA)
				+ b.inverseInertiaWorld * Matrix3x3::CreateSkew(_constraint.armB)) * -1.0f;
			_constraint.holdPoint = pointFromTurn * _constraint.linearMass * -1.0f;
			if (!hasLock)
			{
				response = response + _constraint.holdPoint * pointFromTurn.Transposed();
			}
		}
		if (hasLock)
		{
			// 위와 같은 값이다. 큰 수끼리 빼면 오차가 작은 값을 덮어 음수가 되기도 하므로, 두 바디가 얻는 에너지를 더해서 구한다
			_constraint.angularSoftness = std::fmax(GetMinTurn(a, b, _constraint.armA, _constraint.armB), GetSize(response) * MinFreedomRatio);
			const Matrix3x3& hold = _constraint.holdPoint;
			const Matrix3x3 turnA = Matrix3x3() + hold * Matrix3x3::CreateSkew(_constraint.armA);
			const Matrix3x3 turnB = Matrix3x3() + hold * Matrix3x3::CreateSkew(_constraint.armB);
			const Vector3 one(1.0f, 1.0f, 1.0f);
			response = turnA * a.inverseInertiaWorld * turnA.Transposed() + turnB * b.inverseInertiaWorld * turnB.Transposed()
				+ hold * Matrix3x3::CreateDiagonal(a.axisInverseMass + b.axisInverseMass + one * _constraint.linearSoftness) * hold.Transposed();
		}

		const JointType type = _constraint.joint->settings.type;
		if (type == JointType::Hinge)
		{
			PrepareHinge(_constraint, response, _deltaTime);
			return;
		}
		if (type == JointType::Ball)
		{
			PrepareBallLimits(_constraint, response);
			return;
		}
		_constraint.angularMass = ComputeMass(response, _constraint.angularSoftness);
		_constraint.angularError = GetTurnVector(GetTurn(*_constraint.joint, a, b));
		if (type == JointType::Slider)
		{
			PrepareSlider(_constraint, pointFromTurn, _deltaTime);
		}
	}

	void JointSolver::PrepareHinge(Constraint& _constraint, const Matrix3x3& _response, Float32 _deltaTime)
	{
		Joint& joint = *_constraint.joint;
		const JointDesc& settings = joint.settings;
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;

		const Vector3 direction = GetAxisA(joint, a);
		_constraint.angularMass = ComputeSideMass(_response, direction, _constraint.angularSoftness, joint.angularImpulse);
		_constraint.angularError = Vector3::Cross(direction, GetAxisB(joint, b));

		Axis& axis = AddAxis(_constraint, direction, Vector3::Dot(direction * _response, direction),
			_constraint.angularSoftness, settings.maxMotorTorque * _deltaTime);
		if (settings.enableLimit)
		{
			const Float32 angle = ComputeTwistAngle(joint, a, b);
			SetLimit(axis, angle - settings.lowerAngle, settings.upperAngle - angle);
		}
	}

	void JointSolver::PrepareSlider(Constraint& _constraint, const Matrix3x3& _pointFromTurn, Float32 _deltaTime)
	{
		Joint& joint = *_constraint.joint;
		const JointDesc& settings = joint.settings;
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;
		const Vector3 direction = GetAxisA(joint, a);
		const Matrix3x3 response = ComputePointResponse(a, b, _constraint.armA, _constraint.armB);

		// 질량중심에서 벗어난 점을 밀면 옆으로 벌어지고 돌기도 한다. 회전에 점을 묶은 것처럼 그것을 막을 충격량까지 묶어서 준다
		Vector3 push = direction;
		Vector3 pushTurn;
		if (!_constraint.isSpring)
		{
			push -= direction * response * _constraint.linearMass;
			pushTurn = push * _pointFromTurn.Transposed() * _constraint.angularMass * -1.0f;
			push += pushTurn * _constraint.holdPoint;
		}
		Float32 inverseMass = Vector3::Dot(push * response + pushTurn * _pointFromTurn, direction);
		if (_constraint.angularSoftness > 0.0f)
		{
			// PrepareRotation과 같은 까닭
			const Vector3 turnA = pushTurn + Vector3::Cross(_constraint.armA, push);
			const Vector3 turnB = pushTurn + Vector3::Cross(_constraint.armB, push);
			const Vector3 side = push - direction;
			inverseMass = Vector3::Dot(turnA * a.inverseInertiaWorld, turnA) + Vector3::Dot(turnB * b.inverseInertiaWorld, turnB)
				+ Vector3::Dot(push * (a.axisInverseMass + b.axisInverseMass), push)
				+ Vector3::Dot(side, side) * _constraint.linearSoftness + Vector3::Dot(pushTurn, pushTurn) * _constraint.angularSoftness;
		}

		Axis& axis = AddAxis(_constraint, direction, inverseMass, _constraint.linearSoftness, settings.maxMotorForce * _deltaTime);
		axis.push = push;
		axis.pushTurn = pushTurn;
		if (settings.enableLimit)
		{
			const Float32 distance = ComputeSliderDistance(joint, a, b);
			SetLimit(axis, distance - settings.lowerDistance, settings.upperDistance - distance);
		}
	}

	// 회전을 axis가 기우는 것과 axis로 비틀리는 것으로 나누어 따로 막는다
	void JointSolver::PrepareBallLimits(Constraint& _constraint, const Matrix3x3& _response)
	{
		Joint& joint = *_constraint.joint;
		const JointDesc& settings = joint.settings;
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;
		const Vector3 axisA = GetAxisA(joint, a);
		const Vector3 axisB = GetAxisB(joint, b);
		const Float32 softness = _constraint.angularSoftness;

		// 상대 각속도와 내적하면 비틀리는 빠르기가 되는 벡터. 두 axis의 가운데 방향이고, 많이 기울수록 길다
		// 반대쪽을 보면 비틀림이 정해지지 않으므로 그 근처에서는 막지 않는다
		const Float32 bend = 1.0f + Vector3::Dot(axisA, axisB);
		const bool canTwist = settings.enableLimit && bend > MinBend;
		const Vector3 twistDirection = canTwist ? (axisA + axisB) / bend : Vector3();
		Axis& twist = AddAxis(_constraint, twistDirection, Vector3::Dot(twistDirection * _response, twistDirection), softness, 0.0f);
		if (canTwist)
		{
			const Float32 angle = ComputeTwistAngle(joint, a, b);
			SetLimit(twist, angle - settings.lowerAngle, settings.upperAngle - angle);
		}

		// 벌어진 쪽으로 더 벌어지는 축. 거의 겹쳐 있거나 정반대면 어느 쪽인지 알 수 없으니 아무 수직인 축이나 쓴다
		Vector3 coneDirection = Vector3::Cross(axisA, axisB);
		if (coneDirection.Length() < 1e-5f)
		{
			coneDirection = Vector3::Cross(axisA, std::abs(axisA.x) < 0.57f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f));
		}
		coneDirection.Normalize();

		// 벌어진 쪽이 달라졌으면 지난 충격량도 그만큼만 남긴다
		joint.axisImpulses[1].limits[1] *= std::fmax(Vector3::Dot(coneDirection, joint.coneAxis), 0.0f);
		joint.coneAxis = coneDirection;
		Axis& cone = AddAxis(_constraint, coneDirection, Vector3::Dot(coneDirection * _response, coneDirection), softness, 0.0f);
		if (settings.enableCone)
		{
			SetLimit(cone, NoLimit, settings.coneAngle - ComputeConeAngle(joint, a, b));
		}
	}

	JointSolver::Axis& JointSolver::AddAxis(
		Constraint& _constraint, const Vector3& _direction, Float32 _inverseMass, Float32 _softness, Float32 _maxMotorImpulse)
	{
		AxisImpulses& impulses = _constraint.joint->axisImpulses[_constraint.axisCount];
		Axis& axis = _constraint.axes[_constraint.axisCount++];
		axis = Axis();
		axis.direction = _direction;
		axis.softness = _softness;
		axis.mass = _inverseMass > 0.0f ? 1.0f / (_inverseMass + _softness) : 0.0f;

		// 힘이 아니라 이번에 줄 수 있는 충격량으로 막는다. 모터를 줄이거나 끄면 쌓인 값도 바로 줄어든다
		axis.maxMotorImpulse = axis.mass > 0.0f ? _maxMotorImpulse : 0.0f;
		impulses.motor = std::fmax(-axis.maxMotorImpulse, std::fmin(impulses.motor, axis.maxMotorImpulse));
		if (axis.mass <= 0.0f)
		{
			impulses.limits[0] = 0.0f;
			impulses.limits[1] = 0.0f;
		}
		return axis;
	}

	void JointSolver::SetLimit(Axis& _axis, Float32 _lowerGap, Float32 _upperGap)
	{
		_axis.hasLimit = _axis.mass > 0.0f;
		_axis.gaps[0] = _lowerGap;
		_axis.gaps[1] = _upperGap;
	}

	void JointSolver::WarmStart()
	{
		for (Constraint& constraint : constraints)
		{
			const Joint& joint = *constraint.joint;
			Vector3 impulse = joint.linearImpulse;
			Vector3 turn = joint.angularImpulse;
			for (UInt32 i = 0; i < constraint.axisCount; ++i)
			{
				(joint.settings.type == JointType::Slider ? impulse : turn) += constraint.axes[i].direction * GetSum(joint.axisImpulses[i]);
			}
			ApplyImpulse(*constraint.a, *constraint.b, constraint.armA, constraint.armB, impulse);
			ApplyAngularImpulse(*constraint.a, *constraint.b, turn);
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
		const Vector3 velocity = GetRelativeVelocity(a, b, _constraint.armA, _constraint.armB) + _constraint.linearError * _constraint.errorRate
			+ joint.linearImpulse * _constraint.linearSoftness;
		const Vector3 impulse = velocity * _constraint.linearMass * -_constraint.massScale - joint.linearImpulse * _constraint.impulseScale;
		joint.linearImpulse += impulse;
		ApplyImpulse(a, b, _constraint.armA, _constraint.armB, impulse);

		// Slider의 축은 회전과 점을 모두 붙들고 밀므로 맨 나중에 풀면 다 맞는다
		if (joint.settings.type == JointType::Slider)
		{
			SolveTurn(_constraint);
			SolveAxes(_constraint);
		}
		else
		{
			SolveAxes(_constraint);
			SolveTurn(_constraint);
		}
	}

	void JointSolver::SolveTurn(Constraint& _constraint)
	{
		Joint& joint = *_constraint.joint;
		if (HoldsTurn(joint.settings))
		{
			const Vector3 speed = _constraint.b->angularVelocity - _constraint.a->angularVelocity + _constraint.angularError * _constraint.errorRate
				+ joint.angularImpulse * _constraint.angularSoftness;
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

	void JointSolver::ApplyAxis(Constraint& _constraint, const Axis& _axis, Float32 _impulse)
	{
		Joint& joint = *_constraint.joint;
		if (joint.settings.type != JointType::Slider)
		{
			ApplyTurn(_constraint, _axis.direction * _impulse);
			return;
		}
		joint.linearImpulse += (_axis.push - _axis.direction) * _impulse;
		joint.angularImpulse += _axis.pushTurn * _impulse;
		ApplyImpulse(*_constraint.a, *_constraint.b, _constraint.armA, _constraint.armB, _axis.push * _impulse);
		ApplyAngularImpulse(*_constraint.a, *_constraint.b, _axis.pushTurn * _impulse);
	}

	void JointSolver::ApplyAxisCorrection(Constraint& _constraint, const Axis& _axis, Float32 _impulse)
	{
		if (_constraint.joint->settings.type != JointType::Slider)
		{
			ApplyTurnCorrection(_constraint, _axis.direction * _impulse);
			return;
		}
		ApplyCorrection(*_constraint.a, *_constraint.b, _constraint.armA, _constraint.armB, _axis.push * _impulse);
		ApplyAngularCorrection(*_constraint.a, *_constraint.b, _axis.pushTurn * _impulse);
	}

	void JointSolver::SolveAxes(Constraint& _constraint)
	{
		Joint& joint = *_constraint.joint;
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;
		const auto getSpeed = [&](const Axis& _axis)
		{
			return Vector3::Dot(joint.settings.type == JointType::Slider
				? GetRelativeVelocity(a, b, _constraint.armA, _constraint.armB) : b.angularVelocity - a.angularVelocity, _axis.direction);
		};
		for (UInt32 i = 0; i < _constraint.axisCount; ++i)
		{
			const Axis& axis = _constraint.axes[i];
			AxisImpulses& impulses = joint.axisImpulses[i];
			if (axis.maxMotorImpulse > 0.0f)
			{
				const Float32 wanted = impulses.motor + (joint.settings.motorSpeed - getSpeed(axis) - impulses.motor * axis.softness) * axis.mass;
				const Float32 total = std::fmax(-axis.maxMotorImpulse, std::fmin(wanted, axis.maxMotorImpulse));
				ApplyAxis(_constraint, axis, total - impulses.motor);
				impulses.motor = total;
			}

			// 접촉과 같다. 한계 안쪽으로 밀 수만 있고, 아직 남았으면 이번에 딱 닿을 만큼까지는 다가가도 된다
			for (int k = 0; axis.hasLimit && k < 2; ++k)
			{
				const Float32 inward = k == 0 ? 1.0f : -1.0f;
				const Float32 targetSpeed = -std::fmax(axis.gaps[k], 0.0f) / deltaTime;
				const Float32 total = std::fmax(impulses.limits[k] + (targetSpeed - getSpeed(axis) * inward - impulses.limits[k] * axis.softness) * axis.mass, 0.0f);
				ApplyAxis(_constraint, axis, (total - impulses.limits[k]) * inward);
				impulses.limits[k] = total;
			}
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
		RigidBody& a = *_constraint.a;
		RigidBody& b = *_constraint.b;
		if (!_constraint.isSpring)
		{
			const Vector3 velocity = GetRelativeCorrection(a, b, _constraint.armA, _constraint.armB);
			ApplyCorrection(a, b, _constraint.armA, _constraint.armB,
				(ComputeCorrectionSpeed(_constraint.linearError, deltaTime) - velocity) * _constraint.linearMass);
		}
		if (_constraint.joint->settings.type == JointType::Slider)
		{
			SolveTurnCorrection(_constraint);
			SolveAxisCorrections(_constraint);
		}
		else
		{
			SolveAxisCorrections(_constraint);
			SolveTurnCorrection(_constraint);
		}
	}

	void JointSolver::SolveTurnCorrection(Constraint& _constraint)
	{
		if (!_constraint.isSpring && HoldsTurn(_constraint.joint->settings))
		{
			const Vector3 speed = _constraint.b->angularCorrection - _constraint.a->angularCorrection;
			ApplyTurnCorrection(_constraint, (ComputeCorrectionSpeed(_constraint.angularError, deltaTime) - speed) * _constraint.angularMass);
		}
	}

	void JointSolver::SolveAxisCorrections(Constraint& _constraint)
	{
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;
		for (UInt32 i = 0; i < _constraint.axisCount; ++i)
		{
			Axis& axis = _constraint.axes[i];
			for (int k = 0; axis.hasLimit && k < 2; ++k)
			{
				const Float32 inward = k == 0 ? 1.0f : -1.0f;
				const Float32 speed = Vector3::Dot(_constraint.joint->settings.type == JointType::Slider
					? GetRelativeCorrection(a, b, _constraint.armA, _constraint.armB) : b.angularCorrection - a.angularCorrection, axis.direction) * inward;
				// 아직 닿지 않은 쪽은 남은 만큼 다가가도 된다. 0으로 막으면 반대쪽 한계로 되돌아가는 것을 방해한다
				const Float32 gap = axis.gaps[k];
				const Float32 targetSpeed = gap > 0.0f ? -gap / deltaTime : std::fmin(-gap * CorrectionRate / deltaTime, MaxCorrectionSpeed);
				const Float32 total = std::fmax(axis.corrections[k] + (targetSpeed - speed) * axis.mass, 0.0f);
				ApplyAxisCorrection(_constraint, axis, (total - axis.corrections[k]) * inward);
				axis.corrections[k] = total;
			}
		}
	}

	void JointSolver::AddTotals()
	{
		for (Constraint& constraint : constraints)
		{
			Joint& joint = *constraint.joint;
			joint.totalLinearImpulse += joint.linearImpulse;
			if (joint.settings.type == JointType::Slider)
			{
				joint.totalLinearImpulse += constraint.axes[0].direction * GetSum(joint.axisImpulses[0]);
			}
		}
	}
}
