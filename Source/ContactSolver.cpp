#include "ContactSolver.h"

#include <cmath>

namespace Lucid
{
	namespace
	{
		// 이만큼 파고든 것은 그대로 둔다. 0까지 밀어내면 접촉이 붙었다 떨어졌다 하며 떤다
		constexpr Float32 AllowedPenetration = 0.005f;

		// 한 번에 남은 침투의 이만큼을 밀어낸다. 빨리 밀어낼수록 흔들린다
		constexpr Float32 CorrectionRate = 0.2f;
		constexpr Float32 MaxCorrectionSpeed = 3.0f;

		// 이보다 느리게 부딪히면 튀지 않는다. 가만히 놓인 물체가 중력 때문에 계속 튀는 것을 막는다
		constexpr Float32 BounceThreshold = 1.0f;

		Vector3 GetRelativeVelocity(const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB)
		{
			return _b.linearVelocity + Vector3::Cross(_b.angularVelocity, _armB)
				- _a.linearVelocity - Vector3::Cross(_a.angularVelocity, _armA);
		}

		Float32 ComputeMassAlong(const RigidBody& _a, const RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _direction)
		{
			const Vector3 turnA = Vector3::Cross(_armA, _direction);
			const Vector3 turnB = Vector3::Cross(_armB, _direction);
			const Float32 k = _a.inverseMass + _b.inverseMass
				+ Vector3::Dot(turnA, turnA * _a.inverseInertiaWorld)
				+ Vector3::Dot(turnB, turnB * _b.inverseInertiaWorld);
			LUCID_ASSERT(k > 0.0f);     // 둘 다 움직일 수 없는 쌍은 접촉을 만들지 않는다
			return 1.0f / k;
		}

		// B를 _impulse만큼, A를 그 반대로 민다
		void ApplyImpulse(RigidBody& _a, RigidBody& _b, const Vector3& _armA, const Vector3& _armB, const Vector3& _impulse)
		{
			_a.linearVelocity -= _impulse * _a.inverseMass;
			_a.angularVelocity -= Vector3::Cross(_armA, _impulse) * _a.inverseInertiaWorld;
			_b.linearVelocity += _impulse * _b.inverseMass;
			_b.angularVelocity += Vector3::Cross(_armB, _impulse) * _b.inverseInertiaWorld;
		}
	}

	void ContactSolver::Clear()
	{
		constraints.Clear();
	}

	void ContactSolver::Add(Manifold& _manifold, RigidBody& _a, RigidBody& _b, Float32 _friction, Float32 _restitution)
	{
		Constraint& constraint = constraints.Emplace();
		constraint.manifold = &_manifold;
		constraint.a = &_a;
		constraint.b = &_b;
		constraint.friction = _friction;
		constraint.restitution = _restitution;

		// 마찰 방향은 법선만 보고 정한다. 미끄러지는 방향으로 정하면 멈춘 물체에서는 매번 달라져 제자리에서 돈다
		constraint.normal = _manifold.normal;
		const Vector3 helper = std::abs(_manifold.normal.x) < 0.57f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
		constraint.tangents[0] = Vector3::Cross(_manifold.normal, helper).Normalized();
		constraint.tangents[1] = Vector3::Cross(_manifold.normal, constraint.tangents[0]);

		constraint.pointCount = _manifold.pointCount;
		for (UInt32 i = 0; i < _manifold.pointCount; ++i)
		{
			const ContactPoint& source = _manifold.points[i];
			Point& point = constraint.points[i];
			point.localArmA = Quaternion::RotateVector(_a.orientation.Conjugate(), source.position - _a.centerOfMass);
			point.localArmB = Quaternion::RotateVector(_b.orientation.Conjugate(), source.position - _b.centerOfMass);
			point.startSeparation = source.separation;
			point.normalImpulse = std::fmax(Vector3::Dot(source.startImpulse, constraint.normal), 0.0f);
			for (int k = 0; k < 2; ++k)
			{
				point.tangentImpulse[k] = Vector3::Dot(source.startImpulse, constraint.tangents[k]);
			}
		}
	}

	void ContactSolver::Prepare(Float32 _deltaTime)
	{
		for (Constraint& constraint : constraints)
		{
			for (UInt32 i = 0; i < constraint.pointCount; ++i)
			{
				PreparePoint(constraint, constraint.points[i], _deltaTime);
			}
		}
	}

	void ContactSolver::Solve(UInt32 _velocityIterations, UInt32 _positionIterations)
	{
		for (Constraint& constraint : constraints)
		{
			WarmStart(constraint);
		}
		for (UInt32 i = 0; i < _velocityIterations; ++i)
		{
			for (Constraint& constraint : constraints)
			{
				SolveVelocity(constraint);
			}
		}

		// 정말로 부딪힌 점이 어디인지는 풀어 봐야 안다. 그 점의 목표를 튀는 속도로 바꾸고 다시 푼다
		bool isBouncing = false;
		for (Constraint& constraint : constraints)
		{
			isBouncing |= StartBounce(constraint);
		}
		for (UInt32 i = 0; isBouncing && i < _velocityIterations; ++i)
		{
			for (Constraint& constraint : constraints)
			{
				SolveVelocity(constraint);
			}
		}

		// 이미 떨어지는 중이면 그만큼 덜 밀어낸다. 더하면 튀는 공이 튈 때마다 높아진다
		for (Constraint& constraint : constraints)
		{
			for (UInt32 i = 0; i < constraint.pointCount; ++i)
			{
				Point& point = constraint.points[i];
				const Vector3 velocity = GetRelativeVelocity(*constraint.a, *constraint.b, point.armA, point.armB);
				point.correctionSpeed -= std::fmax(Vector3::Dot(velocity, constraint.normal), 0.0f);
			}
		}
		for (UInt32 i = 0; i < _positionIterations; ++i)
		{
			for (Constraint& constraint : constraints)
			{
				SolveCorrection(constraint);
			}
		}

		for (Constraint& constraint : constraints)
		{
			for (UInt32 i = 0; i < constraint.pointCount; ++i)
			{
				Point& point = constraint.points[i];
				point.totalNormalImpulse += point.normalImpulse;
				point.totalFrictionImpulse += constraint.tangents[0] * point.tangentImpulse[0]
					+ constraint.tangents[1] * point.tangentImpulse[1];
			}
		}
	}

	void ContactSolver::StoreImpulses()
	{
		for (const Constraint& constraint : constraints)
		{
			for (UInt32 i = 0; i < constraint.pointCount; ++i)
			{
				const Point& point = constraint.points[i];
				ContactPoint& target = constraint.manifold->points[i];
				target.normalImpulse = point.totalNormalImpulse;
				target.frictionImpulse = point.totalFrictionImpulse;
				target.startImpulse = constraint.normal * point.normalImpulse
					+ constraint.tangents[0] * point.tangentImpulse[0]
					+ constraint.tangents[1] * point.tangentImpulse[1];
			}
		}
	}

	void ContactSolver::PreparePoint(const Constraint& _constraint, Point& _point, Float32 _deltaTime)
	{
		const RigidBody& a = *_constraint.a;
		const RigidBody& b = *_constraint.b;
		_point.armA = Quaternion::RotateVector(a.orientation, _point.localArmA);
		_point.armB = Quaternion::RotateVector(b.orientation, _point.localArmB);

		// 접촉을 찾았을 때는 두 바디에 붙은 점이 같은 자리였다. 그 뒤로 벌어진 만큼을 더하면 지금 거리다
		const Vector3 moved = (b.centerOfMass + _point.armB) - (a.centerOfMass + _point.armA);
		const Float32 separation = _point.startSeparation + Vector3::Dot(moved, _constraint.normal);

		// 아직 떨어져 있으면 이번에 딱 닿을 만큼까지는 다가와도 된다
		_point.targetSpeed = -std::fmax(separation, 0.0f) / _deltaTime;
		_point.correctionSpeed = std::fmin(
			std::fmax(-separation - AllowedPenetration, 0.0f) * CorrectionRate / _deltaTime, MaxCorrectionSpeed);
		_point.correctionImpulse = 0.0f;
		_point.startSpeed = Vector3::Dot(GetRelativeVelocity(a, b, _point.armA, _point.armB), _constraint.normal);

		_point.normalMass = ComputeMassAlong(a, b, _point.armA, _point.armB, _constraint.normal);
		for (int k = 0; k < 2; ++k)
		{
			_point.tangentMass[k] = ComputeMassAlong(a, b, _point.armA, _point.armB, _constraint.tangents[k]);
		}
	}

	void ContactSolver::WarmStart(Constraint& _constraint)
	{
		for (UInt32 i = 0; i < _constraint.pointCount; ++i)
		{
			const Point& point = _constraint.points[i];
			const Vector3 impulse = _constraint.normal * point.normalImpulse
				+ _constraint.tangents[0] * point.tangentImpulse[0]
				+ _constraint.tangents[1] * point.tangentImpulse[1];
			ApplyImpulse(*_constraint.a, *_constraint.b, point.armA, point.armB, impulse);
		}
	}

	void ContactSolver::SolveVelocity(Constraint& _constraint)
	{
		RigidBody& a = *_constraint.a;
		RigidBody& b = *_constraint.b;

		// 파고들지 않는 것이 더 중요하므로 마찰을 먼저, 법선을 나중에 푼다
		for (UInt32 i = 0; i < _constraint.pointCount; ++i)
		{
			Point& point = _constraint.points[i];
			const Vector3 velocity = GetRelativeVelocity(a, b, point.armA, point.armB);

			Float32 total[2];
			for (int k = 0; k < 2; ++k)
			{
				total[k] = point.tangentImpulse[k] - Vector3::Dot(velocity, _constraint.tangents[k]) * point.tangentMass[k];
			}

			// 마찰은 누르는 힘에 비례하는 크기까지만 버틴다. 이번 변화량이 아니라 쌓인 값을 자른다
			const Float32 limit = _constraint.friction * point.normalImpulse;
			const Float32 length = std::sqrt(total[0] * total[0] + total[1] * total[1]);
			const Float32 scale = length > limit ? limit / length : 1.0f;

			Vector3 impulse;
			for (int k = 0; k < 2; ++k)
			{
				total[k] *= scale;
				impulse += _constraint.tangents[k] * (total[k] - point.tangentImpulse[k]);
				point.tangentImpulse[k] = total[k];
			}
			ApplyImpulse(a, b, point.armA, point.armB, impulse);
		}

		for (UInt32 i = 0; i < _constraint.pointCount; ++i)
		{
			Point& point = _constraint.points[i];
			const Float32 speed = Vector3::Dot(GetRelativeVelocity(a, b, point.armA, point.armB), _constraint.normal);

			// 밀 수만 있고 당길 수는 없다. 쌓인 값을 잘라야 앞에서 너무 민 것을 되돌릴 수 있다
			const Float32 total = std::fmax(point.normalImpulse + (point.targetSpeed - speed) * point.normalMass, 0.0f);
			ApplyImpulse(a, b, point.armA, point.armB, _constraint.normal * (total - point.normalImpulse));
			point.normalImpulse = total;
		}
	}

	void ContactSolver::SolveCorrection(Constraint& _constraint)
	{
		RigidBody& a = *_constraint.a;
		RigidBody& b = *_constraint.b;
		for (UInt32 i = 0; i < _constraint.pointCount; ++i)
		{
			Point& point = _constraint.points[i];
			const Vector3 velocity = b.linearCorrection + Vector3::Cross(b.angularCorrection, point.armB)
				- a.linearCorrection - Vector3::Cross(a.angularCorrection, point.armA);
			const Float32 speed = Vector3::Dot(velocity, _constraint.normal);

			const Float32 total = std::fmax(point.correctionImpulse + (point.correctionSpeed - speed) * point.normalMass, 0.0f);
			const Vector3 impulse = _constraint.normal * (total - point.correctionImpulse);
			point.correctionImpulse = total;

			a.linearCorrection -= impulse * a.inverseMass;
			a.angularCorrection -= Vector3::Cross(point.armA, impulse) * a.inverseInertiaWorld;
			b.linearCorrection += impulse * b.inverseMass;
			b.angularCorrection += Vector3::Cross(point.armB, impulse) * b.inverseInertiaWorld;
		}
	}

	bool ContactSolver::StartBounce(Constraint& _constraint)
	{
		bool isBouncing = false;
		for (UInt32 i = 0; i < _constraint.pointCount; ++i)
		{
			Point& point = _constraint.points[i];
			if (_constraint.restitution > 0.0f && point.startSpeed < -BounceThreshold && point.normalImpulse > 0.0f)
			{
				point.targetSpeed = -_constraint.restitution * point.startSpeed;
				isBouncing = true;
			}
		}
		return isBouncing;
	}
}
