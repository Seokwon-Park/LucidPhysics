#include "ContactSolver.h"

#include <cmath>

#include "SolverMath.h"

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
	}

	void ContactSolver::Clear()
	{
		constraints.Clear();
		isReversed = false;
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

	void ContactSolver::WarmStart()
	{
		for (const Constraint& constraint : constraints)
		{
			for (UInt32 i = 0; i < constraint.pointCount; ++i)
			{
				const Point& point = constraint.points[i];
				const Vector3 impulse = constraint.normal * point.normalImpulse
					+ constraint.tangents[0] * point.tangentImpulse[0]
					+ constraint.tangents[1] * point.tangentImpulse[1];
				ApplyImpulse(*constraint.a, *constraint.b, point.armA, point.armB, impulse);
			}
		}
	}

	// 한 방향으로만 풀면 탑의 한쪽 끝은 늘 덜 풀린 채로 남아 탑이 흔들린다. 번갈아 풀면 같은 계산량으로 훨씬 고르게 풀린다
	void ContactSolver::SolveVelocities()
	{
		const UInt32 count = static_cast<UInt32>(constraints.Size());
		for (UInt32 i = 0; i < count; ++i)
		{
			SolveVelocity(constraints[isReversed ? count - 1 - i : i]);
		}
		isReversed = !isReversed;
	}

	bool ContactSolver::StartBounces()
	{
		bool isBouncing = false;
		for (Constraint& constraint : constraints)
		{
			for (UInt32 i = 0; i < constraint.pointCount; ++i)
			{
				Point& point = constraint.points[i];
				if (constraint.restitution > 0.0f && point.startSpeed < -BounceThreshold && point.normalImpulse > 0.0f)
				{
					point.targetSpeed = -constraint.restitution * point.startSpeed;
					isBouncing = true;
				}
			}
		}
		return isBouncing;
	}

	void ContactSolver::StartCorrections()
	{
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
	}

	void ContactSolver::SolveCorrections()
	{
		for (Constraint& constraint : constraints)
		{
			SolveCorrection(constraint);
		}
	}

	void ContactSolver::AddTotals()
	{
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

		// 축을 잠가서 이제 풀 수 없는 방향이면 지난 충격량이 줄지 않고 계속 남는다
		_point.normalImpulse = _point.normalMass > 0.0f ? _point.normalImpulse : 0.0f;
		for (int k = 0; k < 2; ++k)
		{
			_point.tangentImpulse[k] = _point.tangentMass[k] > 0.0f ? _point.tangentImpulse[k] : 0.0f;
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
			const Float32 speed = Vector3::Dot(GetRelativeCorrection(a, b, point.armA, point.armB), _constraint.normal);

			const Float32 total = std::fmax(point.correctionImpulse + (point.correctionSpeed - speed) * point.normalMass, 0.0f);
			ApplyCorrection(a, b, point.armA, point.armB, _constraint.normal * (total - point.correctionImpulse));
			point.correctionImpulse = total;
		}
	}
}
