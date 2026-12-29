#pragma once
#include "DreamTL/Array.h"

#include "Lucid/Joint.h"
#include "RigidBody.h"

namespace Lucid
{
	// 위치는 바디 원점, 방향은 바디 좌표 기준이다
	struct Joint
	{
		JointDesc settings;
		Vector3 localAnchorA;
		Vector3 localAnchorB;
		Vector3 localAxisA;
		Vector3 localAxisB;
		Quaternion startRotation;           // 만들 때 A에서 본 B의 방향
		Float32 length = 0.0f;              // Distance가 지킬 거리

		// 지난번에 준 충격량. 다음에 풀 때 여기서 시작한다. 월드 좌표이고 B가 받은 쪽이다
		Vector3 linearImpulse;
		Vector3 angularImpulse;
		Float32 motorImpulse = 0.0f;
		Float32 limitImpulses[2] = {};      // 아래 한계, 위 한계

		Vector3 totalLinearImpulse;         // Step 전체에서 준 값
	};

	[[nodiscard]] Joint MakeJoint(const JointDesc& _desc, const RigidBody& _a, const RigidBody& _b);
	void ClearImpulses(Joint& _joint);

	// 만들 때의 자세에서 axis로 얼마나 돌았는지. 한계가 있으면 그 가운데에서 ±π, 없으면 0에서 ±π 안의 값이다
	[[nodiscard]] Float32 ComputeHingeAngle(const Joint& _joint, const RigidBody& _a, const RigidBody& _b);

	// 이은 자리가 벌어지지 않도록 속도를 고친다. 방법은 ContactSolver와 같고, 같은 반복 안에서 번갈아 푼다
	//
	// 종류마다 식을 따로 두지 않는다. 모두 "점의 속도 셋 + 회전 속도 셋"에서 막을 방향만 골라 0으로 만든다
	// 어느 방향을 막는지는 Prepare가 정하는 linearMass와 angularMass에 들어 있다
	class JointSolver
	{
	public:
		void Clear();
		void Add(Joint& _joint, RigidBody& _a, RigidBody& _b);          // 다음 Clear까지 인자를 가리키고 있는다

		void Prepare(Float32 _deltaTime);
		void WarmStart();
		void SolveVelocities();
		void SolveCorrections();
		void AddTotals();

	private:
		struct Constraint
		{
			Joint* joint = nullptr;
			RigidBody* a = nullptr;
			RigidBody* b = nullptr;

			// 아래는 Prepare가 바디의 지금 자세로 채운다
			Vector3 armA;                   // 질량중심에서 이은 점까지, 월드 좌표
			Vector3 armB;

			// 속도에 곱하면 그 속도를 없애는 충격량이 된다. 막지 않는 방향은 0으로 만든다
			Matrix3x3 linearMass = Matrix3x3::Zero();
			Matrix3x3 angularMass = Matrix3x3::Zero();
			// 회전 충격량에 곱하면, 그 회전 때문에 이은 점이 벌어지지 않게 함께 줄 충격량이 된다
			Matrix3x3 holdPoint = Matrix3x3::Zero();

			Vector3 linearError;            // 벌어진 만큼
			Vector3 angularError;           // 틀어진 만큼. 축 × 라디안

			// 스프링이 아니면 속도만 0으로 만들고(1, 0, 0), 벌어진 것은 SolveCorrections가 고친다
			bool isSpring = false;
			Float32 massScale = 1.0f;
			Float32 impulseScale = 0.0f;
			Float32 errorRate = 0.0f;

			// Hinge만
			Vector3 axis;
			Float32 axisMass = 0.0f;
			Float32 maxMotorImpulse = 0.0f;
			Float32 limitGaps[2] = {};      // 한계까지 남은 각도. 음수면 넘었다
			Float32 limitCorrections[2] = {};
		};

		void PrepareRotation(Constraint& _constraint, Float32 _deltaTime);
		void PrepareHinge(Constraint& _constraint, const Matrix3x3& _response, Float32 _deltaTime);
		void SolveVelocity(Constraint& _constraint);
		void SolveHinge(Constraint& _constraint);
		void SolveCorrection(Constraint& _constraint);
		void ApplyTurn(Constraint& _constraint, const Vector3& _impulse);
		void ApplyTurnCorrection(Constraint& _constraint, const Vector3& _impulse);

	private:
		DreamTL::Array<Constraint> constraints;
		Float32 deltaTime = 0.0f;
	};
}
