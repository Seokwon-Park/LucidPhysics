#pragma once
#include "DreamTL/Array.h"

#include "Lucid/World.h"

namespace Lucid
{
	// 질량은 역수로 쓴다. 0이면 무한히 무거운 것이라, Static과 Kinematic을 따로 나누지 않아도 된다
	struct RigidBody
	{
		BodyType type = BodyType::Dynamic;
		bool enableGyroscopic = false;
		bool hasMoved = true;           // 접촉을 찾은 뒤로 자세가 바뀌었을 수 있다

		Vector3 centerOfMass;           // 월드 좌표. 바디 원점이 아니라 이 점을 움직인다
		Quaternion orientation;
		Vector3 linearVelocity;
		Vector3 angularVelocity;        // 월드 좌표
		Vector3 force;                  // Step이 끝나면 0
		Vector3 torque;

		// 파고든 것을 밀어내는 속도. 이번 Step의 위치에만 쓰고 버린다 (ContactSolver.h)
		Vector3 linearCorrection;
		Vector3 angularCorrection;

		MassData massData;
		Float32 inverseMass = 0.0f;
		Matrix3x3 inverseInertiaLocal = Matrix3x3::Zero();
		Matrix3x3 inverseInertiaWorld = Matrix3x3::Zero();     // 방향이 바뀔 때마다 다시 계산

		Float32 linearDamping = 0.0f;
		Float32 angularDamping = 0.0f;
		Float32 gravityScale = 1.0f;
		UInt64 userData = 0;
		DreamTL::Array<ShapeId> shapes;
		DreamTL::Array<JointId> joints;
	};

	[[nodiscard]] Vector3 GetOrigin(const RigidBody& _body);
	void SetPose(RigidBody& _body, const Vector3& _origin, const Quaternion& _orientation);
	void SetMass(RigidBody& _body, const MassData& _massData);

	void IntegrateVelocity(RigidBody& _body, const Vector3& _gravity, Float32 _deltaTime);
	void IntegratePosition(RigidBody& _body, Float32 _deltaTime);
}
