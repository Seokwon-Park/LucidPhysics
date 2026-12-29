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
		bool allowSleep = true;
		bool isBullet = false;
		bool isAwake = false;           // Dynamic만
		bool isActive = false;          // 이번 Step에 움직이거나 옮겨졌다. 둘 다 아닌 쌍은 볼 필요가 없다
		bool hasMoved = true;           // 지난 Step이 시작한 뒤로 자세가 바뀌었을 수 있다

		Vector3 centerOfMass;           // 월드 좌표. 바디 원점이 아니라 이 점을 움직인다
		Quaternion orientation;
		Vector3 linearVelocity;
		Vector3 angularVelocity;        // 월드 좌표
		Vector3 force;                  // Step이 끝나면 0
		Vector3 torque;

		// 파고든 것을 밀어내는 속도. 이번 Step의 위치에만 쓰고 버린다 (ContactSolver.h)
		Vector3 linearCorrection;
		Vector3 angularCorrection;

		Vector3 startCenter;            // Step이 시작할 때의 centerOfMass와 orientation
		Quaternion startOrientation;

		Float32 sleepTime = 0.0f;       // 거의 멈춰 있은 시간
		BodyId nextInIsland;            // 함께 잠든 바디들을 고리로 잇는다. 깨어 있으면 비어 있다

		MassData massData;
		Float32 inverseMass = 0.0f;
		Vector3 axisInverseMass;        // 잠근 축은 0, 나머지는 inverseMass
		Matrix3x3 inverseInertiaLocal = Matrix3x3::Zero();
		Matrix3x3 inverseInertiaWorld = Matrix3x3::Zero();     // 방향이 바뀔 때마다 다시 계산. 잠근 축의 행과 열은 0

		Float32 linearDamping = 0.0f;
		Float32 angularDamping = 0.0f;
		Float32 gravityScale = 1.0f;
		AxisLock linearLock;
		AxisLock angularLock;
		UInt64 userData = 0;
		DreamTL::Array<ShapeId> shapes;
		DreamTL::Array<JointId> joints;
	};

	[[nodiscard]] Vector3 GetOrigin(const RigidBody& _body);
	void SetPose(RigidBody& _body, const Vector3& _origin, const Quaternion& _orientation);
	void SetMass(RigidBody& _body, const MassData& _massData);
	void UpdateInverseMass(RigidBody& _body);       // type, massData, 잠근 축을 바꾸고 나서 부른다

	[[nodiscard]] bool IsLocked(const AxisLock& _lock);
	[[nodiscard]] Vector3 RemoveLocked(const AxisLock& _lock, const Vector3& _vector);
	void StopLockedAxes(RigidBody& _body);          // 잠근 축의 속도를 없앤다

	void IntegrateVelocity(RigidBody& _body, const Vector3& _gravity, Float32 _deltaTime);
	void IntegratePosition(RigidBody& _body, Float32 _deltaTime);
}
