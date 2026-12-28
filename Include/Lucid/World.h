#pragma once
#include "DreamTL/Array.h"
#include "DreamTL/UniquePtr.h"

#include "Contact.h"
#include "Joint.h"
#include "Mass.h"
#include "Shape.h"
#include "Types.h"

namespace Lucid
{
	enum class BodyType : UInt8
	{
		Static,         // 움직이지 않는다
		Kinematic,      // 정해 준 속도로만 움직인다. 힘과 중력을 받지 않는다
		Dynamic,        // 힘과 중력을 받는다
	};

	struct BodyDesc
	{
		BodyType type = BodyType::Dynamic;
		Vector3 position;                       // 바디 원점, 월드 좌표
		Quaternion orientation;
		Vector3 linearVelocity;                 // 질량중심의 속도, m/s
		Vector3 angularVelocity;                // 월드 좌표, rad/s
		Float32 linearDamping = 0.0f;           // 1초에 줄어드는 정도. 0이면 줄지 않는다
		Float32 angularDamping = 0.05f;
		Float32 gravityScale = 1.0f;
		bool enableGyroscopic = false;          // 길쭉하거나 납작한 물체가 돌다가 뒤집히는 움직임까지 계산한다
		UInt64 userData = 0;                    // LucidPhysics는 읽지 않는다. 엔진이 엔티티 번호 등을 넣는다
	};

	struct ShapeDesc
	{
		Shape shape;
		Pose localPose;                         // 바디 원점 기준
		Float32 density = 1000.0f;              // kg/m³. 0이면 바디의 질량에 더하지 않는다
		Float32 friction = 0.6f;                // 닿은 두 값을 곱해 제곱근을 쓴다. 0이면 미끄러진다
		Float32 restitution = 0.0f;             // 튀는 정도, 0~1. 닿은 두 값 중 큰 것을 쓴다
		UInt64 userData = 0;                    // LucidPhysics는 읽지 않는다
	};

	struct WorldDesc
	{
		Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);

		// 많을수록 높은 탑과 큰 무게 차이에 강하고, 그만큼 느리다
		// 같은 계산량이면 반복을 늘리는 것보다 Step을 잘게 나누는 쪽이 훨씬 안정적이다
		UInt32 substeps = 4;                    // Step 하나를 이만큼 나눠 푼다. 접촉은 나누기 전에 한 번만 찾는다
		UInt32 velocityIterations = 3;
		UInt32 positionIterations = 1;          // 파고든 것을 밀어내는 반복
	};

	// 강체를 가지고 있고, 정해진 시간만큼 한 번에 움직인다
	//
	// 단위는 미터, 킬로그램, 초. 위쪽은 +Y
	// 같은 순서로 같은 함수를 부르면 같은 결과가 나온다
	// 번호를 받는 함수는 IsValid, DestroyBody, RemoveShape, DestroyJoint를 빼고 살아 있는 것만 받는다
	class World
	{
	public:
		explicit World(const WorldDesc& _desc = {});
		~World();

		World(const World&) = delete;
		World& operator=(const World&) = delete;

		// 모양이 없는 Dynamic 바디는 1kg이고 힘을 받아도 돌지 않는다
		[[nodiscard]] BodyId CreateBody(const BodyDesc& _desc);
		bool DestroyBody(BodyId _id);           // 붙은 모양과 조인트도 지운다. 이미 지워졌거나 없는 번호면 아무것도 하지 않고 false
		[[nodiscard]] bool IsValid(BodyId _id) const;
		[[nodiscard]] UInt32 GetBodyCount() const;

		// 붙이거나 뗄 때마다 바디의 질량을 남은 모양들의 합으로 다시 계산한다
		[[nodiscard]] ShapeId AddShape(BodyId _id, const ShapeDesc& _desc);
		bool RemoveShape(ShapeId _id);          // 이미 지워졌거나 없는 번호면 아무것도 하지 않고 false
		[[nodiscard]] bool IsValid(ShapeId _id) const;

		[[nodiscard]] BodyId GetBody(ShapeId _id) const;
		[[nodiscard]] const Shape& GetShape(ShapeId _id) const;         // 다음에 모양을 붙이거나 뗄 때까지만 유효하다
		[[nodiscard]] Pose GetPose(ShapeId _id) const;                  // 월드 좌표
		[[nodiscard]] AABB GetAABB(ShapeId _id) const;
		[[nodiscard]] UInt64 GetUserData(ShapeId _id) const;

		// 두 바디가 같거나 둘 다 Dynamic이 아니면 만들지 않고 비어 있는 번호를 돌려준다
		[[nodiscard]] JointId CreateJoint(const JointDesc& _desc);
		bool DestroyJoint(JointId _id);         // 이미 지워졌거나 없는 번호면 아무것도 하지 않고 false
		[[nodiscard]] bool IsValid(JointId _id) const;
		[[nodiscard]] UInt32 GetJointCount() const;

		// Hinge만 받는다
		void SetHingeMotor(JointId _id, Float32 _speed, Float32 _maxTorque);
		[[nodiscard]] Float32 GetHingeAngle(JointId _id) const;         // 라디안. 한계가 없으면 -π~π

		// 지난 Step에서 이은 점을 붙들고 있으려고 B를 민 힘. 월드 좌표, N. A는 반대로 밀렸다
		[[nodiscard]] Vector3 GetJointForce(JointId _id) const;

		// _deltaTime은 매번 같은 값이어야 한다. 프레임 시간을 그대로 넣지 말 것
		void Step(Float32 _deltaTime);

		// 지난 Step이 시작할 때의 자세에서 닿았거나 닿기 직전인 모양들. 충격량은 그 Step에서 준 것이다
		// 둘 다 Dynamic이 아니거나 같은 바디에 붙은 모양끼리는 찾지 않는다. 조인트로 이은 바디끼리도 collideConnected가 아니면 마찬가지다
		[[nodiscard]] const DreamTL::Array<Contact>& GetContacts() const;

		// 모양에서 계산한 질량 대신 쓴다. 바디 원점과 방향은 그대로다. 모양을 붙이거나 떼면 다시 계산한 값으로 돌아간다
		// Dynamic이 아니면 질량중심만 쓰인다
		void SetMassData(BodyId _id, const MassData& _massData);
		[[nodiscard]] const MassData& GetMassData(BodyId _id) const;

		void SetTransform(BodyId _id, const Vector3& _position, const Quaternion& _orientation);
		[[nodiscard]] Vector3 GetPosition(BodyId _id) const;            // 바디 원점
		[[nodiscard]] Vector3 GetCenterOfMass(BodyId _id) const;        // 월드 좌표
		[[nodiscard]] Quaternion GetOrientation(BodyId _id) const;

		// Static 바디의 속도는 늘 0이다. 정해도 무시한다
		void SetLinearVelocity(BodyId _id, const Vector3& _velocity);
		void SetAngularVelocity(BodyId _id, const Vector3& _velocity);
		[[nodiscard]] Vector3 GetLinearVelocity(BodyId _id) const;
		[[nodiscard]] Vector3 GetAngularVelocity(BodyId _id) const;

		// 힘은 다음 Step 한 번에만 쓰이고, 충격량은 속도를 바로 바꾼다. 모두 월드 좌표이고 Dynamic만 받는다
		void ApplyForce(BodyId _id, const Vector3& _force);                                     // 질량중심에
		void ApplyForceAt(BodyId _id, const Vector3& _force, const Vector3& _worldPoint);
		void ApplyTorque(BodyId _id, const Vector3& _torque);
		void ApplyImpulse(BodyId _id, const Vector3& _impulse);                                 // 질량중심에
		void ApplyImpulseAt(BodyId _id, const Vector3& _impulse, const Vector3& _worldPoint);
		void ApplyAngularImpulse(BodyId _id, const Vector3& _impulse);

		[[nodiscard]] BodyType GetBodyType(BodyId _id) const;
		[[nodiscard]] UInt64 GetUserData(BodyId _id) const;

	private:
		struct State;
		DreamTL::UniquePtr<State> state;
	};
}
