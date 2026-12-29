#pragma once
#include "DreamTL/Array.h"
#include "DreamTL/UniquePtr.h"

#include "Contact.h"
#include "Joint.h"
#include "Mass.h"
#include "Query.h"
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

	// 월드의 축마다 true면 잠근다
	struct AxisLock
	{
		bool x = false;
		bool y = false;
		bool z = false;

		bool operator==(const AxisLock&) const = default;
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

		// Dynamic만. 무엇에 밀려도 잠근 축으로는 움직이거나 돌지 않는다. SetTransform은 막지 않는다
		// 캐릭터가 넘어지지 않게 하려면 회전 x와 z를, 옆에서 보는 게임이면 이동 z와 회전 x, y를 잠근다
		// 회전을 한 축만 잠그면 나머지 두 축으로 번갈아 돌아서 결국 그쪽으로도 기울 수 있다
		AxisLock linearLock;                    // 질량중심의 이동
		AxisLock angularLock;

		bool allowSleep = true;                 // false면 닿거나 이어진 바디들도 함께 깨어 있는다
		bool isBullet = false;                  // 빨라도 Static은 원래 뚫지 않는다. true면 움직이는 바디도 뚫지 않는다
		bool enableGyroscopic = false;          // 길쭉하거나 납작한 물체가 돌다가 뒤집히는 움직임까지 계산한다. 회전을 잠그면 쓰지 않는다
		UInt64 userData = 0;                    // LucidPhysics는 읽지 않는다. 엔진이 엔티티 번호 등을 넣는다
	};

	struct ShapeDesc
	{
		Shape shape;
		Pose localPose;                         // 바디 원점 기준
		Float32 density = 1000.0f;              // kg/m³. 0이면 바디의 질량에 더하지 않는다
		Float32 friction = 0.6f;                // 닿은 두 값을 곱해 제곱근을 쓴다. 0이면 미끄러진다
		Float32 restitution = 0.0f;             // 튀는 정도, 0~1. 닿은 두 값 중 큰 것을 쓴다

		// 서로의 maskBits에 상대의 categoryBits가 있어야 부딪힌다
		UInt32 categoryBits = 1;
		UInt32 maskBits = ~0u;

		// 밀지 않고 겹친 것만 알려 준다 (GetContactEvents). 바디의 질량에 더하지 않는다
		// 센서끼리와 둘 다 Static인 것은 찾지 않는다. 한 Step에 지나쳐 버린 것은 놓친다
		// Mesh는 속이 없어서 껍데기에 닿아 있는 동안만 겹친 것이다
		bool isSensor = false;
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

		bool enableSleep = true;                // 멈춘 물체는 깨울 일이 생길 때까지 계산하지 않는다
		bool enableContinuous = true;           // 빠른 물체가 얇은 벽을 건너뛰지 않게 한다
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
		[[nodiscard]] BodyDesc GetBodyDesc(BodyId _id) const;           // 지금 값으로 채운 것

		// 붙이거나 뗄 때마다 바디의 질량을 남은 모양들의 합으로 다시 계산한다
		// Mesh는 Static에만 붙는다. 아니면 붙이지 않고 비어 있는 번호를 돌려준다
		[[nodiscard]] ShapeId AddShape(BodyId _id, const ShapeDesc& _desc);
		bool RemoveShape(ShapeId _id);          // 이미 지워졌거나 없는 번호면 아무것도 하지 않고 false
		[[nodiscard]] bool IsValid(ShapeId _id) const;

		[[nodiscard]] BodyId GetBody(ShapeId _id) const;
		[[nodiscard]] const Shape& GetShape(ShapeId _id) const;         // 다음에 모양을 붙이거나 뗄 때까지만 유효하다
		[[nodiscard]] const ShapeDesc& GetShapeDesc(ShapeId _id) const;         // 위와 같다
		[[nodiscard]] Pose GetPose(ShapeId _id) const;                  // 월드 좌표
		[[nodiscard]] AABB GetAABB(ShapeId _id) const;
		[[nodiscard]] UInt64 GetUserData(ShapeId _id) const;

		// 만든 뒤에 바꾼다. 값이 달라져서 다시 움직일 수 있으면 잠든 바디도 깨운다
		// 모양의 크기나 자리, 센서인지를 바꾸려면 떼고 새로 붙인다

		void SetGravity(const Vector3& _gravity);
		[[nodiscard]] Vector3 GetGravity() const;

		// 조인트는 그대로 남는다. 이은 바디가 둘 다 Dynamic이 아닌 동안만 쉰다
		// Kinematic이나 Static이 되면 멈춘다. 그러지 않으면 떨어지던 속도로 끝없이 간다
		// Mesh가 붙어 있으면 바꾸지 않고 Static으로 남는다
		void SetBodyType(BodyId _id, BodyType _type);
		void SetDamping(BodyId _id, Float32 _linear, Float32 _angular);
		void SetGravityScale(BodyId _id, Float32 _scale);
		void SetAxisLocks(BodyId _id, const AxisLock& _linear, const AxisLock& _angular);
		void SetAllowSleep(BodyId _id, bool _allow);
		void SetBullet(BodyId _id, bool _isBullet);
		void SetGyroscopic(BodyId _id, bool _enable);

		void SetFriction(ShapeId _id, Float32 _friction);
		void SetRestitution(ShapeId _id, Float32 _restitution);
		void SetDensity(ShapeId _id, Float32 _density);                 // 바디의 질량을 모양들의 합으로 다시 계산한다
		void SetFilter(ShapeId _id, UInt32 _categoryBits, UInt32 _maskBits);

		// 두 바디가 같거나 둘 다 Dynamic이 아니면 만들지 않고 비어 있는 번호를 돌려준다
		[[nodiscard]] JointId CreateJoint(const JointDesc& _desc);
		bool DestroyJoint(JointId _id);         // 이미 지워졌거나 없는 번호면 아무것도 하지 않고 false
		[[nodiscard]] bool IsValid(JointId _id) const;
		[[nodiscard]] UInt32 GetJointCount() const;

		// Hinge만 받는다
		void SetHingeMotor(JointId _id, Float32 _speed, Float32 _maxTorque);
		[[nodiscard]] Float32 GetHingeAngle(JointId _id) const;         // 라디안. 한계가 없으면 -π~π

		// Slider만 받는다
		void SetSliderMotor(JointId _id, Float32 _speed, Float32 _maxForce);
		[[nodiscard]] Float32 GetSliderDistance(JointId _id) const;     // 만들 때의 자리에서 axis로 간 거리

		// Ball만 받는다. 라디안. 한계가 없어도 잴 수 있다
		[[nodiscard]] Float32 GetConeAngle(JointId _id) const;          // 두 바디에 붙은 axis가 벌어진 각도, 0~π
		[[nodiscard]] Float32 GetTwistAngle(JointId _id) const;         // axis로 비틀린 각도

		// 지난 Step에서 이은 점을 붙들고 있으려고 B를 민 힘. Slider면 모터와 한계의 힘도 들어 있다. 월드 좌표, N. A는 반대로 밀렸다
		[[nodiscard]] Vector3 GetJointForce(JointId _id) const;

		// 닿거나 조인트로 이어진 Dynamic들은 모두 0.5초 동안 거의 멈춰 있으면 함께 잠든다. 하나가 깨면 모두 깬다
		// 힘이나 속도를 주거나, 옮기거나, 모양과 조인트를 바꾸거나, 움직이는 것이 닿으면 저절로 깬다
		void WakeUp(BodyId _id);
		[[nodiscard]] bool IsAwake(BodyId _id) const;                   // Dynamic이 아니면 늘 false
		[[nodiscard]] UInt32 GetAwakeBodyCount() const;

		// _deltaTime은 매번 같은 값이어야 한다. 프레임 시간을 그대로 넣지 말 것
		void Step(Float32 _deltaTime);

		// 지난 Step이 시작할 때의 자세에서 닿았거나 닿기 직전인 모양들. 충격량은 그 Step에서 준 것이다
		// 잠든 바디의 접촉은 잠들 때의 것이 그대로 남아 있다
		// Mesh와는 닿은 방향마다 하나씩이라 같은 쌍이 여러 번 나올 수 있다. 이벤트는 쌍마다 한 번만 나온다
		// 둘 다 Dynamic이 아니거나 같은 바디에 붙은 모양끼리는 찾지 않는다. 조인트로 이은 바디끼리도 collideConnected가 아니면 마찬가지다
		[[nodiscard]] const DreamTL::Array<Contact>& GetContacts() const;

		// 지난 Step에 닿거나 떨어진 것. 다음 Step까지 유효하므로 읽는 동안 바디를 지워도 된다
		// 바디나 모양을 지워서 떨어진 것은 다음 Step에 End로 나온다. 이때 지운 쪽의 번호는 이미 유효하지 않다
		[[nodiscard]] const DreamTL::Array<ContactEvent>& GetContactEvents() const;

		// 아래 질의들은 지금 자세에서 찾고 아무것도 바꾸지 않는다. World를 바꾸는 함수와 겹치지만 않으면 여러 스레드에서 불러도 된다
		// 광선이 모양 안에서 시작하면 그 모양은 맞지 않는다. 자기 몸 안에서 쏴도 자기가 맞지 않는다
		// Mesh의 뒷면은 맞지 않는다. 미는 모양으로 Mesh를 주면 아무것도 찾지 않는다

		[[nodiscard]] bool RayCastClosest(const Ray& _ray, RayHit& _outHit, const QueryFilter& _filter = {}) const;
		[[nodiscard]] bool RayCastAny(const Ray& _ray, const QueryFilter& _filter = {}) const;                  // 있는지만 본다. 더 빠르다
		void RayCastAll(const Ray& _ray, DreamTL::Array<RayHit>& _outHits, const QueryFilter& _filter = {}) const;      // 가까운 순서

		// 모양을 _ray를 따라 돌리지 않고 밀었을 때 처음 닿는 것. 1mm 앞에서 멈춘다
		// 처음부터 닿아 있으면 그쪽으로 파고드는 방향일 때만 거리 0으로 맞는다. 바닥에 선 채로 옆으로 미는 것은 막히지 않는다
		[[nodiscard]] bool CastShape(const Shape& _shape, const Quaternion& _orientation, const Ray& _ray, RayHit& _outHit,
			const QueryFilter& _filter = {}) const;

		void OverlapShape(const Shape& _shape, const Pose& _pose, DreamTL::Array<ShapeId>& _outShapes, const QueryFilter& _filter = {}) const;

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
