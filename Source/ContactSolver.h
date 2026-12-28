#pragma once
#include "DreamTL/Array.h"

#include "Lucid/Contact.h"
#include "RigidBody.h"

namespace Lucid
{
	// 닿은 물체가 서로 파고들지 않도록 속도를 고친다 (Sequential Impulse)
	//
	// 접촉점을 하나씩 차례로 풀고 여러 번 되풀이한다. 하나를 풀면 이웃이 조금 틀어지지만 되풀이할수록 전체가 맞아 간다
	// 지난 Step의 충격량에서 시작하므로 가만히 있는 탑은 Step이 지날수록 정확해진다
	//
	// 이미 파고든 만큼을 밀어내는 속도는 correction에 따로 계산한다
	// 실제 속도에 섞으면 밀려난 물체가 그 속도로 튀어 오른다
	class ContactSolver
	{
	public:
		void Clear();

		// StoreImpulses까지 인자를 가리키고 있는다. 바디는 접촉을 찾았을 때의 자세여야 한다
		void Add(Manifold& _manifold, RigidBody& _a, RigidBody& _b, Float32 _friction, Float32 _restitution);

		// Step 하나를 작게 나눈 것마다 아래를 차례로 부른다. 조인트와 번갈아 풀 수 있도록 나눠 두었다

		void Prepare(Float32 _deltaTime);       // 부딪히는 속도도 잰다. 중력을 더하기 전에 부르지 않으면 튈 때마다 조금씩 높아진다
		void WarmStart();
		void SolveVelocities();                 // 여러 번 되풀이할수록 정확하다

		// 정말로 부딪힌 점이 어디인지는 풀어 봐야 안다. 그 점의 목표를 튀는 속도로 바꾼다. true면 다시 풀어야 한다
		[[nodiscard]] bool StartBounces();

		void StartCorrections();
		void SolveCorrections();
		void AddTotals();

		// 다 나눠 푼 뒤에 한 번 부른다
		void StoreImpulses();

	private:
		struct Point
		{
			Vector3 localArmA;                  // 질량중심에서 접촉점까지, 바디 좌표
			Vector3 localArmB;
			Float32 startSeparation = 0.0f;     // 접촉을 찾았을 때의 거리

			// Prepare가 바디의 지금 자세로 채운다
			Vector3 armA;                       // 질량중심에서 접촉점까지, 월드 좌표
			Vector3 armB;
			Float32 normalMass = 0.0f;          // 이 방향의 속도를 1 바꾸는 데 드는 충격량
			Float32 tangentMass[2] = {};
			Float32 startSpeed = 0.0f;          // 풀기 전 법선 방향 상대 속도. 음수면 다가오는 중
			Float32 targetSpeed = 0.0f;         // 상대 속도가 이보다 커야 한다
			Float32 correctionSpeed = 0.0f;     // 파고든 만큼 밀어낼 속도

			Float32 normalImpulse = 0.0f;       // 되풀이하면서 쌓인 값
			Float32 tangentImpulse[2] = {};
			Float32 correctionImpulse = 0.0f;

			Float32 totalNormalImpulse = 0.0f;  // Step 전체에서 준 값
			Vector3 totalFrictionImpulse;
		};

		struct Constraint
		{
			Manifold* manifold = nullptr;
			RigidBody* a = nullptr;
			RigidBody* b = nullptr;
			Vector3 normal;
			Vector3 tangents[2];
			Float32 friction = 0.0f;
			Float32 restitution = 0.0f;
			Point points[Manifold::MaxPoints];
			UInt32 pointCount = 0;
		};

		void PreparePoint(const Constraint& _constraint, Point& _point, Float32 _deltaTime);
		void SolveVelocity(Constraint& _constraint);
		void SolveCorrection(Constraint& _constraint);

	private:
		DreamTL::Array<Constraint> constraints;
		bool isReversed = false;
	};
}
