#pragma once
#include "Types.h"

namespace Lucid
{
	enum class JointType : UInt8
	{
		Ball,           // 한 점을 붙인다. 어느 쪽으로나 돌 수 있다
		Hinge,          // 한 점을 붙이고 axis로만 돌게 한다. 문, 바퀴
		Distance,       // 두 점 사이의 거리를 지킨다. 막대
		Fixed,          // 움직이지도 돌지도 못하게 붙인다
	};

	// 두 바디를 잇는다. 만들 때의 자세가 기준이다. 위치와 방향은 월드 좌표로 적으면 바디에 붙어서 따라다닌다
	struct JointDesc
	{
		JointType type = JointType::Ball;
		BodyId bodyA;
		BodyId bodyB;
		Vector3 anchor;                             // 이을 점. Distance면 A 쪽 점
		Vector3 anchorB;                            // Distance만. B 쪽 점
		Vector3 axis = Vector3(0.0f, 1.0f, 0.0f);   // Hinge만. 길이는 1이 아니어도 된다

		// Hinge만. 각도는 A에서 본 B의 회전이고, 만들 때가 0이다. Quaternion::FromAxisAngle(axis, 각도)로 도는 쪽이 +다. 라디안
		bool enableLimit = false;
		Float32 lowerAngle = 0.0f;                  // 두 한계의 차이는 2π까지
		Float32 upperAngle = 0.0f;
		Float32 motorSpeed = 0.0f;                  // rad/s. 0이고 토크가 있으면 뻑뻑한 경첩이 된다
		Float32 maxMotorTorque = 0.0f;              // N·m. 0이면 모터가 없다

		// 0보다 크면 단단히 묶는 대신 1초에 이만큼 출렁이는 스프링으로 묶는다. 한계와 모터는 그대로 단단하다
		// Step을 나눈 것 하나의 네 배보다 짧게 출렁일 수는 없다. 기본 설정에 60 FPS면 60까지다
		Float32 frequency = 0.0f;
		Float32 dampingRatio = 1.0f;                // 1이면 출렁이지 않고 돌아오고, 작을수록 오래 출렁인다

		bool collideConnected = false;              // true면 이은 두 바디끼리도 부딪힌다
	};
}
