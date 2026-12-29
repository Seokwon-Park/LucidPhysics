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
		Slider,         // 돌지 못하게 붙이고 axis로만 미끄러지게 한다. 엘리베이터, 미닫이문
	};

	// 두 바디를 잇는다. 만들 때의 자세가 기준이다. 위치와 방향은 월드 좌표로 적으면 바디에 붙어서 따라다닌다
	struct JointDesc
	{
		JointType type = JointType::Ball;
		BodyId bodyA;
		BodyId bodyB;
		Vector3 anchor;                             // 이을 점. Distance면 A 쪽 점
		Vector3 anchorB;                            // Distance만. B 쪽 점

		// Hinge는 도는 축, Slider는 미끄러지는 방향, 각도 한계가 있는 Ball은 뼈가 뻗은 방향. 길이는 1이 아니어도 된다
		Vector3 axis = Vector3(0.0f, 1.0f, 0.0f);

		// 각도와 거리는 A에서 본 B의 것이고, 만들 때가 0이다. 두 한계는 0을 품지 않아도 된다
		bool enableLimit = false;                   // Hinge, Ball은 각도, Slider는 거리
		Float32 lowerAngle = 0.0f;                  // axis로 돈 각도. Quaternion::FromAxisAngle(axis, 각도)로 도는 쪽이 +다. 라디안
		Float32 upperAngle = 0.0f;                  // 두 한계의 차이는 2π까지
		Float32 lowerDistance = 0.0f;               // axis로 간 거리, m
		Float32 upperDistance = 0.0f;

		// Ball만. 두 바디에 붙은 axis가 이보다 더 벌어지지 않는다. 라디안, 0~π
		// lowerAngle과 upperAngle은 뼈가 제 축으로 비틀리는 각도를 막는다. 170도 가까이 꺾이면 비틀림을 잴 수 없어 막지 못한다
		bool enableCone = false;
		Float32 coneAngle = 0.0f;

		// Hinge와 Slider만. 속도가 0이고 힘이 있으면 뻑뻑해진다
		Float32 motorSpeed = 0.0f;                  // rad/s, Slider는 m/s
		Float32 maxMotorTorque = 0.0f;              // Hinge만. N·m. 0이면 모터가 없다
		Float32 maxMotorForce = 0.0f;               // Slider만. N. 0이면 모터가 없다

		// 0보다 크면 단단히 묶는 대신 1초에 이만큼 출렁이는 스프링으로 묶는다. 한계와 모터는 그대로 단단하다
		// Step을 나눈 것 하나의 네 배보다 짧게 출렁일 수는 없다. 기본 설정에 60 FPS면 60까지다
		Float32 frequency = 0.0f;
		Float32 dampingRatio = 1.0f;                // 1이면 출렁이지 않고 돌아오고, 작을수록 오래 출렁인다

		bool collideConnected = false;              // true면 이은 두 바디끼리도 부딪힌다
	};
}
