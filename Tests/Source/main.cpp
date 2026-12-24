// Tests/Source/main.cpp
// 사용법
//   LucidPhysics.Tests.exe            모든 테스트 실행
//   LucidPhysics.Tests.exe World.     이름에 "World."가 들어간 테스트만 실행
#include "TestFramework.h"

int main(int _argc, char** _argv)
{
	const char* filter = (_argc > 1) ? _argv[1] : nullptr;
	return Lucid::Test::RunAllTests(filter);
}
