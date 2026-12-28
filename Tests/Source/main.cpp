// Tests/Source/main.cpp
// 사용법
//   LucidPhysics.Tests.exe            모든 테스트 실행
//   LucidPhysics.Tests.exe World.     이름에 "World."가 들어간 테스트만 실행
//   LucidPhysics.Tests.exe bench      테스트 대신 쌍 찾기 속도를 잰다. Release로 돌릴 것
#include <cstdlib>
#include <cstring>

#include "BroadPhaseBenchmark.h"
#include "TestFramework.h"

int main(int _argc, char** _argv)
{
#ifdef _MSC_VER
	// assert에 걸리면 오류 창을 띄우고 멈춰 있지 말고 바로 끝난다
	_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif

	const char* filter = (_argc > 1) ? _argv[1] : nullptr;
	if (filter != nullptr && std::strcmp(filter, "bench") == 0)
	{
		Lucid::Test::RunBroadPhaseBenchmark();
		return 0;
	}
	return Lucid::Test::RunAllTests(filter);
}
