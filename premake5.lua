-- DaydreamMath, DreamSTL 위치. 단독 빌드는 이 레포의 서브모듈과 옆에 있는 DreamSTL 폴더를 쓴다.
-- 엔진처럼 이미 둘을 가진 쪽은 이 파일을 include하기 전에 절대 경로로 정의해서
-- 같은 헤더가 두 벌 섞이지 않게 한다.
--   LUCID_DAYDREAMMATH_DIR = path.getabsolute("Daydream/Vendor/DaydreamMath")
--   LUCID_DREAMSTL_DIR = path.getabsolute("Daydream/Vendor/DreamSTL")
LUCID_DAYDREAMMATH_DIR = LUCID_DAYDREAMMATH_DIR or path.join(_SCRIPT_DIR, "Vendor/DaydreamMath")
LUCID_DREAMSTL_DIR = LUCID_DREAMSTL_DIR or path.getabsolute(path.join(_SCRIPT_DIR, "../DreamSTL"))

if not os.isfile(path.join(LUCID_DAYDREAMMATH_DIR, "DaydreamMath/Vector3.h")) then
	error("DaydreamMath not found in " .. LUCID_DAYDREAMMATH_DIR .. ". Run: git submodule update --init")
end

if not os.isfile(path.join(LUCID_DREAMSTL_DIR, "Include/DreamSTL/Array.h")) then
	error("DreamSTL not found in " .. LUCID_DREAMSTL_DIR)
end

project "LucidPhysics"
	kind "StaticLib"
	language "C++"
	cppdialect "C++20"
	staticruntime "off"

	targetdir "Build/Bin/%{cfg.buildcfg}/%{prj.name}"
	objdir    "Build/Intermediate/%{cfg.buildcfg}/%{prj.name}"

	files       { "Include/**.h", "Source/**.h", "Source/**.cpp" }
	includedirs { "Include", "Source" }
	externalincludedirs { LUCID_DAYDREAMMATH_DIR, path.join(LUCID_DREAMSTL_DIR, "Include") }

	warnings "Extra"
	externalwarnings "Off"

	filter "action:vs*"
		multiprocessorcompile "On"
		conformancemode "On"
		buildoptions { "/utf-8", "/Zc:__cplusplus" }
	filter "configurations:Debug"
		runtime "Debug"
		symbols "On"
	filter "configurations:Release"
		runtime "Release"
		optimize "Speed"
		symbols "On"
	filter {}
