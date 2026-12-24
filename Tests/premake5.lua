project "LucidPhysics.Tests"
	kind "ConsoleApp"
	language "C++"
	cppdialect "C++20"
	staticruntime "off"

	targetdir "%{wks.location}/Build/Bin/%{cfg.buildcfg}/%{prj.name}"
	objdir    "%{wks.location}/Build/Intermediate/%{cfg.buildcfg}/%{prj.name}"

	files       { "Source/**.h", "Source/**.cpp" }
	includedirs { "../Include", "../Source" }
	externalincludedirs { LUCID_DAYDREAMMATH_DIR, path.join(LUCID_DREAMSTL_DIR, "Include") }
	links       { "LucidPhysics" }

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
