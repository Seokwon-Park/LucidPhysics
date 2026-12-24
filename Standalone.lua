workspace "LucidPhysics"
	architecture "x64"
	configurations { "Debug", "Release" }
	startproject "LucidPhysics.Tests"

include "premake5.lua"
include "Tests"
