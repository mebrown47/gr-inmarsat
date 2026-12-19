cmake_minimum_required(VERSION 3.16)
project(gr-inmarsat VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_C_FLAGS_RELEASE "-O3")

option(NATIVE "Optimize for this CPU (-march=native)" ON)
if(NATIVE AND NOT APPLE)
	include(CheckCCompilerFlag)
	check_c_compiler_flag("-march=native" COMPILER_SUPPORTS_MARCH_NATIVE)
	if(COMPILER_SUPPORTS_MARCH_NATIVE)
		add_compile_options(-march=native)
	endif()
endif()

add_compile_options(-Wall -Wextra -Wno-unused-parameter)

find_package(Threads REQUIRED)
find_package(PkgConfig)
if(PkgConfig_FOUND)
	pkg_check_modules(LIBACARS libacars-2)
endif()

add_library(inmarsat_shared SHARED
	core/aero.c
	core/apps.c
	core/channel.c
	core/cluster.c
	core/dsp.c
	core/engine.c
	core/fec.c
	core/frontend.c
	core/jbuf.c
	core/msk.c
	core/plans.c
	core/psk.c
	core/scan.c
	core/sha256.c
	core/stdc.c
)
set_target_properties(inmarsat_shared PROPERTIES
	OUTPUT_NAME inmarsat
	POSITION_INDEPENDENT_CODE ON
)
target_include_directories(inmarsat_shared PUBLIC core)
target_link_libraries(inmarsat_shared PRIVATE m Threads::Threads)

if(LIBACARS_FOUND)
	target_compile_definitions(inmarsat_shared PRIVATE HAVE_LIBACARS)
	target_include_directories(inmarsat_shared PRIVATE ${LIBACARS_INCLUDE_DIRS})
	target_link_directories(inmarsat_shared PRIVATE ${LIBACARS_LIBRARY_DIRS})
	target_link_libraries(inmarsat_shared PRIVATE ${LIBACARS_LIBRARIES})
	message(STATUS "libacars-2 found: FANS-1/A CPDLC & ADS-C decoding ON")
else()
	message(STATUS "libacars-2 not found: building without CPDLC/ADS-C decoding (plain ACARS + STD-C EGC still active)")
endif()
