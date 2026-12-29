# Copyright 2026, Eidenz
# SPDX-License-Identifier: BSL-1.0

# Developer tools, not installed.
add_executable(monado-fbt-replay main.cpp)
target_link_libraries(monado-fbt-replay PRIVATE aux_fbt Threads::Threads)

# A stand-in for Valve's driver that plays recordings, see the file for how to use it.
if(XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
	add_library(fake_lighthouse MODULE fake_lighthouse.cpp)
	target_link_libraries(fake_lighthouse PRIVATE aux_fbt xrt-external-openvr Threads::Threads)
	set_target_properties(
		fake_lighthouse
		PROPERTIES PREFIX ""
			   OUTPUT_NAME driver_lighthouse
			   LIBRARY_OUTPUT_DIRECTORY
			   ${CMAKE_BINARY_DIR}/fake_steamvr/drivers/lighthouse/bin/linux64
		)
endif()
