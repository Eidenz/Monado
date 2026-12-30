# Copyright 2026, Eidenz
# SPDX-License-Identifier: BSL-1.0

# Keeps body trackers going while the base stations can't see them.
# Only needs Eigen, so the replay tool and the tests run the same code.

xrt_optimized_math_flags()

add_library(
	aux_fbt STATIC
	fbt_estimator.cpp
	fbt_estimator.hpp
	fbt_head.cpp
	fbt_head.hpp
	fbt_ins.cpp
	fbt_ins.hpp
	fbt_level.cpp
	fbt_level.hpp
	fbt_memory.cpp
	fbt_memory.hpp
	fbt_model.cpp
	fbt_model.hpp
	fbt_record.cpp
	fbt_record.hpp
	fbt_types.hpp
	)
target_link_libraries(
	aux_fbt
	PUBLIC aux-includes Eigen3::Eigen
	PRIVATE xrt-optimized-math
	)
