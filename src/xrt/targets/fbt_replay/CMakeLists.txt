# Copyright 2026, Eidenz
# SPDX-License-Identifier: BSL-1.0

# Developer tool, not installed.
add_executable(monado-fbt-replay main.cpp)
target_link_libraries(monado-fbt-replay PRIVATE aux_fbt Threads::Threads)
