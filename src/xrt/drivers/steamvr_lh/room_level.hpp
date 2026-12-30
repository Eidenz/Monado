// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Remembers the room level from one start to the next.
 * @ingroup drv_steamvr_lh
 */

#pragma once

#include "fbt/fbt_level.hpp"

#include <filesystem>

//! Where this driver keeps what it finds out by itself.
std::filesystem::path
lighthouse_state_dir();

//! @return what was saved last, or nothing to go by.
xrt::auxiliary::fbt::SavedLevel
load_room_level();

bool
save_room_level(const xrt::auxiliary::fbt::SavedLevel &saved);
