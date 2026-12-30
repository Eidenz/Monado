// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What was learned about how trackers are worn, from one session to the next.
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_model.hpp"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace xrt::auxiliary::fbt {

//! Which tracker is which device right now, empty for none. The headset is always 0.
using Serials = std::array<std::string, kMaxDevices>;

struct BodyMemory
{
	Serials serials; //!< Of the trackers in the samples.
	std::string hip; //!< The one worn on the hips.
	std::vector<Snapshot> samples;

	//! The samples as today's devices, only of trackers that are there.
	std::vector<Snapshot>
	as_devices(const Serials &now) const;

	/*!
	 * Take in a session.
	 *
	 * @param now      Who was who in it.
	 * @param learned  New samples.
	 * @param used     The ones from @ref as_devices, as far as they were still found to be true.
	 * @param hip      Device on the hips, or 0.
	 */
	void
	update(const Serials &now,
	       const std::vector<Snapshot> &learned,
	       const std::vector<Snapshot> &used,
	       int hip,
	       size_t most);
};

//! @return nothing if there is none, or it can't be read.
std::optional<BodyMemory>
load_body_memory(const std::string &path);
bool
save_body_memory(const std::string &path, const BodyMemory &memory);

} // namespace xrt::auxiliary::fbt
