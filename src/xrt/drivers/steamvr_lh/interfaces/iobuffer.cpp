// Copyright 2023, Shawn Wallace
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief OpenVR IVRIOBuffer interface implementation.
 * @author Shawn Wallace <yungwallace@live.com>
 * @ingroup drv_steamvr_lh
 */

#include "iobuffer.hpp"

#include "../body_estimation.hpp"

// NOLINTBEGIN(bugprone-easily-swappable-parameters)
vr::EIOBufferError
IOBuffer::Open(const char *pchPath,
               vr::EIOBufferMode mode,
               uint32_t unElementSize,
               uint32_t unElements,
               vr::IOBufferHandle_t *pulBuffer)
{
	if (pulBuffer != nullptr) {
		if (const vr::IOBufferHandle_t handle = body.open_samples(pchPath, unElementSize)) {
			*pulBuffer = handle;
		}
	}
	return vr::IOBuffer_Success;
}

vr::EIOBufferError
IOBuffer::Close(vr::IOBufferHandle_t ulBuffer)
{
	return vr::IOBuffer_Success;
}

vr::EIOBufferError
IOBuffer::Read(vr::IOBufferHandle_t ulBuffer, void *pDst, uint32_t unBytes, uint32_t *punRead)
{
	return vr::IOBuffer_Success;
}

vr::EIOBufferError
IOBuffer::Write(vr::IOBufferHandle_t ulBuffer, void *pSrc, uint32_t unBytes)
{
	body.add_samples(ulBuffer, pSrc, unBytes);
	return vr::IOBuffer_Success;
}

vr::PropertyContainerHandle_t
IOBuffer::PropertyContainer(vr::IOBufferHandle_t ulBuffer)
{
	// Not a device's container, or its factory calibration would end up there.
	return BodyEstimation::FIRST_CONTAINER + ulBuffer;
}

bool
IOBuffer::HasReaders(vr::IOBufferHandle_t ulBuffer)
{
	return body.wants_samples(ulBuffer);
}
// NOLINTEND(bugprone-easily-swappable-parameters)
