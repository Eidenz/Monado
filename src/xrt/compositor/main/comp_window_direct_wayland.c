// Copyright 2019, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Wayland direct mode code.
 * @author Drew DeVault <sir@cmpwn.com>
 * @author Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
 * @author Simon Zeni <simon@bl4ckb0ne.ca>
 * @ingroup comp
 */

#include <errno.h>
#include <linux/input.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <wayland-client.h>
#include <xf86drm.h>

#include "drm-lease-v1-client-protocol.h"
#include "xrt/xrt_compiler.h"
#include "main/comp_window.h"
#include "main/comp_window_direct.h"
#include "util/u_debug.h"

#ifndef VK_EXT_acquire_drm_display
#error "Wayland direct requires the Vulkan extension VK_EXT_acquire_drm_display"
#endif

DEBUG_GET_ONCE_OPTION(requested_connector, "XRT_COMPOSITOR_WAYLAND_CONNECTOR", NULL)

/*!
 * For how long the display may refuse all frames before we give the lease back.
 * Kept short, the desktop can be frozen during that time.
 */
#define MAX_FAILING_TIME_NS (1 * (int64_t)U_TIME_1S_IN_NS)

//! How long to wait before asking for the lease again, doubled each time it didn't help.
#define MIN_LEASE_DELAY_NS (2 * (int64_t)U_TIME_1S_IN_NS)
#define MAX_LEASE_DELAY_NS (30 * (int64_t)U_TIME_1S_IN_NS)

struct direct_wayland_lease
{
	struct comp_window_direct_wayland *w;

	int leased_fd;
	bool finished;
	struct wp_drm_lease_v1 *lease;
};

struct direct_wayland_lease_connector
{
	struct comp_window_direct_wayland *w;

	uint32_t id;
	char *name, *description;
	bool done, withdrawn;
	struct wp_drm_lease_connector_v1 *connector;
	struct direct_wayland_lease_device *dev;
	struct direct_wayland_lease_connector *next;
};

struct direct_wayland_lease_device
{
	struct comp_window_direct_wayland *w;

	int drm_fd;
	char *path;
	bool done;
	struct wp_drm_lease_device_v1 *device;
	struct direct_wayland_lease_connector *connectors;
	struct direct_wayland_lease_device *next;
};

struct comp_window_direct_wayland
{
	struct comp_target_swapchain base;

	struct wl_display *display;
	struct direct_wayland_lease_device *devices;
	struct direct_wayland_lease *lease;

	// The device and connector to use
	struct direct_wayland_lease_device *selected_device;
	struct direct_wayland_lease_connector *selected_connector;

	VkDisplayKHR vk_display;

	//! Creates the images, from the swapchain helper.
	void (*base_create_images)(struct comp_target *ct,
	                           const struct comp_target_create_images_info *create_info,
	                           struct vk_bundle_queue *present_queue);

	//! Presents an image, from the swapchain helper.
	VkResult (*base_present)(struct comp_target *ct,
	                         struct vk_bundle_queue *present_queue,
	                         uint32_t index,
	                         uint64_t timeline_semaphore_value,
	                         int64_t desired_present_time_ns,
	                         int64_t present_slop_ns);

	//! Since when no frame makes it to the display, zero if they do.
	int64_t failing_since_ns;

	//! Did presenting fail with the current images?
	bool present_failed;

	struct
	{
		//! We gave the lease back and want it again.
		bool active;

		//! Name of the connector we had.
		char *connector_name;

		//! Size given when creating the first surface.
		uint32_t width, height;

		//! When to ask for the lease.
		int64_t next_request_ns;

		//! How long to wait the next time we give the lease back.
		int64_t delay_ns;
	} reacquire;
};

static void
direct_wayland_lease_connector_destroy(struct direct_wayland_lease_connector *conn)
{
	wp_drm_lease_connector_v1_destroy(conn->connector);

	free(conn->name);
	free(conn->description);
	free(conn);
}

static void
direct_wayland_lease_device_destroy(struct direct_wayland_lease_device *dev)
{
	struct direct_wayland_lease_connector *conn = dev->connectors, *next_conn;
	while (conn) {
		next_conn = conn->next;
		direct_wayland_lease_connector_destroy(conn);
		conn = next_conn;
	}

	wp_drm_lease_device_v1_destroy(dev->device);
	close(dev->drm_fd);

	free(dev->path);
	free(dev);
}

static inline struct vk_bundle *
get_vk(struct comp_window_direct_wayland *cww)
{
	return &cww->base.base.c->base.vk;
}

/*!
 * Give the lease back to the Wayland compositor, everything using the display
 * must have been destroyed.
 */
static void
release_lease(struct comp_window_direct_wayland *w)
{
	if (w->vk_display != VK_NULL_HANDLE) {
		struct vk_bundle *vk = get_vk(w);
		vk->vkReleaseDisplayEXT(vk->physical_device, w->vk_display);
		w->vk_display = VK_NULL_HANDLE;
		w->base.display = VK_NULL_HANDLE;
	}

	if (w->lease != NULL) {
		if (w->lease->leased_fd >= 0) {
			close(w->lease->leased_fd);
		}
		wp_drm_lease_v1_destroy(w->lease->lease);
		free(w->lease);
		w->lease = NULL;
	}
}

static void
comp_window_direct_wayland_destroy(struct comp_target *w)
{
	struct comp_window_direct_wayland *w_wayland = (struct comp_window_direct_wayland *)w;

	comp_target_swapchain_cleanup(&w_wayland->base);

	release_lease(w_wayland);

	struct direct_wayland_lease_device *dev = w_wayland->devices, *next_dev;
	while (dev) {
		next_dev = dev->next;
		direct_wayland_lease_device_destroy(dev);
		dev = next_dev;
	}

	if (w_wayland->display) {
		wl_display_disconnect(w_wayland->display);
	}
	free(w_wayland->reacquire.connector_name);
	free(w_wayland);
}

static void
_lease_fd(void *data, struct wp_drm_lease_v1 *wp_drm_lease_v1, int32_t leased_fd)
{
	struct direct_wayland_lease *lease = data;
	COMP_DEBUG(lease->w->base.base.c, "Lease granted");

	lease->leased_fd = leased_fd;
}

static void
_lease_finished(void *data, struct wp_drm_lease_v1 *wp_drm_lease_v1)
{
	struct direct_wayland_lease *lease = data;
	if (lease->leased_fd >= 0) {
		close(lease->leased_fd);
		lease->leased_fd = -1;
	}

	COMP_DEBUG(lease->w->base.base.c, "Lease has been closed");

	// If the lease was in use, presenting fails from now on and we ask for a new one.
	lease->finished = true;
}

static const struct wp_drm_lease_v1_listener lease_listener = {
    .lease_fd = _lease_fd,
    .finished = _lease_finished,
};

static VkResult
comp_window_direct_wayland_create_surface(struct comp_window_direct_wayland *w,
                                          VkSurfaceKHR *surface,
                                          uint32_t width,
                                          uint32_t height)
{
	struct vk_bundle *vk = get_vk(w);
	w->vk_display = VK_NULL_HANDLE;
	VkResult ret = VK_ERROR_INCOMPATIBLE_DISPLAY_KHR;

	if (w->selected_device == NULL || w->selected_connector == NULL || w->lease == NULL) {
		COMP_ERROR(w->base.base.c, "Connector was disconnected before it could be acquired");
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	ret = vk->vkGetDrmDisplayEXT(vk->physical_device, w->selected_device->drm_fd, w->selected_connector->id,
	                             &w->vk_display);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(w->base.base.c, "vkGetDrmDisplayEXT failed: %s", vk_str_result(ret));
		return ret;
	}

	ret = vk->vkAcquireDrmDisplayEXT(vk->physical_device, w->lease->leased_fd, w->vk_display);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(w->base.base.c, "vkAcquireDrmDisplayEXT failed: %s", vk_str_result(ret));
		return ret;
	}

	// Vulkan has it now, vkReleaseDisplayEXT closes it.
	w->lease->leased_fd = -1;

	ret = comp_window_direct_create_surface(&w->base, w->vk_display, width, height);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(w->base.base.c, "Failed to create surface: %s", vk_str_result(ret));
	}

	return ret;
}

static bool
comp_window_direct_wayland_init_swapchain(struct comp_target *w, uint32_t width, uint32_t height)
{
	struct comp_window_direct_wayland *w_wayland = (struct comp_window_direct_wayland *)w;
	VkResult ret;

	ret = comp_window_direct_wayland_create_surface(w_wayland, &w_wayland->base.surface.handle, width, height);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(w->c, "Failed to create surface!");
		return false;
	}

	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)w_wayland;
	cts->display = w_wayland->vk_display;

	// For when we have to create it again.
	w_wayland->reacquire.width = width;
	w_wayland->reacquire.height = height;

	return true;
}

static void
comp_window_direct_wayland_flush(struct comp_target *w)
{
	struct comp_window_direct_wayland *w_wayland = (struct comp_window_direct_wayland *)w;

	while (wl_display_prepare_read(w_wayland->display) != 0)
		wl_display_dispatch_pending(w_wayland->display);

	if (wl_display_flush(w_wayland->display) < 0 && errno != EAGAIN) {
		wl_display_cancel_read(w_wayland->display);
		return;
	}

	struct pollfd fds[] = {
	    {
	        .fd = wl_display_get_fd(w_wayland->display),
	        .events = POLLIN,
	    },
	};

	if (poll(fds, 1, 0) > 0) {
		wl_display_read_events(w_wayland->display);
		wl_display_dispatch_pending(w_wayland->display);
	} else {
		wl_display_cancel_read(w_wayland->display);
	}
}

static void
_lease_connector_name(void *data, struct wp_drm_lease_connector_v1 *wp_drm_lease_connector_v1, const char *name)
{
	struct direct_wayland_lease_connector *conn = data;
	conn->name = strdup(name);
}

static void
_lease_connector_description(void *data,
                             struct wp_drm_lease_connector_v1 *wp_drm_lease_connector_v1,
                             const char *description)
{
	struct direct_wayland_lease_connector *conn = data;
	if (conn->description) {
		free(conn->description);
	}
	conn->description = strdup(description);
}

static void
_lease_connector_connector_id(void *data,
                              struct wp_drm_lease_connector_v1 *wp_drm_lease_connector_v1,
                              uint32_t connector_id)
{
	struct direct_wayland_lease_connector *conn = data;
	conn->id = connector_id;
}

static void
_lease_connector_done(void *data, struct wp_drm_lease_connector_v1 *wp_drm_lease_connector_v1)
{
	struct direct_wayland_lease_connector *conn = data;
	conn->done = true;
	COMP_INFO(conn->w->base.base.c, "[%s] connector %s (%s) id: %d", conn->dev->path, conn->name, conn->description,
	          conn->id);
}

static void
_lease_connector_withdrawn(void *data, struct wp_drm_lease_connector_v1 *wp_drm_lease_connector_v1)
{
	struct direct_wayland_lease_connector *conn = data;
	conn->withdrawn = true;
	COMP_INFO(conn->w->base.base.c, "Connector %s has been withdrawn by the compositor", conn->name);
	if (conn == conn->w->selected_connector && conn->w->lease == NULL) {
		conn->w->selected_connector = NULL;
	}
}

static const struct wp_drm_lease_connector_v1_listener lease_connector_listener = {
    .name = _lease_connector_name,
    .description = _lease_connector_description,
    .connector_id = _lease_connector_connector_id,
    .done = _lease_connector_done,
    .withdrawn = _lease_connector_withdrawn,
};

static void
_drm_lease_device_drm_fd(void *data, struct wp_drm_lease_device_v1 *drm_lease_device, int fd)
{
	struct direct_wayland_lease_device *dev = data;
	dev->drm_fd = fd;
	dev->path = drmGetDeviceNameFromFd2(fd);
	COMP_INFO(dev->w->base.base.c, "Available DRM lease device: %s", dev->path);
}

static void
_drm_lease_device_connector(void *data,
                            struct wp_drm_lease_device_v1 *wp_drm_lease_device_v1,
                            struct wp_drm_lease_connector_v1 *wp_drm_lease_connector_v1)
{
	struct direct_wayland_lease_device *dev = data;

	struct direct_wayland_lease_connector *conn = calloc(1, sizeof(struct direct_wayland_lease_connector));
	conn->connector = wp_drm_lease_connector_v1;
	conn->dev = dev;
	conn->w = dev->w;
	wp_drm_lease_connector_v1_add_listener(conn->connector, &lease_connector_listener, conn);

	conn->next = dev->connectors;
	dev->connectors = conn;
}

static void
_drm_lease_device_done(void *data, struct wp_drm_lease_device_v1 *wp_drm_lease_device_v1)
{
	struct direct_wayland_lease_device *dev = data;
	dev->done = true;
}

static void
_drm_lease_device_released(void *data, struct wp_drm_lease_device_v1 *wp_drm_lease_device_v1)
{
	struct direct_wayland_lease_device *dev = data;
	COMP_ERROR(dev->w->base.base.c, "Releasing lease device %s", dev->path);
	if (dev == dev->w->selected_device) {
		dev->w->selected_device = NULL;
		dev->w->selected_connector = NULL;
	}
	direct_wayland_lease_device_destroy(dev);
}

static const struct wp_drm_lease_device_v1_listener drm_lease_device_listener = {
    .drm_fd = _drm_lease_device_drm_fd,
    .connector = _drm_lease_device_connector,
    .done = _drm_lease_device_done,
    .released = _drm_lease_device_released,
};

static void
_registry_global_remove_cb(void *data, struct wl_registry *registry, uint32_t name)
{}

static void
_registry_global_cb(void *data, struct wl_registry *registry, uint32_t name, const char *interface, uint32_t version)
{
	struct comp_window_direct_wayland *w = data;
	if (strcmp(interface, wp_drm_lease_device_v1_interface.name) == 0) {
		struct direct_wayland_lease_device *dev = calloc(1, sizeof(struct direct_wayland_lease_device));
		dev->device = (struct wp_drm_lease_device_v1 *)wl_registry_bind(registry, name,
		                                                                &wp_drm_lease_device_v1_interface, 1);
		dev->w = w;
		dev->drm_fd = -1;
		wp_drm_lease_device_v1_add_listener(dev->device, &drm_lease_device_listener, dev);

		dev->next = w->devices;
		w->devices = dev;
	}
}

static const struct wl_registry_listener registry_listener = {
    .global = _registry_global_cb,
    .global_remove = _registry_global_remove_cb,
};

//! Forget about connectors that can't be leased any more, when they can the compositor sends new ones.
static void
remove_withdrawn_connectors(struct comp_window_direct_wayland *w)
{
	for (struct direct_wayland_lease_device *dev = w->devices; dev != NULL; dev = dev->next) {
		struct direct_wayland_lease_connector **conn_ptr = &dev->connectors;
		while (*conn_ptr != NULL) {
			struct direct_wayland_lease_connector *conn = *conn_ptr;
			if (!conn->withdrawn) {
				conn_ptr = &conn->next;
				continue;
			}

			*conn_ptr = conn->next;
			if (w->selected_connector == conn) {
				w->selected_device = NULL;
				w->selected_connector = NULL;
			}
			direct_wayland_lease_connector_destroy(conn);
		}
	}
}

// Find the connector matching name, return the first available if no match
static bool
get_named_connector_or_first(struct comp_window_direct_wayland *w, const char *name)
{
	struct direct_wayland_lease_device *dev = w->devices;
	struct direct_wayland_lease_connector *conn = NULL;

	while (dev) {
		if (!dev->done) {
			wl_display_dispatch(w->display);
			continue;
		}
		for (conn = dev->connectors; conn != NULL; conn = conn->next) {
			if (!conn->done || conn->withdrawn) {
				continue;
			}

			/* Use the first connector available as default */
			if (!w->selected_connector) {
				w->selected_device = dev;
				w->selected_connector = conn;
			}

			// If no connector is chosen, we're done.
			if (!name) {
				return false;
			}

			if (!strcmp(name, conn->name)) {
				w->selected_device = dev;
				w->selected_connector = conn;
				return true;
			}
		}
		dev = dev->next;
	}
	return false;
}

/*!
 * Ask for a lease of the selected connector, the answer arrives as an event on
 * comp_window_direct_wayland::lease.
 */
static bool
request_lease(struct comp_window_direct_wayland *w)
{
	struct wp_drm_lease_request_v1 *request =
	    wp_drm_lease_device_v1_create_lease_request(w->selected_device->device);
	if (!request) {
		COMP_ERROR(w->base.base.c, "Failed to create lease request");
		return false;
	}

	wp_drm_lease_request_v1_request_connector(request, w->selected_connector->connector);

	struct direct_wayland_lease *lease = calloc(1, sizeof(struct direct_wayland_lease));
	lease->w = w;
	lease->leased_fd = -1;
	lease->finished = false;
	lease->lease = wp_drm_lease_request_v1_submit(request);

	w->lease = lease;

	wp_drm_lease_v1_add_listener(lease->lease, &lease_listener, lease);

	return true;
}

static bool
comp_window_direct_wayland_init(struct comp_target *w)
{
	struct comp_window_direct_wayland *w_wayland = (struct comp_window_direct_wayland *)w;

	w_wayland->display = wl_display_connect(NULL);
	if (!w_wayland->display) {
		COMP_ERROR(w->c, "Failed to connect to Wayland display");
		return false;
	}

	struct wl_registry *registry = wl_display_get_registry(w_wayland->display);
	wl_registry_add_listener(registry, &registry_listener, w_wayland);
	wl_display_roundtrip(w_wayland->display);
	wl_registry_destroy(registry);

	if (!w_wayland->devices) {
		COMP_ERROR(w->c, "Compositor is missing drm-lease support");
		return false;
	}

	const char *requested_connector = debug_get_option_requested_connector();
	if (requested_connector) {
		COMP_INFO(w->c, "Requesting connector %s", requested_connector);
	} else {
		COMP_INFO(w->c, "No connector was chosen, will use first available connector");
	}

	bool found = get_named_connector_or_first(w_wayland, requested_connector);

	if (!w_wayland->selected_connector) {
		COMP_INFO(w->c, "Found no connectors available for direct mode");
		return false;
	}

	// Inform when chosen connector was not found
	if (requested_connector && !found) {
		COMP_WARN(w->c, "Could not find requested connector %s, selected first available connector %s",
		          requested_connector, w_wayland->selected_connector->name);
	}

	COMP_INFO(w->c, "Using DRM node %s", w_wayland->selected_device->path);
	COMP_INFO(w->c, "Connector id %d %s (%s)", w_wayland->selected_connector->id,
	          w_wayland->selected_connector->name, w_wayland->selected_connector->description);

	// To get the same one if we have to ask again.
	w_wayland->reacquire.connector_name = strdup(w_wayland->selected_connector->name);

	if (!request_lease(w_wayland)) {
		return false;
	}

	struct direct_wayland_lease *lease = w_wayland->lease;
	while (lease->leased_fd < 0 && !lease->finished) {
		if (wl_display_dispatch(w_wayland->display) == -1) {
			COMP_ERROR(w->c, "wl_display roundtrip failed");
			return false;
		}
	}

	if (lease->finished) {
		COMP_ERROR(w->c, "Failed to lease connector");
		return false;
	}

	return true;
}

/*!
 * Give the lease back and ask for it again later.
 *
 * A desktop compositor updates all of its displays together. As long as the
 * kernel doesn't accept the state of the leased display it might not be able to
 * update any of them, which freezes the desktop until the lease ends.
 */
static void
reacquire_lease_later(struct comp_window_direct_wayland *w)
{
	comp_target_swapchain_release_surface(&w->base);
	release_lease(w);

	// Don't make the compositor wait for our next frame.
	wl_display_flush(w->display);

	w->failing_since_ns = 0;
	w->present_failed = false;

	w->reacquire.active = true;
	w->reacquire.next_request_ns = os_monotonic_get_ns() + w->reacquire.delay_ns;
	w->reacquire.delay_ns *= 2;
	if (w->reacquire.delay_ns > MAX_LEASE_DELAY_NS) {
		w->reacquire.delay_ns = MAX_LEASE_DELAY_NS;
	}
}

/*!
 * Besides telling if there is a surface this also gets a new lease after we have
 * given it back. Called for every frame, so must not block.
 */
static bool
comp_window_direct_wayland_check_ready(struct comp_target *ct)
{
	struct comp_window_direct_wayland *w = (struct comp_window_direct_wayland *)ct;

	if (!w->reacquire.active) {
		return w->base.surface.handle != VK_NULL_HANDLE;
	}

	// Handle events, normally done while rendering.
	comp_window_direct_wayland_flush(ct);

	if (w->lease == NULL) {
		if (os_monotonic_get_ns() < w->reacquire.next_request_ns) {
			return false;
		}

		remove_withdrawn_connectors(w);
		w->selected_device = NULL;
		w->selected_connector = NULL;

		// Isn't offered while the headset is turned off or unplugged.
		if (!get_named_connector_or_first(w, w->reacquire.connector_name)) {
			return false;
		}

		COMP_INFO(ct->c, "Asking for connector %s again", w->reacquire.connector_name);
		if (!request_lease(w)) {
			reacquire_lease_later(w);
		}
		return false;
	}

	if (w->lease->finished) {
		COMP_WARN(ct->c, "Failed to lease connector %s again", w->reacquire.connector_name);
		reacquire_lease_later(w);
		return false;
	}

	if (w->lease->leased_fd < 0) {
		// No answer yet.
		return false;
	}

	if (!comp_window_direct_wayland_init_swapchain(ct, w->reacquire.width, w->reacquire.height)) {
		reacquire_lease_later(w);
		return false;
	}

	COMP_INFO(ct->c, "Leased connector %s again", w->reacquire.connector_name);
	w->reacquire.active = false;

	return true;
}

static void
comp_window_direct_wayland_create_images(struct comp_target *ct,
                                         const struct comp_target_create_images_info *create_info,
                                         struct vk_bundle_queue *present_queue)
{
	struct comp_window_direct_wayland *w = (struct comp_window_direct_wayland *)ct;

	w->base_create_images(ct, create_info, present_queue);

	int64_t now_ns = os_monotonic_get_ns();
	bool has_images = comp_target_has_images(ct);
	if (!has_images && w->failing_since_ns == 0) {
		w->failing_since_ns = now_ns;
	}

	if (w->lease->finished) {
		COMP_WARN(ct->c, "The lease of connector %s was ended by the compositor", w->reacquire.connector_name);
		reacquire_lease_later(w);
		return;
	}

	bool failing = !has_images || w->present_failed;
	if (failing && now_ns - w->failing_since_ns >= MAX_FAILING_TIME_NS) {
		COMP_WARN(ct->c, "Connector %s doesn't accept any frames, giving the lease back and trying again later",
		          w->reacquire.connector_name);
		reacquire_lease_later(w);
		return;
	}

	w->present_failed = false;
}

static VkResult
comp_window_direct_wayland_present(struct comp_target *ct,
                                   struct vk_bundle_queue *present_queue,
                                   uint32_t index,
                                   uint64_t timeline_semaphore_value,
                                   int64_t desired_present_time_ns,
                                   int64_t present_slop_ns)
{
	struct comp_window_direct_wayland *w = (struct comp_window_direct_wayland *)ct;

	VkResult ret = w->base_present( //
	    ct,                         //
	    present_queue,              //
	    index,                      //
	    timeline_semaphore_value,   //
	    desired_present_time_ns,    //
	    present_slop_ns);           //

	if (ret == VK_SUCCESS || ret == VK_SUBOPTIMAL_KHR) {
		w->failing_since_ns = 0;
		w->reacquire.delay_ns = MIN_LEASE_DELAY_NS;
	} else {
		w->present_failed = true;
		if (w->failing_since_ns == 0) {
			w->failing_since_ns = os_monotonic_get_ns();
		}
	}

	return ret;
}

static void
comp_window_direct_wayland_rendering_stopped(struct comp_target *ct)
{
	struct comp_window_direct_wayland *w = (struct comp_window_direct_wayland *)ct;

	/*
	 * Without frames we wouldn't notice that the display still doesn't work,
	 * so don't hold on to a lease that we can't use.
	 */
	if (w->lease != NULL && !comp_target_has_images(ct)) {
		COMP_WARN(ct->c, "Connector %s isn't working and nothing is rendering, giving the lease back",
		          w->reacquire.connector_name);
		reacquire_lease_later(w);
	}
}

static void
_update_window_title(struct comp_target *ct, const char *title)
{
	/* Not required in direct mode */
}

struct comp_target *
comp_window_direct_wayland_create(struct comp_compositor *c)
{
	struct comp_window_direct_wayland *w = U_TYPED_CALLOC(struct comp_window_direct_wayland);

	comp_target_swapchain_init_and_set_fnptrs(&w->base, COMP_TARGET_FORCE_FAKE_DISPLAY_TIMING);

	w->base.base.name = "wayland-direct";
	w->base.display = VK_NULL_HANDLE;
	w->base.base.destroy = comp_window_direct_wayland_destroy;
	w->base.base.flush = comp_window_direct_wayland_flush;
	w->base.base.init_pre_vulkan = comp_window_direct_wayland_init;
	w->base.base.init_post_vulkan = comp_window_direct_wayland_init_swapchain;
	w->base.base.set_title = _update_window_title;
	w->base.base.c = c;

	// Wrap these to notice when the display doesn't take our frames.
	w->base_create_images = w->base.base.create_images;
	w->base_present = w->base.base.present;
	w->base.base.check_ready = comp_window_direct_wayland_check_ready;
	w->base.base.create_images = comp_window_direct_wayland_create_images;
	w->base.base.present = comp_window_direct_wayland_present;
	w->base.base.rendering_stopped = comp_window_direct_wayland_rendering_stopped;

	w->reacquire.delay_ns = MIN_LEASE_DELAY_NS;

	return &w->base.base;
}


/*
 *
 * Factory
 *
 */

static const char *instance_extensions[] = {
    VK_KHR_DISPLAY_EXTENSION_NAME,             //
    VK_KHR_WAYLAND_SURFACE_EXTENSION_NAME,     //
    VK_EXT_DIRECT_MODE_DISPLAY_EXTENSION_NAME, //

#ifdef VK_EXT_acquire_drm_display
    VK_EXT_ACQUIRE_DRM_DISPLAY_EXTENSION_NAME,
#endif
};

static bool
detect(const struct comp_target_factory *ctf, struct comp_compositor *c)
{
	return false;
}

static bool
create_target(const struct comp_target_factory *ctf, struct comp_compositor *c, struct comp_target **out_ct)
{
	struct comp_target *ct = comp_window_direct_wayland_create(c);
	if (ct == NULL) {
		return false;
	}

	*out_ct = ct;

	return true;
}

const struct comp_target_factory comp_target_factory_direct_wayland = {
    .name = "Wayland Direct-Mode",
    .identifier = "direct_wayland",
    .requires_vulkan_for_create = false,
    .is_deferred = false,
    .required_instance_version = 0,
    .required_instance_extensions = instance_extensions,
    .required_instance_extension_count = ARRAY_SIZE(instance_extensions),
    .optional_device_extensions = NULL,
    .optional_device_extension_count = 0,
    .detect = detect,
    .create_target = create_target,
};
