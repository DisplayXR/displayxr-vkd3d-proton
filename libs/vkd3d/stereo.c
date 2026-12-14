/*
 * Copyright 2026 DisplayXR
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA 02110-1301, USA
 */

#define VKD3D_DBG_CHANNEL VKD3D_DBG_CHANNEL_API

#include "vkd3d_private.h"
#include "stereo_viewcb.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#endif

/* Stereo mode (M4, T1): resource twins. See stereo.h for the model.
 *
 * Tag rule (vkd3d_stereo_should_tag_resource):
 *   committed or placed Texture2D, DepthOrArraySize == 1, Layout UNKNOWN,
 *   Flags & (RENDER_TARGET | DEPTH_STENCIL | UNORDERED_ACCESS), not
 *   cross-adapter, not sampler feedback, DEFAULT heap, heap not SHARED,
 *   and screen-shaped: with a reference size, aspect within 2 % of the
 *   reference and width in [ref_w / 8, 2 * ref_w]; without one, not square
 *   and width >= 256. The reference size is the DXGI swap chain's, recorded
 *   by vkd3d_stereo_notify_swapchain_size() (or VKD3D_STEREO_REF=WxH).
 *
 * Twin lifetime: created right after the eye-0 image is bound (committed
 * and placed paths), in vkd3d-owned memory outside the app heap, so it
 * never aliases and needs no aliasing-barrier work; destroyed with the
 * resource in d3d12_resource_destroy(). Every layout transition recorded
 * on the eye-0 image is mirrored on the twin so both are always in the
 * same layout. */

static const char *vkd3d_stereo_output_name(enum vkd3d_stereo_output output)
{
    switch (output)
    {
        case VKD3D_STEREO_OUTPUT_SBS:
            return "sbs";
        case VKD3D_STEREO_OUTPUT_LEFT:
            return "left";
        case VKD3D_STEREO_OUTPUT_RIGHT:
            return "right";
        default:
            return "?";
    }
}

static const char *vkd3d_stereo_dispatch_replay_name(enum vkd3d_stereo_dispatch_replay mode)
{
    switch (mode)
    {
        case VKD3D_STEREO_DISPATCH_REPLAY_UAV:
            return "uav";
        case VKD3D_STEREO_DISPATCH_REPLAY_ALL:
            return "all";
        case VKD3D_STEREO_DISPATCH_REPLAY_NONE:
            return "none";
        default:
            return "?";
    }
}

#ifdef _WIN32
/* Under Wine the bridge layer is the Linux one, reached through Z:\dev\shm; this file's native
 * Windows paths are for a real Windows host. */
static bool vkd3d_stereo_running_on_wine(void)
{
    HMODULE ntdll = GetModuleHandleA("ntdll.dll");
    return ntdll && GetProcAddress(ntdll, "wine_get_version");
}
#endif

void vkd3d_stereo_bridge_layer_enable(void)
{
#ifdef _WIN32
    static const char layer[] = "VK_LAYER_DXR_sbs_bridge";
    char env[16], dir[MAX_PATH], prev[2048], value[2048 + MAX_PATH];
    HMODULE self = NULL;
    char *slash;

    if (!vkd3d_get_env_var("DXR_BRIDGE", env, sizeof(env)) || !strtoul(env, NULL, 0) || vkd3d_stereo_running_on_wine())
        return;

    /* The store client's overlay layer draws its banner and its pages once across the whole back
     * buffer before the bridge layer takes the frame: on a side-by-side frame that lands in one
     * eye and is woven. It cannot be drawn per eye from here, so it is switched off for a game
     * that runs through the bridge (the layer's own disable_environment switch, read by the
     * Vulkan loader when the instance is created). DXR_BRIDGE_STEAM_OVERLAY=1 keeps it. */
    if (!vkd3d_get_env_var("DXR_BRIDGE_STEAM_OVERLAY", env, sizeof(env)) || !strtoul(env, NULL, 0))
    {
        SetEnvironmentVariableA("DISABLE_VK_LAYER_VALVE_steam_overlay_1", "1");
        INFO("Bridge: the store client's overlay layer is switched off (DXR_BRIDGE_STEAM_OVERLAY=1 keeps it).\n");
    }

    if (!GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            (LPCSTR)&vkd3d_stereo_bridge_layer_enable, &self) || !GetModuleFileNameA(self, dir, sizeof(dir))
            || !(slash = strrchr(dir, '\\')))
        return;
    /* The layer, its manifest and dxr-bridge-host.exe live in a dxr-bridge subfolder: the host
     * must not sit next to the game's dxgi.dll (a stereo fork's), which it would load first. */
    snprintf(slash + 1, sizeof(dir) - (size_t)(slash + 1 - dir), "dxr-bridge");

    if (GetEnvironmentVariableA("VK_ADD_LAYER_PATH", prev, sizeof(prev)) && prev[0])
    {
        if (!strstr(prev, dir))
        {
            snprintf(value, sizeof(value), "%s;%s", dir, prev);
            SetEnvironmentVariableA("VK_ADD_LAYER_PATH", value);
        }
    }
    else
        SetEnvironmentVariableA("VK_ADD_LAYER_PATH", dir);

    if (GetEnvironmentVariableA("VK_INSTANCE_LAYERS", prev, sizeof(prev)) && prev[0])
    {
        if (!strstr(prev, layer))
        {
            snprintf(value, sizeof(value), "%s;%s", prev, layer);
            SetEnvironmentVariableA("VK_INSTANCE_LAYERS", value);
        }
    }
    else
        SetEnvironmentVariableA("VK_INSTANCE_LAYERS", layer);
    INFO("Stereo: bridge layer %s enabled from %s.\n", layer, dir);
#endif
}

bool vkd3d_stereo_viewcb_requested(void)
{
    char env[16];
    bool enabled;

    enabled = VKD3D_CONFIG_FLAG_IS_SET(STEREO);
    if (vkd3d_get_env_var("VKD3D_STEREO", env, sizeof(env)))
        enabled = strtoul(env, NULL, 0) != 0;
    return enabled && vkd3d_get_env_var("VKD3D_STEREO_VIEWCB", env, sizeof(env)) && strtoul(env, NULL, 0);
}

void vkd3d_stereo_device_init(struct d3d12_device *device)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    char env[VKD3D_PATH_MAX];
    unsigned int w, h;
    bool enabled;

    memset(stereo, 0, sizeof(*stereo));
    rwlock_init(&stereo->twin_lock);
    stereo->sep = 0.02f;
    stereo->conv = 0.0f;
    stereo->output = VKD3D_STEREO_OUTPUT_SBS;

    if (vkd3d_get_env_var("VKD3D_STEREO_STATS", env, sizeof(env)))
        stereo->stats_interval = (uint32_t)strtoul(env, NULL, 0);

    if (vkd3d_get_env_var("VKD3D_SBS_UI_SPLIT", env, sizeof(env)))
        stereo->sbs_ui_split = strtoul(env, NULL, 0) != 0;
    if (vkd3d_get_env_var("VKD3D_SBS_UI_SHIFT", env, sizeof(env)))
        stereo->sbs_ui_shift = (float)strtod(env, NULL);
    if (stereo->sbs_ui_split)
    {
        INFO("Side-by-side UI split enabled, shift %f.\n", stereo->sbs_ui_shift);
#ifdef _WIN32
        /* The page the bridge host's whole-frame verdict is read from (vkd3d_stereo_sbs_ui_update);
         * set here because VKD3D_STEREO is off for a game that draws its own pair. */
        if (vkd3d_get_env_var("DXR_BRIDGE", env, sizeof(env)) && strtoul(env, NULL, 0) && !vkd3d_stereo_running_on_wine())
        {
            snprintf(stereo->eyes_name, sizeof(stereo->eyes_name), "displayxr-bridge-eyes.%lu", GetCurrentProcessId());
            stereo->eyes_local = true;
        }
#endif
    }

    /* VKD3D_CONFIG=stereo is the boolean alias; VKD3D_STEREO=0/1 wins when set. */
    enabled = VKD3D_CONFIG_FLAG_IS_SET(STEREO);
    if (vkd3d_get_env_var("VKD3D_STEREO", env, sizeof(env)))
        enabled = strtoul(env, NULL, 0) != 0;

    if (!enabled)
        return;

    stereo->enabled = true;

    if (vkd3d_get_env_var("VKD3D_STEREO_SEP", env, sizeof(env)))
        stereo->sep = (float)strtod(env, NULL);

    if (vkd3d_get_env_var("VKD3D_STEREO_CONV", env, sizeof(env)))
        stereo->conv = (float)strtod(env, NULL);

    stereo->sep_l = stereo->prev_sep_l = -stereo->sep;
    stereo->sep_r = stereo->prev_sep_r = stereo->sep;
    stereo->sep_y = stereo->prev_sep_y = 0.0f;
    stereo->gain = 0.3f;
    stereo->vertical = true;

    if (vkd3d_get_env_var("VKD3D_STEREO_GAIN", env, sizeof(env)))
        stereo->gain = (float)strtod(env, NULL);

    if (vkd3d_get_env_var("VKD3D_STEREO_VERTICAL", env, sizeof(env)))
        stereo->vertical = strtoul(env, NULL, 0) != 0;

    vkd3d_stereo_comfort_init(device);

    if (vkd3d_get_env_var("DXR_BRIDGE_EYES_NAME", env, sizeof(env)) && !strchr(env, '/') && !strchr(env, '\\'))
        vkd3d_strlcpy(stereo->eyes_name, sizeof(stereo->eyes_name), env);
#ifdef _WIN32
    /* Native Windows: the bridge layer runs in this process and publishes the page as a named
     * mapping keyed on our own pid, so no name has to be passed in. */
    else if (vkd3d_get_env_var("DXR_BRIDGE", env, sizeof(env)) && strtoul(env, NULL, 0) && !vkd3d_stereo_running_on_wine())
    {
        snprintf(stereo->eyes_name, sizeof(stereo->eyes_name), "displayxr-bridge-eyes.%lu", GetCurrentProcessId());
        stereo->eyes_local = true;
    }
#endif

    if (vkd3d_get_env_var("VKD3D_STEREO_OUTPUT", env, sizeof(env)))
    {
        if (!strcmp(env, "sbs"))
            stereo->output = VKD3D_STEREO_OUTPUT_SBS;
        else if (!strcmp(env, "left"))
            stereo->output = VKD3D_STEREO_OUTPUT_LEFT;
        else if (!strcmp(env, "right"))
            stereo->output = VKD3D_STEREO_OUTPUT_RIGHT;
        else
            WARN("Unknown VKD3D_STEREO_OUTPUT '%s', expected sbs|left|right. Using sbs.\n", env);
    }

    if (vkd3d_get_env_var("VKD3D_STEREO_VIEWCB", env, sizeof(env)))
        stereo->viewcb = strtoul(env, NULL, 0) != 0;

    if (vkd3d_get_env_var("VKD3D_STEREO_DISPATCH_REPLAY", env, sizeof(env)))
    {
        if (!strcmp(env, "uav"))
            stereo->dispatch_replay = VKD3D_STEREO_DISPATCH_REPLAY_UAV;
        else if (!strcmp(env, "all"))
            stereo->dispatch_replay = VKD3D_STEREO_DISPATCH_REPLAY_ALL;
        else if (!strcmp(env, "none"))
            stereo->dispatch_replay = VKD3D_STEREO_DISPATCH_REPLAY_NONE;
        else
            WARN("Unknown VKD3D_STEREO_DISPATCH_REPLAY '%s', expected uav|all|none. Using uav.\n", env);
    }

    if (vkd3d_get_env_var("VKD3D_STEREO_REPLAY_PROBE", env, sizeof(env)))
    {
        stereo->probe_samepass = !strcmp(env, "samepass");
        stereo->probe_noswitch = !strcmp(env, "noswitch");
        WARN("VKD3D_STEREO_REPLAY_PROBE=%s: both eyes draw into eye 0, measurement only.\n", env);
    }

    if (vkd3d_get_env_var("VKD3D_STEREO_LOG_DISPATCH", env, sizeof(env)))
        stereo->log_dispatch = (uint32_t)strtoul(env, NULL, 0);

    if (vkd3d_get_env_var("VKD3D_STEREO_REF", env, sizeof(env)))
    {
        if (sscanf(env, "%ux%u", &w, &h) == 2 && w && h)
        {
            stereo->ref_w = w;
            stereo->ref_h = h;
            stereo->ref_forced = true;
        }
        else
            WARN("Malformed VKD3D_STEREO_REF '%s', expected WxH. Ignoring.\n", env);
    }

    INFO("Stereo mode enabled: sep %f, conv %f, tracked eyes %s (gain %f, vertical %s), output %s, ref %ux%u%s, "
            "dispatch replay %s, log dispatch %u, view buffers %s%s%s.\n",
            stereo->sep, stereo->conv, stereo->eyes_name[0] ? stereo->eyes_name : "off", stereo->gain,
            stereo->vertical ? "on" : "off", vkd3d_stereo_output_name(stereo->output),
            stereo->ref_w, stereo->ref_h, stereo->ref_forced ? " (forced)" : "",
            vkd3d_stereo_dispatch_replay_name(stereo->dispatch_replay), stereo->log_dispatch,
            stereo->viewcb ? "patched per eye" : "untouched",
            stereo->viewcb ? (vkd3d_stereo_viewcb_scan_enabled() ? ", value scan on" : ", value scan off") : "",
            stereo->viewcb ? (vkd3d_stereo_viewcb_screen_enabled() ? ", screen-space matrices on" : ", screen-space matrices off") : "");

    /* Last: needs conv (the fixed fallback, seeds conv_live / prev_conv). */
    vkd3d_stereo_autoconv_init(device);
}

void vkd3d_stereo_device_apply_shader_quirks(struct d3d12_device *device)
{
    char env[16];

    /* The engine route: the game draws both eyes itself, so the stereo mode is off, and this
     * one engine fault is still ours to repair (vkd3d_shader.h). */
    if (vkd3d_get_env_var("VKD3D_UE_INSTANCED_STEREO_FIX", env, sizeof(env)) && strtoul(env, NULL, 0))
    {
        device->workarounds.quirks.global_quirks |= VKD3D_SHADER_QUIRK_UE_INSTANCED_STEREO_INDEX;
        INFO("VKD3D_UE_INSTANCED_STEREO_FIX: instanced static mesh vertex shaders that load per-instance "
                "data with the raw instance id are rewritten.\n");
    }

    if (!device->stereo.enabled)
        return;

    /* Every blob and the device interface key hash global_quirks (cache.c / device.c),
     * so toggling stereo re-keys the pipeline cache by itself, and so does adding
     * STEREO_DISPATCH_META: a blob from before the dispatch class was recorded carries
     * class 0 (slot-range check) for every shader and must not be reused. */
    device->workarounds.quirks.global_quirks |= VKD3D_SHADER_QUIRK_STEREO_SHIFT |
            VKD3D_SHADER_QUIRK_STEREO_DISPATCH_META | VKD3D_SHADER_QUIRK_STEREO_SHIFT_Y |
            VKD3D_SHADER_QUIRK_STEREO_UAV_REGISTERS;
}

static void vkd3d_stereo_eyes_close(struct vkd3d_stereo_device_state *stereo);

void vkd3d_stereo_device_cleanup(struct d3d12_device *device)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;

    vkd3d_stereo_autoconv_cleanup(device);
    vkd3d_stereo_eyes_close(stereo);

    if (stereo->twin_count)
        WARN("%u stereo twins still mapped at device destruction.\n", (unsigned int)stereo->twin_count);

    vkd3d_free(stereo->twins);
    stereo->twins = NULL;
    stereo->twins_size = 0;
    stereo->twin_count = 0;
    rwlock_destroy(&stereo->twin_lock);
}

void vkd3d_stereo_notify_swapchain_size(struct d3d12_device *device, uint32_t width, uint32_t height)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;

    if (!stereo->enabled || !width || !height)
        return;

    rwlock_lock_write(&stereo->twin_lock);
    if (!stereo->ref_forced && (stereo->ref_w != width || stereo->ref_h != height))
    {
        TRACE("Stereo reference size %ux%u -> %ux%u.\n", stereo->ref_w, stereo->ref_h, width, height);
        stereo->ref_w = width;
        stereo->ref_h = height;
    }
    rwlock_unlock_write(&stereo->twin_lock);
}

bool vkd3d_stereo_should_tag_resource(struct d3d12_device *device, const struct d3d12_resource *resource)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    const D3D12_RESOURCE_DESC1 *desc = &resource->desc;
    uint32_t ref_w, ref_h, width, height;
    double aspect, ref_aspect, diff;

    if (!stereo->enabled)
        return false;

    /* Only committed and placed textures get a twin. Reserved, borrowed
     * (EXTERNAL), host-visible (LINEAR_STAGING_COPY) and RTAS never do. */
    if (resource->flags & (VKD3D_RESOURCE_RESERVED | VKD3D_RESOURCE_EXTERNAL |
            VKD3D_RESOURCE_LINEAR_STAGING_COPY | VKD3D_RESOURCE_ACCELERATION_STRUCTURE))
        return false;

    if (!(resource->flags & (VKD3D_RESOURCE_COMMITTED | VKD3D_RESOURCE_PLACED)))
        return false;

    /* Plain 2D, non-array. Requiring Layout UNKNOWN also keeps out the
     * reserved-resource fallback (64KB_UNDEFINED_SWIZZLE) and row-major
     * cross-adapter textures, which both reach d3d12_resource_create_committed(). */
    if (desc->Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D ||
            desc->DepthOrArraySize != 1 ||
            desc->Layout != D3D12_TEXTURE_LAYOUT_UNKNOWN)
        return false;

    /* Render targets, depth buffers and compute-written intermediates
     * carry per-eye data; a UAV-only texture is filled by the per-eye
     * dispatch replay. Everything else (SRV-only uploads) stays mono. */
    if (!(desc->Flags & (D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET |
            D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL |
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS)))
        return false;

    if (desc->Flags & D3D12_RESOURCE_FLAG_ALLOW_CROSS_ADAPTER)
        return false;

    if (d3d12_resource_desc_is_sampler_feedback(desc))
        return false;

    if (!resource->format)
        return false;

    /* The host only ever sees eye 0: anything shared or not in video memory stays mono. */
    if (resource->heap_properties.Type != D3D12_HEAP_TYPE_DEFAULT)
        return false;

    if (resource->heap_flags & (D3D12_HEAP_FLAG_SHARED | D3D12_HEAP_FLAG_SHARED_CROSS_ADAPTER))
        return false;

    width = (uint32_t)desc->Width;
    height = desc->Height;
    if (!width || !height)
        return false;

    rwlock_lock_read(&stereo->twin_lock);
    ref_w = stereo->ref_w;
    ref_h = stereo->ref_h;
    rwlock_unlock_read(&stereo->twin_lock);

    if (ref_w && ref_h)
    {
        /* Per-eye content lives in targets that share the back buffer's
         * aspect ratio (full, half, quarter resolution, bloom chains ...).
         * Shadow maps and atlases (square, 2:1, 4:1), LUTs and tiny helpers
         * do not, and stay mono. */
        aspect = (double)width / (double)height;
        ref_aspect = (double)ref_w / (double)ref_h;
        diff = aspect - ref_aspect;
        if (diff < 0.0)
            diff = -diff;

        if (diff > 0.02 * ref_aspect)
            return false;

        if (width * 8u < ref_w || width > 2u * ref_w)
            return false;
    }
    else
    {
        /* No swap chain yet: square targets are almost always shadow
         * maps and small ones are helper targets; both stay mono. */
        if (width == height || width < 256u)
            return false;
    }

    return true;
}

/* Twin map. Sorted by eye-0 handle; lookups are binary searches under a read lock. */

static size_t vkd3d_stereo_twin_map_lower_bound(const struct vkd3d_stereo_device_state *stereo, VkImage image)
{
    uint64_t key = (uint64_t)image;
    size_t lo = 0, hi = stereo->twin_count, mid;

    while (lo < hi)
    {
        mid = lo + (hi - lo) / 2;
        if ((uint64_t)stereo->twins[mid].image < key)
            lo = mid + 1;
        else
            hi = mid;
    }

    return lo;
}

static VkImage vkd3d_stereo_twin_map_find_locked(const struct vkd3d_stereo_device_state *stereo, VkImage image)
{
    size_t i = vkd3d_stereo_twin_map_lower_bound(stereo, image);

    if (i < stereo->twin_count && stereo->twins[i].image == image)
        return stereo->twins[i].twin;

    return VK_NULL_HANDLE;
}

static bool vkd3d_stereo_twin_map_insert(struct vkd3d_stereo_device_state *stereo, VkImage image, VkImage twin)
{
    size_t i;

    rwlock_lock_write(&stereo->twin_lock);

    if (!vkd3d_array_reserve((void **)&stereo->twins, &stereo->twins_size,
            stereo->twin_count + 1, sizeof(*stereo->twins)))
    {
        rwlock_unlock_write(&stereo->twin_lock);
        return false;
    }

    i = vkd3d_stereo_twin_map_lower_bound(stereo, image);
    memmove(&stereo->twins[i + 1], &stereo->twins[i], (stereo->twin_count - i) * sizeof(*stereo->twins));
    stereo->twins[i].image = image;
    stereo->twins[i].twin = twin;
    stereo->twin_count++;

    rwlock_unlock_write(&stereo->twin_lock);
    return true;
}

static void vkd3d_stereo_twin_map_remove(struct vkd3d_stereo_device_state *stereo, VkImage image)
{
    size_t i;

    rwlock_lock_write(&stereo->twin_lock);

    i = vkd3d_stereo_twin_map_lower_bound(stereo, image);
    if (i < stereo->twin_count && stereo->twins[i].image == image)
    {
        memmove(&stereo->twins[i], &stereo->twins[i + 1], (stereo->twin_count - i - 1) * sizeof(*stereo->twins));
        stereo->twin_count--;
    }
    else
        ERR("Stereo twin for image %"PRIx64" not in map.\n", (uint64_t)image);

    rwlock_unlock_write(&stereo->twin_lock);
}

VkImage vkd3d_stereo_get_twin_image(struct d3d12_device *device, VkImage image)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    VkImage twin;

    if (!stereo->enabled || image == VK_NULL_HANDLE)
        return VK_NULL_HANDLE;

    rwlock_lock_read(&stereo->twin_lock);
    twin = vkd3d_stereo_twin_map_find_locked(stereo, image);
    rwlock_unlock_read(&stereo->twin_lock);

    return twin;
}

/* Twin creation / destruction. */

HRESULT vkd3d_stereo_create_twin(struct d3d12_device *device, struct d3d12_resource *resource,
        UINT num_castable_formats, const DXGI_FORMAT *castable_formats)
{
    const struct vkd3d_vk_device_procs *vk_procs = &device->vk_procs;
    VkMemoryDedicatedRequirements dedicated_requirements;
    struct vkd3d_allocate_memory_info allocate_info;
    VkMemoryDedicatedAllocateInfo dedicated_info;
    VkImageMemoryRequirementsInfo2 image_info;
    VkMemoryRequirements2 memory_requirements;
    VkBindImageMemoryInfo bind_info;
    VkDeviceSize granularity;
    char name_buffer[64];
    VkImage vk_image;
    VkResult vr;
    HRESULT hr;

    assert(d3d12_resource_is_texture(resource));
    assert(resource->stereo_twin.image == VK_NULL_HANDLE);

    if (FAILED(hr = vkd3d_create_stereo_twin_image(device, resource,
            num_castable_formats, castable_formats, &vk_image)))
        return hr;

    image_info.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2;
    image_info.pNext = NULL;
    image_info.image = vk_image;

    memset(&dedicated_requirements, 0, sizeof(dedicated_requirements));
    dedicated_requirements.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_REQUIREMENTS;

    memory_requirements.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
    memory_requirements.pNext = &dedicated_requirements;

    VK_CALL(vkGetImageMemoryRequirements2(device->vk_device, &image_info, &memory_requirements));

    /* Same shape as the committed-texture path: video memory, RT/DS or
     * non-RT/DS pool, dedicated when the driver prefers it, otherwise kept
     * away from buffers by bufferImageGranularity. The app's heap flags
     * (NOT_ZEROED, SHARED, ...) do not apply: this allocation is ours. */
    memset(&allocate_info, 0, sizeof(allocate_info));
    allocate_info.memory_requirements = memory_requirements.memoryRequirements;
    allocate_info.heap_properties.Type = D3D12_HEAP_TYPE_DEFAULT;
    allocate_info.explicit_global_buffer_usage = 0;

    if (resource->desc.Flags & (D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET | D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL))
        allocate_info.heap_flags = D3D12_HEAP_FLAG_ALLOW_ONLY_RT_DS_TEXTURES;
    else
        allocate_info.heap_flags = D3D12_HEAP_FLAG_ALLOW_ONLY_NON_RT_DS_TEXTURES;

    allocate_info.vk_memory_priority = resource->priority.residency_count ?
            vkd3d_convert_to_vk_prio(resource->priority.d3d12priority) : 0.f;

    if (vkd3d_allocate_image_memory_prefers_dedicated(device, allocate_info.heap_flags,
            &allocate_info.memory_requirements))
        dedicated_requirements.prefersDedicatedAllocation = VK_TRUE;

    if (dedicated_requirements.prefersDedicatedAllocation || dedicated_requirements.requiresDedicatedAllocation)
    {
        dedicated_info.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        dedicated_info.pNext = NULL;
        dedicated_info.image = vk_image;
        dedicated_info.buffer = VK_NULL_HANDLE;
        allocate_info.pNext = &dedicated_info;
        allocate_info.flags = VKD3D_ALLOCATION_FLAG_DEDICATED;
    }
    else
    {
        granularity = device->device_info.properties2.properties.limits.bufferImageGranularity;
        allocate_info.memory_requirements.alignment = max(allocate_info.memory_requirements.alignment, granularity);
        allocate_info.memory_requirements.size = align(allocate_info.memory_requirements.size, granularity);
    }

    if (FAILED(hr = vkd3d_allocate_memory(device, &device->memory_allocator, &allocate_info, &resource->stereo_twin.mem)))
    {
        WARN("Failed to allocate stereo twin memory (%"PRIu64" bytes), hr %#x.\n",
                (uint64_t)allocate_info.memory_requirements.size, hr);
        goto fail_image;
    }

    bind_info.sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO;
    bind_info.pNext = NULL;
    bind_info.image = vk_image;
    bind_info.memory = resource->stereo_twin.mem.device_allocation.vk_memory;
    bind_info.memoryOffset = resource->stereo_twin.mem.offset;

    if ((vr = VK_CALL(vkBindImageMemory2(device->vk_device, 1, &bind_info))) < 0)
    {
        ERR("Failed to bind stereo twin memory, vr %d.\n", vr);
        hr = hresult_from_vk_result(vr);
        goto fail_memory;
    }

    if (VKD3D_CONFIG_FLAG_IS_SET(DEBUG_UTILS))
    {
        snprintf(name_buffer, sizeof(name_buffer), "Stereo Twin (cookie %u)", resource->res.cookie.index);
        vkd3d_set_vk_object_name(device, (uint64_t)vk_image, VK_OBJECT_TYPE_IMAGE, name_buffer);
    }

    if (!vkd3d_stereo_twin_map_insert(&device->stereo, resource->res.vk_image, vk_image))
    {
        ERR("Failed to grow stereo twin map.\n");
        hr = E_OUTOFMEMORY;
        goto fail_memory;
    }

    resource->stereo_twin.image = vk_image;
    vkd3d_stereo_log(resource);
    return S_OK;

fail_memory:
    vkd3d_free_memory(device, &device->memory_allocator, &resource->stereo_twin.mem);
    memset(&resource->stereo_twin.mem, 0, sizeof(resource->stereo_twin.mem));
fail_image:
    VK_CALL(vkDestroyImage(device->vk_device, vk_image, NULL));
    return hr;
}

void vkd3d_stereo_destroy_twin(struct d3d12_device *device, struct d3d12_resource *resource)
{
    const struct vkd3d_vk_device_procs *vk_procs = &device->vk_procs;

    if (resource->stereo_twin.image == VK_NULL_HANDLE)
        return;

    vkd3d_stereo_twin_map_remove(&device->stereo, resource->res.vk_image);

    VK_CALL(vkDestroyImage(device->vk_device, resource->stereo_twin.image, NULL));

    if (resource->stereo_twin.mem.device_allocation.vk_memory)
        vkd3d_free_memory(device, &device->memory_allocator, &resource->stereo_twin.mem);

    memset(&resource->stereo_twin, 0, sizeof(resource->stereo_twin));
}

/* Barrier mirroring. */

bool vkd3d_stereo_twin_image_barrier(struct d3d12_device *device,
        const VkImageMemoryBarrier2 *barrier, VkImageMemoryBarrier2 *twin_barrier)
{
    VkImage twin;

    if (!device->stereo.enabled)
        return false;

    if (!(twin = vkd3d_stereo_get_twin_image(device, barrier->image)))
        return false;

    *twin_barrier = *barrier;
    twin_barrier->image = twin;
    return true;
}

void vkd3d_stereo_mirror_image_barriers(struct d3d12_command_list *list, const VkDependencyInfo *dep_info)
{
    const struct vkd3d_vk_device_procs *vk_procs = &list->device->vk_procs;
    VkImageMemoryBarrier2 twin_barriers[16];
    VkDependencyInfo twin_dep_info;
    uint32_t i, count;

    if (!list->device->stereo.enabled || !dep_info->imageMemoryBarrierCount)
        return;

    /* Only the image barriers are repeated; memory and buffer barriers
     * already covered the twin the first time around. */
    twin_dep_info = *dep_info;
    twin_dep_info.memoryBarrierCount = 0;
    twin_dep_info.pMemoryBarriers = NULL;
    twin_dep_info.bufferMemoryBarrierCount = 0;
    twin_dep_info.pBufferMemoryBarriers = NULL;
    twin_dep_info.pImageMemoryBarriers = twin_barriers;

    count = 0;
    for (i = 0; i < dep_info->imageMemoryBarrierCount; i++)
    {
        if (!vkd3d_stereo_twin_image_barrier(list->device, &dep_info->pImageMemoryBarriers[i], &twin_barriers[count]))
            continue;

        if (++count == ARRAY_SIZE(twin_barriers))
        {
            twin_dep_info.imageMemoryBarrierCount = count;
            VK_CALL(vkCmdPipelineBarrier2(list->cmd.vk_command_buffer, &twin_dep_info));
            count = 0;
        }
    }

    if (count)
    {
        twin_dep_info.imageMemoryBarrierCount = count;
        VK_CALL(vkCmdPipelineBarrier2(list->cmd.vk_command_buffer, &twin_dep_info));
    }
}

bool vkd3d_stereo_initial_transition_twin(const struct d3d12_resource *resource,
        const VkImageMemoryBarrier2 *barrier, VkImageMemoryBarrier2 *twin_barrier)
{
    if (resource->stereo_twin.image == VK_NULL_HANDLE)
        return false;

    *twin_barrier = *barrier;
    twin_barrier->image = resource->stereo_twin.image;

    /* The twin's memory did not go through the app heap's zero-init path;
     * its contents are undefined until the first write. */
    if (twin_barrier->oldLayout == VK_IMAGE_LAYOUT_ZERO_INITIALIZED_EXT)
        twin_barrier->oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    return true;
}

/* Mirrored transfer ops. */

void vkd3d_stereo_copy_image_twins(struct d3d12_command_list *list,
        const struct d3d12_resource *dst_resource, const struct d3d12_resource *src_resource,
        const VkCopyImageInfo2 *copy_info)
{
    const struct vkd3d_vk_device_procs *vk_procs = &list->device->vk_procs;
    VkCopyImageInfo2 twin_info;

    /* stereo -> mono: eye 0 only, nothing to do. */
    if (dst_resource->stereo_twin.image == VK_NULL_HANDLE)
        return;

    /* stereo -> stereo: twin -> twin. mono -> stereo: broadcast eye 0 into the twin. */
    twin_info = *copy_info;
    twin_info.dstImage = dst_resource->stereo_twin.image;
    if (src_resource->stereo_twin.image != VK_NULL_HANDLE)
        twin_info.srcImage = src_resource->stereo_twin.image;

    VK_CALL(vkCmdCopyImage2(list->cmd.vk_command_buffer, &twin_info));
}

void vkd3d_stereo_copy_buffer_to_image_twin(struct d3d12_command_list *list,
        const struct d3d12_resource *dst_resource, const VkCopyBufferToImageInfo2 *copy_info)
{
    const struct vkd3d_vk_device_procs *vk_procs = &list->device->vk_procs;
    VkCopyBufferToImageInfo2 twin_info;

    if (dst_resource->stereo_twin.image == VK_NULL_HANDLE)
        return;

    /* Uploads broadcast. */
    twin_info = *copy_info;
    twin_info.dstImage = dst_resource->stereo_twin.image;

    VK_CALL(vkCmdCopyBufferToImage2(list->cmd.vk_command_buffer, &twin_info));
}

void vkd3d_stereo_resolve_image_twins(struct d3d12_command_list *list,
        const struct d3d12_resource *dst_resource, const struct d3d12_resource *src_resource,
        const VkResolveImageInfo2 *resolve_info)
{
    const struct vkd3d_vk_device_procs *vk_procs = &list->device->vk_procs;
    VkResolveImageInfo2 twin_info;

    if (dst_resource->stereo_twin.image == VK_NULL_HANDLE)
        return;

    twin_info = *resolve_info;
    twin_info.dstImage = dst_resource->stereo_twin.image;
    if (src_resource->stereo_twin.image != VK_NULL_HANDLE)
        twin_info.srcImage = src_resource->stereo_twin.image;

    VK_CALL(vkCmdResolveImage2(list->cmd.vk_command_buffer, &twin_info));
}

void vkd3d_stereo_clear_color_image_twin(struct d3d12_command_list *list,
        const struct d3d12_resource *resource, VkImageLayout layout,
        const VkClearColorValue *color, const VkImageSubresourceRange *range)
{
    const struct vkd3d_vk_device_procs *vk_procs = &list->device->vk_procs;

    if (resource->stereo_twin.image == VK_NULL_HANDLE)
        return;

    VK_CALL(vkCmdClearColorImage(list->cmd.vk_command_buffer,
            resource->stereo_twin.image, layout, color, 1, range));
}

void vkd3d_stereo_warn_unmirrored(const struct d3d12_resource *dst_resource,
        const struct d3d12_resource *src_resource, const char *what)
{
    if ((dst_resource && dst_resource->stereo_twin.image != VK_NULL_HANDLE) ||
            (src_resource && src_resource->stereo_twin.image != VK_NULL_HANDLE))
    {
        FIXME_ONCE("Stereo: %s touching a stereo resource (dst cookie %u, src cookie %u) is not mirrored to the twin.\n",
                what, dst_resource ? dst_resource->res.cookie.index : 0u,
                src_resource ? src_resource->res.cookie.index : 0u);
    }
}

void vkd3d_stereo_log(const struct d3d12_resource *resource)
{
    TRACE("Stereo resource cookie %u: %ux%u, %u levels, %u samples, format %s, flags #%x, %s, image %"PRIx64", twin %"PRIx64".\n",
            resource->res.cookie.index,
            (unsigned int)resource->desc.Width, resource->desc.Height,
            resource->desc.MipLevels, resource->desc.SampleDesc.Count,
            debug_dxgi_format(resource->desc.Format), resource->desc.Flags,
            (resource->flags & VKD3D_RESOURCE_PLACED) ? "placed" : "committed",
            (uint64_t)resource->res.vk_image, (uint64_t)resource->stereo_twin.image);
}

/* The bridge layer's eyes page (displayxr-play bridge/common/bridge_proto.h,
 * struct dxr_bridge_eyes_page, version 2). */
#define VKD3D_STEREO_EYES_MAGIC 0x53455944u
struct vkd3d_stereo_eyes_page
{
    uint32_t magic;
    uint32_t version;
    volatile uint32_t seq;
    uint32_t valid;
    uint32_t tracking;
    uint32_t pad;
    float eyes[2][3];
    uint64_t frame;
    int64_t time_ns;
    float canvas_center[2];
    float canvas_half[2];
    uint32_t canvas_valid;
    uint32_t pad2;
};

#ifdef _WIN32
static void vkd3d_stereo_eyes_close(struct vkd3d_stereo_device_state *stereo)
{
    if (stereo->eyes_view)
        UnmapViewOfFile(stereo->eyes_view);
    if (stereo->eyes_mapping)
        CloseHandle(stereo->eyes_mapping);
    if (stereo->eyes_file && stereo->eyes_file != INVALID_HANDLE_VALUE)
        CloseHandle(stereo->eyes_file);
    stereo->eyes_view = NULL;
    stereo->eyes_mapping = NULL;
    stereo->eyes_file = NULL;
}

/* The layer creates the page with the first woven frame, after the device: retried about once a
 * second until it is there. */
static bool vkd3d_stereo_eyes_open(struct vkd3d_stereo_device_state *stereo)
{
    const struct vkd3d_stereo_eyes_page *page;
    char path[VKD3D_PATH_MAX];
    HANDLE file, mapping;
    void *view;

    if (stereo->eyes_view)
        return true;
    if (stereo->eyes_presents++ % 60u)
        return false;

    if (stereo->eyes_local)
    {
        snprintf(path, sizeof(path), "Local\\%s", stereo->eyes_name);
        file = NULL;
        mapping = OpenFileMappingA(FILE_MAP_READ, FALSE, path);
    }
    else
    {
        snprintf(path, sizeof(path), "Z:\\dev\\shm\\%s", stereo->eyes_name);
        file = CreateFileA(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (file == INVALID_HANDLE_VALUE)
            return false;
        mapping = CreateFileMappingA(file, NULL, PAGE_READONLY, 0, 0, NULL);
    }
    view = mapping ? MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, sizeof(*page)) : NULL;
    if (!view)
    {
        if (mapping)
            CloseHandle(mapping);
        if (file)
            CloseHandle(file);
        return false;
    }

    page = view;
    if (page->magic != VKD3D_STEREO_EYES_MAGIC || page->version < 2)
    {
        if (!stereo->eyes_logged_open)
            WARN("Stereo: eyes page %s has magic %#x version %u, expected version 2 or later.\n",
                    path, page->magic, page->version);
        stereo->eyes_logged_open = true;
        UnmapViewOfFile(view);
        CloseHandle(mapping);
        if (file)
            CloseHandle(file);
        return false;
    }

    stereo->eyes_file = file;
    stereo->eyes_mapping = mapping;
    stereo->eyes_view = view;
    INFO("Stereo: tracked eyes from %s.\n", path);
    return true;
}

/* Tracked shifts, the DXVK fork's raw-rig rule: each eye's x over the window centre in window
 * half-widths, the eyes' mean y over the centre in half-heights, times the gain. Both pan and
 * separation follow the viewer, so the scene is a window into the world. A page without a
 * tracker sample or without the window's position keeps the last shifts, and so does a pair
 * at one point (the tracker losing the face reports both eyes at the nominal centre, which
 * would draw identical eyes). */
static void vkd3d_stereo_eyes_update(struct vkd3d_stereo_device_state *stereo)
{
    const struct vkd3d_stereo_eyes_page *page;
    struct vkd3d_stereo_eyes_page copy;
    float dx, dy, dz, sep_l, sep_r, sep_y;
    unsigned int tries;
    uint32_t seq;

    if (!stereo->eyes_name[0] || !vkd3d_stereo_eyes_open(stereo))
        return;

    page = stereo->eyes_view;
    for (tries = 0; tries < 4; tries++)
    {
        seq = vkd3d_atomic_uint32_load_explicit((uint32_t *)&page->seq, vkd3d_memory_order_acquire);
        if (seq & 1u)
            continue;
        memcpy(&copy, page, sizeof(copy));
        if (vkd3d_atomic_uint32_load_explicit((uint32_t *)&page->seq, vkd3d_memory_order_acquire) == seq)
            break;
    }
    if (tries == 4 || seq == stereo->eyes_seq)
        return;
    stereo->eyes_seq = seq;

    if (!copy.valid)
    {
        stereo->eyes_no_sample++;
        return;
    }
    if (!copy.canvas_valid || !(copy.canvas_half[0] > 0.0f) || !(copy.canvas_half[1] > 0.0f))
    {
        stereo->eyes_no_canvas++;
        return;
    }

    dx = copy.eyes[1][0] - copy.eyes[0][0];
    dy = copy.eyes[1][1] - copy.eyes[0][1];
    dz = copy.eyes[1][2] - copy.eyes[0][2];
    if (!(dx * dx + dy * dy + dz * dz >= 0.01f * 0.01f))
    {
        stereo->eyes_coincident++;
        if (!stereo->eyes_warned_coincident)
            INFO("Stereo: tracked eyes at one point (tracker losing the face?), keeping the last shifts.\n");
        stereo->eyes_warned_coincident = true;
        return;
    }

    sep_l = (copy.eyes[0][0] - copy.canvas_center[0]) / copy.canvas_half[0] * stereo->gain;
    sep_r = (copy.eyes[1][0] - copy.canvas_center[0]) / copy.canvas_half[0] * stereo->gain;
    sep_y = stereo->vertical
            ? (0.5f * (copy.eyes[0][1] + copy.eyes[1][1]) - copy.canvas_center[1]) / copy.canvas_half[1] * stereo->gain
            : 0.0f;

    if (!isfinite(sep_l) || !isfinite(sep_r) || !isfinite(sep_y))
        return;

    /* The shifts before any gain; sep_* = raw * gain (capped by the comfort zone) * ceiling
     * scale, once per Present in vkd3d_stereo_comfort_apply(). */
    stereo->raw_sep_l = (copy.eyes[0][0] - copy.canvas_center[0]) / copy.canvas_half[0];
    stereo->raw_sep_r = (copy.eyes[1][0] - copy.canvas_center[0]) / copy.canvas_half[0];
    stereo->raw_sep_y = (0.5f * (copy.eyes[0][1] + copy.eyes[1][1]) - copy.canvas_center[1]) / copy.canvas_half[1];
    stereo->raw_half_w = copy.canvas_half[0];
    stereo->raw_valid = true;
    vkd3d_stereo_comfort_viewer_sample(stereo, 0.5f * (fabsf(copy.eyes[0][2]) + fabsf(copy.eyes[1][2])));
    stereo->eyes_used++;

    if (!stereo->eyes_logged_params)
    {
        INFO("Stereo: first tracked shifts: sep %f / %f, sep_y %f (eyes %f/%f/%f, %f/%f/%f m, window centre %f/%f m, "
                "half %f x %f m, tracking %u).\n", sep_l, sep_r, sep_y,
                copy.eyes[0][0], copy.eyes[0][1], copy.eyes[0][2], copy.eyes[1][0], copy.eyes[1][1], copy.eyes[1][2],
                copy.canvas_center[0], copy.canvas_center[1], copy.canvas_half[0], copy.canvas_half[1], copy.tracking);
        stereo->eyes_logged_params = true;
    }
}
#else
static void vkd3d_stereo_eyes_close(struct vkd3d_stereo_device_state *stereo)
{
    (void)stereo;
}

static void vkd3d_stereo_eyes_update(struct vkd3d_stereo_device_state *stereo)
{
    (void)stereo;
}
#endif

/* VKD3D_SBS_UI_SPLIT: is the frame a pair at all? The bridge host measures the picture and
 * says so in the presenter block of the eyes page (displayxr-play bridge/common/bridge_proto.h,
 * struct dxr_bridge_eyes_page_v3: the v2 page, 88 bytes, the producer camera, 48 bytes, then
 * struct dxr_bridge_presenter_hints with its own seqlock: seq at 136, flags at 140). */
#define VKD3D_STEREO_PRESENTER_SEQ_OFFSET 136u
#define VKD3D_STEREO_PRESENTER_FLAGS_OFFSET 140u
#define VKD3D_STEREO_HINT_WHOLE_FRAME_2D 0x10u

static void vkd3d_stereo_sbs_ui_update(struct vkd3d_stereo_device_state *stereo)
{
#ifdef _WIN32
    const struct vkd3d_stereo_eyes_page *page;
    uint32_t seq, flags = 0;
    char path[VKD3D_PATH_MAX];
    unsigned int tries;
    const uint8_t *base;
    bool whole;

    if (!stereo->sbs_ui_split || !stereo->eyes_local)
        return;

    if (!stereo->sbs_ui_view)
    {
        /* The layer or the host creates the page with the session: retried about once a second. */
        if (stereo->sbs_ui_presents++ % 60u)
            return;
        snprintf(path, sizeof(path), "Local\\%s", stereo->eyes_name);
        if (!(stereo->sbs_ui_mapping = OpenFileMappingA(FILE_MAP_READ, FALSE, path)))
            return;
        /* Every such mapping is at least one whole page. */
        if (!(stereo->sbs_ui_view = MapViewOfFile(stereo->sbs_ui_mapping, FILE_MAP_READ, 0, 0, 0)))
        {
            CloseHandle(stereo->sbs_ui_mapping);
            stereo->sbs_ui_mapping = NULL;
            return;
        }
        INFO("Side-by-side UI split: the bridge host's whole-frame verdict is read from %s.\n", path);
    }

    page = stereo->sbs_ui_view;
    if (page->magic != VKD3D_STEREO_EYES_MAGIC || page->version < 3)
        return;

    base = stereo->sbs_ui_view;
    for (tries = 0; tries < 4; tries++)
    {
        seq = vkd3d_atomic_uint32_load_explicit((uint32_t *)(base + VKD3D_STEREO_PRESENTER_SEQ_OFFSET),
                vkd3d_memory_order_acquire);
        if (seq & 1u)
            continue;
        memcpy(&flags, base + VKD3D_STEREO_PRESENTER_FLAGS_OFFSET, sizeof(flags));
        if (vkd3d_atomic_uint32_load_explicit((uint32_t *)(base + VKD3D_STEREO_PRESENTER_SEQ_OFFSET),
                vkd3d_memory_order_acquire) == seq)
            break;
    }
    if (tries == 4)
        return;

    whole = (flags & VKD3D_STEREO_HINT_WHOLE_FRAME_2D) != 0;
    if (whole != stereo->sbs_ui_whole)
    {
        stereo->sbs_ui_whole = whole;
        INFO("Side-by-side UI split: %s.\n", whole
                ? "off, the host shows the frame whole (one picture across the back buffer)"
                : "on, the frame is a pair");
    }
#else
    (void)stereo;
#endif
}

void vkd3d_stereo_stats_present(struct d3d12_device *device)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    uint32_t c[VKD3D_STEREO_STAT_COUNT];
    char autoconv[256];
    double n;
    unsigned int i;

    vkd3d_stereo_sbs_ui_update(stereo);

    if (stereo->enabled)
    {
        /* The frame that just ended drew with the current shifts and plane. */
        stereo->prev_sep_l = stereo->sep_l;
        stereo->prev_sep_r = stereo->sep_r;
        stereo->prev_sep_y = stereo->sep_y;
        stereo->prev_conv = stereo->conv_live;
        /* Raw shifts and viewer distance from the page, the plane, then the separation:
         * raw * min(gain, zone cap) * ceiling scale (the ceiling reads this Present's plane). */
        vkd3d_stereo_eyes_update(stereo);
        vkd3d_stereo_autoconv_present(device);
        vkd3d_stereo_comfort_apply(device);
    }

    if (!stereo->stats_interval)
        return;

    if (++stereo->stats_frames < stereo->stats_interval)
        return;

    n = (double)stereo->stats_frames;
    stereo->stats_frames = 0;

    for (i = 0; i < VKD3D_STEREO_STAT_COUNT; i++)
        c[i] = vkd3d_atomic_uint32_exchange_explicit(&stereo->stats[i], 0, vkd3d_memory_order_relaxed);

    autoconv[0] = '\0';
    if (stereo->enabled)
        vkd3d_stereo_autoconv_describe(device, autoconv, sizeof(autoconv));

#define A(x) ((unsigned int)((double)c[VKD3D_STEREO_STAT_##x] / n + 0.5))
    INFO("Stereo stats per frame (%u frames): draws %u stereoRt %u replayGeo %u replayScreen %u | "
            "dispatches %u replayDisp %u | renderPasses %u barriers %u | sep %f / %f sep_y %f%s "
            "(page samples: used %u, no sample %u, no window %u, one point %u) gain %f ceiling %f%s.\n",
            (unsigned int)n, A(DRAWS), A(DRAWS_STEREO_TARGET), A(REPLAY_GEOMETRY), A(REPLAY_SCREEN),
            A(DISPATCHES), A(REPLAY_DISPATCH), A(RENDER_PASSES), A(BARRIERS),
            stereo->sep_l, stereo->sep_r, stereo->sep_y, stereo->eyes_view ? " tracked" : "",
            stereo->eyes_used, stereo->eyes_no_sample, stereo->eyes_no_canvas, stereo->eyes_coincident,
            stereo->gain_applied, stereo->ceiling_enabled ? stereo->ceiling.scale : 1.0f, autoconv);
    stereo->eyes_used = stereo->eyes_no_sample = stereo->eyes_no_canvas = stereo->eyes_coincident = 0;
#undef A
}
