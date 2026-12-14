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
#include "stereo_autoconv_estimator.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Depth-driven auto-convergence. Port of the DXVK fork's DxvkStereoAutoConv
 * (dxvk_stereo_autoconv.cpp, the stereo design notes there), minus its
 * compute shader.
 *
 * 1. Scene depth pick. Command lists note, per stereo-tagged (screen-shaped) depth buffer,
 *    their depth-tested draws, how many of those compare GREATER(_EQUAL) vs LESS(_EQUAL),
 *    and the last depth clear value (vkd3d_stereo_depth_note_*, list-local, no lock). Close
 *    merges them into the device's frame table. Present closes the frame with the DXVK
 *    rules: >= 4 depth-tested draws and at least half the swap chain's width qualify; the
 *    most draws win, ties go to the larger texture; last frame's pick stays unless a
 *    candidate has twice its draws for 3 frames in a row. The Z convention needs the draw
 *    majority and the clear to agree: GREATER + clear 0 = reverse-Z (mode 1), LESS + clear
 *    1 = forward-Z (mode 2), else undetected (no sample).
 *
 * 2. Readback. At most every VKD3D_STEREO_AUTOCONV_PERIOD_MS (125), the present thread's
 *    blit command buffer, which runs after the application's work on that queue, copies a
 *    64 x 36 grid of 4 x 4-texel blocks (each centred in its grid cell) out of layer 0 /
 *    mip 0 / depth aspect of the picked image (eye 0, the application's VkImage) into one
 *    slot of a ring of 3 in a host-visible buffer. One vkCmdCopyImageToBuffer2 with 2304
 *    regions. Between command lists every vkd3d image rests in its common layout (Close
 *    decays tracked DSVs), so the image is in resource->common_layout there: a GENERAL
 *    image is copied in place, any other is transitioned to TRANSFER_SRC and back.
 *
 * 3. Estimator. Present consumes, oldest first and never waiting, every slot whose
 *    submission's queue timeline value has been reached, averages each block's valid
 *    texels into the grid in raw nearness (reverse-Z: d, forward-Z: 1 - d; a far-clear
 *    texel carries no depth), and runs the vendored runtime estimator exactly like
 *    DxvkStereoAutoConv::processSlot / poll: p1..p99 robust range, normalised grid,
 *    u_lift_autoconv_find_subject with subject hysteresis, u_lift_autoconv_filter. The
 *    result is the plane's depth value dc in the buffer's own convention.
 *
 * 4. Plane. With the scene camera's depth mapping recorded by the option A view buffer
 *    patch (vkd3d_stereo_viewcb_depth_projection: d sits at w = b / (d - a)), the plane is
 *    w_c = b / (dc - a) (Unreal's infinite reverse-Z: near / dc). While the estimator
 *    delivers and the mapping is known, stereo->conv_live takes it; otherwise the fixed
 *    VKD3D_STEREO_CONV. */

#define AUTOCONV_GRID_W 64u
#define AUTOCONV_GRID_H 36u
#define AUTOCONV_CELLS (AUTOCONV_GRID_W * AUTOCONV_GRID_H)
/* Texels per side of the block read in each grid cell. */
#define AUTOCONV_BLOCK 4u
#define AUTOCONV_BLOCK_TEXELS (AUTOCONV_BLOCK * AUTOCONV_BLOCK)
#define AUTOCONV_RING 3u
/* Largest texel of the depth aspect copied to a buffer (D32 / D24 in 32 bits). */
#define AUTOCONV_SLOT_SIZE ((VkDeviceSize)AUTOCONV_CELLS * AUTOCONV_BLOCK_TEXELS * 4u)
#define AUTOCONV_TABLE_SIZE 16u
/* A table entry not drawn into for this many frames is dropped (and its reference released). */
#define AUTOCONV_MAX_IDLE_FRAMES 8u
/* No sample for this long: the estimator no longer delivers (DXVK: StereoAutoLossSeconds). */
#define AUTOCONV_STALE_NS (2000ull * 1000ull * 1000ull)

#define AUTOCONV_MODE_UNDETECTED 0u
#define AUTOCONV_MODE_REVERSE_Z 1u
#define AUTOCONV_MODE_FORWARD_Z 2u

enum autoconv_slot_state
{
    AUTOCONV_SLOT_FREE = 0,
    /* Taken by the present thread, commands being recorded / submitted. */
    AUTOCONV_SLOT_RECORDING,
    /* Submitted; done once timeline reaches value. */
    AUTOCONV_SLOT_SUBMITTED,
    /* The submission failed; the application thread frees it. */
    AUTOCONV_SLOT_FAILED,
};

struct autoconv_slot
{
    enum autoconv_slot_state state;
    /* Internal reference, released by the application thread once the GPU is done. */
    struct d3d12_resource *resource;
    VkFormat format;
    uint32_t mode;
    uint32_t width;
    uint32_t height;
    VkSemaphore timeline;
    uint64_t value;
};

struct autoconv_entry
{
    /* Internal reference, held while the entry is in the table. */
    struct d3d12_resource *resource;
    uint32_t draws;
    uint32_t greater;
    uint32_t less;
    bool clear_seen;
    float clear_value;
    uint32_t idle_frames;
};

struct vkd3d_stereo_autoconv
{
    pthread_mutex_t mutex;

    /* Frame table and pick: mutex. The pick holds its own internal reference. */
    struct autoconv_entry entries[AUTOCONV_TABLE_SIZE];
    uint32_t entry_count;
    struct d3d12_resource *pick;
    uint32_t pick_mode;
    uint32_t pick_draws;
    uint32_t pick_width;
    uint32_t pick_height;

    /* Ring: slot states, write_index, last_sample_ns, buffer creation under mutex. */
    struct autoconv_slot slots[AUTOCONV_RING];
    uint32_t write_index;
    uint32_t recording;
    uint64_t period_ns;
    uint64_t last_sample_ns;
    VkBuffer vk_buffer;
    struct vkd3d_device_memory_allocation memory;
    uint8_t *mapped;
    bool buffer_failed;
    /* Present thread only (the regions of the copy being recorded). */
    VkBufferImageCopy2 regions[AUTOCONV_CELLS];

    /* Application (Present) thread only. */
    uint32_t read_index;
    const struct d3d12_resource *challenger;
    uint32_t challenger_frames;
    bool logged_rejected;
    struct u_lift_autoconv_params params;
    struct u_lift_autoconv_filter_params filter_params;
    struct u_lift_autoconv_filter filter;
    struct u_lift_autoconv_estimate last_estimate;
    struct u_lift_autoconv_grid grid;
    float block_mean[AUTOCONV_CELLS];
    float block_max[AUTOCONV_CELLS];
    float sorted[AUTOCONV_CELLS];
    uint32_t mode;
    float range_min;
    float range_max;
    uint32_t depth_width;
    uint32_t depth_height;
    /* Centre-weighted p98 (near) / p2 (far) of the last grid's normalised nearness, for the
     * disparity ceiling (stereo_comfort.c). */
    float near_h;
    float far_h;
    /* Filter locked at the last Present, and the plane's raw nearness (q_c). */
    bool locked;
    float plane_nearness;
    /* Delivered state: usable = the estimator delivers a plane and conv_live took it. */
    bool usable;
    uint32_t locks;
    float dc;
    float proj_a;
    float proj_b;
};

static const char *autoconv_mode_name(uint32_t mode)
{
    switch (mode)
    {
        case AUTOCONV_MODE_REVERSE_Z:
            return "reverse-Z";
        case AUTOCONV_MODE_FORWARD_Z:
            return "forward-Z";
        default:
            return "undetected";
    }
}

/* Bytes per texel of the depth aspect in a buffer copy, 0 for a format not handled. */
static uint32_t autoconv_texel_size(VkFormat format)
{
    switch (format)
    {
        case VK_FORMAT_D16_UNORM:
        case VK_FORMAT_D16_UNORM_S8_UINT:
            return 2u;
        case VK_FORMAT_X8_D24_UNORM_PACK32:
        case VK_FORMAT_D24_UNORM_S8_UINT:
        case VK_FORMAT_D32_SFLOAT:
        case VK_FORMAT_D32_SFLOAT_S8_UINT:
            return 4u;
        default:
            return 0u;
    }
}

static float autoconv_decode(VkFormat format, const uint8_t *p)
{
    uint16_t u16;
    uint32_t u32;
    float f;

    switch (format)
    {
        case VK_FORMAT_D16_UNORM:
        case VK_FORMAT_D16_UNORM_S8_UINT:
            memcpy(&u16, p, sizeof(u16));
            return (float)u16 / 65535.0f;
        case VK_FORMAT_X8_D24_UNORM_PACK32:
        case VK_FORMAT_D24_UNORM_S8_UINT:
            /* 24 valid bits in the low bits, the top 8 undefined. */
            memcpy(&u32, p, sizeof(u32));
            return (float)(u32 & 0xffffffu) / 16777215.0f;
        case VK_FORMAT_D32_SFLOAT:
        case VK_FORMAT_D32_SFLOAT_S8_UINT:
        default:
            memcpy(&f, p, sizeof(f));
            return f;
    }
}

/* Whether a resource can be read back at all: single-sampled 2D depth in a handled format
 * whose images support transfer reads. */
static bool autoconv_resource_readable(const struct d3d12_resource *resource)
{
    const struct vkd3d_format *format = resource->format;

    return format && (format->vk_aspect_mask & VK_IMAGE_ASPECT_DEPTH_BIT) &&
            autoconv_texel_size(format->vk_format) &&
            (format->vk_format_features & VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT) &&
            resource->desc.SampleDesc.Count == 1 &&
            resource->desc.Width >= AUTOCONV_GRID_W * AUTOCONV_BLOCK &&
            resource->desc.Height >= AUTOCONV_GRID_H * AUTOCONV_BLOCK;
}

static uint32_t autoconv_env_uint(const char *name, uint32_t def)
{
    char env[32];

    if (vkd3d_get_env_var(name, env, sizeof(env)) && env[0])
        return (uint32_t)strtoul(env, NULL, 0);
    return def;
}

void vkd3d_stereo_autoconv_init(struct d3d12_device *device)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    struct vkd3d_stereo_autoconv *ac;
    uint32_t period_ms;

    stereo->conv_live = stereo->prev_conv = stereo->conv;

    if (!stereo->enabled || !autoconv_env_uint("VKD3D_STEREO_AUTOCONV", 1u))
        return;

    if (!(ac = vkd3d_calloc(1, sizeof(*ac))))
        return;

    pthread_mutex_init(&ac->mutex, NULL);
    period_ms = autoconv_env_uint("VKD3D_STEREO_AUTOCONV_PERIOD_MS", 125u);
    if (!period_ms)
        period_ms = 125u;
    ac->period_ns = (uint64_t)period_ms * 1000000ull;
    ac->recording = UINT32_MAX;

    /* The DXVK fork's option defaults (d3d11.stereoAutoConv*), which are the runtime's. */
    u_lift_autoconv_params_default(&ac->params);
    u_lift_autoconv_filter_params_default(&ac->filter_params);
    u_lift_autoconv_filter_reset(&ac->filter);
    ac->last_estimate.peak_h = -1.0f;

    stereo->autoconv = ac;
    INFO("Stereo: auto-convergence on (scene depth, every %u ms, %ux%u grid of %ux%u blocks, fixed plane %f).\n",
            period_ms, AUTOCONV_GRID_W, AUTOCONV_GRID_H, AUTOCONV_BLOCK, AUTOCONV_BLOCK, stereo->conv);
}

void vkd3d_stereo_autoconv_release_resources(struct d3d12_device *device)
{
    const struct vkd3d_vk_device_procs *vk_procs = &device->vk_procs;
    struct vkd3d_stereo_autoconv *ac = device->stereo.autoconv;
    VkSemaphoreWaitInfo wait_info;
    struct autoconv_slot *slot;
    unsigned int i;

    if (!ac)
        return;

    /* The swap chains are gone by now and with them every blit that read a picked image;
     * wait anyway (bounded) before a slot's resource can be destroyed under the GPU. */
    for (i = 0; i < AUTOCONV_RING; i++)
    {
        slot = &ac->slots[i];
        if (slot->state == AUTOCONV_SLOT_SUBMITTED)
        {
            memset(&wait_info, 0, sizeof(wait_info));
            wait_info.sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO;
            wait_info.semaphoreCount = 1;
            wait_info.pSemaphores = &slot->timeline;
            wait_info.pValues = &slot->value;
            VK_CALL(vkWaitSemaphores(device->vk_device, &wait_info, 1000000000ull));
        }
        if (slot->resource)
            d3d12_resource_decref(slot->resource);
        slot->resource = NULL;
        slot->state = AUTOCONV_SLOT_FREE;
    }

    for (i = 0; i < ac->entry_count; i++)
        d3d12_resource_decref(ac->entries[i].resource);
    ac->entry_count = 0;

    if (ac->pick)
        d3d12_resource_decref(ac->pick);
    ac->pick = NULL;
}

void vkd3d_stereo_autoconv_cleanup(struct d3d12_device *device)
{
    const struct vkd3d_vk_device_procs *vk_procs = &device->vk_procs;
    struct vkd3d_stereo_autoconv *ac = device->stereo.autoconv;

    if (!ac)
        return;

    vkd3d_stereo_autoconv_release_resources(device);

    if (ac->vk_buffer)
    {
        VK_CALL(vkDestroyBuffer(device->vk_device, ac->vk_buffer, NULL));
        vkd3d_free_device_memory(device, &ac->memory);
    }

    pthread_mutex_destroy(&ac->mutex);
    vkd3d_free(ac);
    device->stereo.autoconv = NULL;
}

/* Record time. */

static struct vkd3d_stereo_depth_note *vkd3d_stereo_depth_note_get(struct vkd3d_stereo_depth_notes *notes,
        struct d3d12_resource *resource)
{
    struct vkd3d_stereo_depth_note *note;
    uint32_t i;

    if (notes->last < notes->count && notes->notes[notes->last].resource == resource)
        return &notes->notes[notes->last];

    for (i = 0; i < notes->count; i++)
    {
        if (notes->notes[i].resource == resource)
        {
            notes->last = i;
            return &notes->notes[i];
        }
    }

    /* A list that draws into more depth buffers than this is not the scene pass. */
    if (notes->count >= VKD3D_STEREO_DEPTH_NOTE_COUNT)
        return NULL;

    note = &notes->notes[notes->count];
    memset(note, 0, sizeof(*note));
    note->resource = resource;
    d3d12_resource_incref(resource);
    notes->last = notes->count++;
    return note;
}

void vkd3d_stereo_depth_note_draw(struct vkd3d_stereo_depth_notes *notes, struct d3d12_resource *resource,
        VkCompareOp compare)
{
    struct vkd3d_stereo_depth_note *note;

    if (!(note = vkd3d_stereo_depth_note_get(notes, resource)))
        return;

    note->draws++;
    if (compare == VK_COMPARE_OP_GREATER || compare == VK_COMPARE_OP_GREATER_OR_EQUAL)
        note->greater++;
    else if (compare == VK_COMPARE_OP_LESS || compare == VK_COMPARE_OP_LESS_OR_EQUAL)
        note->less++;
}

void vkd3d_stereo_depth_note_clear(struct vkd3d_stereo_depth_notes *notes, struct d3d12_resource *resource,
        float depth)
{
    struct vkd3d_stereo_depth_note *note;

    if (!(note = vkd3d_stereo_depth_note_get(notes, resource)))
        return;

    note->clear_seen = true;
    note->clear_value = depth;
}

void vkd3d_stereo_depth_notes_release(struct vkd3d_stereo_depth_notes *notes)
{
    uint32_t i;

    for (i = 0; i < notes->count; i++)
        d3d12_resource_decref(notes->notes[i].resource);
    notes->count = 0;
    notes->last = 0;
}

void vkd3d_stereo_depth_notes_flush(struct d3d12_device *device, struct vkd3d_stereo_depth_notes *notes)
{
    struct d3d12_resource *release[VKD3D_STEREO_DEPTH_NOTE_COUNT];
    struct vkd3d_stereo_autoconv *ac = device->stereo.autoconv;
    struct vkd3d_stereo_depth_note *note;
    struct autoconv_entry *entry;
    uint32_t i, j, release_count = 0;

    if (!notes->count)
        return;

    if (!ac)
    {
        vkd3d_stereo_depth_notes_release(notes);
        return;
    }

    pthread_mutex_lock(&ac->mutex);
    for (i = 0; i < notes->count; i++)
    {
        note = &notes->notes[i];

        for (j = 0, entry = NULL; j < ac->entry_count; j++)
        {
            if (ac->entries[j].resource == note->resource)
            {
                entry = &ac->entries[j];
                break;
            }
        }

        if (entry)
        {
            /* The table already holds a reference. */
            release[release_count++] = note->resource;
        }
        else if (ac->entry_count < AUTOCONV_TABLE_SIZE)
        {
            /* The note's reference moves into the table. */
            entry = &ac->entries[ac->entry_count++];
            memset(entry, 0, sizeof(*entry));
            entry->resource = note->resource;
        }
        else
        {
            release[release_count++] = note->resource;
            continue;
        }

        entry->draws += note->draws;
        entry->greater += note->greater;
        entry->less += note->less;
        if (note->clear_seen)
        {
            entry->clear_seen = true;
            entry->clear_value = note->clear_value;
        }
    }
    pthread_mutex_unlock(&ac->mutex);

    notes->count = 0;
    notes->last = 0;

    for (i = 0; i < release_count; i++)
        d3d12_resource_decref(release[i]);
}

/* Present: frame close and pick. Called with ac->mutex held; appends the references to drop
 * once it is released. */
static void autoconv_close_frame(struct d3d12_device *device, struct vkd3d_stereo_autoconv *ac,
        uint32_t ref_w, struct d3d12_resource **release, uint32_t *release_count)
{
    int32_t best = -1, last = -1, pick, rejected = -1;
    const struct autoconv_entry *e, *b;
    struct d3d12_resource *resource;
    uint32_t i, mode, min_width;
    bool beaten, qualifies;
    uint64_t pixels_e, pixels_b;

    min_width = ref_w / 2u;

    for (i = 0; i < ac->entry_count; i++)
    {
        e = &ac->entries[i];
        if (e->resource == ac->pick)
            last = (int32_t)i;

        qualifies = e->draws >= 4u && e->resource->desc.Width >= min_width;
        if (qualifies && !autoconv_resource_readable(e->resource))
        {
            if (rejected < 0 || e->draws > ac->entries[rejected].draws)
                rejected = (int32_t)i;
            continue;
        }
        if (!qualifies)
            continue;

        if (best >= 0)
        {
            b = &ac->entries[best];
            pixels_e = (uint64_t)e->resource->desc.Width * e->resource->desc.Height;
            pixels_b = (uint64_t)b->resource->desc.Width * b->resource->desc.Height;
            if (e->draws < b->draws || (e->draws == b->draws && pixels_e <= pixels_b))
                continue;
        }
        best = (int32_t)i;
    }

    /* Said once: the busiest depth buffer cannot be read back (format, MSAA, size). */
    if (rejected >= 0 && !ac->logged_rejected && (best < 0 || ac->entries[rejected].draws > ac->entries[best].draws))
    {
        e = &ac->entries[rejected];
        INFO("Stereo: auto-convergence cannot read depth %ux%u (format %d, %u samples, %u draws); skipped.\n",
                (unsigned int)e->resource->desc.Width, e->resource->desc.Height,
                e->resource->format ? (int)e->resource->format->vk_format : 0,
                e->resource->desc.SampleDesc.Count, e->draws);
        ac->logged_rejected = true;
    }

    /* Stickiness: keep last frame's pick while it still qualifies unless the candidate beats
     * it 2x for 3 consecutive frames (a depth prepass and the main pass alias the same scene).
     * A pick not drawn into this frame gives way at once. */
    pick = best;
    if (last >= 0 && best >= 0 && best != last && ac->entries[last].draws >= 4u &&
            ac->entries[last].resource->desc.Width >= min_width)
    {
        beaten = ac->entries[best].draws >= 2u * ac->entries[last].draws;
        if (beaten)
        {
            if (ac->challenger == ac->entries[best].resource)
            {
                ac->challenger_frames++;
            }
            else
            {
                ac->challenger = ac->entries[best].resource;
                ac->challenger_frames = 1;
            }
        }
        else
        {
            ac->challenger = NULL;
            ac->challenger_frames = 0;
        }

        if (!beaten || ac->challenger_frames < 3u)
            pick = last;
    }

    if (pick == best)
    {
        ac->challenger = NULL;
        ac->challenger_frames = 0;
    }

    if (pick >= 0)
    {
        e = &ac->entries[pick];

        /* Z convention: the majority compare op and the clear value have to agree. */
        mode = AUTOCONV_MODE_UNDETECTED;
        if (e->clear_seen)
        {
            if (e->greater > e->less && e->clear_value == 0.0f)
                mode = AUTOCONV_MODE_REVERSE_Z;
            else if (e->less > e->greater && e->clear_value == 1.0f)
                mode = AUTOCONV_MODE_FORWARD_Z;
        }

        if (e->resource != ac->pick)
        {
            if (ac->pick)
                release[(*release_count)++] = ac->pick;
            d3d12_resource_incref(e->resource);
            ac->pick = e->resource;
        }
        ac->pick_mode = mode;
        ac->pick_draws = e->draws;
        ac->pick_width = (uint32_t)e->resource->desc.Width;
        ac->pick_height = e->resource->desc.Height;
    }
    else if (ac->pick)
    {
        release[(*release_count)++] = ac->pick;
        ac->pick = NULL;
        ac->pick_mode = AUTOCONV_MODE_UNDETECTED;
        ac->pick_draws = 0;
    }

    /* New frame: reset the counters, keep the clear evidence, evict idle entries. */
    for (i = 0; i < ac->entry_count; )
    {
        struct autoconv_entry *entry = &ac->entries[i];

        entry->idle_frames = entry->draws ? 0u : entry->idle_frames + 1u;
        entry->draws = 0;
        entry->greater = 0;
        entry->less = 0;

        if (entry->idle_frames > AUTOCONV_MAX_IDLE_FRAMES)
        {
            resource = entry->resource;
            release[(*release_count)++] = resource;
            *entry = ac->entries[--ac->entry_count];
            continue;
        }
        i++;
    }
}

static int autoconv_compare_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;

    return x < y ? -1 : x > y ? 1 : 0;
}

static void autoconv_reset_estimator(struct vkd3d_stereo_autoconv *ac)
{
    u_lift_autoconv_filter_reset(&ac->filter);
    memset(&ac->last_estimate, 0, sizeof(ac->last_estimate));
    ac->last_estimate.peak_h = -1.0f;
    ac->range_min = 0.0f;
    ac->range_max = 0.0f;
    ac->near_h = 0.0f;
    ac->far_h = 0.0f;
}

/* DxvkStereoAutoConv::processSlot, on the blocks read back into one slot. */
static void autoconv_process_slot(struct vkd3d_stereo_autoconv *ac, const struct autoconv_slot *slot,
        const uint8_t *data, uint64_t now_ns)
{
    struct u_lift_autoconv_estimate estimate;
    struct u_lift_autoconv_params params;
    double counts[U_LIFT_AUTOCONV_BINS], wsum;
    uint32_t texel_size, i, t, count, n, i_lo, i_hi;
    float d, q, sum, peak, qmin, qmax, range, inv;
    bool have_grid = false;

    if (slot->mode != ac->mode)
    {
        /* A convention change invalidates every normalised value so far. */
        autoconv_reset_estimator(ac);
        ac->mode = slot->mode;
    }

    ac->depth_width = slot->width;
    ac->depth_height = slot->height;
    texel_size = autoconv_texel_size(slot->format);

    /* Block reduction (the DXVK fork's compute shader): nearness = d (reverse-Z) or 1 - d
     * (forward-Z); a far-clear texel (nearness <= 0) carries no scene depth. */
    for (i = 0, n = 0; i < AUTOCONV_CELLS; i++)
    {
        sum = 0.0f;
        peak = 0.0f;
        count = 0;
        for (t = 0; t < AUTOCONV_BLOCK_TEXELS; t++)
        {
            d = autoconv_decode(slot->format, data + ((size_t)i * AUTOCONV_BLOCK_TEXELS + t) * texel_size);
            q = slot->mode == AUTOCONV_MODE_REVERSE_Z ? d : 1.0f - d;
            if (q > 0.0f && q <= 1.0f)
            {
                sum += q;
                if (q > peak)
                    peak = q;
                count++;
            }
        }

        ac->block_max[i] = peak;
        ac->block_mean[i] = count ? sum / (float)count : NAN;
        if (count && peak > 0.0f && isfinite(ac->block_mean[i]))
            ac->sorted[n++] = ac->block_mean[i];
        else
            ac->block_mean[i] = NAN;
    }

    memset(&estimate, 0, sizeof(estimate));

    /* Robust range of the block means: p1 .. p99, so a single stray block cannot stretch
     * the normalisation. */
    if (n >= 2u)
    {
        qsort(ac->sorted, n, sizeof(*ac->sorted), autoconv_compare_float);
        i_lo = (uint32_t)floor(0.01 * (double)(n - 1u));
        i_hi = (uint32_t)ceil(0.99 * (double)(n - 1u));
        qmin = ac->sorted[i_lo];
        qmax = ac->sorted[i_hi];
        range = qmax - qmin;

        /* A flat frame (loading screen, a single plane) has no depth to pick. */
        if (range > 1e-6f * max(fabsf(qmax), 1.0f))
        {
            ac->range_min = qmin;
            ac->range_max = qmax;
            ac->grid.w = AUTOCONV_GRID_W;
            ac->grid.h = AUTOCONV_GRID_H;
            inv = 1.0f / range;

            for (i = 0; i < AUTOCONV_CELLS; i++)
            {
                if (isfinite(ac->block_mean[i]))
                {
                    q = (ac->block_mean[i] - qmin) * inv;
                    ac->grid.v[i] = q < 0.0f ? 0.0f : q > 1.0f ? 1.0f : q;
                }
                else
                {
                    ac->grid.v[i] = NAN;
                }
            }
            have_grid = true;
        }
    }

    if (have_grid)
    {
        /* Subject hysteresis: keep following the clump we follow. */
        params = ac->params;
        params.prefer_h = ac->last_estimate.valid ? ac->last_estimate.peak_h : -1.0f;
        u_lift_autoconv_find_subject(&ac->grid, NULL, &params, &estimate);

        /* Centre-weighted p2 / p98 of nearness for the disparity ceiling. */
        wsum = 0.0;
        if (u_lift_autoconv_grid_histogram(&ac->grid, NULL, &ac->params, counts, &wsum))
        {
            ac->far_h = u_lift_autoconv_weighted_quantile(counts, wsum, 0.02);
            ac->near_h = u_lift_autoconv_weighted_quantile(counts, wsum, 0.98);
        }
    }

    if (estimate.valid)
        ac->last_estimate = estimate;

    /* An invalid estimate holds the target; the measurement is still counted. */
    u_lift_autoconv_filter_measure(&ac->filter, &ac->filter_params, &estimate, now_ns);
}

/* Consumes every completed slot, oldest first, never waiting. */
static void autoconv_poll_ring(struct d3d12_device *device, struct vkd3d_stereo_autoconv *ac, uint64_t now_ns)
{
    const struct vkd3d_vk_device_procs *vk_procs = &device->vk_procs;
    struct d3d12_resource *resource;
    enum autoconv_slot_state state;
    struct autoconv_slot *slot;
    uint64_t value;
    unsigned int i;
    VkResult vr;

    for (i = 0; i < AUTOCONV_RING; i++)
    {
        slot = &ac->slots[ac->read_index];

        pthread_mutex_lock(&ac->mutex);
        state = slot->state;
        pthread_mutex_unlock(&ac->mutex);

        if (state == AUTOCONV_SLOT_SUBMITTED)
        {
            /* Only this thread moves a slot out of SUBMITTED, so it is read without the lock. */
            vr = VK_CALL(vkGetSemaphoreCounterValue(device->vk_device, slot->timeline, &value));
            if (vr != VK_SUCCESS || value < slot->value)
                break;

            autoconv_process_slot(ac, slot, ac->mapped + ac->read_index * AUTOCONV_SLOT_SIZE, now_ns);
        }
        else if (state != AUTOCONV_SLOT_FAILED)
        {
            break;
        }

        pthread_mutex_lock(&ac->mutex);
        resource = slot->resource;
        slot->resource = NULL;
        slot->state = AUTOCONV_SLOT_FREE;
        pthread_mutex_unlock(&ac->mutex);

        if (resource)
            d3d12_resource_decref(resource);
        ac->read_index = (ac->read_index + 1u) % AUTOCONV_RING;
    }
}

void vkd3d_stereo_autoconv_present(struct d3d12_device *device)
{
    struct d3d12_resource *release[AUTOCONV_TABLE_SIZE + 1];
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    struct vkd3d_stereo_autoconv *ac = stereo->autoconv;
    uint32_t i, release_count = 0, ref_w;
    float convergence, plane, c, w_c, a, b;
    uint64_t now_ns, last_sample_ns;
    bool locked, stale, usable;

    if (!ac)
        return;

    now_ns = vkd3d_get_current_time_ns();

    rwlock_lock_read(&stereo->twin_lock);
    ref_w = stereo->ref_w;
    rwlock_unlock_read(&stereo->twin_lock);

    pthread_mutex_lock(&ac->mutex);
    autoconv_close_frame(device, ac, ref_w, release, &release_count);
    last_sample_ns = ac->last_sample_ns;
    pthread_mutex_unlock(&ac->mutex);

    for (i = 0; i < release_count; i++)
        d3d12_resource_decref(release[i]);

    autoconv_poll_ring(device, ac, now_ns);

    /* Advance the follower every Present, whether or not a sample landed. */
    convergence = 0.0f;
    locked = u_lift_autoconv_filter_step(&ac->filter, &ac->filter_params, now_ns, &convergence);
    stale = !last_sample_ns || now_ns - last_sample_ns > AUTOCONV_STALE_NS;

    /* convergence = 1 - h: the plane sits at h = 1 - c of the frame's normalised range,
     * dc = qmin + (1 - c)(qmax - qmin) in reverse-Z nearness, 1 - that for forward-Z. */
    c = convergence < 0.0f ? 0.0f : convergence > 1.0f ? 1.0f : convergence;
    plane = ac->range_min + (1.0f - c) * (ac->range_max - ac->range_min);
    ac->dc = ac->mode == AUTOCONV_MODE_FORWARD_Z ? 1.0f - plane : plane;
    ac->locked = locked;
    ac->plane_nearness = plane;

    usable = locked && !stale && ac->mode != AUTOCONV_MODE_UNDETECTED && isfinite(ac->dc);

    /* dc -> w: the scene camera's depth mapping, w = b / (d - a). */
    w_c = 0.0f;
    if (usable && vkd3d_stereo_viewcb_depth_projection(&a, &b))
    {
        ac->proj_a = a;
        ac->proj_b = b;
        w_c = b / (ac->dc - a);
    }
    else
    {
        usable = false;
    }

    if (!(w_c > 0.0f) || !isfinite(w_c))
        usable = false;

    if (usable && !ac->usable)
    {
        INFO("Stereo: auto-convergence %s: dc %f (%s), depth mapping a %f b %f, conv %f (fixed %f), "
                "depth %ux%u (%u draws), h %f conf %f range %f..%f.\n",
                ac->locks ? "lock" : "first lock", ac->dc, autoconv_mode_name(ac->mode), ac->proj_a, ac->proj_b,
                w_c, stereo->conv, ac->depth_width, ac->depth_height, ac->pick_draws,
                1.0f - c, ac->filter.conf, ac->range_min, ac->range_max);
        ac->locks++;
    }
    else if (!usable && ac->usable)
    {
        INFO("Stereo: auto-convergence lost (%s), conv back to fixed %f.\n",
                stale ? "no recent depth sample" : !locked ? "filter not locked" :
                ac->mode == AUTOCONV_MODE_UNDETECTED ? "Z convention undetected" : "no camera depth mapping",
                stereo->conv);
    }

    ac->usable = usable;
    stereo->conv_live = usable ? w_c : stereo->conv;
}

bool vkd3d_stereo_autoconv_spread_inputs(struct d3d12_device *device, float *q_near, float *q_far,
        float *q_plane, uint32_t *cuts)
{
    struct vkd3d_stereo_autoconv *ac = device->stereo.autoconv;

    *cuts = ac ? ac->filter.cuts : 0u;
    if (!ac || !ac->locked || !ac->filter.measurements)
        return false;

    *q_near = ac->range_min + ac->near_h * (ac->range_max - ac->range_min);
    *q_far = ac->range_min + ac->far_h * (ac->range_max - ac->range_min);
    *q_plane = ac->plane_nearness;
    return true;
}

bool vkd3d_stereo_autoconv_record(struct d3d12_device *device, VkCommandBuffer vk_cmd)
{
    const struct vkd3d_vk_device_procs *vk_procs = &device->vk_procs;
    struct vkd3d_stereo_autoconv *ac = device->stereo.autoconv;
    uint32_t index, texel_size, gx, gy, x0, x1, y0, y1, bx, by, i;
    VkImageMemoryBarrier2 image_barrier;
    VkBufferMemoryBarrier2 buffer_barrier;
    VkCopyImageToBufferInfo2 copy_info;
    struct d3d12_resource *resource;
    VkDependencyInfo dep_info;
    VkImageLayout layout;
    struct autoconv_slot *slot;
    VkBufferImageCopy2 *region;
    VkDeviceSize offset;
    uint64_t now_ns;
    void *mapped;

    if (!ac)
        return false;

    now_ns = vkd3d_get_current_time_ns();

    pthread_mutex_lock(&ac->mutex);

    if (!ac->pick || ac->pick_mode == AUTOCONV_MODE_UNDETECTED || ac->buffer_failed ||
            (ac->last_sample_ns && now_ns - ac->last_sample_ns < ac->period_ns))
    {
        pthread_mutex_unlock(&ac->mutex);
        return false;
    }

    /* Never stall: the GPU (or the Present side) has not retired this slot yet. */
    slot = &ac->slots[ac->write_index];
    resource = ac->pick;
    if (slot->state != AUTOCONV_SLOT_FREE ||
            vkd3d_atomic_uint32_load_explicit(&resource->initial_layout_transition, vkd3d_memory_order_relaxed))
    {
        pthread_mutex_unlock(&ac->mutex);
        return false;
    }

    if (!ac->vk_buffer)
    {
        if (FAILED(vkd3d_create_buffer_explicit_usage(device, VK_BUFFER_USAGE_2_TRANSFER_DST_BIT_KHR,
                AUTOCONV_RING * AUTOCONV_SLOT_SIZE, "stereo-autoconv-readback", &ac->vk_buffer)) ||
                (FAILED(vkd3d_allocate_internal_buffer_memory(device, ac->vk_buffer,
                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                        VK_MEMORY_PROPERTY_HOST_CACHED_BIT, 0, &ac->memory)) &&
                FAILED(vkd3d_allocate_internal_buffer_memory(device, ac->vk_buffer,
                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, 0, &ac->memory))) ||
                VK_CALL(vkMapMemory(device->vk_device, ac->memory.vk_memory, 0, VK_WHOLE_SIZE, 0, &mapped)) != VK_SUCCESS)
        {
            ERR("Stereo: auto-convergence cannot allocate its readback buffer; conv stays fixed.\n");
            ac->buffer_failed = true;
            pthread_mutex_unlock(&ac->mutex);
            return false;
        }
        ac->mapped = mapped;
    }

    index = ac->write_index;
    d3d12_resource_incref(resource);
    slot->resource = resource;
    slot->format = resource->format->vk_format;
    slot->mode = ac->pick_mode;
    slot->width = (uint32_t)resource->desc.Width;
    slot->height = resource->desc.Height;
    slot->state = AUTOCONV_SLOT_RECORDING;
    ac->recording = index;
    ac->write_index = (ac->write_index + 1u) % AUTOCONV_RING;
    ac->last_sample_ns = now_ns;

    pthread_mutex_unlock(&ac->mutex);

    /* One 4x4 block centred in each grid cell; the copy packs them tightly, block after block. */
    texel_size = autoconv_texel_size(slot->format);
    offset = index * AUTOCONV_SLOT_SIZE;
    for (gy = 0, i = 0; gy < AUTOCONV_GRID_H; gy++)
    {
        y0 = gy * slot->height / AUTOCONV_GRID_H;
        y1 = (gy + 1u) * slot->height / AUTOCONV_GRID_H;
        by = (y0 + y1) / 2u;
        by = by >= AUTOCONV_BLOCK / 2u ? by - AUTOCONV_BLOCK / 2u : 0u;
        by = min(by, slot->height - AUTOCONV_BLOCK);

        for (gx = 0; gx < AUTOCONV_GRID_W; gx++, i++)
        {
            x0 = gx * slot->width / AUTOCONV_GRID_W;
            x1 = (gx + 1u) * slot->width / AUTOCONV_GRID_W;
            bx = (x0 + x1) / 2u;
            bx = bx >= AUTOCONV_BLOCK / 2u ? bx - AUTOCONV_BLOCK / 2u : 0u;
            bx = min(bx, slot->width - AUTOCONV_BLOCK);

            region = &ac->regions[i];
            memset(region, 0, sizeof(*region));
            region->sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
            region->bufferOffset = offset + (VkDeviceSize)i * AUTOCONV_BLOCK_TEXELS * texel_size;
            region->imageSubresource.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
            region->imageSubresource.layerCount = 1;
            region->imageOffset.x = (int32_t)bx;
            region->imageOffset.y = (int32_t)by;
            region->imageExtent.width = AUTOCONV_BLOCK;
            region->imageExtent.height = AUTOCONV_BLOCK;
            region->imageExtent.depth = 1;
        }
    }

    /* The application's work on this queue was submitted before this command buffer; between
     * command lists the image rests in its common layout. A GENERAL image is read in place, any
     * other goes to TRANSFER_SRC and back. The whole subresource (every aspect) transitions. */
    layout = resource->common_layout == VK_IMAGE_LAYOUT_GENERAL ?
            VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

    memset(&image_barrier, 0, sizeof(image_barrier));
    image_barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
    image_barrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    image_barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
    image_barrier.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    image_barrier.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
    image_barrier.oldLayout = resource->common_layout;
    image_barrier.newLayout = layout;
    image_barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    image_barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    image_barrier.image = resource->res.vk_image;
    image_barrier.subresourceRange.aspectMask = resource->format->vk_aspect_mask;
    image_barrier.subresourceRange.levelCount = 1;
    image_barrier.subresourceRange.layerCount = 1;

    /* The slot was last read by the host (WAR against the previous use of the slot). */
    memset(&buffer_barrier, 0, sizeof(buffer_barrier));
    buffer_barrier.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2;
    buffer_barrier.srcStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    buffer_barrier.srcAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    buffer_barrier.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    buffer_barrier.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    buffer_barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    buffer_barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    buffer_barrier.buffer = ac->vk_buffer;
    buffer_barrier.offset = offset;
    buffer_barrier.size = AUTOCONV_SLOT_SIZE;

    memset(&dep_info, 0, sizeof(dep_info));
    dep_info.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep_info.imageMemoryBarrierCount = 1;
    dep_info.pImageMemoryBarriers = &image_barrier;
    dep_info.bufferMemoryBarrierCount = 1;
    dep_info.pBufferMemoryBarriers = &buffer_barrier;
    VK_CALL(vkCmdPipelineBarrier2(vk_cmd, &dep_info));

    memset(&copy_info, 0, sizeof(copy_info));
    copy_info.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_TO_BUFFER_INFO_2;
    copy_info.srcImage = resource->res.vk_image;
    copy_info.srcImageLayout = layout;
    copy_info.dstBuffer = ac->vk_buffer;
    copy_info.regionCount = AUTOCONV_CELLS;
    copy_info.pRegions = ac->regions;
    VK_CALL(vkCmdCopyImageToBuffer2(vk_cmd, &copy_info));

    /* Back to the common layout for whatever the application records next; the copy's writes
     * made visible to the host. */
    image_barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    image_barrier.srcAccessMask = VK_ACCESS_2_NONE;
    image_barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    image_barrier.dstAccessMask = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
    image_barrier.oldLayout = layout;
    image_barrier.newLayout = resource->common_layout;

    buffer_barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    buffer_barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    buffer_barrier.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    buffer_barrier.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;

    VK_CALL(vkCmdPipelineBarrier2(vk_cmd, &dep_info));
    return true;
}

void vkd3d_stereo_autoconv_submitted(struct d3d12_device *device, bool success,
        VkSemaphore timeline, uint64_t value)
{
    struct vkd3d_stereo_autoconv *ac = device->stereo.autoconv;
    struct autoconv_slot *slot;

    if (!ac)
        return;

    pthread_mutex_lock(&ac->mutex);
    if (ac->recording < AUTOCONV_RING)
    {
        slot = &ac->slots[ac->recording];
        slot->timeline = timeline;
        slot->value = value;
        slot->state = success ? AUTOCONV_SLOT_SUBMITTED : AUTOCONV_SLOT_FAILED;
        ac->recording = UINT32_MAX;
    }
    pthread_mutex_unlock(&ac->mutex);
}

void vkd3d_stereo_autoconv_describe(struct d3d12_device *device, char *buf, size_t size)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    struct vkd3d_stereo_autoconv *ac = stereo->autoconv;
    uint32_t mode, draws, width, height;
    bool pick;

    if (!size)
        return;

    if (!ac)
    {
        snprintf(buf, size, " | conv %f (fixed)", stereo->conv_live);
        return;
    }

    pthread_mutex_lock(&ac->mutex);
    pick = !!ac->pick;
    mode = ac->pick_mode;
    draws = ac->pick_draws;
    width = ac->pick_width;
    height = ac->pick_height;
    pthread_mutex_unlock(&ac->mutex);

    if (pick)
        snprintf(buf, size, " | conv %f (%s), dc %f, depth %ux%u %s %u draws, measurements %u held %u cuts %u",
                stereo->conv_live, ac->usable ? "auto" : "fixed", ac->dc, width, height,
                autoconv_mode_name(mode), draws, ac->filter.measurements, ac->filter.held, ac->filter.cuts);
    else
        snprintf(buf, size, " | conv %f (%s), no scene depth", stereo->conv_live, ac->usable ? "auto" : "fixed");
}
