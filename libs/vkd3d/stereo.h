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

#ifndef __VKD3D_STEREO_H
#define __VKD3D_STEREO_H

/* Stereo mode (M4, T1): resource twins.
 *
 * This header is included from vkd3d_private.h right after
 * struct vkd3d_memory_allocation, so it may embed that struct by value.
 * Everything here is inert unless device->stereo.enabled.
 *
 * A "stereo" resource is a screen-shaped RT/DS/UAV Texture2D tagged with
 * VKD3D_RESOURCE_STEREO at creation. Eye 0 is the application's VkImage
 * (resource->res.vk_image); eye 1 is a second VkImage of identical shape,
 * the twin, allocated in vkd3d-owned memory (never in an app heap, so it
 * never aliases anything). Every layout transition recorded on the eye-0
 * image is mirrored on the twin, so both are always in the same layout. */

struct d3d12_device;
struct d3d12_resource;
struct d3d12_command_list;
struct vkd3d_stereo_autoconv;

enum vkd3d_stereo_output
{
    VKD3D_STEREO_OUTPUT_SBS = 0,
    VKD3D_STEREO_OUTPUT_LEFT,
    VKD3D_STEREO_OUTPUT_RIGHT,
};

/* VKD3D_STEREO_DISPATCH_REPLAY=uav|all|none: which compute dispatches run once per eye
 * (d3d12_command_list_stereo_classify_dispatch() in command.c). */
enum vkd3d_stereo_dispatch_replay
{
    /* Default: only a dispatch that can write a stereo-twinned texture through a UAV in one
     * of its bound descriptor tables (stereo_heap.c UAV bitmap). Everything else runs once:
     * buffers are never twinned, and a dispatch that only reads stereo textures while writing
     * mono outputs cannot be made per-eye anyway and must not double-step its state. */
    VKD3D_STEREO_DISPATCH_REPLAY_UAV = 0,
    /* M4a behaviour: every dispatch that can reach a shadowed CBV_SRV_UAV heap. */
    VKD3D_STEREO_DISPATCH_REPLAY_ALL,
    /* Never replay a dispatch; bring-up only. */
    VKD3D_STEREO_DISPATCH_REPLAY_NONE,
};

struct vkd3d_stereo_twin
{
    /* VK_NULL_HANDLE when the resource is not stereo. */
    VkImage image;
    /* Private memory backing the twin. Freed with the resource. */
    struct vkd3d_memory_allocation mem;
};

struct vkd3d_stereo_twin_map_entry
{
    VkImage image;
    VkImage twin;
};

/* Depth-driven auto-convergence (stereo_autoconv.c): what one command list saw of the
 * stereo-tagged depth buffers it drew into. Kept per list so a draw costs no lock; merged
 * into the device's per-frame table at Close. Each entry holds an internal reference on
 * its resource (d3d12_resource_incref) until it is merged or released. */
#define VKD3D_STEREO_DEPTH_NOTE_COUNT 8

struct vkd3d_stereo_depth_note
{
    struct d3d12_resource *resource;
    /* Depth-tested draws, and of those the ones comparing GREATER(_EQUAL) / LESS(_EQUAL). */
    uint32_t draws;
    uint32_t greater;
    uint32_t less;
    /* The last depth clear value recorded on it (ClearDepthStencilView or a render pass CLEAR). */
    bool clear_seen;
    float clear_value;
};

struct vkd3d_stereo_depth_notes
{
    struct vkd3d_stereo_depth_note notes[VKD3D_STEREO_DEPTH_NOTE_COUNT];
    uint32_t count;
    /* The entry the previous note hit: consecutive draws almost always share their DSV. */
    uint32_t last;
};

/* Disparity ceiling (stereo_comfort.c, port of the DXVK fork's DxvkStereoCeiling): scales the
 * tracked separation down so the scene's between-eye disparity spread stays inside a budget.
 * Spreads and budgets are fractions of the image width; a budget of 0 is off. */
struct vkd3d_stereo_ceiling
{
    float budget_total;
    float budget_behind;
    float budget_front;
    float tau;
    float tau_cut;
    bool engaged;
    bool transition;
    float scale;
    float velocity;
    float target;
    bool fast;
    float fast_elapsed;
    bool have_cuts;
    uint32_t last_cuts;
    /* Spread seen by the last update. */
    float spread_front;
    float spread_behind;
    float spread_total;
};

/* VKD3D_STEREO_STATS=N: per-frame averages logged every N presents. */
enum vkd3d_stereo_stat
{
    VKD3D_STEREO_STAT_DRAWS = 0,
    VKD3D_STEREO_STAT_DRAWS_STEREO_TARGET,
    VKD3D_STEREO_STAT_REPLAY_GEOMETRY,
    VKD3D_STEREO_STAT_REPLAY_SCREEN,
    VKD3D_STEREO_STAT_DISPATCHES,
    VKD3D_STEREO_STAT_REPLAY_DISPATCH,
    VKD3D_STEREO_STAT_RENDER_PASSES,
    VKD3D_STEREO_STAT_BARRIERS,
    VKD3D_STEREO_STAT_COUNT
};

struct vkd3d_stereo_device_state
{
    /* VKD3D_STEREO_STATS (0 = off), counters and presents since the last log line.
     * Parsed whether or not stereo is enabled, so a 2D run can be compared. */
    uint32_t stats_interval;
    uint32_t stats_frames;
    uint32_t stats[VKD3D_STEREO_STAT_COUNT];

    /* VKD3D_SBS_UI_SPLIT=1, independent of VKD3D_STEREO: for a game that draws its own
     * side-by-side eye pair into the back buffer. A back buffer draw whose viewport crosses
     * the centre line is 2D content drawn once over both eyes (menus, HUD): it is drawn once
     * per half instead, squeezed to the half (d3d12_command_list_sbs_ui_draw() in command.c). */
    bool sbs_ui_split;
    /* VKD3D_SBS_UI_SHIFT: offset between the two copies in back buffer pixels,
     * 0 = at the screen plane, positive = behind it. */
    float sbs_ui_shift;
    /* The bridge host's verdict on the frame (the presenter block of the eyes page, flag
     * DXR_BRIDGE_HINT_WHOLE_FRAME_2D): the game is drawing ONE picture across the whole back
     * buffer (a main menu, a logo, a film), not a pair, and the host shows it whole. 2D content
     * is then left as the game drew it. Refreshed once per Present; false without a host. */
    bool sbs_ui_whole;
    void *sbs_ui_view;
    void *sbs_ui_mapping;
    uint32_t sbs_ui_presents;

    /* VKD3D_STEREO=1 or VKD3D_CONFIG=stereo. */
    bool enabled;
    /* VKD3D_STEREO_SEP: clip-space eye separation, sep_eye = (eye ? +1 : -1) * sep. */
    float sep;
    /* The shifts the next recorded draws use: x per eye, y for both (vertical look-around).
     * -sep / +sep / 0 until the bridge's eyes page delivers a tracked viewer, then the
     * viewer's eyes over the window on the panel, times gain. Written once per Present,
     * read at record time; a draw recorded during the update may mix two frames' values. */
    float sep_l;
    float sep_r;
    float sep_y;
    /* The shifts the previous frame's draws used: the view buffers' previous-frame matrices
     * (motion vectors, temporal AA) are sheared with these, or a moving viewer reads as scene
     * motion and the temporal history smears (shadows trailing the head). */
    float prev_sep_l;
    float prev_sep_r;
    float prev_sep_y;
    /* VKD3D_STEREO_GAIN (default 0.3): tracked shift = eye offset in window half-widths times this. */
    float gain;
    /* The last used page sample before any gain: eye offsets over the window in half-widths
     * (x per eye) and half-heights (y), the window half-width in metres. sep_* are derived
     * from these once per Present (stereo_comfort.c): raw * gain * ceiling scale. */
    bool raw_valid;
    float raw_sep_l;
    float raw_sep_r;
    float raw_sep_y;
    float raw_half_w;
    /* Comfort zone (stereo_comfort.c). VKD3D_STEREO_COMFORT=percival|shibata|<diopters>|off
     * (comfort_zone: enum u_stereo_comfort_zone, 0 = off), VKD3D_STEREO_COMFORT_DEPTH (user scale,
     * (0, 1]). viewer_m: the eyes' mean |z|, low-passed (0.5 s). gain_applied: min(gain, zone cap). */
    uint32_t comfort_zone;
    float comfort_custom;
    float comfort_depth;
    bool viewer_valid;
    float viewer_m;
    uint64_t viewer_ns;
    float gain_applied;
    float comfort_cap;
    float comfort_budget_front;
    float comfort_budget_behind;
    bool comfort_logged;
    float comfort_logged_gain;
    float comfort_logged_viewer;
    /* VKD3D_STEREO_CEILING=0 turns the disparity ceiling off. ceiling_ns: the last update. */
    bool ceiling_enabled;
    struct vkd3d_stereo_ceiling ceiling;
    uint64_t ceiling_ns;
    /* VKD3D_STEREO_VERTICAL=0 keeps sep_y at 0. */
    bool vertical;
    /* DXR_BRIDGE_EYES_NAME: the bridge layer's eyes page, opened as Z:\dev\shm\<name> (Wine).
     * Native Windows with DXR_BRIDGE=1: the layer's named mapping Local\<name>, eyes_local set. */
    char eyes_name[128];
    bool eyes_local;
    void *eyes_view;
    void *eyes_file;
    void *eyes_mapping;
    uint32_t eyes_presents;
    uint32_t eyes_seq;
    bool eyes_logged_open;
    bool eyes_logged_params;
    bool eyes_warned_coincident;
    /* Page samples since the last stats line, by outcome (VKD3D_STEREO_STATS). */
    uint32_t eyes_used, eyes_no_sample, eyes_no_canvas, eyes_coincident;
    /* VKD3D_STEREO_CONV: w-space convergence plane, the fixed fallback of auto-convergence. */
    float conv;
    /* The plane the next recorded draws use: conv, or the auto-convergence plane while it
     * delivers (stereo_autoconv.c). Every reader of the convergence (push block, option A
     * patches, logs) takes this one. Written once per Present, read at record time, like
     * sep_l. prev_conv: the plane the previous frame drew with, rotated with prev_sep_*. */
    float conv_live;
    float prev_conv;
    /* VKD3D_STEREO_AUTOCONV=0 keeps conv fixed (default on). NULL when off or not set up. */
    struct vkd3d_stereo_autoconv *autoconv;
    /* VKD3D_STEREO_OUTPUT=sbs|left|right. */
    enum vkd3d_stereo_output output;
    /* VKD3D_STEREO_VIEWCB=1: option A, per-eye patched view uniform buffers (stereo_viewcb.h). */
    bool viewcb;
    /* VKD3D_STEREO_DISPATCH_REPLAY=uav|all|none. */
    enum vkd3d_stereo_dispatch_replay dispatch_replay;
    /* VKD3D_STEREO_REPLAY_PROBE=samepass: measurement only, WRONG OUTPUT. Eye 1 of a
     * graphics replay draws into eye 0's attachments without ending the render pass, so
     * the GPU work stays the same but the per-eye pass breaks disappear: an upper bound on
     * what keeping both eyes in one pass could save. */
    bool probe_samepass;
    /* VKD3D_STEREO_REPLAY_PROBE=noswitch: measurement only, WRONG OUTPUT. Same as samepass
     * (eye 1 into eye 0's attachments, so the same early-depth rejection) but the per-eye
     * render pass breaks stay: noswitch - samepass = what the breaks themselves cost. */
    bool probe_noswitch;
    /* VKD3D_STEREO_LOG_DISPATCH=N (default 0): the first N replayed dispatches log their
     * shader hash, meta flags and the UAV slot ranges checked, so a dispatch that slips
     * through the class + slot-range rules can be listed for the quirk table.
     * log_dispatch_count counts them, atomically (command lists record on any thread). */
    uint32_t log_dispatch;
    uint32_t log_dispatch_count;
    /* Reference (swap-chain) size for the tag rule. Recorded by
     * vkd3d_stereo_notify_swapchain_size() unless VKD3D_STEREO_REF=WxH forced it. */
    uint32_t ref_w;
    uint32_t ref_h;
    bool ref_forced;

    /* VkImage -> twin VkImage, sorted by image handle. Guarded by twin_lock. */
    rwlock_t twin_lock;
    struct vkd3d_stereo_twin_map_entry *twins;
    size_t twins_size;
    size_t twin_count;
};

/* Device lifetime. init parses VKD3D_STEREO* and the config flag; it cannot fail.
 * apply_shader_quirks ORs VKD3D_SHADER_QUIRK_STEREO_SHIFT (T4) and
 * VKD3D_SHADER_QUIRK_STEREO_DISPATCH_META into device->workarounds.quirks.global_quirks;
 * call it after d3d12_device_init_workarounds() and before
 * vkd3d_compute_shader_interface_key(). */
void vkd3d_stereo_device_init(struct d3d12_device *device);
/* Called once per Present: reads the bridge's eyes page into sep_l / sep_r / sep_y, and logs
 * when VKD3D_STEREO_STATS is set. */
void vkd3d_stereo_stats_present(struct d3d12_device *device);
/* True when stereo and option A (VKD3D_STEREO_VIEWCB) are requested. Reads the environment only, so
 * device setup that runs before vkd3d_stereo_device_init() (memory topology, root descriptor model)
 * can depend on it. */
bool vkd3d_stereo_viewcb_requested(void);
/* Native Windows, DXR_BRIDGE=1: put VK_LAYER_DXR_sbs_bridge (manifest next to this DLL) into
 * the next vkCreateInstance through the loader's environment. Nothing is registered machine-wide,
 * so no other Vulkan program sees the layer. No-op elsewhere. */
void vkd3d_stereo_bridge_layer_enable(void);
void vkd3d_stereo_device_apply_shader_quirks(struct d3d12_device *device);
void vkd3d_stereo_device_cleanup(struct d3d12_device *device);

/* Auto-convergence (stereo_autoconv.c). init / cleanup run from vkd3d_stereo_device_init() /
 * cleanup; release_resources drops every resource reference it holds and must run at the start
 * of d3d12_device_destroy(), while destroying a resource still works. */
void vkd3d_stereo_autoconv_init(struct d3d12_device *device);
void vkd3d_stereo_autoconv_release_resources(struct d3d12_device *device);
void vkd3d_stereo_autoconv_cleanup(struct d3d12_device *device);
/* Record time (command.c): a depth-tested draw into a stereo DSV (compare: the pipeline's depth
 * compare op), a depth clear of one. flush merges a closed list's notes into the frame table;
 * release drops them (reset or destruction without Close). */
void vkd3d_stereo_depth_note_draw(struct vkd3d_stereo_depth_notes *notes, struct d3d12_resource *resource,
        VkCompareOp compare);
void vkd3d_stereo_depth_note_clear(struct vkd3d_stereo_depth_notes *notes, struct d3d12_resource *resource,
        float depth);
void vkd3d_stereo_depth_notes_flush(struct d3d12_device *device, struct vkd3d_stereo_depth_notes *notes);
void vkd3d_stereo_depth_notes_release(struct vkd3d_stereo_depth_notes *notes);
/* Once per Present (application thread), from vkd3d_stereo_stats_present(): closes the frame's
 * depth table (the pick), consumes landed readbacks without waiting, steps the estimator and
 * sets stereo->conv_live. */
void vkd3d_stereo_autoconv_present(struct d3d12_device *device);
/* The present thread's blit command buffer (swapchain.c), recorded after the application's
 * work on the queue: at most every VKD3D_STEREO_AUTOCONV_PERIOD_MS, copies a 64x36 grid of
 * small blocks of the picked depth image into a host-visible ring slot. Returns true when it
 * recorded one; then autoconv_submitted must follow with the submission's outcome and the
 * value it signals on timeline. */
bool vkd3d_stereo_autoconv_record(struct d3d12_device *device, VkCommandBuffer vk_cmd);
void vkd3d_stereo_autoconv_submitted(struct d3d12_device *device, bool success,
        VkSemaphore timeline, uint64_t value);
/* The disparity ceiling's inputs (raw nearness of the nearest content, the farthest, the plane)
 * while the estimator's filter is locked; cuts: its confirmed cuts, always set. */
bool vkd3d_stereo_autoconv_spread_inputs(struct d3d12_device *device, float *q_near, float *q_far,
        float *q_plane, uint32_t *cuts);

/* Comfort zone + disparity ceiling (stereo_comfort.c). init parses VKD3D_STEREO_COMFORT* and
 * VKD3D_STEREO_CEILING. viewer_sample takes the eyes' mean |z| of a used page sample. apply runs
 * once per Present after the auto-convergence step: with a tracked sample, sep_* = raw * gain *
 * scale; without one it leaves sep_* alone. */
void vkd3d_stereo_comfort_init(struct d3d12_device *device);
void vkd3d_stereo_comfort_viewer_sample(struct vkd3d_stereo_device_state *stereo, float viewer_m);
void vkd3d_stereo_comfort_apply(struct d3d12_device *device);

/* Appended to the VKD3D_STEREO_STATS line: " conv %f (auto|fixed) ...". */
void vkd3d_stereo_autoconv_describe(struct d3d12_device *device, char *buf, size_t size);

/* T3 (swapchain.c): call before the user buffers are (re)allocated so the
 * back buffer and everything shaped like it tag themselves. */
void vkd3d_stereo_notify_swapchain_size(struct d3d12_device *device, uint32_t width, uint32_t height);

/* Tag rule, evaluated in d3d12_resource_create() once object->flags, desc,
 * heap_properties and heap_flags are filled in. */
bool vkd3d_stereo_should_tag_resource(struct d3d12_device *device, const struct d3d12_resource *resource);

/* resource.c: create the twin VkImage from the same create info as the
 * eye-0 image, minus VK_IMAGE_CREATE_ALIAS_BIT. Does not bind memory. */
HRESULT vkd3d_create_stereo_twin_image(struct d3d12_device *device, struct d3d12_resource *resource,
        UINT num_castable_formats, const DXGI_FORMAT *castable_formats, VkImage *vk_image);

/* Allocates + binds the twin and registers it in the twin map. Call after
 * the eye-0 image is bound. On failure the resource stays mono. */
HRESULT vkd3d_stereo_create_twin(struct d3d12_device *device, struct d3d12_resource *resource,
        UINT num_castable_formats, const DXGI_FORMAT *castable_formats);
void vkd3d_stereo_destroy_twin(struct d3d12_device *device, struct d3d12_resource *resource);

/* T2 (view creation): twin VkImage for an eye-0 VkImage, or VK_NULL_HANDLE. */
VkImage vkd3d_stereo_get_twin_image(struct d3d12_device *device, VkImage image);

/* Barrier mirroring. twin_image_barrier() fills *twin_barrier with a copy of
 * *barrier retargeted at the twin and returns true if the image has one.
 * mirror_image_barriers() re-issues every image barrier of dep_info that hits
 * a twin as a second vkCmdPipelineBarrier2 (for sites that bypass the batch). */
bool vkd3d_stereo_twin_image_barrier(struct d3d12_device *device,
        const VkImageMemoryBarrier2 *barrier, VkImageMemoryBarrier2 *twin_barrier);
void vkd3d_stereo_mirror_image_barriers(struct d3d12_command_list *list, const VkDependencyInfo *dep_info);
/* Submit-time initial transition (command queue transition pool). */
bool vkd3d_stereo_initial_transition_twin(const struct d3d12_resource *resource,
        const VkImageMemoryBarrier2 *barrier, VkImageMemoryBarrier2 *twin_barrier);

/* Mirrored transfer ops. Rule: stereo -> stereo repeats on both twins,
 * mono -> stereo broadcasts eye 0 into the twin, stereo -> mono copies eye 0 only. */
void vkd3d_stereo_copy_image_twins(struct d3d12_command_list *list,
        const struct d3d12_resource *dst_resource, const struct d3d12_resource *src_resource,
        const VkCopyImageInfo2 *copy_info);
void vkd3d_stereo_copy_buffer_to_image_twin(struct d3d12_command_list *list,
        const struct d3d12_resource *dst_resource, const VkCopyBufferToImageInfo2 *copy_info);
void vkd3d_stereo_resolve_image_twins(struct d3d12_command_list *list,
        const struct d3d12_resource *dst_resource, const struct d3d12_resource *src_resource,
        const VkResolveImageInfo2 *resolve_info);
void vkd3d_stereo_clear_color_image_twin(struct d3d12_command_list *list,
        const struct d3d12_resource *resource, VkImageLayout layout,
        const VkClearColorValue *color, const VkImageSubresourceRange *range);
/* FIXME_ONCE for a path that touches a stereo resource without mirroring it. */
void vkd3d_stereo_warn_unmirrored(const struct d3d12_resource *dst_resource,
        const struct d3d12_resource *src_resource, const char *what);

/* One line per stereo resource, debug (TRACE) level. */
void vkd3d_stereo_log(const struct d3d12_resource *resource);

#endif  /* __VKD3D_STEREO_H */
