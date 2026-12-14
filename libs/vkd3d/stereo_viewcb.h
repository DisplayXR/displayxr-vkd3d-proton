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

#ifndef __VKD3D_STEREO_VIEWCB_H
#define __VKD3D_STEREO_VIEWCB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Stereo option A: per-eye patching of the engine's view uniform buffer.
 * Port of the DXVK fork's d3d11_stereo_viewcb (same math, same profiles).
 *
 * The generic stereo path shifts every vertex in clip space at the last
 * SV_Position write: x += sep * (w - w_c). Passes that go back from the
 * screen to the world (temporal AA history reprojection, velocity, motion
 * blur, deferred light reconstruction) use the engine's own matrices, which
 * describe the unshifted camera, and so disagree with the shifted geometry.
 *
 * In clip space the shift is the shear S = I + q e_x^T (row-vector
 * convention, clip' = clip * S) with q = sep * e_w - sep * w_c * P^-1[:,w].
 * Every camera field of the view buffer is then one of:
 *   clip-out  (X -> clip)            M' = M * S
 *   clip-in   (clip -> Y)            N' = S^-1 * N
 *   screen-in (screen -> clip -> Y)  K' = K * Mp * S^-1 * Mp^-1  (Mp: its clip-out partner)
 *   clip->prev-clip                  C' = S^-1 * C * S_prev
 * Previous-frame fields use S built from the previous projection.
 *
 * Profiles, each identified and verified per bind by its content; a bind
 * that does not verify is left alone, so a wrong guess degrades to the
 * generic path:
 *   Unreal Engine 4.25 FViewUniformShaderParameters (8192 bytes): a
 *   perspective ViewToClip at +448 whose inverse is the ClipToView at +576.
 *   Unity built-in UnityPerFrame (368): projection at +80 with view * projection
 *   equal to the view-projection at +272. Unity 6 UnityPerFrame (368): the
 *   projection slot left zero, a rigid view at +144, and the projection
 *   derived as view^-1 * view-projection perspective and not square (square
 *   ones are shadow-map faces). UnityPerCameraRare (352): projection at +96
 *   and a rigid world-to-camera at +224. UnityPerCamera (144):
 *   _WorldSpaceCameraPos at +64 equal to the last UnityPerFrame camera's
 *   origin (origin only, no shear); here, unlike the DXVK fork, its _Time at
 *   +0 must also read (t / 20, t, 2t, 3t), since nothing else bounds what a
 *   root CBV points at.
 * The patch also moves camera-origin fields by the eye's baseline along the
 * camera's right axis (the shear is that camera translation plus an image shift).
 *
 *   Unity scriptable render pipelines ("Unity SRP globals", any size, tried
 *   last, Unity players only): the camera matrices are shader globals packed per shader, so they
 *   are found by value. A rigid view with, within 512 bytes after it, a
 *   view-projection whose V^-1 * VP is a non-square perspective records the
 *   camera; a buffer holding that camera's view-projection, projection, their
 *   inverses, the previous view-projection, a screen-to-world matrix or the
 *   camera position is patched where those values sit.
 *
 * D3D11 knows each constant buffer's size and the DXVK fork matches it
 * exactly. A D3D12 root CBV carries only an address; its size is what the
 * shaders of the bound pipeline declare for that root parameter (the
 * pipeline records the largest declaration per root CBV at creation). The
 * window matched and patched is that declared size, bounded by what is
 * readable from the address (the rest of its allocation) and by
 * VKD3D_STEREO_VIEWCB_WINDOW_MAX, a multiple of 16
 * (vkd3d_stereo_viewcb_window), and fixed profiles must have exactly that
 * size, as in the DXVK fork. Without a declaration (ray tracing, or a
 * pipeline whose shaders could not be scanned) the readable bytes are only
 * a bound and fixed profiles whose size fits are tried, largest first. The
 * scan profile then takes the whole window, and its patched copy is the
 * window. The profile table, its math and every other match rule are
 * the DXVK fork's. */

/* Largest window: 4096 float4 constants. */
#define VKD3D_STEREO_VIEWCB_WINDOW_MAX 65536u

/* No shader declaration is known for a root CBV: the readable bytes bound the window. */
#define VKD3D_STEREO_VIEWCB_DECLARED_UNKNOWN UINT32_MAX

/* Bytes of a root CBV to match and patch: 0 when declared is 0 (no stage reads it), else
 * min(available, declared rounded up to 16, VKD3D_STEREO_VIEWCB_WINDOW_MAX) rounded down
 * to 16 (declared VKD3D_STEREO_VIEWCB_DECLARED_UNKNOWN: no declared bound). */
uint32_t vkd3d_stereo_viewcb_window(size_t available, uint32_t declared);

/* Fixed-layout profiles only (never the value scan), for a root CBV whose shaders declare
 * fewer bytes than the whole buffer: a compiler may trim a constant buffer's declared size
 * to the last member the shader reads, so the declaration is a lower bound there. Tries
 * profiles of min_size <= size <= available bytes, largest first, reading src in place for
 * a first check and copying a candidate's layout to staging (at least the largest fixed
 * profile's size) only when that passes. */
int32_t vkd3d_stereo_viewcb_match_fixed(const void *src, size_t available, uint32_t min_size, void *staging);

/* The screen-space matrix profile alone (vkd3d_stereo_viewcb_match never returns it): profile
 * index, or -1. Tried last, once no view buffer layout matched the window, so that a view
 * buffer whose declaration is trimmed is not taken for a loose-parameter buffer. */
int32_t vkd3d_stereo_viewcb_match_screen(const void *data, uint32_t size);

/* Changes whenever a camera or a new screen-space view is recorded, so a cached "not a view buffer" verdict can be
 * dropped once a camera-dependent profile might match. */
uint32_t vkd3d_stereo_viewcb_camera_generation(void);

/* Whether the value scan would record a camera from these bytes; records nothing. */
bool vkd3d_stereo_viewcb_scan_finds_camera(const void *data, uint32_t size);

/* Whether the value-scan profile runs: in Unity players only (UnityPlayer.dll loaded), or as
 * VKD3D_STEREO_VIEWCB_SCAN=0|1 says. Evaluated once. */
bool vkd3d_stereo_viewcb_scan_enabled(void);

/* Whether the screen-space matrix profile runs (Unreal's ScreenToShadowMatrix and other
 * ScreenToTranslatedWorld * orthogonally-scaled affine matrices, patched per eye once an Unreal
 * view buffer has been matched): VKD3D_STEREO_VIEWCB_SCREEN=0|1, default 1. Evaluated once. */
bool vkd3d_stereo_viewcb_screen_enabled(void);

/* Profile index, or -1. size: window bytes at data. exact_size: the window is the size the
 * shaders declare, so a fixed profile must have exactly that size (the DXVK fork's rule for
 * D3D11 buffers); otherwise the window is only a readable bound and any fixed profile that
 * fits is tried. Matching a profile that records a
 * camera (UnityPerFrame, or the scan finding a view and view-projection) updates it for
 * the profiles that depend on it (thread-safe). */
int32_t vkd3d_stereo_viewcb_match(const void *data, uint32_t size, bool exact_size);

/* Bytes a profile's patched copy covers for a window of size bytes (0 for an invalid
 * profile): the profile's own size, or the whole window for the scan profile. */
uint32_t vkd3d_stereo_viewcb_patch_size(int32_t profile, uint32_t size);

/* Whether a profile's patch shears clip space: a draw that reads such a copy must not
 * also get the generic vertex shift. Origin-only profiles leave the shift alone. */
bool vkd3d_stereo_viewcb_profile_shears(int32_t profile);

/* Profile name for logs. */
const char *vkd3d_stereo_viewcb_profile_name(int32_t profile);

/* Writes the patched copy for one eye, vkd3d_stereo_viewcb_patch_size(profile, size) bytes
 * (sep / sep_y: this eye's shifts, prev_sep / prev_sep_y: the ones the previous frame drew with,
 * for the previous-frame matrices; w_c / prev_w_c: this frame's and the previous frame's
 * convergence plane). Returns false and leaves a plain copy if a matrix could not be inverted
 * or no camera is recorded yet. A patched perspective camera's depth mapping is recorded for
 * vkd3d_stereo_viewcb_depth_projection(). */
bool vkd3d_stereo_viewcb_patch(int32_t profile, const void *src, uint32_t size, float sep, float sep_y,
        float prev_sep, float prev_sep_y, float w_c, float prev_w_c, void *dst);

/* The last patched scene camera's depth mapping: a depth-buffer value d sits at clip
 * w = b / (d - a) (a = P[2][2] * P[2][3], b = P[3][2]; Unreal's infinite reverse-Z: a = 0,
 * b = near). False until a perspective, non-square camera was patched. Thread-safe. */
bool vkd3d_stereo_viewcb_depth_projection(float *a, float *b);

#endif  /* __VKD3D_STEREO_VIEWCB_H */
