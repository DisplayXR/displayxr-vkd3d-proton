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

#include "stereo_viewcb.h"
#include "vkd3d_threads.h"
#include "vkd3d_platform.h"

#include <math.h>
#include <string.h>

/* Row-major, m[r * 4 + c]. */
typedef struct { double m[16]; } viewcb_mat;

enum viewcb_kind
{
    VIEWCB_OUT,
    VIEWCB_IN,
    /* Clip-in, patched only when it is the inverse of the profile's projection
     * (engines leave unused inverse slots at identity or zero). */
    VIEWCB_IN_CHECKED,
    VIEWCB_SCREEN_IN,
    VIEWCB_CLIP_TO_CLIP,
};

struct viewcb_field
{
    uint32_t offset;
    enum viewcb_kind kind;
    bool prev;          /* uses the previous-frame shear */
    uint32_t partner;   /* SCREEN_IN: clip-out partner offset */
};

enum viewcb_match
{
    /* P * N = I, N at signature. */
    VIEWCB_MATCH_INVERSE,
    /* V * P = VP, V at signature, VP at product (rotation rows only: the view slot may
     * hold the rotation without the translation). */
    VIEWCB_MATCH_PRODUCT,
    /* The float3 at signature is the last recorded camera's origin. */
    VIEWCB_MATCH_CAMERA_ORIGIN,
    /* P perspective and the matrix at signature a rigid transform. */
    VIEWCB_MATCH_RIGID,
    /* No projection slot: P = V^-1 * VP is perspective, V at signature rigid, VP at product,
     * and the slot at projection left zero. */
    VIEWCB_MATCH_VIEW_PROJECTION,
    /* Any size, no fixed layout: the camera's matrices are found by value. */
    VIEWCB_MATCH_SCAN,
    /* Any size: screen-to-X matrices of a recorded view (screen_to_world), found by value. */
    VIEWCB_MATCH_SCREEN_AFFINE,
};

#define VIEWCB_NONE UINT32_MAX

struct viewcb_profile
{
    const char *name;
    uint32_t size;
    enum viewcb_match match;
    uint32_t projection;        /* current projection P (VIEWCB_NONE: origin-only profile) */
    uint32_t signature;
    uint32_t product;
    uint32_t prev_projection;   /* VIEWCB_NONE: same as P */
    const struct viewcb_field *fields;
    unsigned int field_count;
    /* Camera origins, moved by b along the camera's right axis (row 0 of the axis
     * matrix, which maps camera space to world space). VIEWCB_NONE: right axis from
     * the camera cache. */
    uint32_t axis;
    const uint32_t *origins;
    unsigned int origin_count;
    uint32_t prev_axis;
    const uint32_t *prev_origins;
    unsigned int prev_origin_count;
    /* The patch shears clip space, so the generic vertex shift must stay off for a
     * draw that reads the patched copy. */
    bool shear;
    /* Matching this profile records the camera for CAMERA_ORIGIN profiles: the origin
     * from the inverse of the view-projection at product, the right axis from column 0
     * of the view rotation at signature. */
    bool record_camera;
    /* CAMERA_ORIGIN only, not in the DXVK fork: offset of a float4 time vector
     * (t / 20, t, 2t, 3t) that must check out too. A root CBV carries no size to rule out
     * unrelated buffers, and with the camera at the world origin any zero-filled range
     * would otherwise match. VIEWCB_NONE: no check. */
    uint32_t time;
    /* Matching this profile records the view for VIEWCB_MATCH_SCREEN_AFFINE: the offset of
     * its screen-to-translated-world matrix (input (x * w, y * w, w, 1)), 0 = none. */
    uint32_t screen_to_world;
    /* VIEWCB_MATCH_INVERSE only, for profiles that share a size and a projection check
     * (Unreal 4.25 and 5.7): the float3 at origin_check must equal the translation row of the
     * camera-to-world matrix at axis, and the float3 at forward_check its row 2 (forward axis).
     * In both engines the translated-world camera origin is usually zero, so the origin alone
     * does not tell them apart. 0 = no check (offset 0 is always a matrix). */
    uint32_t origin_check;
    uint32_t forward_check;
};

#define VIEWCB_COUNT(a) (sizeof(a) / sizeof((a)[0]))

/* Unreal Engine 4.25 FViewUniformShaderParameters, verified on a shipped title: offsets of
 * every field that maps to or from clip space. */
static const struct viewcb_field viewcb_ue425_fields[] =
{
    {    0u, VIEWCB_OUT,          false, 0u },     /* TranslatedWorldToClip */
    {   64u, VIEWCB_OUT,          false, 0u },     /* WorldToClip */
    {  128u, VIEWCB_IN,           false, 0u },     /* ClipToWorld */
    {  448u, VIEWCB_OUT,          false, 0u },     /* ViewToClip */
    {  512u, VIEWCB_OUT,          false, 0u },     /* ViewToClipNoAA */
    {  576u, VIEWCB_IN,           false, 0u },     /* ClipToView */
    {  640u, VIEWCB_IN,           false, 0u },     /* ClipToTranslatedWorld */
    {  704u, VIEWCB_SCREEN_IN,    false, 0u },     /* SVPositionToTranslatedWorld */
    {  768u, VIEWCB_SCREEN_IN,    false, 64u },    /* ScreenToWorld */
    {  832u, VIEWCB_SCREEN_IN,    false, 0u },     /* ScreenToTranslatedWorld */
    { 1136u, VIEWCB_OUT,          true,  0u },     /* PrevProjection */
    { 1200u, VIEWCB_OUT,          true,  0u },     /* PrevViewProj */
    { 1264u, VIEWCB_OUT,          true,  0u },     /* PrevViewRotationProj */
    { 1328u, VIEWCB_OUT,          true,  0u },     /* PrevViewToClip */
    { 1392u, VIEWCB_IN,           true,  0u },     /* PrevClipToView */
    { 1456u, VIEWCB_OUT,          true,  0u },     /* PrevTranslatedWorldToClip */
    { 1824u, VIEWCB_IN,           true,  0u },     /* PrevInvViewProj */
    { 1888u, VIEWCB_SCREEN_IN,    true,  1456u },  /* PrevScreenToTranslatedWorld */
    { 2016u, VIEWCB_CLIP_TO_CLIP, false, 0u },     /* ClipToPrevClip */
};

static const uint32_t viewcb_ue425_origins[] =
{
    1072u,  /* WorldCameraOrigin */
    1088u,  /* TranslatedWorldCameraOrigin */
    1104u,  /* WorldViewOrigin */
};

static const uint32_t viewcb_ue425_prev_origins[] =
{
    1776u,  /* PrevWorldCameraOrigin */
    1792u,  /* PrevWorldViewOrigin */
};

/* Unreal Engine 5.7 FViewUniformShaderParameters (SceneView.h, VIEW_UNIFORM_BUFFER_MEMBER_TABLE),
 * checked against a dump of a 5.7.4 Shipping build (DXVK fork f0578d77). Same size as 4.25 and the
 * same offsets up to ScreenToTranslatedWorld (832); world-space members became tile-relative and
 * the camera origins and the previous-frame block moved. The 4.25 origins (1072-1104) land inside
 * FirstPersonTransform / PrevFirstPersonTransform here. */
static const struct viewcb_field viewcb_ue57_fields[] =
{
    {    0u, VIEWCB_OUT,          false, 0u },     /* TranslatedWorldToClip */
    {   64u, VIEWCB_OUT,          false, 0u },     /* RelativeWorldToClip */
    {  128u, VIEWCB_IN,           false, 0u },     /* ClipToRelativeWorld */
    {  448u, VIEWCB_OUT,          false, 0u },     /* ViewToClip */
    {  512u, VIEWCB_OUT,          false, 0u },     /* ViewToClipNoAA */
    {  576u, VIEWCB_IN,           false, 0u },     /* ClipToView */
    {  640u, VIEWCB_IN,           false, 0u },     /* ClipToTranslatedWorld */
    {  704u, VIEWCB_SCREEN_IN,    false, 0u },     /* SVPositionToTranslatedWorld */
    {  768u, VIEWCB_SCREEN_IN,    false, 64u },    /* ScreenToRelativeWorld */
    {  832u, VIEWCB_SCREEN_IN,    false, 0u },     /* ScreenToTranslatedWorld */
    { 1376u, VIEWCB_OUT,          true,  0u },     /* PrevViewToClip */
    { 1440u, VIEWCB_IN,           true,  0u },     /* PrevClipToView */
    { 1504u, VIEWCB_OUT,          true,  0u },     /* PrevTranslatedWorldToClip */
    { 2048u, VIEWCB_IN,           true,  0u },     /* PrevClipToRelativeWorld */
    { 2112u, VIEWCB_SCREEN_IN,    true,  1504u },  /* PrevScreenToTranslatedWorld */
    { 2176u, VIEWCB_CLIP_TO_CLIP, false, 0u },     /* ClipToPrevClip */
    { 2240u, VIEWCB_CLIP_TO_CLIP, false, 0u },     /* ClipToPrevClipWithAA */
};

static const uint32_t viewcb_ue57_origins[] =
{
    1280u,  /* ViewOriginLow (high + low = the camera's world origin) */
    1296u,  /* TranslatedWorldCameraOrigin */
    1328u,  /* WorldViewOriginLow */
    1952u,  /* RelativeWorldCameraOriginTO */
    1968u,  /* RelativeWorldViewOriginTO */
};

static const uint32_t viewcb_ue57_prev_origins[] =
{
    1824u,  /* PrevTranslatedWorldCameraOrigin */
    1856u,  /* PrevWorldCameraOriginLow */
    1888u,  /* PrevWorldViewOriginLow */
    2000u,  /* PrevRelativeWorldCameraOriginTO */
    2016u,  /* PrevRelativeWorldViewOriginTO */
};

/* Unity built-in render pipeline, UnityShaderVariables.cginc. Unity stores its column-vector
 * matrices column-major, so in memory order they act as row-vector matrices, the same
 * convention as above. */
static const struct viewcb_field viewcb_unity_per_frame_fields[] =
{
    {  80u, VIEWCB_OUT,        false, 0u },  /* glstate_matrix_projection */
    { 272u, VIEWCB_OUT,        false, 0u },  /* unity_MatrixVP */
};

static const struct viewcb_field viewcb_unity6_per_frame_fields[] =
{
    { 272u, VIEWCB_OUT,        false, 0u },  /* unity_MatrixVP */
};

static const struct viewcb_field viewcb_unity_per_camera_rare_fields[] =
{
    {  96u, VIEWCB_OUT,        false, 0u },  /* unity_CameraProjection */
    { 160u, VIEWCB_IN_CHECKED, false, 0u },  /* unity_CameraInvProjection */
};

static const uint32_t viewcb_unity_per_camera_origins[] =
{
    64u,    /* _WorldSpaceCameraPos */
};

/* Largest first: vkd3d_stereo_viewcb_match tries them in this order. */
static const struct viewcb_profile viewcb_profiles[] =
{
    /* UE 5.7 before 4.25: both are 8192 bytes with ClipToView at 576, so the camera origin
     * and forward axis (rows 3 and 2 of ViewToTranslatedWorld at 256) tell them apart. */
    {
        "UE5.7 view", 8192u, VIEWCB_MATCH_INVERSE, 448u, 576u, 0u, 1376u,
        viewcb_ue57_fields, VIEWCB_COUNT(viewcb_ue57_fields),
        256u,  /* ViewToTranslatedWorld */
        viewcb_ue57_origins, VIEWCB_COUNT(viewcb_ue57_origins),
        1632u, /* PrevViewToTranslatedWorld */
        viewcb_ue57_prev_origins, VIEWCB_COUNT(viewcb_ue57_prev_origins),
        true, false, VIEWCB_NONE,
        832u,  /* ScreenToTranslatedWorld */
        1296u, /* TranslatedWorldCameraOrigin */
        1168u, /* ViewForward */
    },
    {
        "UE4.25 view", 8192u, VIEWCB_MATCH_INVERSE, 448u, 576u, 0u, 1328u,
        viewcb_ue425_fields, VIEWCB_COUNT(viewcb_ue425_fields),
        256u,  /* ViewToTranslatedWorld */
        viewcb_ue425_origins, VIEWCB_COUNT(viewcb_ue425_origins),
        1584u, /* PrevViewToTranslatedWorld */
        viewcb_ue425_prev_origins, VIEWCB_COUNT(viewcb_ue425_prev_origins),
        true, false, VIEWCB_NONE,
        832u,  /* ScreenToTranslatedWorld */
        1088u, /* TranslatedWorldCameraOrigin */
        0u,
    },
    /* UnityPerFrame: projection +80, view +144, inverse view +208, view-projection +272.
     * Seen on a shipped Unity 2019 title: +144 holds the view rotation only and +208 is zero. */
    {
        "Unity UnityPerFrame", 368u, VIEWCB_MATCH_PRODUCT, 80u, 144u, 272u, VIEWCB_NONE,
        viewcb_unity_per_frame_fields, VIEWCB_COUNT(viewcb_unity_per_frame_fields),
        VIEWCB_NONE, NULL, 0u, VIEWCB_NONE, NULL, 0u,
        true, true, VIEWCB_NONE,
    },
    /* Unity 6 UnityPerFrame: same layout, but the projection slot +80 and the inverse view
     * +208 are left zero and the view +144 carries its translation. */
    {
        "Unity 6 UnityPerFrame", 368u, VIEWCB_MATCH_VIEW_PROJECTION, 80u, 144u, 272u, VIEWCB_NONE,
        viewcb_unity6_per_frame_fields, VIEWCB_COUNT(viewcb_unity6_per_frame_fields),
        VIEWCB_NONE, NULL, 0u, VIEWCB_NONE, NULL, 0u,
        true, true, VIEWCB_NONE,
    },
    /* UnityPerCameraRare: clip planes +0, projection +96, inverse projection +160,
     * world-to-camera +224, camera-to-world +288 (+160 and +288 seen left at identity). */
    {
        "Unity UnityPerCameraRare", 352u, VIEWCB_MATCH_RIGID, 96u, 224u, 0u, VIEWCB_NONE,
        viewcb_unity_per_camera_rare_fields, VIEWCB_COUNT(viewcb_unity_per_camera_rare_fields),
        VIEWCB_NONE, NULL, 0u, VIEWCB_NONE, NULL, 0u,
        false, false, VIEWCB_NONE,
    },
    /* UnityPerCamera: _Time .. unity_DeltaTime, _WorldSpaceCameraPos +64, ... */
    {
        "Unity UnityPerCamera", 144u, VIEWCB_MATCH_CAMERA_ORIGIN, VIEWCB_NONE, 64u, 0u, VIEWCB_NONE,
        NULL, 0u,
        VIEWCB_NONE, viewcb_unity_per_camera_origins, VIEWCB_COUNT(viewcb_unity_per_camera_origins),
        VIEWCB_NONE, NULL, 0u,
        false, false,
        0u,  /* _Time */
    },
    /* Last, after every fixed layout. Unity scriptable render pipelines (URP): the camera
     * matrices are plain shader globals, packed per shader into that shader's own buffer. A
     * buffer holding the view and, within 512 bytes after it, a view-projection whose
     * V^-1 * VP is a non-square perspective records the camera; any buffer holding copies of
     * its matrices or its position is patched where they are. Size 0: any window of at
     * least VIEWCB_SCAN_MIN_SIZE bytes. */
    {
        "Unity SRP globals", 0u, VIEWCB_MATCH_SCAN, VIEWCB_NONE, 0u, 0u, VIEWCB_NONE,
        NULL, 0u, VIEWCB_NONE, NULL, 0u, VIEWCB_NONE, NULL, 0u,
        true, false, VIEWCB_NONE,
    },
    /* Unreal loose shader parameters ($Globals) and other buffers that carry a matrix built as
     * ScreenToTranslatedWorld * (an affine map whose linear part has orthogonal columns:
     * rotation times per-axis scale). The deferred shadow projection's ScreenToShadowMatrix is
     * one: the view's screen-to-world chain followed by the light's orthographic projection.
     * Size 0: any window; active once a view with screen_to_world was recorded. No shear: the
     * pass's own view buffer decides the generic shift. */
    {
        "UE screen-space matrices", 0u, VIEWCB_MATCH_SCREEN_AFFINE, VIEWCB_NONE, 0u, 0u, VIEWCB_NONE,
        NULL, 0u, VIEWCB_NONE, NULL, 0u, VIEWCB_NONE, NULL, 0u,
        false, false, VIEWCB_NONE,
    },
};

/* The last camera a record_camera profile matched: origin, right axis and projection scale,
 * for profiles that carry an origin but no matrix. Command lists record on any thread. */
static pthread_mutex_t viewcb_camera_mutex = PTHREAD_MUTEX_INITIALIZER;
/* Bumped whenever either camera (the UnityPerFrame one or the scan one) is recorded. */
static uint32_t viewcb_generation;
static struct
{
    bool valid;
    float origin[3];
    float axis[3];
    float up[3];
    double p00;
    double p11;
} viewcb_camera;

static viewcb_mat viewcb_load(const uint8_t *p, uint32_t offset)
{
    viewcb_mat m;
    float f[16];
    unsigned int i;

    memcpy(f, p + offset, sizeof(f));
    for (i = 0; i < 16; i++)
        m.m[i] = f[i];
    return m;
}

static void viewcb_store(uint8_t *p, uint32_t offset, const viewcb_mat *m)
{
    float f[16];
    unsigned int i;

    for (i = 0; i < 16; i++)
        f[i] = (float)m->m[i];
    memcpy(p + offset, f, sizeof(f));
}

static viewcb_mat viewcb_mul(const viewcb_mat *a, const viewcb_mat *b)
{
    unsigned int i, j, k;
    viewcb_mat r;
    double s;

    for (i = 0; i < 4; i++)
    {
        for (j = 0; j < 4; j++)
        {
            s = 0.0;
            for (k = 0; k < 4; k++)
                s += a->m[i * 4 + k] * b->m[k * 4 + j];
            r.m[i * 4 + j] = s;
        }
    }
    return r;
}

static void viewcb_identity(viewcb_mat *m)
{
    unsigned int i;

    memset(m, 0, sizeof(*m));
    for (i = 0; i < 4; i++)
        m->m[i * 4 + i] = 1.0;
}

/* Gauss-Jordan with partial pivoting. */
static bool viewcb_invert(const viewcb_mat *m, viewcb_mat *out)
{
    unsigned int i, j, c, r, p;
    double a[4][8], inv, f, t;

    for (i = 0; i < 4; i++)
    {
        for (j = 0; j < 4; j++)
        {
            a[i][j] = m->m[i * 4 + j];
            a[i][j + 4] = i == j ? 1.0 : 0.0;
        }
    }

    for (c = 0; c < 4; c++)
    {
        p = c;
        for (r = c + 1; r < 4; r++)
            if (fabs(a[r][c]) > fabs(a[p][c]))
                p = r;
        if (fabs(a[p][c]) < 1e-30)
            return false;
        if (p != c)
        {
            for (j = 0; j < 8; j++)
            {
                t = a[p][j];
                a[p][j] = a[c][j];
                a[c][j] = t;
            }
        }
        inv = 1.0 / a[c][c];
        for (j = 0; j < 8; j++)
            a[c][j] *= inv;
        for (r = 0; r < 4; r++)
        {
            if (r == c || (f = a[r][c]) == 0.0)
                continue;
            for (j = 0; j < 8; j++)
                a[r][j] -= f * a[c][j];
        }
    }

    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++)
            out->m[i * 4 + j] = a[i][j + 4];
    return true;
}

static bool viewcb_is_perspective(const viewcb_mat *m)
{
    /* Row-vector projection: column w = (0, 0, +-1, 0). */
    return fabs(m->m[3]) < 1e-5 && fabs(m->m[7]) < 1e-5
            && fabs(fabs(m->m[11]) - 1.0) < 1e-4 && fabs(m->m[15]) < 1e-5
            && fabs(m->m[0]) > 0.05 && fabs(m->m[5]) > 0.05
            && fabs(m->m[14]) > 1e-9
            && isfinite(m->m[0]) && isfinite(m->m[5]) && isfinite(m->m[10]) && isfinite(m->m[14]);
}

/* The scene camera's depth mapping, for auto-convergence (stereo_autoconv.c): with a row-vector
 * perspective projection, clip w = P[2][3] * z_view and clip z = P[2][2] * z_view + P[3][2], so a
 * depth-buffer value d sits at w = P[3][2] / (d - P[2][2] * P[2][3]) (P[2][3] = +-1). Recorded from
 * every patched perspective, non-square camera (square ones are shadow-map faces); Unreal's
 * infinite reverse-Z projection has P[2][2] = 0 and P[3][2] = the near plane. Packed into one
 * 64-bit word (P[2][2] * P[2][3], P[3][2] as float bits) so readers see a consistent pair. */
static uint64_t viewcb_depth_projection;

static void viewcb_note_depth_projection(const viewcb_mat *p)
{
    union { float f; uint32_t u; } a, b;

    if (!viewcb_is_perspective(p) || !(fabs(fabs(p->m[0]) - fabs(p->m[5])) > 1e-3 * fabs(p->m[5])))
        return;

    a.f = (float)(p->m[10] * p->m[11]);
    b.f = (float)p->m[14];
    vkd3d_atomic_uint64_store_explicit(&viewcb_depth_projection, ((uint64_t)a.u << 32) | b.u,
            vkd3d_memory_order_relaxed);
}

bool vkd3d_stereo_viewcb_depth_projection(float *a, float *b)
{
    uint64_t v = vkd3d_atomic_uint64_load_explicit(&viewcb_depth_projection, vkd3d_memory_order_relaxed);
    union { float f; uint32_t u; } x, y;

    if (!v)
        return false;

    x.u = (uint32_t)(v >> 32);
    y.u = (uint32_t)v;
    *a = x.f;
    *b = y.f;
    return true;
}

static bool viewcb_nearly_equal(const viewcb_mat *a, const viewcb_mat *b, double tol)
{
    unsigned int i;

    for (i = 0; i < 16; i++)
        if (!(fabs(a->m[i] - b->m[i]) <= tol * (1.0 + fabs(b->m[i]))))
            return false;
    return true;
}

static bool viewcb_is_inverse(const viewcb_mat *p, const viewcb_mat *n)
{
    viewcb_mat id, prod;

    viewcb_identity(&id);
    prod = viewcb_mul(p, n);
    return viewcb_nearly_equal(&prod, &id, 1e-3);
}

/* Orthonormal 3x3 rotation, w column (0, 0, 0, 1). */
static bool viewcb_is_rigid(const viewcb_mat *m)
{
    unsigned int i, j;
    double d;

    if (fabs(m->m[3]) > 1e-4 || fabs(m->m[7]) > 1e-4 || fabs(m->m[11]) > 1e-4 || fabs(m->m[15] - 1.0) > 1e-4)
        return false;

    for (i = 0; i < 3; i++)
    {
        for (j = 0; j < 3; j++)
        {
            d = m->m[i * 4] * m->m[j * 4] + m->m[i * 4 + 1] * m->m[j * 4 + 1] + m->m[i * 4 + 2] * m->m[j * 4 + 2];
            if (fabs(d - (i == j ? 1.0 : 0.0)) > 1e-3)
                return false;
        }
    }
    return true;
}

/* Shear S and its inverse for projection P, separations sep (x) and sep_y (y, the viewer's
 * height) and plane w_c: x' = x + sep * clip . v, y' = y + sep_y * clip . v,
 * v = e_w - w_c * P^-1[:,w] (clip . v = w - w_c). */
static bool viewcb_shear(const viewcb_mat *p, double sep, double sep_y, double w_c, viewcb_mat *s, viewcb_mat *s_inv)
{
    viewcb_mat p_inv;
    unsigned int i;
    double v[4], d;

    if (!viewcb_invert(p, &p_inv))
        return false;

    for (i = 0; i < 4; i++)
        v[i] = -w_c * p_inv.m[i * 4 + 3];
    v[3] += 1.0;

    viewcb_identity(s);
    for (i = 0; i < 4; i++)
    {
        s->m[i * 4 + 0] += sep * v[i];
        s->m[i * 4 + 1] += sep_y * v[i];
    }

    /* (I + v u^T)^-1 = I - v u^T / (1 + u . v), u = (sep, sep_y, 0, 0) */
    d = 1.0 + sep * v[0] + sep_y * v[1];
    if (fabs(d) < 1e-12)
        return false;

    viewcb_identity(s_inv);
    for (i = 0; i < 4; i++)
    {
        s_inv->m[i * 4 + 0] -= sep * v[i] / d;
        s_inv->m[i * 4 + 1] -= sep_y * v[i] / d;
    }
    return true;
}

/* Moves origins by b along the camera's right axis and b_y along its up axis. */
static void viewcb_offset_origins(uint8_t *out, const uint8_t *in, const float *axis, double b,
        const float *up, double b_y, const uint32_t *origins, unsigned int count)
{
    float origin[3];
    unsigned int i, c;

    if (!isfinite(b) || !isfinite(b_y))
        return;

    for (i = 0; i < count; i++)
    {
        memcpy(origin, in + origins[i], sizeof(origin));
        for (c = 0; c < 3; c++)
            origin[c] = (float)(origin[c] + b * axis[c] + b_y * up[c]);
        memcpy(out + origins[i], origin, sizeof(origin));
    }
}

/* Scan profile state: the last camera found by value, and the view-projection of the camera
 * before it (previous-frame matrices for motion vectors). */
struct viewcb_scan_camera
{
    bool valid;
    viewcb_mat vp, vp_inv, p, p_inv, prev_vp, prev_vp_inv;
    bool prev_valid;
    float origin[3];
    float axis[3];
    float up[3];
};

static pthread_mutex_t viewcb_scan_mutex = PTHREAD_MUTEX_INITIALIZER;
static struct viewcb_scan_camera viewcb_scan;

#define VIEWCB_SCAN_MIN_SIZE     128u
#define VIEWCB_SCAN_PAIR_WINDOW  512u

static bool viewcb_is_non_square_perspective(const viewcb_mat *p)
{
    return viewcb_is_perspective(p) && fabs(fabs(p->m[0]) - fabs(p->m[5])) > 1e-3 * fabs(p->m[5]);
}

/* A view and a view-projection by value: V rigid with its translation, VP within the window
 * after it, V^-1 * VP a non-square perspective. */
static bool viewcb_scan_find_camera(const uint8_t *p, uint32_t size, viewcb_mat *v, viewcb_mat *vp, viewcb_mat *proj)
{
    viewcb_mat v_inv;
    uint32_t a, b;

    for (a = 0; a + 64u <= size; a += 16u)
    {
        *v = viewcb_load(p, a);

        /* Cheap reject first: w column (0, 0, 0, 1). */
        if (fabs(v->m[15] - 1.0) > 1e-4 || fabs(v->m[3]) > 1e-4 || fabs(v->m[7]) > 1e-4 || fabs(v->m[11]) > 1e-4)
            continue;
        if (!viewcb_is_rigid(v))
            continue;
        if (!viewcb_invert(v, &v_inv))
            continue;

        for (b = a + 64u; b + 64u <= size && b <= a + VIEWCB_SCAN_PAIR_WINDOW; b += 16u)
        {
            *vp = viewcb_load(p, b);
            *proj = viewcb_mul(&v_inv, vp);

            if (viewcb_is_non_square_perspective(proj))
                return true;
        }
    }
    return false;
}

enum viewcb_scan_kind
{
    VIEWCB_SCAN_NONE,
    VIEWCB_SCAN_OUT,
    VIEWCB_SCAN_IN,
    VIEWCB_SCAN_PREV_OUT,
    VIEWCB_SCAN_PREV_IN,
    VIEWCB_SCAN_SCREEN_IN,
};

static enum viewcb_scan_kind viewcb_scan_classify(const struct viewcb_scan_camera *cam, const viewcb_mat *m)
{
    const double tol = 2e-3;
    unsigned int i;
    viewcb_mat x;
    bool screen;

    if (viewcb_nearly_equal(m, &cam->vp, tol) || viewcb_nearly_equal(m, &cam->p, tol))
        return VIEWCB_SCAN_OUT;
    if (viewcb_nearly_equal(m, &cam->vp_inv, tol) || viewcb_nearly_equal(m, &cam->p_inv, tol))
        return VIEWCB_SCAN_IN;
    if (cam->prev_valid && viewcb_nearly_equal(m, &cam->prev_vp, tol))
        return VIEWCB_SCAN_PREV_OUT;
    if (cam->prev_valid && viewcb_nearly_equal(m, &cam->prev_vp_inv, tol))
        return VIEWCB_SCAN_PREV_IN;

    /* Screen to world (deferred light reconstruction): M * VP maps pixel coordinates to clip
     * space with a per-axis scale and offset only. */
    x = viewcb_mul(m, &cam->vp);
    if (!(fabs(x.m[15]) > 1e-9))
        return VIEWCB_SCAN_NONE;
    /* In place, as the DXVK fork does: x.m[15] itself is divided last. */
    for (i = 0; i < 16; i++)
        x.m[i] /= x.m[15];

    screen = fabs(x.m[1]) < 1e-5 && fabs(x.m[4]) < 1e-5
            && fabs(x.m[3]) < 1e-5 && fabs(x.m[7]) < 1e-5 && fabs(x.m[11]) < 1e-4
            && fabs(x.m[2]) < 1e-5 && fabs(x.m[6]) < 1e-5
            && fabs(x.m[10] - 1.0) < 1e-3
            && fabs(x.m[0]) > 1e-6 && fabs(x.m[0]) < 0.1
            && fabs(x.m[5]) > 1e-6 && fabs(x.m[5]) < 0.1;
    return screen ? VIEWCB_SCAN_SCREEN_IN : VIEWCB_SCAN_NONE;
}

static bool viewcb_scan_is_origin(const struct viewcb_scan_camera *cam, const uint8_t *p, uint32_t offset)
{
    unsigned int c;
    float v[3];

    memcpy(v, p + offset, sizeof(v));
    for (c = 0; c < 3; c++)
        if (!(fabsf(v[c] - cam->origin[c]) <= 1e-4f * (1.0f + fabsf(cam->origin[c]))))
            return false;
    /* A zero origin would match every zero-filled slot. */
    return cam->origin[0] != 0.0f || cam->origin[1] != 0.0f || cam->origin[2] != 0.0f;
}

/* The value scan runs in Unity players only: other engines keep their own camera data in
 * buffers that can hold a view and a view-projection too, and a by-value patch there would be
 * a guess. Every Unity player loads UnityPlayer.dll. VKD3D_STEREO_VIEWCB_SCAN=0|1 overrides
 * the detection; elsewhere than Windows the scan is on unless the override says 0. */
static bool viewcb_scan_detect(void)
{
    char env[16];

    if (vkd3d_get_env_var("VKD3D_STEREO_VIEWCB_SCAN", env, sizeof(env)) && env[0])
        return strcmp(env, "0") != 0;
#ifdef _WIN32
    return GetModuleHandleA("UnityPlayer.dll") != NULL;
#else
    return true;
#endif
}

bool vkd3d_stereo_viewcb_scan_enabled(void)
{
    /* 0: not evaluated yet, 1: off, 2: on. Racing first callers compute the same answer. */
    static uint32_t state;
    uint32_t v = vkd3d_atomic_uint32_load_explicit(&state, vkd3d_memory_order_acquire);

    if (!v)
    {
        v = viewcb_scan_detect() ? 2u : 1u;
        vkd3d_atomic_uint32_store_explicit(&state, v, vkd3d_memory_order_release);
    }
    return v == 2u;
}

static bool viewcb_scan_match(const uint8_t *p, uint32_t size)
{
    viewcb_mat v, vp, proj, vp_inv, p_inv, m;
    unsigned int c;
    uint32_t o;
    bool ret;

    if (size < VIEWCB_SCAN_MIN_SIZE || !vkd3d_stereo_viewcb_scan_enabled())
        return false;

    if (viewcb_scan_find_camera(p, size, &v, &vp, &proj))
    {
        if (!viewcb_invert(&vp, &vp_inv) || !viewcb_invert(&proj, &p_inv) || fabs(vp_inv.m[11]) < 1e-12)
            return false;

        pthread_mutex_lock(&viewcb_scan_mutex);

        if (viewcb_scan.valid && !viewcb_nearly_equal(&vp, &viewcb_scan.vp, 1e-6))
        {
            viewcb_scan.prev_vp = viewcb_scan.vp;
            viewcb_scan.prev_vp_inv = viewcb_scan.vp_inv;
            viewcb_scan.prev_valid = true;
        }

        viewcb_scan.vp = vp;
        viewcb_scan.vp_inv = vp_inv;
        viewcb_scan.p = proj;
        viewcb_scan.p_inv = p_inv;

        /* Eye position: row 2 of VP^-1 over its w; right axis: column 0 of the view rotation. */
        for (c = 0; c < 3; c++)
        {
            viewcb_scan.origin[c] = (float)(vp_inv.m[8 + c] / vp_inv.m[11]);
            viewcb_scan.axis[c] = (float)v.m[c * 4];
            viewcb_scan.up[c] = (float)v.m[c * 4 + 1];
        }

        viewcb_scan.valid = true;
        vkd3d_atomic_uint32_increment(&viewcb_generation, vkd3d_memory_order_release);
        pthread_mutex_unlock(&viewcb_scan_mutex);
        return true;
    }

    pthread_mutex_lock(&viewcb_scan_mutex);
    ret = false;
    if (viewcb_scan.valid)
    {
        for (o = 0; o + 64u <= size && !ret; o += 16u)
        {
            m = viewcb_load(p, o);
            ret = viewcb_scan_classify(&viewcb_scan, &m) != VIEWCB_SCAN_NONE;
        }
    }
    pthread_mutex_unlock(&viewcb_scan_mutex);
    return ret;
}

static bool viewcb_scan_patch(const uint8_t *in, uint32_t size, float sep, float sep_y, float prev_sep,
        float prev_sep_y, float w_c, float prev_w_c, uint8_t *out)
{
    viewcb_mat s, s_inv, sp, sp_inv, m, r, t, vp_inv;
    enum viewcb_scan_kind kind;
    struct viewcb_scan_camera cam;
    double w_c_d = w_c, b, b_y;
    uint32_t o;

    pthread_mutex_lock(&viewcb_scan_mutex);
    cam = viewcb_scan;
    pthread_mutex_unlock(&viewcb_scan_mutex);

    if (!cam.valid)
        return false;

    viewcb_note_depth_projection(&cam.p);

    if (!viewcb_shear(&cam.p, sep, sep_y, w_c_d, &s, &s_inv) ||
            !viewcb_shear(&cam.p, prev_sep, prev_sep_y, prev_w_c, &sp, &sp_inv))
        return false;

    /* A patched matrix is skipped whole (16 + 48 bytes). */
    for (o = 0; o + 64u <= size; o += 16u)
    {
        m = viewcb_load(in, o);

        kind = viewcb_scan_classify(&cam, &m);
        switch (kind)
        {
            case VIEWCB_SCAN_OUT:
            case VIEWCB_SCAN_PREV_OUT:
                r = viewcb_mul(&m, kind == VIEWCB_SCAN_PREV_OUT ? &sp : &s);
                viewcb_store(out, o, &r);
                o += 48u;
                break;

            case VIEWCB_SCAN_IN:
            case VIEWCB_SCAN_PREV_IN:
                r = viewcb_mul(kind == VIEWCB_SCAN_PREV_IN ? &sp_inv : &s_inv, &m);
                viewcb_store(out, o, &r);
                o += 48u;
                break;

            case VIEWCB_SCAN_SCREEN_IN:
                if (viewcb_invert(&cam.vp, &vp_inv))
                {
                    t = viewcb_mul(&m, &cam.vp);
                    t = viewcb_mul(&t, &s_inv);
                    r = viewcb_mul(&t, &vp_inv);
                    viewcb_store(out, o, &r);
                    o += 48u;
                }
                break;

            case VIEWCB_SCAN_NONE:
            default:
                break;
        }
    }

    b = (double)sep * w_c_d / cam.p.m[0];
    b_y = (double)sep_y * w_c_d / cam.p.m[5];

    for (o = 0; o + 12u <= size; o += 16u)
        if (viewcb_scan_is_origin(&cam, in, o))
            viewcb_offset_origins(out, in, cam.axis, b, cam.up, b_y, &o, 1u);

    return true;
}

/* Screen-space matrices (port of the DXVK fork's ScreenAffine profile, d3d11.stereoViewCbScreen).
 * Unreal's deferred shadow projection reconstructs each pixel's position with
 * ScreenToShadowMatrix = ScreenToTranslatedWorld * (shadow transform), a loose shader parameter,
 * not a view buffer field: left mono, every eye looks its shadows up with the centre camera and
 * they sit at the screen plane. A matrix M with M = STW * Y, STW one of the last views'
 * ScreenToTranslatedWorld and Y affine with orthogonal linear columns, gets
 * M' = A * S^-1 * A^-1 * M, A the view's screen-to-clip map. */
struct viewcb_screen_cam
{
    viewcb_mat stw, stw_inv, a, a_inv, p;
    float wcol[4];  /* STW's w column, the cheap pre-check on raw floats */
};

static pthread_mutex_t viewcb_screen_mutex = PTHREAD_MUTEX_INITIALIZER;
static struct
{
    struct viewcb_screen_cam cams[4];
    uint32_t count, next;
} viewcb_screen;

/* Slots (window bytes, offset) where a screen-space matrix passed the full test once: an
 * axis-aligned light and camera make a real shadow matrix's plain columns orthogonal too, and
 * in a known slot that must not snap the shadows to mono. Append-only, read without a lock. */
#define VIEWCB_SCREEN_SLOTS 64u
static uint64_t viewcb_screen_slot_keys[VIEWCB_SCREEN_SLOTS];
static uint32_t viewcb_screen_slot_count;
static pthread_mutex_t viewcb_screen_slot_mutex = PTHREAD_MUTEX_INITIALIZER;

static bool viewcb_env_flag(const char *name, bool def)
{
    char env[16];

    if (vkd3d_get_env_var(name, env, sizeof(env)) && env[0])
        return strcmp(env, "0") != 0;
    return def;
}

bool vkd3d_stereo_viewcb_screen_enabled(void)
{
    /* 0: not evaluated yet, 1: off, 2: on. */
    static uint32_t state;
    uint32_t v = vkd3d_atomic_uint32_load_explicit(&state, vkd3d_memory_order_acquire);

    if (!v)
    {
        v = viewcb_env_flag("VKD3D_STEREO_VIEWCB_SCREEN", true) ? 2u : 1u;
        vkd3d_atomic_uint32_store_explicit(&state, v, vkd3d_memory_order_release);
    }
    return v == 2u;
}

static void viewcb_record_screen_view(const struct viewcb_profile *prof, const uint8_t *p)
{
    static uint32_t warned, logged;
    struct viewcb_screen_cam cam;
    unsigned int i, r;

    if (!prof->screen_to_world || !vkd3d_stereo_viewcb_screen_enabled())
        return;

    cam.stw = viewcb_load(p, prof->screen_to_world);
    cam.p = viewcb_load(p, prof->projection);

    /* Screen (x * w, y * w, w, 1) to clip (x * w, y * w, z, w): z = P[2][2] w + P[3][2]. */
    memset(&cam.a, 0, sizeof(cam.a));
    cam.a.m[0] = 1.0;
    cam.a.m[5] = 1.0;
    cam.a.m[10] = cam.p.m[10];
    cam.a.m[11] = 1.0;
    cam.a.m[14] = cam.p.m[14];

    if (!viewcb_invert(&cam.stw, &cam.stw_inv) || !viewcb_invert(&cam.a, &cam.a_inv))
    {
        /* P[3][2] = 0 (no reversed-Z near term) makes A singular. */
        if (!vkd3d_atomic_uint32_exchange_explicit(&warned, 1u, vkd3d_memory_order_relaxed))
            WARN("Stereo: option A screen-space matrices: view skipped, screen-to-world or screen-to-clip "
                    "not invertible (P[2][2] %f, P[3][2] %f); its screen-space matrices stay mono.\n",
                    cam.p.m[10], cam.p.m[14]);
        return;
    }

    for (r = 0; r < 4; r++)
        cam.wcol[r] = (float)cam.stw.m[r * 4 + 3];

    pthread_mutex_lock(&viewcb_screen_mutex);

    for (i = 0; i < viewcb_screen.count; i++)
    {
        if (viewcb_nearly_equal(&viewcb_screen.cams[i].stw, &cam.stw, 1e-6))
        {
            viewcb_screen.cams[i] = cam;
            pthread_mutex_unlock(&viewcb_screen_mutex);
            return;
        }
    }

    viewcb_screen.cams[viewcb_screen.next] = cam;
    viewcb_screen.next = (viewcb_screen.next + 1u) % VIEWCB_COUNT(viewcb_screen.cams);
    if (viewcb_screen.count < VIEWCB_COUNT(viewcb_screen.cams))
        viewcb_screen.count++;
    /* A new view: "no screen-space matrix" verdicts cached against the old ones are stale. */
    vkd3d_atomic_uint32_increment(&viewcb_generation, vkd3d_memory_order_release);
    pthread_mutex_unlock(&viewcb_screen_mutex);

    if (!vkd3d_atomic_uint32_exchange_explicit(&logged, 1u, vkd3d_memory_order_relaxed))
        INFO("Stereo: option A screen-space matrices: first view recorded, w column (%f, %f, %f, %f).\n",
                cam.wcol[0], cam.wcol[1], cam.wcol[2], cam.wcol[3]);
}

/* M = STW * Y with Y affine: M's w column is STW's. */
static bool viewcb_screen_wcolumn(const struct viewcb_screen_cam *cam, const uint8_t *p, uint32_t offset)
{
    unsigned int r;
    float a, b;

    for (r = 0; r < 4; r++)
    {
        memcpy(&a, p + offset + 16u * r + 12u, sizeof(a));
        b = cam->wcol[r];
        if (!(fabsf(a - b) <= 1e-4f * (1.0f + fabsf(b))))
            return false;
    }
    return true;
}

static uint64_t viewcb_screen_slot_key(uint32_t size, uint32_t offset)
{
    return ((uint64_t)size << 32) | offset;
}

static bool viewcb_screen_slot_known(uint32_t size, uint32_t offset)
{
    uint32_t n = vkd3d_atomic_uint32_load_explicit(&viewcb_screen_slot_count, vkd3d_memory_order_acquire);
    uint64_t key = viewcb_screen_slot_key(size, offset);
    unsigned int i;

    for (i = 0; i < n; i++)
        if (viewcb_screen_slot_keys[i] == key)
            return true;
    return false;
}

static void viewcb_screen_slot_remember(uint32_t size, uint32_t offset)
{
    uint32_t n;

    if (viewcb_screen_slot_known(size, offset))
        return;

    pthread_mutex_lock(&viewcb_screen_slot_mutex);
    n = vkd3d_atomic_uint32_load_explicit(&viewcb_screen_slot_count, vkd3d_memory_order_relaxed);
    if (!viewcb_screen_slot_known(size, offset) && n < VIEWCB_SCREEN_SLOTS)
    {
        viewcb_screen_slot_keys[n] = viewcb_screen_slot_key(size, offset);
        vkd3d_atomic_uint32_store_explicit(&viewcb_screen_slot_count, n + 1u, vkd3d_memory_order_release);
    }
    pthread_mutex_unlock(&viewcb_screen_slot_mutex);
}

/* Y = STW^-1 * M affine with mutually orthogonal, non-zero linear columns; and M's own columns
 * not orthogonal (or the slot known), since identities, scale-biases and rigid transforms pass
 * the first test trivially. *plain: M's columns were plainly orthogonal. */
static bool viewcb_screen_classify(const struct viewcb_screen_cam *cam, const viewcb_mat *m,
        uint32_t size, uint32_t offset, bool *plain)
{
    viewcb_mat y, id;
    unsigned int c, i, j;
    double n[3], d;
    bool plain_orthogonal;

    y = viewcb_mul(&cam->stw_inv, m);

    if (!(fabs(y.m[3]) < 1e-3 && fabs(y.m[7]) < 1e-3 && fabs(y.m[11]) < 1e-3 && fabs(y.m[15] - 1.0) < 1e-3))
        return false;

    for (c = 0; c < 3; c++)
    {
        n[c] = sqrt(y.m[c] * y.m[c] + y.m[4 + c] * y.m[4 + c] + y.m[8 + c] * y.m[8 + c]);
        if (!(n[c] > 1e-9) || !isfinite(n[c]))
            return false;
    }

    for (i = 0; i < 3; i++)
    {
        for (j = i + 1; j < 3; j++)
        {
            d = y.m[i] * y.m[j] + y.m[4 + i] * y.m[4 + j] + y.m[8 + i] * y.m[8 + j];
            if (!(fabs(d) <= 2e-3 * n[i] * n[j]))
                return false;
        }
    }

    /* STW's rows are the camera axes scaled by 1/P[0][0], 1/P[1][1] and 1, so the test above is
     * column orthogonality of M under the metric diag(P00^2, P11^2, 1). A real screen-space
     * matrix mixes the camera axes, so its plain columns are not orthogonal. */
    for (c = 0; c < 3; c++)
        n[c] = sqrt(m->m[c] * m->m[c] + m->m[4 + c] * m->m[4 + c] + m->m[8 + c] * m->m[8 + c]);

    plain_orthogonal = true;
    for (i = 0; i < 3 && plain_orthogonal; i++)
    {
        for (j = i + 1; j < 3; j++)
        {
            d = m->m[i] * m->m[j] + m->m[4 + i] * m->m[4 + j] + m->m[8 + i] * m->m[8 + j];
            if (!(fabs(d) <= 2e-2 * n[i] * n[j]))
            {
                plain_orthogonal = false;
                break;
            }
        }
    }
    if (plain)
        *plain = plain_orthogonal;

    if (!plain_orthogonal)
        return true;

    /* In a slot that held a screen-space matrix before, keep it, but never an identity: shadow
     * matrices scale world units into texture space. */
    viewcb_identity(&id);
    return !viewcb_nearly_equal(m, &id, 1e-4) && viewcb_screen_slot_known(size, offset);
}

/* Offsets (any buffer size) where a screen-space matrix passed the full test: Unreal's spot and
 * per-object shadow projection shaders read the same FShadowProjectionShaderParameters as the
 * directional one, so their ScreenToShadowMatrix sits where the sun's was found. */
static bool viewcb_screen_offset_known(uint32_t offset)
{
    uint32_t n = vkd3d_atomic_uint32_load_explicit(&viewcb_screen_slot_count, vkd3d_memory_order_acquire);
    unsigned int i;

    for (i = 0; i < n; i++)
        if ((uint32_t)viewcb_screen_slot_keys[i] == offset)
            return true;
    return false;
}

/* VKD3D_STEREO_VIEWCB_SCREEN_SPOT=0 leaves perspective (spot light) shadow matrices mono. */
static bool viewcb_screen_spot_enabled(void)
{
    /* 0: not evaluated yet, 1: off, 2: on. */
    static uint32_t state;
    uint32_t v = vkd3d_atomic_uint32_load_explicit(&state, vkd3d_memory_order_acquire);

    if (!v)
    {
        v = viewcb_env_flag("VKD3D_STEREO_VIEWCB_SCREEN_SPOT", true) ? 2u : 1u;
        vkd3d_atomic_uint32_store_explicit(&state, v, vkd3d_memory_order_release);
    }
    return v == 2u;
}

/* Perspective (spot light) shadow: Y = STW^-1 * M = (translation) * light view * perspective *
 * scale-bias. Its w column is the light's forward axis, a unit vector; columns 0 and 1 are the
 * light's x and y axes scaled, plus a multiple of the forward axis from the texture scale-bias,
 * and orthogonal once that is removed; column 2 is parallel to the forward axis. *xy_ratio: the
 * x / y axis scale ratio. Port of the DXVK fork's screenSpotClassify. */
static bool viewcb_screen_spot_classify(const struct viewcb_screen_cam *cam, const uint8_t *p, uint32_t offset,
        double *xy_ratio)
{
    double w[4], c[3][3], n[3], rr[2][3], rn[2], wn, d;
    unsigned int k, r, i;
    float wc[4];
    viewcb_mat m, y;

    for (r = 0; r < 4; r++)
        memcpy(&wc[r], p + offset + 16u * r + 12u, sizeof(float));

    /* Cheap pre-check: Y's w column = STW^-1 * M's w column, unit in xyz */
    for (r = 0; r < 4; r++)
        w[r] = cam->stw_inv.m[r * 4 + 0] * wc[0] + cam->stw_inv.m[r * 4 + 1] * wc[1]
             + cam->stw_inv.m[r * 4 + 2] * wc[2] + cam->stw_inv.m[r * 4 + 3] * wc[3];

    wn = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (!(fabs(wn - 1.0) < 1e-3))
        return false;

    m = viewcb_load(p, offset);
    y = viewcb_mul(&cam->stw_inv, &m);
    for (k = 0; k < 3; k++)
    {
        for (r = 0; r < 3; r++)
            c[k][r] = y.m[r * 4 + k];
        n[k] = sqrt(c[k][0] * c[k][0] + c[k][1] * c[k][1] + c[k][2] * c[k][2]);
        if (!(n[k] > 1e-9) || !isfinite(n[k]))
            return false;
    }

    /* A texture scale-bias adds a multiple of w to x and y: compare what is left */
    for (k = 0; k < 2; k++)
    {
        d = (c[k][0] * w[0] + c[k][1] * w[1] + c[k][2] * w[2]) / (wn * wn);
        for (i = 0; i < 3; i++)
            rr[k][i] = c[k][i] - d * w[i];
        rn[k] = sqrt(rr[k][0] * rr[k][0] + rr[k][1] * rr[k][1] + rr[k][2] * rr[k][2]);
        if (!(rn[k] > 1e-6 * n[k]))
            return false;
    }

    if (!(fabs(rr[0][0] * rr[1][0] + rr[0][1] * rr[1][1] + rr[0][2] * rr[1][2]) <= 2e-3 * rn[0] * rn[1]))
        return false;

    if (xy_ratio)
        *xy_ratio = rn[0] / rn[1];

    /* column 2 parallel to the forward axis */
    return fabs(fabs(c[2][0] * w[0] + c[2][1] * w[1] + c[2][2] * w[2]) / wn - n[2]) <= 2e-3 * n[2];
}

/* Titles with no shadowed sun (indoor scenes lit by spot lights and a flashlight) never give the
 * spot search a known offset. Until a sun's matrix has matched, buffers up to 2 KB are tried at
 * every offset with a stricter test, and the (size, offset) slots it accepts are searched from
 * then on (DXVK fork a3f97fc9). */
#define VIEWCB_SPOT_SLOTS 64u
#define VIEWCB_SPOT_SEARCH_MAX_SIZE 2048u
static uint64_t viewcb_spot_slot_keys[VIEWCB_SPOT_SLOTS];
static uint32_t viewcb_spot_slot_count;
static pthread_mutex_t viewcb_spot_slot_mutex = PTHREAD_MUTEX_INITIALIZER;

static bool viewcb_spot_slot_known(uint32_t size, uint32_t offset)
{
    uint32_t n = vkd3d_atomic_uint32_load_explicit(&viewcb_spot_slot_count, vkd3d_memory_order_acquire);
    uint64_t key = viewcb_screen_slot_key(size, offset);
    unsigned int i;

    for (i = 0; i < n; i++)
        if (viewcb_spot_slot_keys[i] == key)
            return true;
    return false;
}

static void viewcb_spot_slot_remember(uint32_t size, uint32_t offset)
{
    uint32_t n;

    pthread_mutex_lock(&viewcb_spot_slot_mutex);
    n = vkd3d_atomic_uint32_load_explicit(&viewcb_spot_slot_count, vkd3d_memory_order_relaxed);
    if (!viewcb_spot_slot_known(size, offset) && n < VIEWCB_SPOT_SLOTS)
    {
        viewcb_spot_slot_keys[n] = viewcb_screen_slot_key(size, offset);
        vkd3d_atomic_uint32_store_explicit(&viewcb_spot_slot_count, n + 1u, vkd3d_memory_order_release);
        INFO("Stereo: option A spot shadow matrix slot learned without a sun (%u bytes, +%u).\n", size, offset);
    }
    pthread_mutex_unlock(&viewcb_spot_slot_mutex);
}

/* Stricter spot test for an offset no sun vouched for: M's w column (the camera's screen axes
 * dotted with the light's forward axis) has no exact zeros, since an affine transform read one
 * row late (w column 0, 0, 1, 0) passes the rest; the light's x and y axes are scaled alike (a
 * square shadow tile in an atlas of aspect at most 4); and M's plain columns mix the camera axes
 * (a constant block of zeros, ones and sizes does not). */
static bool viewcb_screen_spot_strict(const struct viewcb_screen_cam *cam, const uint8_t *p, uint32_t offset)
{
    unsigned int r, i, j, zeros = 0;
    double ratio = 0.0, mc[3], d;
    viewcb_mat m;
    float a;

    for (r = 0; r < 4; r++)
    {
        memcpy(&a, p + offset + 16u * r + 12u, sizeof(a));
        zeros += a == 0.0f ? 1u : 0u;
    }
    if (zeros >= 2u)
        return false;

    if (!viewcb_screen_spot_classify(cam, p, offset, &ratio) || !(ratio >= 0.25 && ratio <= 4.0))
        return false;

    m = viewcb_load(p, offset);
    for (i = 0; i < 3; i++)
    {
        mc[i] = sqrt(m.m[i] * m.m[i] + m.m[4 + i] * m.m[4 + i] + m.m[8 + i] * m.m[8 + i]);
        if (!(mc[i] > 1e-12) || !isfinite(mc[i]))
            return false;
    }

    for (i = 0; i < 3; i++)
    {
        for (j = i + 1; j < 3; j++)
        {
            d = m.m[i] * m.m[j] + m.m[4 + i] * m.m[4 + j] + m.m[8 + i] * m.m[8 + j];
            if (!(fabs(d) <= 2e-2 * mc[i] * mc[j]))
                return true;
        }
    }
    return false;
}

/* A spot matrix at this offset of a buffer this size. */
static bool viewcb_screen_spot_at(const struct viewcb_screen_cam *cam, const uint8_t *p, uint32_t size, uint32_t offset)
{
    if (!viewcb_screen_spot_enabled())
        return false;

    if (viewcb_screen_offset_known(offset) || viewcb_spot_slot_known(size, offset))
        return viewcb_screen_spot_classify(cam, p, offset, NULL);

    if (size > VIEWCB_SPOT_SEARCH_MAX_SIZE
            || vkd3d_atomic_uint32_load_explicit(&viewcb_screen_slot_count, vkd3d_memory_order_acquire)
            || !viewcb_screen_spot_strict(cam, p, offset))
        return false;

    viewcb_spot_slot_remember(size, offset);
    return true;
}

static uint32_t viewcb_screen_copy_cams(struct viewcb_screen_cam *out)
{
    uint32_t i, count;

    pthread_mutex_lock(&viewcb_screen_mutex);
    count = viewcb_screen.count;
    for (i = 0; i < count; i++)
        out[i] = viewcb_screen.cams[i];
    pthread_mutex_unlock(&viewcb_screen_mutex);
    return count;
}

static bool viewcb_screen_match(const uint8_t *p, uint32_t size)
{
    struct viewcb_screen_cam cams[4];
    uint32_t count, o, i;
    viewcb_mat m;

    if (size < 64u || !vkd3d_stereo_viewcb_screen_enabled()
            || !(count = viewcb_screen_copy_cams(cams)))
        return false;

    for (o = 0; o + 64u <= size; o += 16u)
    {
        for (i = 0; i < count; i++)
        {
            if (!viewcb_screen_wcolumn(&cams[i], p, o))
            {
                if (viewcb_screen_spot_at(&cams[i], p, size, o))
                    return true;
                continue;
            }
            m = viewcb_load(p, o);
            if (viewcb_screen_classify(&cams[i], &m, size, o, NULL))
                return true;
        }
    }
    return false;
}

/* VKD3D_STEREO_VIEWCB_SCREEN_LOG=1: logs the first matches, one per (window, offset). */
static void viewcb_screen_log_match(uint32_t size, uint32_t offset, const viewcb_mat *m)
{
    static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
    static uint64_t seen[48];
    static uint32_t seen_count;
    static int enabled = -1;
    uint64_t key = viewcb_screen_slot_key(size, offset);
    unsigned int i;

    if (enabled < 0)
        enabled = viewcb_env_flag("VKD3D_STEREO_VIEWCB_SCREEN_LOG", false);
    if (!enabled)
        return;

    pthread_mutex_lock(&mutex);
    for (i = 0; i < seen_count; i++)
        if (seen[i] == key)
            break;
    if (i < seen_count || seen_count >= VIEWCB_COUNT(seen))
    {
        pthread_mutex_unlock(&mutex);
        return;
    }
    seen[seen_count++] = key;
    pthread_mutex_unlock(&mutex);

    INFO("Stereo: screen-space match %u bytes +%u: %f %f %f %f | %f %f %f %f | %f %f %f %f | %f %f %f %f\n",
            size, offset, m->m[0], m->m[1], m->m[2], m->m[3], m->m[4], m->m[5], m->m[6], m->m[7],
            m->m[8], m->m[9], m->m[10], m->m[11], m->m[12], m->m[13], m->m[14], m->m[15]);
}

static bool viewcb_screen_patch(const uint8_t *in, uint32_t size, float sep, float sep_y, float w_c, uint8_t *out)
{
    static uint32_t logged;
    struct viewcb_screen_cam cams[4];
    viewcb_mat m, s, s_inv, r;
    uint32_t count, o, i;
    bool any = false, plain;

    count = viewcb_screen_copy_cams(cams);

    for (o = 0; o + 64u <= size; o += 16u)
    {
        for (i = 0; i < count; i++)
        {
            if (!viewcb_screen_wcolumn(&cams[i], in, o))
            {
                if (!viewcb_screen_spot_at(&cams[i], in, size, o))
                    continue;
                m = viewcb_load(in, o);
            }
            else
            {
                m = viewcb_load(in, o);
                plain = false;
                if (!viewcb_screen_classify(&cams[i], &m, size, o, &plain))
                    continue;
                if (!plain)
                    viewcb_screen_slot_remember(size, o);
            }

            /* In the eye's sheared clip space: M' = A * S^-1 * A^-1 * M. */
            if (!viewcb_shear(&cams[i].p, sep, sep_y, w_c, &s, &s_inv))
                return any;

            r = viewcb_mul(&cams[i].a, &s_inv);
            r = viewcb_mul(&r, &cams[i].a_inv);
            r = viewcb_mul(&r, &m);
            viewcb_store(out, o, &r);
            any = true;
            viewcb_screen_log_match(size, o, &m);

            if (vkd3d_atomic_uint32_load_explicit(&logged, vkd3d_memory_order_relaxed) < 16u &&
                    vkd3d_atomic_uint32_increment(&logged, vkd3d_memory_order_relaxed) <= 16u)
                INFO("Stereo: option A screen-space matrix patched (%u bytes, +%u, view %u, sep %f).\n",
                        size, o, i, sep);

            o += 48u;
            break;
        }
    }
    return any;
}

/* The profile's projection: stored, or derived from V and VP. */
static bool viewcb_projection_of(const struct viewcb_profile *prof, const uint8_t *p, viewcb_mat *proj)
{
    viewcb_mat v, v_inv, vp;

    if (prof->match != VIEWCB_MATCH_VIEW_PROJECTION)
    {
        *proj = viewcb_load(p, prof->projection);
        return true;
    }

    v = viewcb_load(p, prof->signature);
    if (!viewcb_invert(&v, &v_inv))
        return false;

    vp = viewcb_load(p, prof->product);
    *proj = viewcb_mul(&v_inv, &vp);
    return true;
}

/* Unity's _Time is (t / 20, t, t * 2, t * 3) with t > 0 once a scene runs. */
static bool viewcb_is_time(const uint8_t *p, uint32_t offset)
{
    float t[4];

    memcpy(t, p + offset, sizeof(t));
    return t[1] > 0.0f && isfinite(t[1]) && t[2] == 2.0f * t[1]
            && fabsf(t[3] - 3.0f * t[1]) <= 1e-5f * t[3]
            && fabsf(20.0f * t[0] - t[1]) <= 1e-5f * t[1];
}

static bool viewcb_match_profile(const struct viewcb_profile *prof, const uint8_t *p)
{
    viewcb_mat proj, v, vp, ref, zero;
    float origin[3];
    unsigned int i, c;
    bool ret;

    if (prof->match == VIEWCB_MATCH_CAMERA_ORIGIN)
    {
        if (prof->time != VIEWCB_NONE && !viewcb_is_time(p, prof->time))
            return false;

        memcpy(origin, p + prof->signature, sizeof(origin));

        pthread_mutex_lock(&viewcb_camera_mutex);
        ret = viewcb_camera.valid;
        for (c = 0; c < 3 && ret; c++)
            if (!(fabsf(origin[c] - viewcb_camera.origin[c]) <= 1e-3f * (1.0f + fabsf(viewcb_camera.origin[c]))))
                ret = false;
        pthread_mutex_unlock(&viewcb_camera_mutex);
        return ret;
    }

    if (prof->match == VIEWCB_MATCH_VIEW_PROJECTION)
    {
        memset(&zero, 0, sizeof(zero));
        proj = viewcb_load(p, prof->projection);
        v = viewcb_load(p, prof->signature);
        /* Shadow-map cube faces and spot lights render square. */
        return viewcb_nearly_equal(&proj, &zero, 0.0) && viewcb_is_rigid(&v)
                && viewcb_projection_of(prof, p, &proj) && viewcb_is_perspective(&proj)
                && fabs(fabs(proj.m[0]) - fabs(proj.m[5])) > 1e-3 * fabs(proj.m[5]);
    }

    proj = viewcb_load(p, prof->projection);
    if (!viewcb_is_perspective(&proj))
        return false;

    v = viewcb_load(p, prof->signature);

    if (prof->match == VIEWCB_MATCH_INVERSE)
    {
        if (!viewcb_is_inverse(&proj, &v))
            return false;
        if (prof->origin_check && prof->axis != VIEWCB_NONE)
        {
            float o[3];

            ref = viewcb_load(p, prof->axis);
            memcpy(o, p + prof->origin_check, sizeof(o));
            for (c = 0; c < 3; c++)
                if (!(fabs(ref.m[12 + c] - (double)o[c]) <= 1e-3 * (1.0 + fabs((double)o[c]))))
                    return false;
            if (prof->forward_check)
            {
                memcpy(o, p + prof->forward_check, sizeof(o));
                for (c = 0; c < 3; c++)
                    if (!(fabs(ref.m[8 + c] - (double)o[c]) <= 1e-3))
                        return false;
            }
        }

        /* The first field (Unreal's TranslatedWorldToClip) must be a rigid transform times the
         * projection. Other Unreal buffers carry the same projection pair at the same offsets
         * with unrelated members in front (screen sizes, integers); shearing those as matrices
         * corrupted the screen-space constants of whole frames. */
        if (prof->field_count && prof->fields[0].kind == VIEWCB_OUT && !prof->fields[0].prev)
        {
            viewcb_mat proj_inv, rigid;

            ref = viewcb_load(p, prof->fields[0].offset);
            if (!viewcb_invert(&proj, &proj_inv))
                return false;
            rigid = viewcb_mul(&ref, &proj_inv);
            if (!viewcb_is_rigid(&rigid))
                return false;
        }
        return true;
    }

    if (prof->match == VIEWCB_MATCH_RIGID)
        return viewcb_is_rigid(&v);

    /* Rotation rows of V * P against the view-projection's. */
    vp = viewcb_mul(&v, &proj);
    ref = viewcb_load(p, prof->product);

    for (i = 0; i < 12; i++)
        if (!(fabs(vp.m[i] - ref.m[i]) <= 1e-3 * (1.0 + fabs(ref.m[i]))))
            return false;
    return viewcb_is_rigid(&v);
}

static void viewcb_record_camera(const struct viewcb_profile *prof, const uint8_t *p)
{
    viewcb_mat v, vp, vp_inv, proj;
    unsigned int c;

    if (!prof->record_camera)
        return;

    /* The eye is the point the view-projection maps to w = 0, x = y = 0:
     * [c, 1] is proportional to e_z * VP^-1 (row 2 of the inverse). */
    v = viewcb_load(p, prof->signature);
    vp = viewcb_load(p, prof->product);

    if (!viewcb_invert(&vp, &vp_inv) || fabs(vp_inv.m[11]) < 1e-12)
        return;

    if (!viewcb_projection_of(prof, p, &proj))
        return;

    pthread_mutex_lock(&viewcb_camera_mutex);
    for (c = 0; c < 3; c++)
    {
        viewcb_camera.origin[c] = (float)(vp_inv.m[8 + c] / vp_inv.m[11]);
        viewcb_camera.axis[c] = (float)v.m[c * 4];  /* view x axis in world: column 0 of the rotation */
        viewcb_camera.up[c] = (float)v.m[c * 4 + 1];  /* view y axis: column 1 */
    }
    viewcb_camera.p00 = proj.m[0];
    viewcb_camera.p11 = proj.m[5];
    viewcb_camera.valid = true;
    vkd3d_atomic_uint32_increment(&viewcb_generation, vkd3d_memory_order_release);
    pthread_mutex_unlock(&viewcb_camera_mutex);
}

static const struct viewcb_profile *viewcb_get_profile(int32_t profile)
{
    if (profile < 0 || (uint32_t)profile >= VIEWCB_COUNT(viewcb_profiles))
        return NULL;
    return &viewcb_profiles[profile];
}

uint32_t vkd3d_stereo_viewcb_window(size_t available, uint32_t declared)
{
    if (!declared)
        return 0u;

    /* A declaration is a whole number of float4 constants in DXBC, but may end mid-float4 in
     * DXIL: the shader still reads the whole last register. */
    if (declared != VKD3D_STEREO_VIEWCB_DECLARED_UNKNOWN && available > ((uint64_t)declared + 15u) / 16u * 16u)
        available = ((uint64_t)declared + 15u) / 16u * 16u;
    if (available > VKD3D_STEREO_VIEWCB_WINDOW_MAX)
        available = VKD3D_STEREO_VIEWCB_WINDOW_MAX;
    return (uint32_t)available & ~15u;
}

uint32_t vkd3d_stereo_viewcb_camera_generation(void)
{
    return vkd3d_atomic_uint32_load_explicit(&viewcb_generation, vkd3d_memory_order_acquire);
}

bool vkd3d_stereo_viewcb_scan_finds_camera(const void *data, uint32_t size)
{
    viewcb_mat v, vp, proj, vp_inv, p_inv;

    /* What viewcb_scan_match would record, without recording it. */
    return size >= VIEWCB_SCAN_MIN_SIZE && vkd3d_stereo_viewcb_scan_enabled()
            && viewcb_scan_find_camera(data, size, &v, &vp, &proj)
            && viewcb_invert(&vp, &vp_inv) && viewcb_invert(&proj, &p_inv) && fabs(vp_inv.m[11]) >= 1e-12;
}

int32_t vkd3d_stereo_viewcb_match(const void *data, uint32_t size, bool exact_size)
{
    const struct viewcb_profile *prof;
    const uint8_t *p = data;
    unsigned int i;

    for (i = 0; i < VIEWCB_COUNT(viewcb_profiles); i++)
    {
        prof = &viewcb_profiles[i];

        if (prof->match == VIEWCB_MATCH_SCAN)
        {
            if (viewcb_scan_match(p, size))
                return (int32_t)i;
            continue;
        }

        /* Tried by vkd3d_stereo_viewcb_match_screen, after every view buffer layout. */
        if (prof->match == VIEWCB_MATCH_SCREEN_AFFINE)
            continue;

        if ((exact_size ? prof->size != size : prof->size > size) || !viewcb_match_profile(prof, p))
            continue;

        viewcb_record_camera(prof, p);
        viewcb_record_screen_view(prof, p);
        return (int32_t)i;
    }

    return -1;
}

int32_t vkd3d_stereo_viewcb_match_screen(const void *data, uint32_t size)
{
    unsigned int i;

    for (i = 0; i < VIEWCB_COUNT(viewcb_profiles); i++)
        if (viewcb_profiles[i].match == VIEWCB_MATCH_SCREEN_AFFINE)
            return viewcb_screen_match(data, size) ? (int32_t)i : -1;
    return -1;
}

/* A first look at a fixed profile through 64 bytes read in place, so that a root CBV that is
 * no view buffer costs no copy of the whole layout out of upload memory. */
static bool viewcb_fixed_candidate(const struct viewcb_profile *prof, const uint8_t *src)
{
    static const viewcb_mat zero;
    viewcb_mat m;

    if (prof->match == VIEWCB_MATCH_CAMERA_ORIGIN)
        return true;

    m = viewcb_load(src, prof->projection);
    if (prof->match == VIEWCB_MATCH_VIEW_PROJECTION)
        return viewcb_nearly_equal(&m, &zero, 0.0);
    return viewcb_is_perspective(&m);
}

int32_t vkd3d_stereo_viewcb_match_fixed(const void *src, size_t available, uint32_t min_size, void *staging)
{
    const struct viewcb_profile *prof;
    unsigned int i;

    for (i = 0; i < VIEWCB_COUNT(viewcb_profiles); i++)
    {
        prof = &viewcb_profiles[i];

        if (prof->match == VIEWCB_MATCH_SCAN || prof->match == VIEWCB_MATCH_SCREEN_AFFINE || prof->size < min_size || prof->size > available
                || !viewcb_fixed_candidate(prof, src))
            continue;

        memcpy(staging, src, prof->size);
        if (!viewcb_match_profile(prof, staging))
            continue;

        viewcb_record_camera(prof, staging);
        viewcb_record_screen_view(prof, staging);
        return (int32_t)i;
    }

    return -1;
}

uint32_t vkd3d_stereo_viewcb_patch_size(int32_t profile, uint32_t size)
{
    const struct viewcb_profile *prof = viewcb_get_profile(profile);

    if (!prof)
        return 0u;
    return prof->match == VIEWCB_MATCH_SCAN || prof->match == VIEWCB_MATCH_SCREEN_AFFINE ? size : prof->size;
}

bool vkd3d_stereo_viewcb_profile_shears(int32_t profile)
{
    const struct viewcb_profile *prof = viewcb_get_profile(profile);

    return prof && prof->shear;
}

const char *vkd3d_stereo_viewcb_profile_name(int32_t profile)
{
    const struct viewcb_profile *prof = viewcb_get_profile(profile);

    return prof ? prof->name : "none";
}

bool vkd3d_stereo_viewcb_patch(int32_t profile, const void *src, uint32_t size, float sep, float sep_y,
        float prev_sep, float prev_sep_y, float w_c, float prev_w_c, void *dst)
{
    viewcb_mat proj, prev_proj, s, s_inv, sp, sp_inv, m, mp, mp_inv, r, t;
    const struct viewcb_profile *prof;
    const struct viewcb_field *f;
    const uint8_t *in = src;
    double p00, p11, w_c_d = w_c, prev_w_c_d = prev_w_c;
    uint8_t *out = dst;
    float axis[3], up[3];
    unsigned int i;
    bool valid;

    if (!(prof = viewcb_get_profile(profile)))
        return false;

    if (prof->match == VIEWCB_MATCH_SCAN)
    {
        memcpy(out, in, size);
        return viewcb_scan_patch(in, size, sep, sep_y, prev_sep, prev_sep_y, w_c, prev_w_c, out);
    }

    if (prof->match == VIEWCB_MATCH_SCREEN_AFFINE)
    {
        memcpy(out, in, size);
        return viewcb_screen_patch(in, size, sep, sep_y, w_c, out);
    }

    memcpy(out, in, prof->size);

    if (prof->projection == VIEWCB_NONE)
    {
        /* Origin only: the camera's projection and axes come from the cache. */
        pthread_mutex_lock(&viewcb_camera_mutex);
        valid = viewcb_camera.valid;
        memcpy(axis, viewcb_camera.axis, sizeof(axis));
        memcpy(up, viewcb_camera.up, sizeof(up));
        p00 = viewcb_camera.p00;
        p11 = viewcb_camera.p11;
        pthread_mutex_unlock(&viewcb_camera_mutex);

        if (!valid)
            return false;

        viewcb_offset_origins(out, in, axis, (double)sep * w_c_d / p00, up, (double)sep_y * w_c_d / p11,
                prof->origins, prof->origin_count);
        return true;
    }

    if (!viewcb_projection_of(prof, in, &proj))
        return false;

    prev_proj = prof->prev_projection != VIEWCB_NONE ? viewcb_load(in, prof->prev_projection) : proj;
    if (!viewcb_is_perspective(&prev_proj))
        prev_proj = proj;

    viewcb_note_depth_projection(&proj);

    /* Previous-frame matrices: the previous frame's eye and plane, so a moving viewer or a
     * moving auto-convergence plane is no motion. */
    if (!viewcb_shear(&proj, sep, sep_y, w_c_d, &s, &s_inv) ||
            !viewcb_shear(&prev_proj, prev_sep, prev_sep_y, prev_w_c_d, &sp, &sp_inv))
        return false;

    for (i = 0; i < prof->field_count; i++)
    {
        f = &prof->fields[i];
        m = viewcb_load(in, f->offset);

        switch (f->kind)
        {
            case VIEWCB_OUT:
                r = viewcb_mul(&m, f->prev ? &sp : &s);
                break;

            case VIEWCB_IN:
                r = viewcb_mul(f->prev ? &sp_inv : &s_inv, &m);
                break;

            case VIEWCB_IN_CHECKED:
                if (!viewcb_is_inverse(f->prev ? &prev_proj : &proj, &m))
                    continue;
                r = viewcb_mul(f->prev ? &sp_inv : &s_inv, &m);
                break;

            case VIEWCB_SCREEN_IN:
                mp = viewcb_load(in, f->partner);
                if (!viewcb_invert(&mp, &mp_inv))
                    continue;
                t = viewcb_mul(&m, &mp);
                t = viewcb_mul(&t, f->prev ? &sp_inv : &s_inv);
                r = viewcb_mul(&t, &mp_inv);
                break;

            case VIEWCB_CLIP_TO_CLIP:
            default:
                t = viewcb_mul(&s_inv, &m);
                r = viewcb_mul(&t, &sp);
                break;
        }

        viewcb_store(out, f->offset, &r);
    }

    /* The shear is a camera moved b = sep * w_c / P[0][0] along view +x and
     * b_y = sep_y * w_c / P[1][1] along view +y, plus an image shift. Passes that start rays or
     * view vectors at the camera need the eye's origin too; PreViewTranslation stays, so
     * translated world keeps the centre camera's frame. Rows 0 and 1 of the camera-to-world
     * matrix are the right and up axes. */
    if (prof->axis != VIEWCB_NONE)
    {
        memcpy(axis, in + prof->axis, sizeof(axis));
        memcpy(up, in + prof->axis + 16u, sizeof(up));
        viewcb_offset_origins(out, in, axis, (double)sep * w_c_d / proj.m[0], up, (double)sep_y * w_c_d / proj.m[5],
                prof->origins, prof->origin_count);
    }

    if (prof->prev_axis != VIEWCB_NONE)
    {
        memcpy(axis, in + prof->prev_axis, sizeof(axis));
        memcpy(up, in + prof->prev_axis + 16u, sizeof(up));
        viewcb_offset_origins(out, in, axis, (double)prev_sep * prev_w_c_d / prev_proj.m[0], up,
                (double)prev_sep_y * prev_w_c_d / prev_proj.m[5], prof->prev_origins, prof->prev_origin_count);
    }

    return true;
}
