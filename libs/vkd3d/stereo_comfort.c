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
#include "stereo_comfort_zone.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Comfort-zone sizing of the tracked separation and the disparity ceiling. Port of the DXVK
 * fork's XR_DXR_stereo_comfort path (DxvkStereoXr's comfort block, D3D11SwapChain::
 * ApplyStereoComfort / UpdateStereoCeiling) and DxvkStereoCeiling.
 *
 * The D3D11 route gets the zone from XrStereoComfortDXR on xrLocateViews. The D3D12 route
 * weaves through a bridge host that never locates views, so the zone is computed here with
 * the runtime's own u_stereo_comfort_compute (vendored, stereo_comfort_zone.c), from the
 * viewer distance of the tracked eyes on the bridge's page: their mean |z|, low-passed with
 * a 0.5 s time constant (the page carries unsmoothed tracker samples). The eye separation is
 * the runtime's constant 0.063 m, as the runtime itself uses.
 *
 * The shift is x_clip += sep * (w - w_c), so the eyes' images of a point at infinity differ
 * by |sep_r - sep_l| clip units, i.e. |sep_r - sep_l| * W metres on the glass, W the window
 * half-width the shifts are derived over. With raw (pre-gain) shifts:
 *   gain cap    = behind_disparity_m / (|raw_r - raw_l| * W)   (infinite when behind is)
 *   gain        = min(VKD3D_STEREO_GAIN, cap)
 *   budgets     front = front_disparity_m / (2 W), behind = behind_disparity_m / (2 W)
 *               (0 when infinite), total = front + behind when behind is finite, else 0.
 *
 * Disparity ceiling (M3-AUTOCONV-DESIGN §6b in the DXVK fork): with the plane at raw nearness
 * q_c the between-eye disparity of content at nearness q is (sep_r - sep_l)(1 - q / q_c) in
 * NDC, half that as a fraction of the width. From the auto-convergence estimator's p98
 * (q_near) and p2 (q_far) while it is locked:
 *   behind = 1/2 |sep_r - sep_l| (1 - q_far / q_c), front = 1/2 |sep_r - sep_l| (q_near / q_c - 1)
 *   s* = min(1, B_total / total, B_behind / behind, B_front / front)
 * followed by a critically damped spring (tau 1.5 s, 0.05 s after a confirmed cut of the
 * convergence filter), engaging at s* < 0.97 and releasing once every spread is below 0.9 x
 * its budget. Its scale multiplies sep_l, sep_r and sep_y. Budgets: the zone's, or with
 * VKD3D_STEREO_COMFORT=off the DXVK fork's defaults 12 % total, 6 % behind, 6 % front. */

#define COMFORT_VIEWER_TAU_S 0.5
#define CEILING_ENGAGE_BELOW 0.97f
#define CEILING_RELEASE_FACTOR 0.90f
#define CEILING_SCALE_FLOOR 1.0e-3f
#define CEILING_FAST_DONE_DELTA 0.01f
#define CEILING_FAST_MAX_S 0.4f
#define CEILING_DT_MAX_S 0.5f
/* d3d11.stereoDisparityBudget / ...Behind / ...Front defaults. */
#define CEILING_DEFAULT_TOTAL 0.12f
#define CEILING_DEFAULT_BEHIND 0.06f
#define CEILING_DEFAULT_FRONT 0.06f
/* StereoCeilingTauSeconds and d3d11.stereoAutoConvTauCut. */
#define CEILING_TAU_S 1.5f
#define CEILING_TAU_CUT_S 0.05f

static const char *comfort_zone_name(uint32_t zone)
{
    switch (zone)
    {
        case U_STEREO_COMFORT_ZONE_SHIBATA:
            return "shibata";
        case U_STEREO_COMFORT_ZONE_PERCIVAL:
            return "percival";
        case U_STEREO_COMFORT_ZONE_CUSTOM:
            return "diopters";
        default:
            return "off";
    }
}

static void ceiling_reset(struct vkd3d_stereo_ceiling *c)
{
    memset(c, 0, sizeof(*c));
    c->budget_total = CEILING_DEFAULT_TOTAL;
    c->budget_behind = CEILING_DEFAULT_BEHIND;
    c->budget_front = CEILING_DEFAULT_FRONT;
    c->tau = CEILING_TAU_S;
    c->tau_cut = CEILING_TAU_CUT_S;
    c->scale = 1.0f;
    c->target = 1.0f;
}

void vkd3d_stereo_comfort_init(struct d3d12_device *device)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    enum u_stereo_comfort_zone zone;
    char env[64];
    float custom;
    double depth;

    stereo->comfort_zone = U_STEREO_COMFORT_ZONE_PERCIVAL;
    stereo->comfort_custom = 0.0f;
    stereo->comfort_depth = 1.0f;
    stereo->gain_applied = stereo->gain;
    stereo->comfort_cap = INFINITY;
    stereo->ceiling_enabled = true;
    ceiling_reset(&stereo->ceiling);

    if (vkd3d_get_env_var("VKD3D_STEREO_COMFORT", env, sizeof(env)) && env[0])
    {
        if (!strcmp(env, "off") || !strcmp(env, "0"))
            stereo->comfort_zone = 0;
        else if (!strcmp(env, "runtime"))
            INFO("Stereo: VKD3D_STEREO_COMFORT=runtime: no runtime zone on the D3D12 route, using percival "
                    "(the runtime's default).\n");
        else if (u_stereo_comfort_parse_zone(env, &zone, &custom))
        {
            stereo->comfort_zone = zone;
            stereo->comfort_custom = zone == U_STEREO_COMFORT_ZONE_CUSTOM ? custom : 0.0f;
        }
        else
            WARN("Unknown VKD3D_STEREO_COMFORT '%s', expected percival|shibata|<diopters>|off. Using percival.\n", env);
    }

    if (vkd3d_get_env_var("VKD3D_STEREO_COMFORT_DEPTH", env, sizeof(env)) && env[0])
    {
        depth = strtod(env, NULL);
        if (depth > 0.0 && depth <= 1.0)
            stereo->comfort_depth = (float)depth;
        else
            WARN("VKD3D_STEREO_COMFORT_DEPTH '%s' outside (0, 1]. Using 1.\n", env);
    }

    if (vkd3d_get_env_var("VKD3D_STEREO_CEILING", env, sizeof(env)) && env[0])
        stereo->ceiling_enabled = strtoul(env, NULL, 0) != 0;

    INFO("Stereo: comfort zone %s (custom %f D, depth %f), disparity ceiling %s.\n",
            comfort_zone_name(stereo->comfort_zone), stereo->comfort_custom, stereo->comfort_depth,
            stereo->ceiling_enabled ? "on" : "off");
}

void vkd3d_stereo_comfort_viewer_sample(struct vkd3d_stereo_device_state *stereo, float viewer_m)
{
    uint64_t now_ns = vkd3d_get_current_time_ns();
    double dt, alpha;

    if (!isfinite(viewer_m) || !(viewer_m > 0.0f))
        return;

    if (!stereo->viewer_valid)
    {
        stereo->viewer_m = viewer_m;
        stereo->viewer_valid = true;
    }
    else
    {
        /* One-pole low-pass over the time since the last used sample. */
        dt = (double)(now_ns - stereo->viewer_ns) * 1e-9;
        alpha = 1.0 - exp(-dt / COMFORT_VIEWER_TAU_S);
        stereo->viewer_m += (float)(alpha * (viewer_m - stereo->viewer_m));
    }
    stereo->viewer_ns = now_ns;
}

static float ceiling_target(const struct vkd3d_stereo_ceiling *c)
{
    float s = 1.0f;

    if (c->budget_total > 0.0f && c->spread_total > 0.0f)
        s = min(s, c->budget_total / c->spread_total);
    if (c->budget_behind > 0.0f && c->spread_behind > 0.0f)
        s = min(s, c->budget_behind / c->spread_behind);
    if (c->budget_front > 0.0f && c->spread_front > 0.0f)
        s = min(s, c->budget_front / c->spread_front);

    if (!isfinite(s))
        s = 1.0f;
    return s < CEILING_SCALE_FLOOR ? CEILING_SCALE_FLOOR : s > 1.0f ? 1.0f : s;
}

static bool ceiling_within_release(const struct vkd3d_stereo_ceiling *c)
{
    bool ok = true;

    if (c->budget_total > 0.0f)
        ok = ok && c->spread_total < CEILING_RELEASE_FACTOR * c->budget_total;
    if (c->budget_behind > 0.0f)
        ok = ok && c->spread_behind < CEILING_RELEASE_FACTOR * c->budget_behind;
    if (c->budget_front > 0.0f)
        ok = ok && c->spread_front < CEILING_RELEASE_FACTOR * c->budget_front;
    return ok;
}

/* DxvkStereoCeiling::update. The spread is already in c->spread_*. */
static float ceiling_update(struct vkd3d_stereo_ceiling *c, uint32_t cuts, float dt_s)
{
    double w, y0, v0, k, e, y, v, dt;
    float star, tau, scale;

    star = ceiling_target(c);

    /* Hysteresis: a scene hovering at the limit must not flicker the gain. */
    if (!c->engaged)
    {
        if (star < CEILING_ENGAGE_BELOW)
        {
            c->engaged = true;
            c->transition = true;
        }
    }
    else if (ceiling_within_release(c))
    {
        c->engaged = false;
        c->transition = true;
    }

    c->target = c->engaged ? star : 1.0f;

    /* A confirmed cut in the convergence filter: follow fast, as it does. */
    if (!c->have_cuts)
    {
        c->have_cuts = true;
        c->last_cuts = cuts;
    }
    else if (cuts != c->last_cuts)
    {
        c->last_cuts = cuts;
        c->fast = true;
        c->fast_elapsed = 0.0f;
    }

    dt = isfinite(dt_s) ? (dt_s < 0.0f ? 0.0 : dt_s > CEILING_DT_MAX_S ? CEILING_DT_MAX_S : dt_s) : 0.0;
    tau = c->fast ? (c->tau_cut > 0.0f ? c->tau_cut : 0.05f) : (c->tau > 0.0f ? c->tau : 1.5f);

    /* Exact critically damped spring (u_lift_autoconv_filter_step): y = x - target,
     * y(t) = (y0 + (v0 + w y0) t) e^-wt, v(t) = (v0 - w (v0 + w y0) t) e^-wt. */
    w = 1.0 / (double)tau;
    y0 = (double)c->scale - (double)c->target;
    v0 = (double)c->velocity;
    k = v0 + w * y0;
    e = exp(-w * dt);
    y = (y0 + k * dt) * e;
    v = (v0 - w * k * dt) * e;

    /* One-way: never above the user's gain. */
    scale = (float)((double)c->target + y);
    c->scale = scale < CEILING_SCALE_FLOOR ? CEILING_SCALE_FLOOR : scale > 1.0f ? 1.0f : scale;
    c->velocity = (float)v;

    if (c->fast)
    {
        c->fast_elapsed += (float)dt;
        if (fabsf(c->scale - c->target) < CEILING_FAST_DONE_DELTA || c->fast_elapsed > CEILING_FAST_MAX_S)
        {
            c->fast = false;
            /* Drop the fast follower's speed before the slow spring takes over. */
            c->velocity = 0.0f;
        }
    }

    return c->scale;
}

void vkd3d_stereo_comfort_apply(struct d3d12_device *device)
{
    struct vkd3d_stereo_device_state *stereo = &device->stereo;
    struct vkd3d_stereo_ceiling *c = &stereo->ceiling;
    float gain, cap, w_half, dsep, sep_l, sep_r, sep_y, scale, half_sep, q_near, q_far, q_plane;
    struct u_stereo_comfort zone;
    uint64_t now_ns;
    bool unbounded, log;
    uint32_t cuts;
    float dt;

    /* Fixed +-VKD3D_STEREO_SEP until the page delivers: no zone, no ceiling. */
    if (!stereo->raw_valid)
        return;

    now_ns = vkd3d_get_current_time_ns();
    dt = stereo->ceiling_ns ? (float)((double)(now_ns - stereo->ceiling_ns) * 1e-9) : 0.0f;
    stereo->ceiling_ns = now_ns;

    gain = stereo->gain;
    w_half = stereo->raw_half_w;

    if (stereo->comfort_zone && stereo->viewer_valid && w_half > 0.0f && isfinite(w_half))
    {
        u_stereo_comfort_compute((enum u_stereo_comfort_zone)stereo->comfort_zone, stereo->comfort_custom,
                stereo->viewer_m, stereo->comfort_depth, &zone);

        if (isfinite(zone.front_disparity_m) && zone.front_disparity_m > 0.0f)
        {
            dsep = fabsf(stereo->raw_sep_r - stereo->raw_sep_l);
            unbounded = !isfinite(zone.behind_disparity_m);
            cap = unbounded || !(dsep * w_half > 0.0f) ? INFINITY : zone.behind_disparity_m / (dsep * w_half);

            stereo->comfort_cap = cap;
            stereo->comfort_budget_front = zone.front_disparity_m / (2.0f * w_half);
            stereo->comfort_budget_behind = unbounded ? INFINITY : zone.behind_disparity_m / (2.0f * w_half);

            if (cap > 0.0f && cap < gain)
                gain = cap;

            /* The zone is the ceiling's budget (0 switches a term off: an unbounded behind side). */
            c->budget_front = stereo->comfort_budget_front;
            c->budget_behind = unbounded ? 0.0f : stereo->comfort_budget_behind;
            c->budget_total = unbounded ? 0.0f : c->budget_front + c->budget_behind;

            /* Once when comfort starts, then on a 10 % change of the applied gain or 5 cm of viewer. */
            log = !stereo->comfort_logged ||
                    fabsf(gain - stereo->comfort_logged_gain) > 0.1f * stereo->comfort_logged_gain ||
                    fabsf(zone.viewer_m - stereo->comfort_logged_viewer) > 0.05f;
            if (log)
            {
                INFO("Stereo comfort: viewer %f m, gain %f (option %f, zone cap %f), budget front %f behind %f "
                        "of the width (zone %s, %f / %f D, window half-width %f m).\n",
                        zone.viewer_m, gain, stereo->gain, cap, stereo->comfort_budget_front,
                        stereo->comfort_budget_behind, comfort_zone_name(zone.zone), zone.front_diopters,
                        zone.behind_diopters, w_half);
                stereo->comfort_logged = true;
                stereo->comfort_logged_gain = gain;
                stereo->comfort_logged_viewer = zone.viewer_m;
            }
        }
    }

    stereo->gain_applied = gain;
    sep_l = stereo->raw_sep_l * gain;
    sep_r = stereo->raw_sep_r * gain;
    sep_y = stereo->vertical ? stereo->raw_sep_y * gain : 0.0f;

    /* The ceiling over the unscaled separation. With no measurable spread s* = 1 and the
     * follower releases on its own time constant. */
    scale = 1.0f;
    if (stereo->ceiling_enabled)
    {
        c->spread_front = c->spread_behind = c->spread_total = 0.0f;
        if (vkd3d_stereo_autoconv_spread_inputs(device, &q_near, &q_far, &q_plane, &cuts) &&
                q_plane > 0.0f && isfinite(q_plane) && isfinite(q_near) && isfinite(q_far))
        {
            half_sep = 0.5f * fabsf(sep_r - sep_l);
            c->spread_behind = max(0.0f, half_sep * (1.0f - q_far / q_plane));
            c->spread_front = max(0.0f, half_sep * (q_near / q_plane - 1.0f));
            c->spread_total = c->spread_behind + c->spread_front;
        }

        scale = ceiling_update(c, cuts, dt);
        if (!(scale > 0.0f) || scale > 1.0f)
            scale = 1.0f;

        if (c->transition)
        {
            INFO("Stereo ceiling: %s, spread %f (front %f behind %f), budget %f (behind %f front %f), "
                    "scale %f target %f.\n", c->engaged ? "engaged" : "released", c->spread_total,
                    c->spread_front, c->spread_behind, c->budget_total, c->budget_behind, c->budget_front,
                    c->scale, c->target);
            c->transition = false;
        }
    }

    if (!isfinite(sep_l * scale) || !isfinite(sep_r * scale) || !isfinite(sep_y * scale))
        return;

    stereo->sep_l = sep_l * scale;
    stereo->sep_r = sep_r * scale;
    stereo->sep_y = sep_y * scale;
}
