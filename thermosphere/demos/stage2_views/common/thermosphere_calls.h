/*
 * Copyright (c) Atmosphère-NX
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once
#include <switch.h>
#include <string.h>

/* Thermosphère's calls, through svcCallSecureMonitor (see thermosphere/src/hvisor_stage2_views.hpp, hvisor_hot_swap.hpp) */
#define THERMOSPHERE_VIEW_HOOK      0xC6000020ull
#define THERMOSPHERE_VIEW_STATUS    0xC6000021ull
#define THERMOSPHERE_NOTE           0xC6000015ull

enum {
    ViewState_None    = 0,
    ViewState_Pending = 1,
    ViewState_Active  = 2,
    ViewState_Failed  = 3,
};

static inline u64 thermosphereCall(u64 function_id, u64 x1, u64 x2, u64 x3, u64 out[3]) {
    SecmonArgs args = {0};
    args.X[0] = function_id;
    args.X[1] = x1;
    args.X[2] = x2;
    args.X[3] = x3;
    svcCallSecureMonitor(&args);
    if (out) {
        out[0] = args.X[1];
        out[1] = args.X[2];
        out[2] = args.X[3];
    }
    return args.X[0];
}

/* A line in Thermosphère's log: "note from process <pid>: <tag> a b c" */
static inline void thermosphereNote(const char *tag, u64 a, u64 b, u64 c) {
    u64 packed = 0;
    size_t len = strlen(tag);
    memcpy(&packed, tag, len < sizeof(packed) ? len : sizeof(packed));
    SecmonArgs args = {0};
    args.X[0] = THERMOSPHERE_NOTE;
    args.X[1] = packed;
    args.X[2] = a;
    args.X[3] = b;
    args.X[4] = c;
    svcCallSecureMonitor(&args);
}
