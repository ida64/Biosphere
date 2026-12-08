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
#include "bpc_shim.h"
#include <stratosphere/sf/sf_mitm_dispatch.h>

/* Forwarding shims. */
Result bpcGetEventFwd(Service *s, u32 cmd_id, u32 target, Handle *out_event) {
    return serviceMitmDispatchIn(s, cmd_id, target,
        .out_handle_attrs = { SfOutHandleAttr_HipcCopy },
        .out_handles = out_event,
    );
}

Result bpcGetPowerButtonFwd(Service *s, bool *out_pushed) {
    u8 pushed = 0;
    Result rc = serviceMitmDispatchOut(s, 14, pushed);
    if (R_SUCCEEDED(rc) && out_pushed) *out_pushed = pushed & 1;
    return rc;
}
