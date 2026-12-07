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

/*
 * Horizon's end of the bridge (see bridge_protocol.h), plain BSD sockets: connects where the guest asks,
 * resolves names for it, and forwards connections to a port of ours to a port of the guest's.
 */

#pragma once

#include <stdint.h>

#include "../common/bridge_core.h"

/* Connections to public_port (on every interface) go to the guest's guest_port. Then call bridge_run. */
void bridge_host_initialize(const struct bridge_transport *transport, uint16_t public_port, uint16_t guest_port);
