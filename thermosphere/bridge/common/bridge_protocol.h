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
 * What Horizon (the "host": it has the network) and Linux (the "guest") tell each other through the
 * hypervisor's mailbox (see thermosphere's hvisor_guest_mailbox.hpp), to give the guest TCP connections
 * to the outside world and the outside world TCP connections to the guest.
 *
 * Each message: a header, then a payload (for some types). Connections are numbered by whoever creates
 * them, the host setting BRIDGE_HOST_CONNECTION_BIT in its numbers.
 *
 * Flow control: one sends at most BRIDGE_WINDOW bytes of data on a connection that the other hasn't
 * acknowledged (BRIDGE_ACK) yet; one acknowledges data once it's been handed over to the local socket.
 */

#pragma once

#include <stdint.h>

#define BRIDGE_MAX_MESSAGE_SIZE     0x1000u
#define BRIDGE_WINDOW               (256u * 1024u)
#define BRIDGE_HOST_CONNECTION_BIT  0x80000000u

enum bridge_message_type {
    /* Either way, when starting: forget every connection there is */
    BRIDGE_RESET = 1,
    /* Guest to host: connect to the IPv4 address in the payload (4 bytes, network order), port "value" */
    BRIDGE_CONNECT,
    /* Host to guest: someone connected to us, connect to the guest's port "value" */
    BRIDGE_INCOMING,
    /* Answer to the two above: "value" is 0 if connected, an errno value otherwise (and the connection is gone) */
    BRIDGE_CONNECTED,
    /* Data (the payload) on a connection */
    BRIDGE_DATA,
    /* "value" more bytes of the data sent on a connection were handed over */
    BRIDGE_ACK,
    /* The connection is gone, after the data sent so far */
    BRIDGE_CLOSE,
    /* Guest to host: resolve the host name in the payload (not NUL-terminated); "connection" is the query number */
    BRIDGE_RESOLVE,
    /* Host to guest: answer to BRIDGE_RESOLVE: "value" IPv4 addresses (4 bytes each, network order) in the payload */
    BRIDGE_RESOLVED,
};

struct bridge_header {
    uint8_t type;
    uint8_t reserved[3];
    uint32_t connection;
    uint32_t value;
    uint32_t reserved2;
};

#define BRIDGE_MAX_PAYLOAD_SIZE (BRIDGE_MAX_MESSAGE_SIZE - sizeof(struct bridge_header))
