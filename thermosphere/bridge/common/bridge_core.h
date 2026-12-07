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
 * What both ends of the bridge do the same way: carrying the data of TCP connections between local
 * sockets and the mailbox (see bridge_protocol.h), one poll loop for everything. What's specific to
 * each end (how connections start, name resolution) is up to its "role".
 */

#pragma once

#include <poll.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bridge_protocol.h"

#define BRIDGE_MAX_CONNECTIONS 64

struct bridge_transport {
    /* 0 if sent, -EAGAIN if there's no room for it right now, another negative errno value on failure */
    int (*send)(const void *message, size_t size);
    /* Size of the message received, 0 if there was none, a negative errno value on failure */
    int (*receive)(void *buffer, size_t size);
};

struct bridge_role {
    /* Messages the core doesn't handle (it handles data, acknowledgements, CONNECTED and CLOSE) */
    void (*on_message)(const struct bridge_header *header, const void *payload, size_t payload_size);
    /* Sockets of its own to poll: returns how many it put in "fds" (at most "max") */
    int (*get_poll_fds)(struct pollfd *fds, int max);
    /* What happened to them */
    void (*on_poll_events)(const struct pollfd *fds, int count);
};

enum bridge_connection_state {
    /* Local socket connected, waiting for the other end to be (BRIDGE_CONNECTED) */
    BRIDGE_WAITING_FOR_PEER,
    /* Local socket connecting (non-blocking connect), the other end waiting for us */
    BRIDGE_CONNECTING,
    BRIDGE_OPEN,
};

void bridge_initialize(const struct bridge_transport *transport, const struct bridge_role *role);

/* Queues the message if the mailbox is full: messages always arrive in order */
void bridge_send(uint8_t type, uint32_t connection, uint32_t value, const void *payload, size_t payload_size);

/* Takes ownership of the socket (made non-blocking). False if there's no room for another connection. */
bool bridge_add_connection(uint32_t id, int fd, enum bridge_connection_state state);

/* Closes every connection (sending nothing) */
void bridge_reset(void);

/* Carries everything there is to carry, forever */
void bridge_run(void);

/* Fails if the socket can't be made non-blocking */
bool bridge_set_non_blocking(int fd);
