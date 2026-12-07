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

#include <arpa/inet.h>
#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "bridge_host.h"

#define MAX_RESOLVED_ADDRESSES  16
#define LISTEN_RETRY_SECONDS    2

static uint16_t g_public_port;
static uint16_t g_guest_port;
static int g_listen_socket = -1;
static time_t g_last_listen_attempt;
static uint32_t g_next_connection = 1;

static time_t monotonic_seconds(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return now.tv_sec;
}

static void connect_outgoing(uint32_t id, const void *address, uint16_t port)
{
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0 || !bridge_set_non_blocking(fd)) {
        if (fd >= 0) {
            close(fd);
        }
        bridge_send(BRIDGE_CONNECTED, id, EMFILE, NULL, 0);
        return;
    }

    struct sockaddr_in destination = { .sin_family = AF_INET, .sin_port = htons(port) };
    memcpy(&destination.sin_addr.s_addr, address, 4);
    if (connect(fd, (const struct sockaddr *)&destination, sizeof(destination)) != 0 && errno != EINPROGRESS) {
        const int error = errno;
        close(fd);
        bridge_send(BRIDGE_CONNECTED, id, error, NULL, 0);
        return;
    }

    /* The core tells the guest once it's connected */
    if (!bridge_add_connection(id, fd, BRIDGE_CONNECTING)) {
        close(fd);
        bridge_send(BRIDGE_CONNECTED, id, EMFILE, NULL, 0);
    }
}

static void resolve(uint32_t id, const char *name, size_t name_length)
{
    char host[256];
    if (name_length >= sizeof(host)) {
        bridge_send(BRIDGE_RESOLVED, id, 0, NULL, 0);
        return;
    }
    memcpy(host, name, name_length);
    host[name_length] = '\0';

    uint8_t addresses[4 * MAX_RESOLVED_ADDRESSES];
    uint32_t count = 0;

    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
    struct addrinfo *result = NULL;
    if (getaddrinfo(host, NULL, &hints, &result) == 0) {
        for (const struct addrinfo *info = result; info != NULL && count < MAX_RESOLVED_ADDRESSES; info = info->ai_next) {
            if (info->ai_family == AF_INET) {
                const struct sockaddr_in *address = (const struct sockaddr_in *)info->ai_addr;
                memcpy(addresses + 4 * count, &address->sin_addr.s_addr, 4);
                count++;
            }
        }
        freeaddrinfo(result);
    }

    bridge_send(BRIDGE_RESOLVED, id, count, addresses, 4 * count);
}

static void on_message(const struct bridge_header *header, const void *payload, size_t payload_size)
{
    switch (header->type) {
        case BRIDGE_CONNECT:
            if (payload_size == 4 && (header->connection & BRIDGE_HOST_CONNECTION_BIT) == 0) {
                connect_outgoing(header->connection, payload, (uint16_t)header->value);
            }
            break;

        case BRIDGE_RESOLVE:
            resolve(header->connection, payload, payload_size);
            break;

        default:
            break;
    }
}

static void open_listen_socket(void)
{
    g_last_listen_attempt = monotonic_seconds();

    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return;
    }

    const int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    const struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(g_public_port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(fd, (const struct sockaddr *)&local, sizeof(local)) != 0 || listen(fd, 8) != 0 || !bridge_set_non_blocking(fd)) {
        close(fd);
        return;
    }
    g_listen_socket = fd;
}

static void accept_incoming(void)
{
    const int fd = accept(g_listen_socket, NULL, NULL);
    if (fd < 0) {
        return;
    }

    const uint32_t id = BRIDGE_HOST_CONNECTION_BIT | g_next_connection;
    g_next_connection = (g_next_connection + 1) & ~BRIDGE_HOST_CONNECTION_BIT;

    if (!bridge_add_connection(id, fd, BRIDGE_WAITING_FOR_PEER)) {
        close(fd);
        return;
    }
    bridge_send(BRIDGE_INCOMING, id, g_guest_port, NULL, 0);
}

static int get_poll_fds(struct pollfd *fds, int max)
{
    (void)max;

    /* The network may come and go (sleep, Wi-Fi): we keep trying */
    if (g_listen_socket < 0 && monotonic_seconds() - g_last_listen_attempt >= LISTEN_RETRY_SECONDS) {
        open_listen_socket();
    }
    if (g_listen_socket < 0) {
        return 0;
    }

    fds[0] = (struct pollfd){ .fd = g_listen_socket, .events = POLLIN };
    return 1;
}

static void on_poll_events(const struct pollfd *fds, int count)
{
    if (count == 0) {
        return;
    }

    if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
        close(g_listen_socket);
        g_listen_socket = -1;
    } else if (fds[0].revents & POLLIN) {
        accept_incoming();
    }
}

static const struct bridge_role g_role = {
    .on_message = on_message,
    .get_poll_fds = get_poll_fds,
    .on_poll_events = on_poll_events,
};

void bridge_host_initialize(const struct bridge_transport *transport, uint16_t public_port, uint16_t guest_port)
{
    g_public_port = public_port;
    g_guest_port = guest_port;
    bridge_initialize(transport, &g_role);
    bridge_send(BRIDGE_RESET, 0, 0, NULL, 0);
}
