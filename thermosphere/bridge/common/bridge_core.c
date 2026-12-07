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

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "bridge_core.h"

/* Messages received per loop, not to starve the sockets */
#define MAX_MESSAGES_PER_RUN    256
/* Queued messages beyond which we stop reading from sockets, until the other end catches up */
#define MAX_QUEUED_MESSAGES     64
/* Acknowledge data in chunks at least that big (or once all of it was handed over) */
#define ACK_THRESHOLD           (32u * 1024u)
#define MAX_ROLE_FDS            8

struct connection {
    bool used;
    uint32_t id;
    int fd;
    enum bridge_connection_state state;

    /* From the other end, not handed over to the socket yet: [offset, size) */
    uint8_t *pending;
    size_t pending_offset;
    size_t pending_size;
    size_t pending_capacity;

    /* Sent, not acknowledged */
    uint32_t in_flight;
    /* Handed over, not acknowledged */
    uint32_t to_ack;
    /* The other end closed it: close once what's pending is handed over */
    bool closing;
};

struct queued_message {
    struct queued_message *next;
    size_t size;
    uint8_t data[];
};

static const struct bridge_transport *g_transport;
static const struct bridge_role *g_role;
static struct connection g_connections[BRIDGE_MAX_CONNECTIONS];

static struct queued_message *g_queue_head;
static struct queued_message *g_queue_tail;
static size_t g_queue_length;

static uint8_t g_message[BRIDGE_MAX_MESSAGE_SIZE];

bool bridge_set_non_blocking(int fd)
{
    const int flags = fcntl(fd, F_GETFL, 0);
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

void bridge_initialize(const struct bridge_transport *transport, const struct bridge_role *role)
{
    g_transport = transport;
    g_role = role;
}

static void flush_queue(void)
{
    while (g_queue_head != NULL) {
        if (g_transport->send(g_queue_head->data, g_queue_head->size) == -EAGAIN) {
            return;
        }

        /* Sent, or failed: either way, it's gone */
        struct queued_message *sent = g_queue_head;
        g_queue_head = sent->next;
        if (g_queue_head == NULL) {
            g_queue_tail = NULL;
        }
        g_queue_length--;
        free(sent);
    }
}

void bridge_send(uint8_t type, uint32_t connection, uint32_t value, const void *payload, size_t payload_size)
{
    struct bridge_header header = { .type = type, .connection = connection, .value = value };
    const size_t size = sizeof(header) + payload_size;

    if (g_queue_head == NULL) {
        memcpy(g_message, &header, sizeof(header));
        if (payload_size != 0) {
            memcpy(g_message + sizeof(header), payload, payload_size);
        }
        if (g_transport->send(g_message, size) != -EAGAIN) {
            return;
        }
    }

    struct queued_message *message = malloc(sizeof(*message) + size);
    if (message == NULL) {
        return;
    }
    message->next = NULL;
    message->size = size;
    memcpy(message->data, &header, sizeof(header));
    if (payload_size != 0) {
        memcpy(message->data + sizeof(header), payload, payload_size);
    }

    if (g_queue_tail != NULL) {
        g_queue_tail->next = message;
    } else {
        g_queue_head = message;
    }
    g_queue_tail = message;
    g_queue_length++;
}

static struct connection *find_connection(uint32_t id)
{
    for (size_t i = 0; i < BRIDGE_MAX_CONNECTIONS; i++) {
        if (g_connections[i].used && g_connections[i].id == id) {
            return &g_connections[i];
        }
    }
    return NULL;
}

bool bridge_add_connection(uint32_t id, int fd, enum bridge_connection_state state)
{
    for (size_t i = 0; i < BRIDGE_MAX_CONNECTIONS; i++) {
        struct connection *c = &g_connections[i];
        if (!c->used) {
            if (!bridge_set_non_blocking(fd)) {
                return false;
            }
            memset(c, 0, sizeof(*c));
            c->used = true;
            c->id = id;
            c->fd = fd;
            c->state = state;
            return true;
        }
    }
    return false;
}

static void free_connection(struct connection *c)
{
    close(c->fd);
    free(c->pending);
    memset(c, 0, sizeof(*c));
}

void bridge_reset(void)
{
    for (size_t i = 0; i < BRIDGE_MAX_CONNECTIONS; i++) {
        if (g_connections[i].used) {
            free_connection(&g_connections[i]);
        }
    }
}

static void close_connection(struct connection *c)
{
    bridge_send(BRIDGE_CLOSE, c->id, 0, NULL, 0);
    free_connection(c);
}

static bool append_pending(struct connection *c, const void *data, size_t size)
{
    /* Compact, then grow if needed */
    if (c->pending_offset != 0) {
        memmove(c->pending, c->pending + c->pending_offset, c->pending_size - c->pending_offset);
        c->pending_size -= c->pending_offset;
        c->pending_offset = 0;
    }
    if (c->pending_size + size > c->pending_capacity) {
        size_t capacity = c->pending_capacity != 0 ? c->pending_capacity : 0x4000;
        while (capacity < c->pending_size + size) {
            capacity *= 2;
        }
        uint8_t *pending = realloc(c->pending, capacity);
        if (pending == NULL) {
            return false;
        }
        c->pending = pending;
        c->pending_capacity = capacity;
    }

    memcpy(c->pending + c->pending_size, data, size);
    c->pending_size += size;
    return true;
}

/* Returns false if the connection is gone */
static bool write_pending(struct connection *c)
{
    while (c->pending_offset < c->pending_size) {
        const ssize_t written = send(c->fd, c->pending + c->pending_offset, c->pending_size - c->pending_offset, 0);
        if (written < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            /* The other end closed it already, or will learn now */
            if (c->closing) {
                free_connection(c);
            } else {
                close_connection(c);
            }
            return false;
        }
        c->pending_offset += written;
        c->to_ack += written;
    }

    const bool empty = c->pending_offset == c->pending_size;
    if (c->to_ack != 0 && (c->to_ack >= ACK_THRESHOLD || empty)) {
        bridge_send(BRIDGE_ACK, c->id, c->to_ack, NULL, 0);
        c->to_ack = 0;
    }

    if (empty && c->closing) {
        free_connection(c);
        return false;
    }
    return true;
}

/* Returns false if the connection is gone */
static bool read_socket(struct connection *c)
{
    uint8_t buffer[BRIDGE_MAX_PAYLOAD_SIZE];
    const size_t room = BRIDGE_WINDOW - c->in_flight;
    const size_t size = room < sizeof(buffer) ? room : sizeof(buffer);

    const ssize_t received = recv(c->fd, buffer, size, 0);
    if (received > 0) {
        bridge_send(BRIDGE_DATA, c->id, 0, buffer, received);
        c->in_flight += received;
        return true;
    } else if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return true;
    } else {
        close_connection(c);
        return false;
    }
}

static void finish_connecting(struct connection *c)
{
    int error = 0;
    socklen_t length = sizeof(error);
    if (getsockopt(c->fd, SOL_SOCKET, SO_ERROR, &error, &length) != 0) {
        error = errno;
    }

    bridge_send(BRIDGE_CONNECTED, c->id, (uint32_t)error, NULL, 0);
    if (error != 0) {
        free_connection(c);
    } else {
        c->state = BRIDGE_OPEN;
    }
}

static void handle_message(const struct bridge_header *header, const uint8_t *payload, size_t payload_size)
{
    struct connection *c = find_connection(header->connection);

    switch (header->type) {
        case BRIDGE_DATA:
            if (c != NULL && !c->closing) {
                if (!append_pending(c, payload, payload_size)) {
                    close_connection(c);
                } else {
                    write_pending(c);
                }
            }
            break;

        case BRIDGE_ACK:
            if (c != NULL) {
                c->in_flight = header->value <= c->in_flight ? c->in_flight - header->value : 0;
            }
            break;

        case BRIDGE_CLOSE:
            if (c != NULL) {
                c->closing = true;
                write_pending(c);
            }
            break;

        case BRIDGE_CONNECTED:
            if (c != NULL && c->state == BRIDGE_WAITING_FOR_PEER) {
                if (header->value == 0) {
                    c->state = BRIDGE_OPEN;
                } else {
                    free_connection(c);
                }
            }
            break;

        case BRIDGE_RESET:
            bridge_reset();
            g_role->on_message(header, payload, payload_size);
            break;

        default:
            g_role->on_message(header, payload, payload_size);
            break;
    }
}

/* Returns how many messages were received */
static int receive_messages(void)
{
    static uint8_t buffer[BRIDGE_MAX_MESSAGE_SIZE] __attribute__((aligned(BRIDGE_MAX_MESSAGE_SIZE)));

    int count = 0;
    for (; count < MAX_MESSAGES_PER_RUN; count++) {
        const int size = g_transport->receive(buffer, sizeof(buffer));
        if (size <= 0) {
            break;
        }
        if ((size_t)size < sizeof(struct bridge_header)) {
            continue;
        }

        struct bridge_header header;
        memcpy(&header, buffer, sizeof(header));
        handle_message(&header, buffer + sizeof(header), size - sizeof(header));
    }
    return count;
}

/* Returns whether anything happened */
static bool run_once(int timeout_ms)
{
    struct pollfd fds[BRIDGE_MAX_CONNECTIONS + MAX_ROLE_FDS];
    struct connection *polled[BRIDGE_MAX_CONNECTIONS];
    int count = 0;

    const bool can_send = g_queue_length < MAX_QUEUED_MESSAGES;
    for (size_t i = 0; i < BRIDGE_MAX_CONNECTIONS; i++) {
        struct connection *c = &g_connections[i];
        if (!c->used) {
            continue;
        }

        short events = 0;
        if (c->state == BRIDGE_CONNECTING) {
            events = POLLOUT;
        } else if (c->state == BRIDGE_OPEN) {
            if (can_send && !c->closing && c->in_flight < BRIDGE_WINDOW) {
                events |= POLLIN;
            }
            if (c->pending_offset < c->pending_size) {
                events |= POLLOUT;
            }
        }

        if (events != 0) {
            fds[count] = (struct pollfd){ .fd = c->fd, .events = events };
            polled[count] = c;
            count++;
        }
    }

    const int connection_count = count;
    count += g_role->get_poll_fds(fds + count, MAX_ROLE_FDS);

    const bool polled_something = poll(fds, count, timeout_ms) > 0;
    if (polled_something) {
        for (int i = 0; i < connection_count; i++) {
            struct connection *c = polled[i];
            const short revents = fds[i].revents;
            if (revents == 0 || !c->used) {
                continue;
            }

            if (c->state == BRIDGE_CONNECTING) {
                finish_connecting(c);
                continue;
            }
            if ((revents & POLLOUT) && !write_pending(c)) {
                continue;
            }
            /* Only when we asked for it: we may be waiting for the other end to acknowledge data */
            if ((fds[i].events & POLLIN) && (revents & (POLLIN | POLLHUP | POLLERR)) && c->used) {
                read_socket(c);
            }
        }

        g_role->on_poll_events(fds + connection_count, count - connection_count);
    }

    const bool received_something = receive_messages() != 0;
    flush_queue();
    return polled_something || received_something;
}

void bridge_run(void)
{
    /* Nothing tells us about messages: we look every millisecond, every 10 once nothing happened for a while */
    unsigned idle_runs = 0;
    for (;;) {
        idle_runs = run_once(idle_runs > 1000 ? 10 : 1) ? 0 : idle_runs + 1;
    }
}
