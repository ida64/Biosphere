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
 * The guest's end of the bridge (see bridge_protocol.h): gives Linux TCP connections to the outside world
 * and name resolution through Horizon, and the outside world connections to Linux's own ports.
 *
 *  - Outgoing TCP connections are redirected to us by netfilter
 *    (iptables -t nat -A OUTPUT -p tcp ! -d 127.0.0.0/8 -j REDIRECT --to-ports 1081): we ask Horizon to connect
 *    where they were going (SO_ORIGINAL_DST).
 *  - DNS queries (UDP, 127.0.0.1:53): A records come from Horizon's resolver, other types get no answer.
 *  - Connections Horizon accepts for us (BRIDGE_INCOMING) go to 127.0.0.1, on the port it says.
 *
 * Talks to the hypervisor through /dev/thmsbridge, or, for tests, to a SOCK_SEQPACKET socket at $BRIDGE_SOCKET.
 */

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/netfilter_ipv4.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "../common/bridge_core.h"

#define PROXY_PORT          1081
#define DNS_PORT            53
#define MAX_DNS_QUERIES     32
#define MAX_DNS_MESSAGE     512
#define DNS_HEADER_SIZE     12
#define DNS_TTL             60

static int g_mailbox = -1;
static bool g_mailbox_is_socket;
static int g_proxy_socket = -1;
static int g_dns_socket = -1;
static uint32_t g_next_connection = 1;

struct dns_query {
    bool used;
    uint32_t id;
    struct sockaddr_in client;
    uint8_t message[MAX_DNS_MESSAGE];
    size_t question_end;
    time_t time;
};

static struct dns_query g_dns_queries[MAX_DNS_QUERIES];
static uint32_t g_next_dns_query = 1;

/* Transport */

static int mailbox_send(const void *message, size_t size)
{
    const ssize_t ret = g_mailbox_is_socket ? send(g_mailbox, message, size, MSG_DONTWAIT) : write(g_mailbox, message, size);
    if (ret < 0) {
        return (errno == EAGAIN || errno == EWOULDBLOCK) ? -EAGAIN : -errno;
    }
    return 0;
}

static int mailbox_receive(void *buffer, size_t size)
{
    const ssize_t ret = g_mailbox_is_socket ? recv(g_mailbox, buffer, size, MSG_DONTWAIT) : read(g_mailbox, buffer, size);
    if (ret < 0) {
        return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -errno;
    }
    return (int)ret;
}

static const struct bridge_transport g_transport = {
    .send = mailbox_send,
    .receive = mailbox_receive,
};

/* Outgoing connections */

static void accept_proxied_connection(void)
{
    const int fd = accept(g_proxy_socket, NULL, NULL);
    if (fd < 0) {
        return;
    }

    struct sockaddr_in destination;
    socklen_t length = sizeof(destination);
    if (getsockopt(fd, SOL_IP, SO_ORIGINAL_DST, &destination, &length) != 0) {
        close(fd);
        return;
    }

    const uint32_t id = g_next_connection;
    g_next_connection = (g_next_connection + 1) & ~BRIDGE_HOST_CONNECTION_BIT;
    if (g_next_connection == 0) {
        g_next_connection = 1;
    }

    if (!bridge_add_connection(id, fd, BRIDGE_WAITING_FOR_PEER)) {
        close(fd);
        return;
    }
    bridge_send(BRIDGE_CONNECT, id, ntohs(destination.sin_port), &destination.sin_addr.s_addr, 4);
}

/* Incoming connections */

static void connect_incoming(uint32_t id, uint16_t port)
{
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0 || !bridge_set_non_blocking(fd)) {
        if (fd >= 0) {
            close(fd);
        }
        bridge_send(BRIDGE_CONNECTED, id, EMFILE, NULL, 0);
        return;
    }

    const struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(INADDR_LOOPBACK),
    };
    if (connect(fd, (const struct sockaddr *)&address, sizeof(address)) != 0 && errno != EINPROGRESS) {
        const int error = errno;
        close(fd);
        bridge_send(BRIDGE_CONNECTED, id, error, NULL, 0);
        return;
    }

    /* The core tells the other end once it's connected */
    if (!bridge_add_connection(id, fd, BRIDGE_CONNECTING)) {
        close(fd);
        bridge_send(BRIDGE_CONNECTED, id, EMFILE, NULL, 0);
    }
}

/* DNS */

static void send_dns_answer(struct dns_query *query, uint16_t flags, const uint8_t *addresses, uint32_t count)
{
    uint8_t answer[MAX_DNS_MESSAGE];
    size_t size = query->question_end;
    memcpy(answer, query->message, size);

    /* Response, recursion available; same id, opcode and RD as the query */
    answer[2] = 0x80 | (query->message[2] & 0x79);
    answer[3] = 0x80 | (flags & 0x0F);
    answer[6] = 0;
    answer[7] = 0;
    answer[8] = answer[9] = answer[10] = answer[11] = 0;

    uint16_t answers = 0;
    for (uint32_t i = 0; i < count && size + 16 <= sizeof(answer); i++) {
        const uint8_t record[16] = {
            0xC0, DNS_HEADER_SIZE,      /* the name in the question */
            0x00, 0x01, 0x00, 0x01,     /* A, IN */
            0x00, 0x00, 0x00, DNS_TTL,
            0x00, 0x04,
            addresses[4 * i], addresses[4 * i + 1], addresses[4 * i + 2], addresses[4 * i + 3],
        };
        memcpy(answer + size, record, sizeof(record));
        size += sizeof(record);
        answers++;
    }
    answer[6] = answers >> 8;
    answer[7] = answers & 0xFF;

    sendto(g_dns_socket, answer, size, 0, (const struct sockaddr *)&query->client, sizeof(query->client));
    query->used = false;
}

static void handle_dns_query(void)
{
    struct dns_query query = { .used = true, .time = time(NULL) };
    socklen_t length = sizeof(query.client);
    const ssize_t size = recvfrom(g_dns_socket, query.message, sizeof(query.message), 0, (struct sockaddr *)&query.client, &length);
    if (size < DNS_HEADER_SIZE) {
        return;
    }

    /* One question, standard query */
    const uint8_t *m = query.message;
    if ((m[2] & 0xF8) != 0 || m[4] != 0 || m[5] != 1) {
        return;
    }

    /* The name, as a dotted string */
    char name[256];
    size_t name_length = 0;
    size_t offset = DNS_HEADER_SIZE;
    while (offset < (size_t)size && m[offset] != 0) {
        const size_t label = m[offset];
        if ((label & 0xC0) != 0 || offset + 1 + label > (size_t)size || name_length + label + 1 >= sizeof(name)) {
            return;
        }
        if (name_length != 0) {
            name[name_length++] = '.';
        }
        memcpy(name + name_length, m + offset + 1, label);
        name_length += label;
        offset += 1 + label;
    }
    if (offset + 5 > (size_t)size) {
        return;
    }
    const uint16_t type = (m[offset + 1] << 8) | m[offset + 2];
    query.question_end = offset + 5;

    /* We only know IPv4 addresses: anything else has no answer */
    if (type != 1) {
        send_dns_answer(&query, 0, NULL, 0);
        return;
    }

    struct dns_query *slot = NULL;
    for (size_t i = 0; i < MAX_DNS_QUERIES; i++) {
        /* Forget queries Horizon never answered */
        if (g_dns_queries[i].used && time(NULL) - g_dns_queries[i].time > 30) {
            g_dns_queries[i].used = false;
        }
        if (!g_dns_queries[i].used && slot == NULL) {
            slot = &g_dns_queries[i];
        }
    }
    if (slot == NULL) {
        return;
    }

    query.id = g_next_dns_query++;
    *slot = query;
    bridge_send(BRIDGE_RESOLVE, query.id, 0, name, name_length);
}

static void handle_dns_answer(uint32_t id, const uint8_t *addresses, uint32_t count)
{
    for (size_t i = 0; i < MAX_DNS_QUERIES; i++) {
        if (g_dns_queries[i].used && g_dns_queries[i].id == id) {
            /* NXDOMAIN if there's no address */
            send_dns_answer(&g_dns_queries[i], count == 0 ? 3 : 0, addresses, count);
            return;
        }
    }
}

/* Role */

static void on_message(const struct bridge_header *header, const void *payload, size_t payload_size)
{
    switch (header->type) {
        case BRIDGE_INCOMING:
            connect_incoming(header->connection, (uint16_t)header->value);
            break;

        case BRIDGE_RESOLVED:
            if (header->value <= payload_size / 4) {
                handle_dns_answer(header->connection, payload, header->value);
            }
            break;

        case BRIDGE_RESET:
            fprintf(stderr, "thmsbridged: Horizon's end (re)started\n");
            break;

        default:
            break;
    }
}

static int get_poll_fds(struct pollfd *fds, int max)
{
    (void)max;
    fds[0] = (struct pollfd){ .fd = g_proxy_socket, .events = POLLIN };
    fds[1] = (struct pollfd){ .fd = g_dns_socket, .events = POLLIN };
    return 2;
}

static void on_poll_events(const struct pollfd *fds, int count)
{
    (void)count;
    if (fds[0].revents & POLLIN) {
        accept_proxied_connection();
    }
    if (fds[1].revents & POLLIN) {
        handle_dns_query();
    }
}

static const struct bridge_role g_role = {
    .on_message = on_message,
    .get_poll_fds = get_poll_fds,
    .on_poll_events = on_poll_events,
};

/* Setup */

static int open_mailbox(void)
{
    const char *path = getenv("BRIDGE_SOCKET");
    if (path == NULL) {
        return open("/dev/thmsbridge", O_RDWR | O_NONBLOCK);
    }

    g_mailbox_is_socket = true;
    const int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
    struct sockaddr_un address = { .sun_family = AF_UNIX };
    strncpy(address.sun_path, path, sizeof(address.sun_path) - 1);
    if (fd < 0 || connect(fd, (const struct sockaddr *)&address, sizeof(address)) != 0) {
        return -1;
    }
    return fd;
}

static int open_listening_socket(int type, uint32_t address, uint16_t port)
{
    const int fd = socket(AF_INET, type, 0);
    if (fd < 0) {
        return -1;
    }

    const int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    const struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(address),
    };
    if (bind(fd, (const struct sockaddr *)&local, sizeof(local)) != 0 || (type == SOCK_STREAM && listen(fd, 16) != 0)) {
        close(fd);
        return -1;
    }
    bridge_set_non_blocking(fd);
    return fd;
}

int main(void)
{
    g_mailbox = open_mailbox();
    g_proxy_socket = open_listening_socket(SOCK_STREAM, INADDR_ANY, PROXY_PORT);
    g_dns_socket = open_listening_socket(SOCK_DGRAM, INADDR_LOOPBACK, DNS_PORT);
    if (g_mailbox < 0 || g_proxy_socket < 0 || g_dns_socket < 0) {
        fprintf(stderr, "thmsbridged: setup failed (mailbox %d, proxy %d, dns %d): %s\n", g_mailbox, g_proxy_socket, g_dns_socket, strerror(errno));
        return 1;
    }

    bridge_initialize(&g_transport, &g_role);
    bridge_send(BRIDGE_RESET, 0, 0, NULL, 0);
    fprintf(stderr, "thmsbridged: running\n");

    bridge_run();
}
