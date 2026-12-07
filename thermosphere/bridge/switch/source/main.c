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
 * thmsbridge: Horizon's end of the bridge to the Linux guest thermosphere runs (see bridge_host.h).
 * Gives it the network, and gives ssh (port 2222 here) to it (port 22 there).
 *
 * Talks to thermosphere's mailbox (hvisor_guest_mailbox.hpp) through svcCallSecureMonitor: bit 9 of the function
 * id has the kernel translate x1, the address of our buffer, to a physical address.
 */

#include <errno.h>
#include <string.h>
#include <switch.h>

#include "bridge_host.h"

#define PUBLIC_SSH_PORT     2222
#define GUEST_SSH_PORT      22

#define MAILBOX_SEND        0xC6000001u
#define MAILBOX_RECEIVE     0xC6000002u
#define TRANSLATE_X1        (1u << 9)
#define MAILBOX_SUCCESS     0
#define MAILBOX_FULL        1

#define INNER_HEAP_SIZE     0x200000

u32 __nx_applet_type = AppletType_None;
u32 __nx_fs_num_sessions = 1;

static u8 g_mailbox_page[0x1000] __attribute__((aligned(0x1000)));

void __libnx_initheap(void)
{
    static char heap[INNER_HEAP_SIZE];
    extern char *fake_heap_start;
    extern char *fake_heap_end;
    fake_heap_start = heap;
    fake_heap_end = heap + sizeof(heap);
}

void __appInit(void)
{
    Result rc = smInitialize();
    if (R_FAILED(rc)) {
        diagAbortWithResult(rc);
    }

    if (R_SUCCEEDED(setsysInitialize())) {
        SetSysFirmwareVersion firmware;
        if (R_SUCCEEDED(setsysGetFirmwareVersion(&firmware))) {
            hosversionSet(MAKEHOSVERSION(firmware.major, firmware.minor, firmware.micro));
        }
        setsysExit();
    }

    /* Small buffers: we're a system module, there isn't much memory */
    static const SocketInitConfig socketConfig = {
        .tcp_tx_buf_size        = 0x8000,
        .tcp_rx_buf_size        = 0x10000,
        .tcp_tx_buf_max_size    = 0x40000,
        .tcp_rx_buf_max_size    = 0x40000,
        .udp_tx_buf_size        = 0x2400,
        .udp_rx_buf_size        = 0xA500,
        .sb_efficiency          = 2,
        .num_bsd_sessions       = 3,
        .bsd_service_type       = BsdServiceType_Auto,
    };
    rc = socketInitialize(&socketConfig);
    if (R_FAILED(rc)) {
        diagAbortWithResult(rc);
    }

    // Not closing our session with sm: name resolution (sfdnsres) gets a service session for each request
}

void __appExit(void)
{
    socketExit();
    smExit();
}

static int mailbox_send(const void *message, size_t size)
{
    memcpy(g_mailbox_page, message, size);

    SecmonArgs args = { .X = { MAILBOX_SEND | TRANSLATE_X1, (u64)g_mailbox_page, size } };
    svcCallSecureMonitor(&args);

    switch (args.X[0]) {
        case MAILBOX_SUCCESS:   return 0;
        case MAILBOX_FULL:      return -EAGAIN;
        default:                return -EIO;
    }
}

static int mailbox_receive(void *buffer, size_t size)
{
    SecmonArgs args = { .X = { MAILBOX_RECEIVE | TRANSLATE_X1, (u64)g_mailbox_page, sizeof(g_mailbox_page) } };
    svcCallSecureMonitor(&args);

    if (args.X[0] != MAILBOX_SUCCESS) {
        return -EIO;
    }

    const size_t received = args.X[1] < size ? args.X[1] : size;
    memcpy(buffer, g_mailbox_page, received);
    return (int)received;
}

static const struct bridge_transport g_transport = {
    .send = mailbox_send,
    .receive = mailbox_receive,
};

int main(void)
{
    bridge_host_initialize(&g_transport, PUBLIC_SSH_PORT, GUEST_SSH_PORT);
    bridge_run();
    return 0;
}
