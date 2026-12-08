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
    Stage 2 views demo, the target: a sysmodule with 256KB of zeros in its .bss, which it watches. Whatever page of it
    stops reading as zeros is told to Thermosphère's log (its address, its first 8 bytes, how many of its bytes aren't
    zero), once. Nothing here ever writes to it: s2v-hooker has Thermosphère give this process a view of its own memory.
    (Its zeros are the largest run of zero pages in this process' data, whatever else is zero next to them: the hooker
    picks the middle of that run.)
*/
#include <switch.h>
#include "thermosphere_calls.h"

#define NUM_PAGES 64

u32 __nx_applet_type = AppletType_None;

void __libnx_initheap(void) {
    static u8 heap[0x10000];
    extern void *fake_heap_start, *fake_heap_end;
    fake_heap_start = heap;
    fake_heap_end = heap + sizeof(heap);
}

void __appInit(void) {
    thermosphereNote("tgtinit", 0, 0, 0);
}
void __appExit(void) {}

static volatile u8 g_zeros[NUM_PAGES][0x1000] __attribute__((aligned(0x1000)));

static u32 nonzeroBytes(volatile const u8 *page, u64 *first) {
    u32 count = 0;
    for (size_t i = 0; i < 0x1000; i++) {
        count += page[i] != 0;
    }
    *first = *(volatile const u64 *)page;
    return count;
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    u64 pid = 0;
    svcGetProcessId(&pid, CUR_PROCESS_HANDLE);
    thermosphereNote("tgtstart", pid, (u64)(uintptr_t)g_zeros, NUM_PAGES);

    bool told[NUM_PAGES] = {0};
    while (true) {
        for (size_t i = 0; i < NUM_PAGES; i++) {
            u64 first;
            const u32 count = nonzeroBytes(g_zeros[i], &first);
            if (count != 0 && !told[i]) {
                told[i] = true;
                thermosphereNote("tgtsees", (u64)(uintptr_t)g_zeros[i], first, count);
            } else if (count == 0 && told[i]) {
                told[i] = false;
                thermosphereNote("tgtzero", (u64)(uintptr_t)g_zeros[i], 0, 0);
            }
        }
        svcSleepThread(500000000ll);
    }
    return 0;
}
