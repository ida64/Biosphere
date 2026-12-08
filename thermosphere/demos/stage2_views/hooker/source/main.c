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
    Stage 2 views demo, the hooker: a sysmodule which, once at boot, finds a page of zeros in another sysmodule's
    memory (s2v-target's: the middle of its longest run of zero pages, read as a debugger) and has Thermosphère make it
    read as "S2 VIEW!" repeated, for that process only (see thermosphere/src/hvisor_stage2_views.hpp). Then it reads the
    page again as a debugger: the kernel does that as this process runs, in the primary guest's own view, so zeros.
    Everything goes to Thermosphère's log.
*/
#include <switch.h>
#include "thermosphere_calls.h"

#define TARGET_PROGRAM_ID 0x4200000000564901ull
#define PATTERN           0x2157454956203253ull /* "S2 VIEW!" */

u32 __nx_applet_type = AppletType_None;

void __libnx_initheap(void) {
    static u8 heap[0x8000];
    extern void *fake_heap_start, *fake_heap_end;
    fake_heap_start = heap;
    fake_heap_end = heap + sizeof(heap);
}

void __appInit(void) {
    svcSleepThread(15000000000ll); /* the system services and s2v-target up */
    if (R_FAILED(smInitialize())) {
        return;
    }
    /* libnx picks pm:dmnt's command ids by the firmware version */
    if (R_SUCCEEDED(setsysInitialize())) {
        SetSysFirmwareVersion fw;
        if (R_SUCCEEDED(setsysGetFirmwareVersion(&fw))) {
            hosversionSet(MAKEHOSVERSION(fw.major, fw.minor, fw.micro));
        }
        setsysExit();
    }
    pmdmntInitialize();
}

void __appExit(void) {
    pmdmntExit();
    smExit();
}

static u8 g_page[0x1000];

static bool isZeroPage(void) {
    for (size_t i = 0; i < sizeof(g_page); i++) {
        if (g_page[i] != 0) {
            return false;
        }
    }
    return true;
}

static u32 nonzeroBytes(void) {
    u32 count = 0;
    for (size_t i = 0; i < sizeof(g_page); i++) {
        count += g_page[i] != 0;
    }
    return count;
}

/* The middle page of the longest run of zero pages in the process' data (its modules' .data/.bss), 0 if none */
static u64 findZeroPage(Handle debug, u64 *out_run) {
    u64 best_start = 0, best_run = 0;
    u64 address = 0;
    while (true) {
        MemoryInfo info;
        u32 page_info;
        if (R_FAILED(svcQueryDebugProcessMemory(&info, &page_info, debug, address))) {
            break;
        }
        if (info.type == MemType_CodeMutable && (info.perm & Perm_Rw) == Perm_Rw) {
            u64 run_start = 0, run = 0;
            for (u64 page = info.addr; page < info.addr + info.size; page += 0x1000) {
                if (R_SUCCEEDED(svcReadDebugProcessMemory(g_page, debug, page, sizeof(g_page))) && isZeroPage()) {
                    if (run++ == 0) {
                        run_start = page;
                    }
                    if (run > best_run) {
                        best_run = run;
                        best_start = run_start;
                    }
                } else {
                    run = 0;
                }
            }
        }
        const u64 next = info.addr + info.size;
        if (next <= address) {
            break;
        }
        address = next;
    }
    *out_run = best_run;
    return best_run != 0 ? best_start + (best_run / 2) * 0x1000 : 0;
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    u64 pid = 0;
    Result rc = pmdmntGetProcessId(&pid, TARGET_PROGRAM_ID);
    if (R_FAILED(rc)) {
        /* Not running (yet): launched from here, as boot2 does */
        const NcmProgramLocation location = { .program_id = TARGET_PROGRAM_ID, .storageID = NcmStorageId_None };
        if (R_SUCCEEDED(pmshellInitialize())) {
            rc = pmshellLaunchProgram(0, &location, &pid);
            pmshellExit();
        }
        thermosphereNote("hklaunch", rc, pid, 0);
        if (R_FAILED(rc)) {
            return 0;
        }
        svcSleepThread(1000000000ll);
    }

    Handle debug;
    if (R_FAILED(rc = svcDebugActiveProcess(&debug, pid))) {
        thermosphereNote("hknodbg", rc, pid, 0);
        return 0;
    }
    u64 run = 0;
    const u64 va = findZeroPage(debug, &run);
    svcCloseHandle(debug);
    thermosphereNote("hkzeros", pid, va, run);
    if (va == 0) {
        return 0;
    }

    u64 out[3];
    const u64 result = thermosphereCall(THERMOSPHERE_VIEW_HOOK, pid, va, PATTERN, out);
    const u64 view = out[0];
    thermosphereNote("hkhook", result, view, va);
    if (result != 0) {
        return 0;
    }

    /* Made the first time the target runs */
    u64 state = ViewState_Pending;
    for (int i = 0; i < 100 && state == ViewState_Pending; i++) {
        svcSleepThread(100000000ll);
        if (thermosphereCall(THERMOSPHERE_VIEW_STATUS, view, 0, 0, out) == 0) {
            state = out[0];
        }
    }
    thermosphereNote("hkstatus", state, out[1], out[2]);

    /* What a debugger sees there: the primary guest's own page */
    if (R_SUCCEEDED(svcDebugActiveProcess(&debug, pid))) {
        rc = svcReadDebugProcessMemory(g_page, debug, va, sizeof(g_page));
        svcCloseHandle(debug);
        thermosphereNote("hkdbgrd", rc, *(const u64 *)g_page, nonzeroBytes());
    }
    return 0;
}
