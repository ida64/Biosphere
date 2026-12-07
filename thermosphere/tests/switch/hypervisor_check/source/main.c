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
 * Tells whether Horizon is running under thermosphere and shows the hypervisor's log (guest consoles included),
 * as it grows. What the hypervisor still keeps of its log is saved to LOG_PATH on start, and again on Y.
 *
 * Thermosphere answers configuration items of its own (see HandleSmc), which travel the usual way:
 * spl -> kernel -> smc, the latter being what the hypervisor intercepts. Without thermosphere,
 * exosphere gets the request and rejects it.
 */

#include <stdio.h>
#include <switch.h>

#define HYPERVISOR_INFO_CONFIG_ITEM             65100
#define HYPERVISOR_INFO_MAGIC                   0x534D4854u // "THMS"
#define HYPERVISOR_RESERVED_MEMORY_CONFIG_ITEM  65101
#define HYPERVISOR_LOG_SIZE_ITEM                65102       // characters written so far
#define HYPERVISOR_LOG_CHUNK_ITEMS              0x40000000u // + N: characters 8N to 8N + 7
#define HYPERVISOR_LOG_KEPT                     0x8000u     // how many the hypervisor keeps

#define LOG_PATH                                "sdmc:/atmosphere/thermosphere/hypervisor.log"

// Per frame, not to keep the screen from refreshing when there's a lot to catch up on
#define MAX_CHUNKS_PER_FRAME                    256

#define EXOSPHERE_API_VERSION_CONFIG_ITEM 65000

// Whether thermosphere is there
static bool ShowStatus(void)
{
    u64 value = 0;

    if (R_SUCCEEDED(splGetConfig((SplConfigItem)EXOSPHERE_API_VERSION_CONFIG_ITEM, &value))) {
        printf("Atmosphere %u.%u.%u\n\n", (unsigned)((value >> 56) & 0xFF), (unsigned)((value >> 48) & 0xFF), (unsigned)((value >> 40) & 0xFF));
    }

    value = 0;
    Result rc = splGetConfig((SplConfigItem)HYPERVISOR_INFO_CONFIG_ITEM, &value);
    if (R_FAILED(rc)) {
        printf("HYPERVISOR: NOT RUNNING (the secure monitor answered 0x%x)\n", rc);
        return false;
    } else if ((u32)(value >> 32) != HYPERVISOR_INFO_MAGIC) {
        printf("HYPERVISOR: unexpected answer 0x%016lx\n", value);
        return false;
    }

    printf("HYPERVISOR: RUNNING\n");
    printf("Number of guests: %u\n", (unsigned)(value & 0xFFFFFFFFu));

    if (R_SUCCEEDED(splGetConfig((SplConfigItem)HYPERVISOR_RESERVED_MEMORY_CONFIG_ITEM, &value))) {
        printf("Memory set aside for it: %lu MB\n", value >> 20);
    }

    return true;
}

// The position of the oldest character the hypervisor still keeps, out of size written
static u64 GetOldestKept(u64 size)
{
    return size > HYPERVISOR_LOG_KEPT ? (size - HYPERVISOR_LOG_KEPT + 7) & ~7ul : 0;
}

// Reads the log from *position on, up to size or max_chunks chunks, moving *position; calls out for each character.
// Skips what was overwritten before we got to it, saying so.
static void ReadLog(u64 *position, u64 size, unsigned max_chunks, void (*out)(char, void *), void *arg)
{
    for (unsigned i = 0; i < max_chunks && *position < size; i++) {
        u64 chunk = 0;
        if (R_FAILED(splGetConfig((SplConfigItem)(HYPERVISOR_LOG_CHUNK_ITEMS + *position / 8), &chunk))) {
            for (const char *s = "\n[...]\n"; *s != '\0'; s++) {
                out(*s, arg);
            }
            *position = GetOldestKept(size + HYPERVISOR_LOG_KEPT / 2);
            continue;
        }

        // We may be in the middle of the chunk (we stopped at the end of what was written last time),
        // and only take what had been written when we asked for the size
        for (u64 j = *position % 8; j < 8 && *position < size; j++, (*position)++) {
            const char c = (char)((chunk >> (8 * j)) & 0xFF);
            if (c != '\r') {
                out(c, arg);
            }
        }
    }
}

static void PutToScreen(char c, void *arg)
{
    putchar(c);
}

static void PutToFile(char c, void *arg)
{
    fputc(c, (FILE *)arg);
}

static void SaveLog(void)
{
    u64 size = 0;
    if (R_FAILED(splGetConfig((SplConfigItem)HYPERVISOR_LOG_SIZE_ITEM, &size))) {
        printf("Could not get the log's size\n");
        return;
    }

    FILE *f = fopen(LOG_PATH, "w");
    if (f == NULL) {
        printf("Could not open %s\n", LOG_PATH);
        return;
    }

    u64 position = GetOldestKept(size);
    ReadLog(&position, size, ~0u, PutToFile, f);
    fclose(f);
    printf("(%lu characters saved to %s)\n", size - GetOldestKept(size), LOG_PATH);
}

int main(int argc, char **argv)
{
    consoleInit(NULL);

    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    PadState pad;
    padInitializeDefault(&pad);

    printf("thermosphere check (Y: save the log again, +: exit)\n\n");

    bool running = false;
    Result rc = splInitialize();
    if (R_FAILED(rc)) {
        printf("Could not talk to spl (0x%x), no way to tell.\n", rc);
    } else {
        running = ShowStatus();
    }

    // Everything the hypervisor still has, then what comes
    u64 position = 0;
    if (running) {
        SaveLog();
        printf("\n----- hypervisor log -----\n");
        u64 size = 0;
        if (R_SUCCEEDED(splGetConfig((SplConfigItem)HYPERVISOR_LOG_SIZE_ITEM, &size))) {
            position = GetOldestKept(size);
        }
    }

    while (appletMainLoop()) {
        padUpdate(&pad);
        const u64 down = padGetButtonsDown(&pad);
        if (down & HidNpadButton_Plus) {
            break;
        }

        if (running) {
            if (down & HidNpadButton_Y) {
                SaveLog();
            }

            u64 size = 0;
            if (R_SUCCEEDED(splGetConfig((SplConfigItem)HYPERVISOR_LOG_SIZE_ITEM, &size))) {
                ReadLog(&position, size, MAX_CHUNKS_PER_FRAME, PutToScreen, NULL);
            }
        }
        consoleUpdate(NULL);
    }

    if (R_SUCCEEDED(rc)) {
        splExit();
    }
    consoleExit(NULL);
    return 0;
}
