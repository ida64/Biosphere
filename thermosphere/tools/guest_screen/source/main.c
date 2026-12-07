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
 * The screen of the guest thermosphere runs next to Horizon, and the controller as its keyboard (see
 * thermosphere's hvisor_guest_display.hpp): shows its frame buffer, scaled up as much as it fits, and sends it
 * an event for every button pressed or released: the button's bit number in HidNpadButton (bits 0-7), bit 31
 * set when pressed. + and - together: quit.
 */

#include <string.h>
#include <switch.h>

#define DISPLAY_INFO        0xC6000004u
#define DISPLAY_READ        0xC6000005u
#define INPUT_SEND          0xC6000007u
#define TRANSLATE_X(n)      (1u << (8 + (n)))   // have the kernel translate xn, a pointer, to a physical address

#define SCREEN_WIDTH        1280
#define SCREEN_HEIGHT       720
#define PAGE_SIZE           0x1000
#define MAX_FRAME_SIZE      0x100000
#define PAGES_PER_READ      6
#define EVENTS_PER_SEND     6
#define NUM_BUTTONS         24                  // up to the right stick's directions

static u8 g_frame[MAX_FRAME_SIZE] __attribute__((aligned(PAGE_SIZE)));

typedef struct {
    u32 width, height, stride, size;
    u64 frames;
} DisplayInfo;

static bool GetDisplayInfo(DisplayInfo *info)
{
    SecmonArgs args = { .X = { DISPLAY_INFO } };
    svcCallSecureMonitor(&args);
    if (args.X[0] != 0 || args.X[1] == 0) {
        return false;
    }

    info->width = args.X[1] & 0xFFFF;
    info->height = (args.X[1] >> 16) & 0xFFFF;
    info->stride = (u32)args.X[2];
    info->size = (u32)args.X[3];
    info->frames = args.X[4];
    return info->size <= MAX_FRAME_SIZE && (u64)info->stride * info->height <= info->size;
}

static bool ReadFrame(const DisplayInfo *info)
{
    const u32 pages = (info->stride * info->height + PAGE_SIZE - 1) / PAGE_SIZE;
    for (u32 page = 0; page < pages; page += PAGES_PER_READ) {
        SecmonArgs args = { .X = { DISPLAY_READ, (u64)page * PAGE_SIZE } };
        for (u32 i = 0; i < PAGES_PER_READ && page + i < pages; i++) {
            args.X[0] |= TRANSLATE_X(2 + i);
            args.X[2 + i] = (u64)&g_frame[(page + i) * PAGE_SIZE];
        }
        svcCallSecureMonitor(&args);
        if (args.X[0] != 0) {
            return false;
        }
    }
    return true;
}

static void SendButtons(u64 held, u64 changed)
{
    SecmonArgs args = { .X = { INPUT_SEND } };
    u32 count = 0;
    for (u32 button = 0; button < NUM_BUTTONS; button++) {
        if (!(changed & BIT(button))) {
            continue;
        }
        args.X[2 + count++] = button | ((held & BIT(button)) ? BIT(31) : 0);
        if (count == EVENTS_PER_SEND) {
            args.X[1] = count;
            svcCallSecureMonitor(&args);
            args = (SecmonArgs){ .X = { INPUT_SEND } };
            count = 0;
        }
    }
    if (count != 0) {
        args.X[1] = count;
        svcCallSecureMonitor(&args);
    }
}

// The guest's xRGB pixels, as big as they fit, centered; RGBA8888 for us
static void Draw(Framebuffer *fb, const DisplayInfo *info)
{
    u32 stride;
    u32 *screen = framebufferBegin(fb, &stride);
    stride /= sizeof(u32);

    u32 scale = SCREEN_WIDTH / info->width < SCREEN_HEIGHT / info->height ? SCREEN_WIDTH / info->width : SCREEN_HEIGHT / info->height;
    scale = scale != 0 ? scale : 1;
    const u32 width = info->width * scale < SCREEN_WIDTH ? info->width * scale : SCREEN_WIDTH;
    const u32 height = info->height * scale < SCREEN_HEIGHT ? info->height * scale : SCREEN_HEIGHT;
    const u32 left = (SCREEN_WIDTH - width) / 2;
    const u32 top = (SCREEN_HEIGHT - height) / 2;

    for (u32 y = 0; y < SCREEN_HEIGHT; y++) {
        u32 *row = screen + y * stride;
        if (y < top || y >= top + height) {
            memset(row, 0, SCREEN_WIDTH * sizeof(u32));
            continue;
        }

        const u32 *src = (const u32 *)(g_frame + (size_t)((y - top) / scale) * info->stride);
        memset(row, 0, left * sizeof(u32));
        for (u32 x = 0; x < width; x++) {
            const u32 pixel = src[x / scale];
            row[left + x] = 0xFF000000u | (pixel & 0xFF) << 16 | (pixel & 0xFF00) | (pixel >> 16 & 0xFF);
        }
        memset(row + left + width, 0, (SCREEN_WIDTH - left - width) * sizeof(u32));
    }

    framebufferEnd(fb);
}

int main(int argc, char **argv)
{
    Framebuffer fb;
    framebufferCreate(&fb, nwindowGetDefault(), SCREEN_WIDTH, SCREEN_HEIGHT, PIXEL_FORMAT_RGBA_8888, 2);
    framebufferMakeLinear(&fb);

    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    PadState pad;
    padInitializeDefault(&pad);

    u64 previous = 0;
    u64 lastFrame = ~0ul;
    bool drawnOnce = false;

    while (appletMainLoop()) {
        padUpdate(&pad);
        const u64 held = padGetButtons(&pad);
        if ((held & HidNpadButton_Plus) && (held & HidNpadButton_Minus)) {
            break;
        }
        if (held != previous) {
            SendButtons(held, held ^ previous);
            previous = held;
        }

        DisplayInfo info;
        if (GetDisplayInfo(&info) && info.frames != lastFrame && ReadFrame(&info)) {
            lastFrame = info.frames;
            Draw(&fb, &info);
            drawnOnce = true;
        } else if (!drawnOnce) {
            // Nothing to show yet: a black screen rather than whatever was there
            u32 stride;
            memset(framebufferBegin(&fb, &stride), 0, (size_t)stride * SCREEN_HEIGHT);
            framebufferEnd(&fb);
        } else {
            svcSleepThread(2000000);
        }
    }

    framebufferClose(&fb);
    return 0;
}
