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
 * Has thermosphere pause Horizon (see hvisor_guest_pause.hpp): the secondary guest gets all the cores, then
 * Horizon carries on where it was. Shows how long it was away and how much CPU time each side got.
 */

#include <stdio.h>
#include <switch.h>

#define PAUSE       0xC6000009u
#define STATUS      0xC600000Bu

static const char *const g_reasons[] = { "none", "time limit", "volume buttons", "the guest" };

static void ShowLastPause(void)
{
    SecmonArgs args = { .X = { STATUS } };
    svcCallSecureMonitor(&args);
    if (args.X[0] != 0) {
        printf("Status: error %lu (is there a secondary guest?)\n", args.X[0]);
        return;
    }

    const double freq = (double)args.X[5];
    const double duration = args.X[2] / freq;
    printf("Last pause: %.2f s, ended by %s\n", duration, args.X[6] < 4 ? g_reasons[args.X[6]] : "?");
    printf("  CPU time, all cores together: guest %.2f s (%.0f%% of 4 cores), Horizon %.2f s\n",
        args.X[3] / freq, duration > 0 ? 100.0 * args.X[3] / freq / (4 * duration) : 0.0, args.X[4] / freq);
    printf("  Guest frames drawn on the screen: %lu (%.1f per second)\n", args.X[7], duration > 0 ? args.X[7] / duration : 0.0);
}

static void Pause(u64 ms)
{
    printf("Pausing Horizon for %lu s at most...\n", ms / 1000);
    consoleUpdate(NULL);
    svcSleepThread(100000000ul); // let the screen show it

    const u64 before = armGetSystemTick();
    SecmonArgs args = { .X = { PAUSE, ms } };
    svcCallSecureMonitor(&args);
    const u64 after = armGetSystemTick();

    if (args.X[0] != 0) {
        printf("Pause: error %lu\n", args.X[0]);
        return;
    }
    printf("Back after %.2f s.\n", armTicksToNs(after - before) / 1e9);
    ShowLastPause();
    printf("\n");
}

int main(int argc, char **argv)
{
    consoleInit(NULL);
    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    PadState pad;
    padInitializeDefault(&pad);

    printf("thermosphere: pausing Horizon\n\n");
    printf("A: pause for 10 s\n");
    printf("X: pause for up to 60 s (hold both volume buttons to come back sooner)\n");
    printf("+: exit\n\n");
    ShowLastPause();
    printf("\n");

    while (appletMainLoop()) {
        padUpdate(&pad);
        const u64 down = padGetButtonsDown(&pad);
        if (down & HidNpadButton_Plus) {
            break;
        } else if (down & HidNpadButton_A) {
            Pause(10000);
        } else if (down & HidNpadButton_X) {
            Pause(60000);
        }
        consoleUpdate(NULL);
    }

    consoleExit(NULL);
    return 0;
}
