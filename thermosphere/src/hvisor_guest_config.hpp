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

#pragma once

#include "defines.hpp"

namespace ams::hvisor {

    /*
        Description of a secondary guest, provided by the platform.

        The primary guest (guest 0) is the one the hardware belongs to: it sees the physical memory map,
        its entry point comes from the boot chain, and its virtual CPUs come and go with the physical
        cores. A secondary guest only gets:
            - RAM: [ramIpa, ramIpa + ramSize) in its address space, backed by [ramPa, ramPa + ramSize).
              Both addresses and the size have to be multiples of 2MB, and the range must not cross
              a 1GB boundary.
            - a GIC, at the same addresses as the physical one, with only SGIs and the timer interrupts;
            - the generic timers;
            - a console (transmit side of a PL011) at consoleIpa;
            - PSCI, through SMC or HVC.
        Its virtual CPU 0 starts at entrypoint (in its address space) with x0 = argument.
    */
    struct GuestConfig {
        uintptr_t entrypoint;
        u64 argument;

        uintptr_t ramIpa;
        uintptr_t ramPa;
        size_t ramSize;

        uintptr_t consoleIpa;
    };

}
