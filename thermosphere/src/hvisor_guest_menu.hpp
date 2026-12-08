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
        The guest menu (hot swap, Tegra): over whatever the panel shows, a frosted glass panel with a tile per Horizon
        instance, emuMMC on the left and sysMMC on the right, the other instance's picked; volume down and up pick one,
        the power button chooses it. Horizon is stopped meanwhile (see GuestPause::StopPrimaryForHypervisor) and finds
        its picture as it left it.
    */
    class GuestMenu final {
        public:
            // From a trap of the primary guest's, on the core it came from. Instances: 0 (the booted one) or 1. Whether
            // the other instance was chosen and armSwitch armed the switch (the screen dark already); false also if the
            // menu couldn't come up, or after MenuTimeoutSeconds without a choice.
            static bool Run(u32 runningInstance, u32 emummcInstance, bool (*armSwitch)());

            static constexpr u64 MenuTimeoutSeconds = 15;
    };

}
