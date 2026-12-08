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
#include <stratosphere.hpp>

namespace ams::mitm::bpc {

    /*
        Thermosphère's hot swap: its guest menu, once an instance to switch to is chosen, has Horizon put the console to
        sleep as a press of the power button would (Horizon, awake, takes those from bpc only). The power button's
        events bpc gives our clients are ours, signaled when bpc's are, and when Thermosphère asks for a press (which
        a thread of ours polls it for); bpc's GetPowerButton says pushed, then released, as such a press goes. What
        our clients ask about the power button goes to Thermosphère's log.
    */
    void StartPowerButtonThread();
    /* GetPowerEvent (5) or GetPowerButtonEvent (7): bpc's event, proxied as above. */
    Result GetEvent(sf::OutCopyHandle &out, u32 command, u32 target, ::Service *forward_service);
    /* Development aid: a note for Thermosphère's log. */
    void NoteToThermosphere(const char *tag, u64 a, u64 b = 0, u64 c = 0);
    Result GetPowerButton(sf::Out<bool> &out, ::Service *forward_service);

}
