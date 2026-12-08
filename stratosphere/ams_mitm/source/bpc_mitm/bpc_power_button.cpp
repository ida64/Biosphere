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
#include <stratosphere.hpp>
#include "bpc_power_button.hpp"
#include "bpc_shim.h"

namespace ams::mitm::bpc {

    namespace {

        /* Thermosphère's calls (see its hvisor_hot_swap.hpp): x1 = 1 once a press is wanted; a note for its log. */
        constexpr u64 SleepRequestFunctionId = 0xC6000014;
        constexpr u64 NoteFunctionId         = 0xC6000015;

        constexpr size_t MaxProxiedEvents = 8;
        constexpr TimeSpan PollInterval   = TimeSpan::FromMilliSeconds(50);
        constexpr TimeSpan PressDuration  = TimeSpan::FromMilliSeconds(150);
        /* After a press of ours, GetPowerButton says released for this long, whatever the button does (the guest */
        /* menu's own last press, maybe still held). */
        constexpr TimeSpan ReleaseDuration = TimeSpan::FromSeconds(3);
        constexpr u32 MaxForwardedNotes = 32;

        struct ProxiedEvent {
            u32 target;
            os::NativeHandle real;
            os::SystemEventType ours;
        };

        enum class FakeButton { None, Pushed, Released };

        constinit os::SdkMutex g_lock;
        ProxiedEvent g_events[MaxProxiedEvents];
        constinit size_t g_num_events = 0;
        constinit FakeButton g_fake_button = FakeButton::None;
        constinit s64 g_fake_end_tick = 0;
        constinit u32 g_forwarded_notes = 0;

        alignas(os::ThreadStackAlignment) u8 g_thread_stack[0x2000];
        os::ThreadType g_thread;

        u64 CallThermosphere(u64 function_id, u64 x1, u64 x2, u64 x3, u64 x4, u64 *out_x1) {
            ::SecmonArgs args = {};
            args.X[0] = function_id;
            args.X[1] = x1;
            args.X[2] = x2;
            args.X[3] = x3;
            args.X[4] = x4;
            ::svcCallSecureMonitor(std::addressof(args));
            if (out_x1 != nullptr) {
                *out_x1 = args.X[1];
            }
            return args.X[0];
        }

        void Note(const char *tag, u64 a, u64 b = 0, u64 c = 0) {
            u64 packed = 0;
            std::memcpy(std::addressof(packed), tag, std::min<size_t>(std::strlen(tag), sizeof(packed)));
            CallThermosphere(NoteFunctionId, packed, a, b, c, nullptr);
        }

        void SignalAllEvents() {
            for (size_t i = 0; i < g_num_events; i++) {
                os::SignalSystemEvent(std::addressof(g_events[i].ours));
            }
        }

        void PressPowerButton() {
            {
                std::scoped_lock lk(g_lock);
                g_fake_button = FakeButton::Pushed;
                SignalAllEvents();
                Note("pressed", g_num_events);
            }
            os::SleepThread(PressDuration);
            {
                std::scoped_lock lk(g_lock);
                g_fake_button = FakeButton::Released;
                g_fake_end_tick = os::GetSystemTick().GetInt64Value() + os::ConvertToTick(ReleaseDuration).GetInt64Value();
                SignalAllEvents();
                Note("released", g_num_events);
            }
        }

        void PowerButtonThreadFunction(void *) {
            bool polling = true;
            Note("started", 0);
            while (true) {
                /* bpc's events, ours signaled with them. */
                os::NativeHandle handles[MaxProxiedEvents];
                s32 num_handles;
                {
                    std::scoped_lock lk(g_lock);
                    num_handles = static_cast<s32>(g_num_events);
                    for (s32 i = 0; i < num_handles; i++) {
                        handles[i] = g_events[i].real;
                    }
                }
                if (num_handles == 0) {
                    os::SleepThread(PollInterval);
                } else {
                    s32 index = -1;
                    if (R_SUCCEEDED(::svcWaitSynchronization(std::addressof(index), handles, num_handles, PollInterval.GetNanoSeconds()))) {
                        std::scoped_lock lk(g_lock);
                        ::svcClearEvent(handles[index]);
                        os::SignalSystemEvent(std::addressof(g_events[index].ours));
                        Note("event", g_events[index].target, index);
                    }
                }

                /* Thermosphère's requests: none without it (the secure monitor knows nothing of the call). */
                if (polling) {
                    u64 requested = 0;
                    if (CallThermosphere(SleepRequestFunctionId, 0, 0, 0, 0, std::addressof(requested)) != 0) {
                        polling = false;
                    } else if (requested != 0) {
                        PressPowerButton();
                    }
                }
            }
        }

    }

    void StartPowerButtonThread() {
        R_ABORT_UNLESS(os::CreateThread(std::addressof(g_thread), PowerButtonThreadFunction, nullptr, g_thread_stack, sizeof(g_thread_stack), os::GetThreadCurrentPriority(os::GetCurrentThread())));
        os::SetThreadNamePointer(std::addressof(g_thread), "bpc.PowerButton");
        os::StartThread(std::addressof(g_thread));
    }

    void NoteToThermosphere(const char *tag, u64 a, u64 b, u64 c) {
        Note(tag, a, b, c);
    }

    Result GetEvent(sf::OutCopyHandle &out, u32 command, u32 target, ::Service *forward_service) {
        os::NativeHandle real = os::InvalidNativeHandle;
        R_TRY(bpcGetEventFwd(forward_service, command, target, std::addressof(real)));
        /* Its command too, for our notes (see Thermosphère's log). */
        target |= command << 8;

        std::scoped_lock lk(g_lock);
        if (g_num_events == MaxProxiedEvents) {
            /* No room: bpc's own. */
            Note("evfull", target);
            out.SetValue(real, true);
            R_SUCCEED();
        }

        ProxiedEvent &event = g_events[g_num_events];
        R_ABORT_UNLESS(os::CreateSystemEvent(std::addressof(event.ours), os::EventClearMode_ManualClear, true));
        event.target = target;
        event.real   = real;
        g_num_events++;
        Note("getevent", target, g_num_events);

        out.SetValue(os::GetReadableHandleOfSystemEvent(std::addressof(event.ours)), false);
        R_SUCCEED();
    }

    Result GetPowerButton(sf::Out<bool> &out, ::Service *forward_service) {
        {
            std::scoped_lock lk(g_lock);
            if (g_fake_button == FakeButton::Released && os::GetSystemTick().GetInt64Value() >= g_fake_end_tick) {
                g_fake_button = FakeButton::None;
            }
            if (g_fake_button != FakeButton::None) {
                const bool pushed = g_fake_button == FakeButton::Pushed;
                Note("button", pushed, 1);
                out.SetValue(pushed);
                R_SUCCEED();
            }
        }

        bool pushed = false;
        R_TRY(bpcGetPowerButtonFwd(forward_service, std::addressof(pushed)));
        if (g_forwarded_notes < MaxForwardedNotes) {
            g_forwarded_notes++;
            Note("button", pushed, 0);
        }
        out.SetValue(pushed);
        R_SUCCEED();
    }

}
