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

#include <mutex>

#include "hvisor_guest_pause.hpp"
#include "hvisor_guest_mailbox.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_generic_timer.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_scheduler.hpp"
#include "hvisor_synchronization.hpp"
#include "platform/hvisor_platform.hpp"
#include "cpu/hvisor_cpu_caches.hpp"

namespace ams::hvisor {

    namespace {

        // How often the buttons are looked at, while paused (by the first core)
        constexpr u64 ButtonPollMs = 20;

        struct LastPause {
            u64 duration;
            u64 secondaryTicks;
            u64 primaryTicks;
            u64 reason;
            u64 framesOnScreen;
        };

        std::atomic<bool> g_paused{false};
        // The hypervisor stopped the primary guest for itself (StopPrimaryForHypervisor): no time limit, no buttons
        std::atomic<bool> g_internalStop{false};
        // Which cores have left the primary guest since StopPrimaryForHypervisor, their caches cleaned
        std::atomic<u32> g_stopAcknowledgements{0};
        // How long the other cores get to leave the primary guest
        constexpr u64 StopTimeoutMs = 100;
        Spinlock g_lock{};
        u64 g_pauseStart = 0;
        std::atomic<u64> g_pauseNumber{0};
        u64 g_deadline = 0;
        u64 g_ticksAtPauseStart[2]{};
        LastPause g_lastPause{};
        std::atomic<u64> g_framesOnScreen{0};

        // CPU time per guest, all cores together; only the first two guests matter here
        std::atomic<u64> g_runTicks[2]{};

        u64 MsToTicks(u64 ms)
        {
            return ms * THERMOSPHERE_GET_SYSREG(cntfrq_el0) / 1000;
        }

        void RescheduleAllCores()
        {
            for (u32 coreId = 0; coreId < MAX_CORE; coreId++) {
                Scheduler::RequestReschedule(coreId);
            }
        }

        void Pause(u64 now, u64 ms)
        {
            {
                std::scoped_lock lk{g_lock};
                g_pauseStart = now;
                g_deadline = now + MsToTicks(ms);
                g_ticksAtPauseStart[0] = g_runTicks[0].load();
                g_ticksAtPauseStart[1] = g_runTicks[1].load();
                g_framesOnScreen.store(0);
                g_pauseNumber.fetch_add(1);
                g_paused.store(true);
            }
            DEBUG("EL2 [core %u]: primary guest paused, for %lums at most\n", currentCoreCtx->GetCoreId(), ms);
            RescheduleAllCores();
        }

        void Resume(u64 now, GuestPause::ResumeReason reason)
        {
            {
                std::scoped_lock lk{g_lock};
                if (!g_paused.load()) {
                    return;
                }
                g_paused.store(false);
                g_lastPause = {
                    .duration       = now - g_pauseStart,
                    .secondaryTicks = g_runTicks[1].load() - g_ticksAtPauseStart[1],
                    .primaryTicks   = g_runTicks[0].load() - g_ticksAtPauseStart[0],
                    .reason         = reason,
                    .framesOnScreen = g_framesOnScreen.load(),
                };
            }
            DEBUG("EL2 [core %u]: primary guest resumed (reason %lu)\n", currentCoreCtx->GetCoreId(), static_cast<u64>(reason));
            RescheduleAllCores();
        }

    }

    bool GuestPause::IsPrimaryPaused()
    {
        return g_paused.load();
    }

    u64 GuestPause::GetPauseNumber()
    {
        return g_paused.load() ? g_pauseNumber.load() : 0;
    }

    void GuestPause::CountFrameOnScreen()
    {
        g_framesOnScreen.fetch_add(1);
    }

    void GuestPause::AccountRunTime(u32 guestId, u64 ticks)
    {
        if (guestId < 2) {
            g_runTicks[guestId].fetch_add(ticks);
        }
    }

    bool GuestPause::StopPrimaryForHypervisor(u32 excludedCores)
    {
        {
            std::scoped_lock lk{g_lock};
            if (g_paused.load()) {
                return false;
            }
            g_stopAcknowledgements.store(0);
            g_internalStop.store(true);
            g_paused.store(true);
        }

        const u32 self = currentCoreCtx->GetCoreId();
        for (u32 coreId = 0; coreId < MAX_CORE; coreId++) {
            if (coreId != self) {
                Scheduler::RequestReschedule(coreId);
            }
        }

        const u32 others = ((1u << MAX_CORE) - 1) & ~BIT(self) & ~excludedCores;
        const u64 deadline = static_cast<u64>(GenericTimer::GetSystemTick()) + MsToTicks(StopTimeoutMs);
        while ((g_stopAcknowledgements.load() & others) != others) {
            if (static_cast<u64>(GenericTimer::GetSystemTick()) >= deadline) {
                DEBUG(
                    "EL2 [core %u]: cores 0x%x didn't leave the primary guest, giving up\n",
                    self, others & ~g_stopAcknowledgements.load()
                );
                ReleasePrimaryFromHypervisor();
                return false;
            }
        }

        // What the primary guest wrote last on this core, in DRAM too
        cpu::CleanInvalidateAllDataCaches();
        return true;
    }

    void GuestPause::AcknowledgeStop()
    {
        const u32 bit = BIT(currentCoreCtx->GetCoreId());
        if (g_internalStop.load() && (g_stopAcknowledgements.load() & bit) == 0) {
            cpu::CleanInvalidateAllDataCaches();
            g_stopAcknowledgements.fetch_or(bit);
        }
    }

    void GuestPause::ReleasePrimaryFromHypervisor()
    {
        {
            std::scoped_lock lk{g_lock};
            g_paused.store(false);
            g_internalStop.store(false);
        }
        RescheduleAllCores();
    }

    void GuestPause::Update(u64 now)
    {
        if (!g_paused.load() || g_internalStop.load()) {
            return;
        }

        if (now >= g_deadline) {
            Resume(now, ResumeReason_TimeLimit);
        } else if (currentCoreCtx->GetCoreId() == 0 && platform::IsResumeButtonComboHeld()) {
            Resume(now, ResumeReason_Buttons);
        }
    }

    std::optional<u64> GuestPause::GetNextCheck(u64 now)
    {
        if (!g_paused.load() || g_internalStop.load()) {
            return {};
        }
        return currentCoreCtx->GetCoreId() == 0 ? std::min(g_deadline, now + MsToTicks(ButtonPollMs)) : g_deadline;
    }

    void GuestPause::HandleCall(ExceptionStackFrame *frame, Guest &caller, u32 functionId)
    {
        if (!platform::AreSecondaryGuestsPresent() || caller.GetId() > 1) {
            frame->WriteRegister(0, GuestMailbox::Result_NotPresent);
            return;
        }

        const u64 now = GenericTimer::GetSystemTick();
        GuestMailbox::Result result = GuestMailbox::Result_Success;
        switch (functionId) {
            case PauseFunctionId: {
                const u64 ms = frame->ReadRegister(1);
                if (!caller.IsPrimary() || ms == 0 || ms > MaxPauseMs) {
                    result = GuestMailbox::Result_InvalidArgument;
                } else {
                    Pause(now, ms);
                }
                break;
            }

            case ResumeFunctionId:
                if (caller.IsPrimary()) {
                    result = GuestMailbox::Result_InvalidArgument;
                } else {
                    Resume(now, ResumeReason_Guest);
                }
                break;

            case StatusFunctionId: {
                std::scoped_lock lk{g_lock};
                frame->WriteRegister(1, g_paused.load() ? 1 : 0);
                frame->WriteRegister(2, g_lastPause.duration);
                frame->WriteRegister(3, g_lastPause.secondaryTicks);
                frame->WriteRegister(4, g_lastPause.primaryTicks);
                frame->WriteRegister(5, THERMOSPHERE_GET_SYSREG(cntfrq_el0));
                frame->WriteRegister(6, g_lastPause.reason);
                frame->WriteRegister(7, g_lastPause.framesOnScreen);
                break;
            }

            default:
                result = GuestMailbox::Result_InvalidArgument;
                break;
        }

        frame->WriteRegister(0, result);
    }

}
