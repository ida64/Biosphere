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
        Hot swap: the console runs one of two complete Horizon instances at a time (the sysMMC one and an emuMMC one,
        say), each with all of the hardware, switching through a deep sleep. The boot chain starts one of them; the
        other's kernel and initial processes come in this image, which the loader builds as it would that
        instance's package2 and leaves in DRAM (BootInfo::alternateImageAddress). We copy it into the memory set
        aside for it (BootInfo::alternateAreaSize) on coldboot, and use it to boot that instance the first time.

        Layout: this header (HeaderSize bytes), then the kernel payload: what exosphere would have put at
        KernelPayloadAddress (mesosphere, then the INI1).

        The loader's copy of this definition is in fusee (fusee_setup_horizon.cpp): keep them in sync.
    */
    struct HotSwapImageHeader {
        static constexpr u32 Magic = 0x30575348; // "HSW0"
        static constexpr size_t HeaderSize = 0x1000;
        static constexpr uintptr_t KernelPayloadAddress = 0x80060000;

        // As exosphere's secmon::EmummcConfiguration: base (magic "EFS0", type: 0 none, 1 partition, 2 file,
        // id, FS version), then the start sector or the path of the emuMMC (0x80 bytes), then the path of its
        // Nintendo directory (0x80 bytes). Type 0 for a sysMMC instance.
        static constexpr size_t EmummcConfigurationSize = 0x110;

        u32 magic;
        u32 payloadSize;            // bytes of kernel payload after the header
        u32 payloadCrc32;           // CRC-32 (IEEE 802.3) of it
        u32 targetFirmware;         // as ams::TargetFirmware; the boot chain checked it's the booted instance's
        u32 isEmummc;               // 0: the sysMMC instance, 1: an emuMMC one
        u32 reserved0;
        // The swap files (see SwapFileHeader): first sector on the SD card and size in sectors, 0 if there's none.
        // [0]: the booted instance's, [1]: the other's.
        u64 swapNonce;              // this boot's, also in each swap file's header
        struct { u32 sector, sectorCount; } swapFiles[2];
        u8 reserved[0x100 - 0x30];
        u8 emummcConfiguration[EmummcConfigurationSize]; // at +0x100: what that instance's FS is to be told
    };
    static_assert(offsetof(HotSwapImageHeader, swapNonce) == 0x18 && offsetof(HotSwapImageHeader, swapFiles) == 0x20);
    static_assert(offsetof(HotSwapImageHeader, emummcConfiguration) == 0x100);
    static_assert(sizeof(HotSwapImageHeader) <= HotSwapImageHeader::HeaderSize);

    /*
        The swap files keep an instance's RAM while the other runs. The boot chain makes them anew on every boot,
        contiguous, in the SD card's file system (atmosphere/thermosphere/swap/booted.swap and other.swap), and we only
        ever write their sectors, never their file system. Their first sector is this header, which has to match before
        we write anything; the first SwapHeaderAreaSize bytes are theirs, the RAM image follows.
    */
    struct SwapFileHeader {
        static constexpr u32 Magic = 0x46575348; // "HSWF"
        static constexpr size_t SwapHeaderAreaSize = 1024 * 1024;

        u32 magic;
        u32 role;                   // 0: the booted instance's, 1: the other's
        u64 nonce;                  // HotSwapImageHeader::swapNonce
        u32 sectorCount;            // the whole file
    };

}
