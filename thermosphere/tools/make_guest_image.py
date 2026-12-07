#!/usr/bin/env python3
#
# Copyright (c) Atmosphère-NX
#
# This program is free software; you can redistribute it and/or modify it
# under the terms and conditions of the GNU General Public License,
# version 2, as published by the Free Software Foundation.
#
# This program is distributed in the hope it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

"""
Makes the image of a secondary guest running Linux (see src/hvisor_guest_image.hpp): the kernel (arm64 "Image"),
its initramfs, and a device tree describing what the guest sees on the given platform:
    - its RAM;
    - 4 CPUs, turned on through PSCI (hvc);
    - the GIC (GICv2: distributor and CPU interface), the architected timer;
    - its console: PL011 (for earlycon), and the debug communications channel (hvc0);
    - a screen Horizon shows (see src/hvisor_guest_display.hpp, bridge/linux/thmsbridge.c): its frame buffer is
      some of the RAM, set aside.
"""

import argparse
import struct

PLATFORMS = {
    'qemu': {
        'ram': 0x60000000,
        'gicd': 0x08000000,
        'gicc': 0x08010000,
        'uart': 0x09000000,
    },
    'tegra': {
        'ram': 0x80000000,
        'gicd': 0x50041000,
        'gicc': 0x50042000,
        'uart': 0x70006000,
    },
}

NUM_CPUS = 4
GIC_PHANDLE = 1
MiB = 1 << 20

# The screen: 320x200 (the PC's classic resolution, which guest_screen scales up 3 times), 32-bit pixels
DISPLAY_WIDTH = 320
DISPLAY_HEIGHT = 200
DISPLAY_STRIDE = 4 * DISPLAY_WIDTH
DISPLAY_SIZE = 1 * MiB


class FdtWriter:
    """The flattened device tree format, version 17."""

    FDT_BEGIN_NODE = 1
    FDT_END_NODE = 2
    FDT_PROP = 3
    FDT_END = 9

    def __init__(self):
        self.structure = bytearray()
        self.strings = bytearray()
        self.string_offsets = {}

    def _align(self):
        self.structure += b'\0' * (-len(self.structure) % 4)

    def begin_node(self, name):
        self.structure += struct.pack('>I', self.FDT_BEGIN_NODE) + name.encode() + b'\0'
        self._align()

    def end_node(self):
        self.structure += struct.pack('>I', self.FDT_END_NODE)

    def prop(self, name, value=b''):
        if isinstance(value, str):
            value = value.encode() + b'\0'
        elif isinstance(value, list) and all(isinstance(v, str) for v in value):
            value = b''.join(v.encode() + b'\0' for v in value)
        elif isinstance(value, list):
            value = struct.pack('>%dI' % len(value), *value)
        elif isinstance(value, int):
            value = struct.pack('>I', value)
        if name not in self.string_offsets:
            self.string_offsets[name] = len(self.strings)
            self.strings += name.encode() + b'\0'
        self.structure += struct.pack('>III', self.FDT_PROP, len(value), self.string_offsets[name]) + value
        self._align()

    def finish(self):
        self.structure += struct.pack('>I', self.FDT_END)
        header_size = 40
        reserve_map = b'\0' * 16
        off_rsvmap = header_size
        off_struct = off_rsvmap + len(reserve_map)
        off_strings = off_struct + len(self.structure)
        total_size = off_strings + len(self.strings)
        header = struct.pack(
            '>10I', 0xD00DFEED, total_size, off_struct, off_strings, off_rsvmap,
            17, 16, 0, len(self.strings), len(self.structure)
        )
        return header + reserve_map + bytes(self.structure) + bytes(self.strings)


def reg64(address, size):
    return [address >> 32, address & 0xFFFFFFFF, size >> 32, size & 0xFFFFFFFF]


def make_device_tree(platform, ram_size, initrd_start, initrd_end, display_address, bootargs):
    fdt = FdtWriter()
    fdt.begin_node('')
    fdt.prop('#address-cells', 2)
    fdt.prop('#size-cells', 2)
    fdt.prop('compatible', 'atmosphere,thermosphere-guest')
    fdt.prop('model', 'Thermosphere secondary guest')
    fdt.prop('interrupt-parent', GIC_PHANDLE)

    fdt.begin_node('chosen')
    fdt.prop('bootargs', bootargs)
    fdt.prop('linux,initrd-start', [initrd_start >> 32, initrd_start & 0xFFFFFFFF])
    fdt.prop('linux,initrd-end', [initrd_end >> 32, initrd_end & 0xFFFFFFFF])
    fdt.end_node()

    fdt.begin_node('memory@%x' % platform['ram'])
    fdt.prop('device_type', 'memory')
    fdt.prop('reg', reg64(platform['ram'], ram_size))
    fdt.end_node()

    fdt.begin_node('cpus')
    fdt.prop('#address-cells', 1)
    fdt.prop('#size-cells', 0)
    for i in range(NUM_CPUS):
        fdt.begin_node('cpu@%x' % i)
        fdt.prop('device_type', 'cpu')
        fdt.prop('compatible', 'arm,armv8')
        fdt.prop('reg', i)
        fdt.prop('enable-method', 'psci')
        fdt.end_node()
    fdt.end_node()

    fdt.begin_node('psci')
    fdt.prop('compatible', ['arm,psci-1.0', 'arm,psci-0.2'])
    fdt.prop('method', 'hvc')
    fdt.end_node()

    fdt.begin_node('interrupt-controller@%x' % platform['gicd'])
    fdt.prop('compatible', 'arm,gic-400')
    fdt.prop('#interrupt-cells', 3)
    fdt.prop('#address-cells', 0)
    fdt.prop('interrupt-controller')
    fdt.prop('reg', reg64(platform['gicd'], 0x1000) + reg64(platform['gicc'], 0x2000))
    fdt.prop('phandle', GIC_PHANDLE)
    fdt.end_node()

    # PPIs, level-triggered, to all CPUs: secure and non-secure physical timers, virtual timer, hypervisor timer
    fdt.begin_node('timer')
    fdt.prop('compatible', 'arm,armv8-timer')
    fdt.prop('interrupts', [1, 13, 0xF04, 1, 14, 0xF04, 1, 11, 0xF04, 1, 10, 0xF04])
    fdt.end_node()

    # The frame buffer is ours, not the kernel's to use as RAM
    fdt.begin_node('reserved-memory')
    fdt.prop('#address-cells', 2)
    fdt.prop('#size-cells', 2)
    fdt.prop('ranges')
    fdt.begin_node('display@%x' % display_address)
    fdt.prop('reg', reg64(display_address, DISPLAY_SIZE))
    fdt.prop('no-map')
    fdt.end_node()
    fdt.end_node()

    fdt.begin_node('thermosphere-display@%x' % display_address)
    fdt.prop('compatible', 'atmosphere,thermosphere-display')
    fdt.prop('reg', reg64(display_address, DISPLAY_SIZE))
    fdt.prop('width', DISPLAY_WIDTH)
    fdt.prop('height', DISPLAY_HEIGHT)
    fdt.prop('stride', DISPLAY_STRIDE)
    fdt.end_node()

    fdt.end_node()
    return fdt.finish()


def align_up(value, alignment):
    return (value + alignment - 1) & ~(alignment - 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--platform', choices=PLATFORMS.keys(), required=True)
    parser.add_argument('--ram-size', type=lambda s: int(s, 0), default=64 * MiB, help='RAM of the guest, in bytes')
    parser.add_argument('--kernel', required=True, help='arm64 Linux kernel, "Image" format')
    parser.add_argument('--initramfs', required=True)
    parser.add_argument('--bootargs', default='', help='added to the kernel command line')
    parser.add_argument('-o', '--output', required=True)
    args = parser.parse_args()

    platform = PLATFORMS[args.platform]
    ram_size = args.ram_size

    with open(args.kernel, 'rb') as f:
        kernel = f.read()
    with open(args.initramfs, 'rb') as f:
        initramfs = f.read()

    # See Documentation/arch/arm64/booting.rst: the kernel goes text_offset bytes after a 2MB-aligned address
    # (the start of the RAM), the device tree 8-byte aligned, not crossing a 2MB boundary.
    text_offset, image_size, magic = struct.unpack_from('<QQ32xI', kernel, 8)
    if magic != 0x644D5241:
        raise SystemExit('%s is not an arm64 Linux kernel image' % args.kernel)
    kernel_end = text_offset + max(image_size, len(kernel))

    dtb_offset = ram_size - 2 * MiB
    display_offset = ram_size - 4 * MiB
    initrd_offset = align_up(kernel_end, 2 * MiB)
    initrd_end = initrd_offset + len(initramfs)
    if initrd_end > display_offset:
        raise SystemExit('kernel and initramfs too big for %d MB of RAM' % (ram_size // MiB))

    # No device does DMA for the guest: no need for bounce buffers, which would otherwise take half of its RAM
    bootargs = 'earlycon=pl011,mmio32,0x%x console=hvc0 rdinit=/init swiotlb=noforce' % platform['uart']
    if args.bootargs:
        bootargs += ' ' + args.bootargs
    dtb = make_device_tree(
        platform, ram_size, platform['ram'] + initrd_offset, platform['ram'] + initrd_end, platform['ram'] + display_offset, bootargs
    )

    # (RAM offset, data)
    sections = [(text_offset, kernel), (initrd_offset, initramfs), (dtb_offset, dtb)]

    header_size = 24 + 24 * len(sections)
    image_offset = header_size
    header = struct.pack('<IIQQ', 0x31474854, len(sections), text_offset, dtb_offset)
    body = b''
    for ram_offset, data in sections:
        header += struct.pack('<QQQ', ram_offset, image_offset, len(data))
        body += data
        image_offset += len(data)

    with open(args.output, 'wb') as f:
        f.write(header + body)

    print('%s: kernel at +0x%x, initramfs at +0x%x (0x%x bytes), device tree at +0x%x, %d bytes in all' % (
        args.output, text_offset, initrd_offset, len(initramfs), dtb_offset, len(header) + len(body)))


if __name__ == '__main__':
    main()
