#!/usr/bin/env python3
"""
Boots Thermosphère (QEMU platform) with the test guest(s) under qemu-system-aarch64, and checks that
every guest runs to completion.

Thermosphère starts with the guests paused, waiting for a debugger: this script plays the part of GDB
over the (TCP-backed) UART, attaches, and lets them run. The primary guest shares that UART, so its
output is whatever isn't a GDB remote protocol packet. The secondary guests only have a virtual
console, which ends up in the hypervisor's log (qemu's semihosting console), one line at a time,
prefixed with "[guest N] ".

Usage: run_qemu_test.py <thermosphere.elf> <directory containing test_kernel.bin> [timeout in seconds] [number of guests]
Exit status: 0 if every guest printed "[guest] PASS", 1 otherwise.
"""

import os
import re
import socket
import subprocess
import sys
import tempfile
import time

GDB_PORT = 2222


def make_packet(data: str) -> bytes:
    return b"$" + data.encode() + b"#" + f"{sum(data.encode()) & 0xFF:02x}".encode()


def strip_gdb_packets(stream: bytes) -> bytes:
    # Remove well-formed packets/notifications ($...#xx, %...#xx), then stray acks at the start
    stream = re.sub(rb"[$%][^#$%]*#[0-9a-fA-F]{2}", b"", stream)
    return stream.lstrip(b"+-")


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2

    elf = os.path.abspath(sys.argv[1])
    kernel_dir = os.path.abspath(sys.argv[2])
    timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
    num_guests = int(sys.argv[4]) if len(sys.argv) > 4 else 1

    qemu_cmd = [
        "qemu-system-aarch64",
        "-nodefaults",
        "-display", "none",
        "-machine", "virt,virtualization=on,accel=tcg,gic-version=2",
        "-cpu", "cortex-a57",
        "-smp", "4",
        "-m", "1024",
        "-kernel", elf,
        "-d", "unimp,guest_errors",
        "-semihosting-config", "enable=on,target=native",
        "-chardev", f"socket,id=uart,port={GDB_PORT},host=127.0.0.1,server=on,wait=off",
        "-serial", "chardev:uart",
        "-monitor", "none",
    ]

    # Semihosting file I/O is relative to qemu's working directory. The hypervisor's own log
    # (semihosting console) and qemu's diagnostics go to this file, which we read back separately
    # (qemu owns the file offset of the handle it writes through).
    log_fd, log_path = tempfile.mkstemp(prefix="thermosphere-test-")
    log_file = os.fdopen(log_fd, "wb")
    qemu = subprocess.Popen(qemu_cmd, cwd=kernel_dir, stdin=subprocess.DEVNULL, stdout=log_file, stderr=subprocess.STDOUT)

    def read_log() -> bytes:
        with open(log_path, "rb") as f:
            return f.read()

    def guest_said(guest: int, what: bytes) -> bool:
        if guest == 0:
            return b"[guest] " + what in stream
        else:
            return f"[guest {guest}] [guest] ".encode() + what in read_log()

    def guest_is_done(guest: int) -> bool:
        return guest_said(guest, b"PASS") or guest_said(guest, b"FAIL")

    stream = b""
    results = [False] * num_guests
    try:
        deadline = time.monotonic() + timeout

        sock = None
        while sock is None and time.monotonic() < deadline:
            try:
                sock = socket.create_connection(("127.0.0.1", GDB_PORT), timeout=1.0)
            except OSError:
                if qemu.poll() is not None:
                    break
                time.sleep(0.1)
        if sock is None:
            print("ERROR: could not connect to the UART socket; qemu said:")
            print(read_log().decode(errors="replace").rstrip())
            return 1

        sock.settimeout(0.2)

        def pump(until, limit):
            nonlocal stream
            while time.monotonic() < limit and not until():
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                stream += data
            return until()

        # Give the hypervisor some time to reach the point where it waits for us.
        time.sleep(1.0)

        # Attach: ask for the stop reason, wait for the stop reply, acknowledge it
        sock.sendall(make_packet("?"))
        if not pump(lambda: re.search(rb"\$T[0-9a-fA-F]{2}[^#]*#[0-9a-fA-F]{2}", stream) is not None, time.monotonic() + 10.0):
            print("ERROR: no stop reply from the GDB stub")
        else:
            sock.sendall(b"+")
            # Let every core run
            sock.sendall(make_packet("vCont;c"))
            pump(lambda: all(guest_is_done(g) for g in range(num_guests)), deadline)
            # Let trailing output through
            time.sleep(0.3)
            pump(lambda: False, time.monotonic() + 0.3)
            results = [guest_said(g, b"PASS") for g in range(num_guests)]
        sock.close()
    finally:
        qemu.kill()
        qemu.wait()
        log_file.close()

    print("===== hypervisor log / qemu output =====")
    print(read_log().decode(errors="replace").rstrip())
    os.unlink(log_path)
    print("===== raw UART stream =====")
    print(stream.decode(errors="replace").rstrip())
    print("===== guest 0 output =====")
    print(strip_gdb_packets(stream).decode(errors="replace").rstrip())
    for guest, ok in enumerate(results):
        print(f"===== guest {guest}: " + ("PASS" if ok else "FAIL") + " =====")
    passed = all(results)
    print("===== result: " + ("PASS" if passed else "FAIL") + " =====")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
