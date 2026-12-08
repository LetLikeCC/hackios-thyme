#!/usr/bin/env python3
"""Verify live kernel records through stock idevicesyslog on a guarded thyme boot."""

import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import plistlib
import queue
import re
import runpy
import subprocess
import sys
import threading
import time

inventory = runpy.run_path(str(Path(__file__).with_name("test-installation-inventory.py")))
fixture = inventory["fixture"]
check = fixture["check"]
MARKER = re.compile(rb"System message buffer configured: (\d+) bytes")

@contextmanager
def client(locator):
    with subprocess.Popen(["idevicesyslog", "--no-colors", "-x", "-u", locator],
                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as process:
        received = queue.Queue()

        def read():
            for line in process.stdout:
                if line.strip() in (b"[connected]", b"[disconnected]"):
                    received.put(line.strip())
                else:
                    marker = MARKER.search(line)
                    if marker:
                        received.put(int(marker[1]))
            received.put(None)

        reader = threading.Thread(target=read)
        reader.start()
        try:
            yield process, received
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=4)
            reader.join()


def expect(stream, expected, label, timeout=8):
    process, received = stream
    try:
        actual = received.get(timeout=timeout)
    except queue.Empty:
        raise RuntimeError(f"{label} timed out (client exit {process.poll()})") from None
    check(label, actual, expected)


def connected(hdb, locator):
    with client(locator) as first, client(locator) as second:
        expect(first, b"[connected]", "first stock syslog client attached")
        expect(second, b"[connected]", "second stock syslog client attached")
        time.sleep(3)
        check("first listener remains attached while idle", first[0].poll() is None, True)
        check("second listener remains attached while idle", second[0].poll() is None, True)
        model = subprocess.check_output(["ideviceinfo", "-u", locator, "-k", "HardwareModel"],
                                        timeout=10, text=True).strip()
        check("independent encrypted Lockdown during log capture", model, "thyme")

        size = int(hdb("/var/jb/usr/sbin/sysctl", "-n", "kern.msgbuf").strip())
        for expected in (size + 4096, size + 8192):
            started = time.monotonic()
            hdb("/var/jb/usr/sbin/sysctl", f"kern.msgbuf={expected}")
            expect(first, expected, "first stock client received the new kernel record")
            expect(second, expected, "second stock client received the same kernel record")
            print(f"fresh record reached both clients in {time.monotonic() - started:.2f}s", flush=True)
            time.sleep(2)
            check("first listener did not replay the record", first[1].empty(), True)
            check("second listener did not replay the record", second[1].empty(), True)

        hdb("/var/jb/usr/sbin/sysctl", "kern.hakios.thyme_usb.reconnect=1")
        expect(first, b"[disconnected]", "first stock listener observed USB disconnect")
        expect(second, b"[disconnected]", "second stock listener observed USB disconnect")
        check("first stock client exited on disconnect", first[0].wait(timeout=5), 0)
        check("second stock client exited on disconnect", second[0].wait(timeout=5), 0)

    for _ in range(12):
        ids = subprocess.check_output(["idevice_id", "-l"], text=True, timeout=10).split()
        if ids == [locator]:
            break
        time.sleep(1)
    else:
        raise RuntimeError("USB device did not reappear after reattachment")

    with client(locator) as reopened:
        expect(reopened, b"[connected]", "fresh stock listener attached after USB reattachment")
        expected = size + 12288
        hdb("/var/jb/usr/sbin/sysctl", f"kern.msgbuf={expected}")
        expect(reopened, expected, "fresh listener received a new kernel record")


def run(material, pair_file, hdb_state):
    locator, = subprocess.check_output(["idevice_id", "-l"], text=True, timeout=15).split()
    if not re.fullmatch(r"thyme-usb-[a-f0-9]{20}", locator):
        raise ValueError("expected one thyme development device")
    address = subprocess.check_output(
        ["ideviceinfo", "-u", locator, "-s", "-q", "com.hakios.debug", "-k", "SSHAddress"],
        text=True, timeout=10).strip()
    if not re.fullmatch(r"(?:\d{1,3}\.){3}\d{1,3}", address):
        raise RuntimeError("pinned HDB address is not ready")

    def hdb(*args):
        result = subprocess.run([sys.executable, str(fixture["HDB"]), "--state", str(hdb_state),
                                 "--host", address, "shell", *args], text=True, capture_output=True, timeout=15)
        if result.returncode:
            raise RuntimeError("pinned HDB test command failed")
        return result.stdout

    check("root HDB test stimulus channel", hdb("/var/jb/usr/bin/id", "-u").strip(), "0")
    public = fixture["serialization"].load_pem_public_key(
        plistlib.loads(fixture["query"](locator, "DevicePublicKey", "-x")))
    _, record, root = inventory["record_from_ram_fixture"](material, public)
    pairing = fixture["Lockdown"](locator)
    with pairing.connection() as connection:
        check("syslog test Pair", pairing.lib.lockdownd_pair(connection, record), 0)
    with fixture["stock_pair_record"](pair_file, locator, record, root[1]):
        connected(hdb, locator)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ram-fixture", type=Path, required=True)
    parser.add_argument("--stock-record", type=Path, required=True)
    parser.add_argument("--hdb-state", type=Path, required=True)
    args = parser.parse_args()
    run(args.ram_fixture, args.stock_record, args.hdb_state)
