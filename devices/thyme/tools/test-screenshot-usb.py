#!/usr/bin/env python3
"""Verify the stock screenshot client against a screenshot-enabled RAM Boot."""

import argparse
import hashlib
import os
from pathlib import Path
import plistlib
import re
import runpy
import socket
import ssl
import subprocess
import time

from PIL import Image, ImageChops

inventory = runpy.run_path(str(Path(__file__).with_name("test-installation-inventory.py")))
fixture = inventory["fixture"]
check = fixture["check"]
PORT = 62083
SERVICE = "com.apple.mobile.screenshotr"


def screenshot(locator, path):
    began = time.monotonic()
    result = subprocess.run(["idevicescreenshot", "-u", locator, str(path)],
                            capture_output=True, timeout=90)
    if result.returncode or not path.exists():
        output = (result.stdout + result.stderr).decode(errors="replace").replace(locator, "thyme-usb-[local]")
        raise RuntimeError(f"stock idevicescreenshot failed ({result.returncode}): {output[:500]}")
    print(f"stock idevicescreenshot wrote {path.stat().st_size} bytes in {time.monotonic() - began:.2f}s", flush=True)
    with Image.open(path) as image:
        check("screenshot format", image.format, "PNG")
        check("screenshot dimensions", image.size, (1080, 2340))
        rgb = image.convert("RGB")
    colors = rgb.getcolors(256)
    check("screenshot contains rendered color", colors is None or len(colors) > 64, True)
    print(f"screenshot blob SHA-256 {hashlib.sha256(path.read_bytes()).hexdigest()}", flush=True)
    return rgb


def admission(locator, pins, record, root_credential):
    address = os.environ["USBMUXD_SOCKET_ADDRESS"].removeprefix("UNIX:")
    mux, request = fixture["mux_request"], fixture["plist_request"]
    entry = next(device for device in mux(address, {"MessageType": "ListDevices"})["DeviceList"]
                 if device["Properties"]["SerialNumber"] == locator)

    def connect(port, switch=False):
        return mux(address, {"MessageType": "Connect", "DeviceID": entry["DeviceID"],
                             "PortNumber": socket.htons(port)}, switch=switch)

    service = {"Request": "StartService", "Service": SERVICE}
    check("screenshot service without an offer", connect(PORT)["Number"], 3)
    with connect(62078, switch=True) as (reply, stream):
        check("Lockdown opened for screenshot admission", reply["Number"], 0)
        check("plaintext screenshot StartService refused", request(stream, service).get("Error"), "SessionInactive")
        start = request(stream, {"Request": "StartSession", "HostID": pins["HostID"], "SystemBUID": pins["SystemBUID"]})
        check("screenshot admission requires Lockdown TLS", start.get("EnableSessionSSL"), True)
        context = fixture["tls_context"](record, root_credential)
        with context.wrap_socket(stream, server_hostname="thyme.hakios.test") as control:
            grant = request(control, service)
            check("screenshot grant port", grant.get("Port"), PORT)
            check("screenshot grant requires separate TLS", grant.get("EnableServiceSSL"), True)
            with connect(PORT, switch=True) as (reply, wire):
                check("screenshot grant accepted once", reply["Number"], 0)
                # Use the test CA to verify the device, with no approved client certificate.
                unauthenticated = ssl.create_default_context(cadata=record.root_certificate.decode())
                unauthenticated.maximum_version = ssl.TLSVersion.TLSv1_2
                try:
                    with unauthenticated.wrap_socket(wire, server_hostname="thyme.hakios.test"):
                        raise RuntimeError("screenshot accepted a client without a certificate")
                except (ssl.SSLError, ConnectionResetError):
                    print("screenshot TLS refused the missing client certificate", flush=True)
            check("screenshot grant cannot be reused", connect(PORT)["Number"], 3)
            model = request(control, {"Request": "GetValue", "Key": "HardwareModel"})
            check("Lockdown survives rejected screenshot TLS", model.get("Value"), "thyme")


def run(material, pair_file, output, interval):
    locator, = subprocess.check_output(["idevice_id", "-l"], text=True, timeout=15).split()
    if not re.fullmatch(r"thyme-usb-[a-f0-9]{20}", locator):
        raise ValueError("expected one thyme development device")
    if any((output / name).exists() for name in ("first.png", "second.png")):
        raise ValueError("use a new screenshot evidence directory")
    public = fixture["serialization"].load_pem_public_key(
        plistlib.loads(fixture["query"](locator, "DevicePublicKey", "-x")))
    pins, record, root = inventory["record_from_ram_fixture"](material, public)
    pairing = fixture["Lockdown"](locator)
    with pairing.connection() as client:
        check("screenshot test Pair", pairing.lib.lockdownd_pair(client, record), 0)
    with fixture["stock_pair_record"](pair_file, locator, record, root[1]):
        first = screenshot(locator, output / "first.png")
        if interval:
            time.sleep(interval)
            second = screenshot(locator, output / "second.png")
            histogram = ImageChops.difference(first, second).convert("L").histogram()
            changed = first.width * first.height - histogram[0]
            print(f"second screenshot changed {changed} rendered pixels", flush=True)
            check("screenshot follows the display change", changed > 5000, True)
        admission(locator, pins, record, root)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ram-fixture", type=Path, required=True)
    parser.add_argument("--stock-record", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--interval", type=int, default=0,
                        metavar="SECONDS", help="capture again after this interval and check for a real display change")
    args = parser.parse_args()
    if args.interval < 0:
        parser.error("--interval must be nonnegative")
    run(args.ram_fixture, args.stock_record, args.output, args.interval)
