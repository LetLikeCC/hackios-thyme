#!/usr/bin/env python3
"""Give a WSL client a private usbmuxd socket backed by the thyme WinUSB development profile."""

import argparse
import base64
from contextlib import contextmanager
import ctypes
import ctypes.util
import errno
import hashlib
import ipaddress
import os
from pathlib import Path
import plistlib
import queue
import re
import select
import socket
import socketserver
import stat
import struct
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from xml.parsers.expat import ExpatError


HEADER = struct.Struct("<IIII")
CLIENT_VERSION, PLIST_PACKET = 1, 8
BAD_COMMAND, BAD_DEVICE, CONNECTION_REFUSED, BAD_VERSION = 1, 2, 3, 6
MAX_MESSAGE = 131072
PAIR_RECORD_MAX = 16384
LOCKDOWN_HEADER = struct.Struct(">I")
LOCKDOWN_MESSAGE_MAX = 32768
DIAGNOSTICS_PORT = 62080
AFC_PORT = 62081
INSTALLATION_PORT = 62082
SCREENSHOT_PORT = 62083
SYSLOG_PORT = 62084
SERVICE_PORTS = (DIAGNOSTICS_PORT, AFC_PORT, INSTALLATION_PORT, SCREENSHOT_PORT, SYSLOG_PORT)
TLS_HEADER = struct.Struct(">BBBH")
TLS_PAYLOAD_MAX = 18432
MORE_PREFIX = b"more "
TLS_REPLY_MAX = 20 * 1024 * 1024
MAX_ENCODED_LINE = len(MORE_PREFIX) + 4 * ((LOCKDOWN_MESSAGE_MAX + 2) // 3) + 2
PROBE = Path(__file__).with_name("test-usb-bulk.ps1").resolve()
THYME_VID = 0x1209
THYME_PID = 0x0001
THYME_USBMUX_BCD = 0x0103
EP_BULK_OUT = 0x01
EP_BULK_IN = 0x81
HIGH_SPEED_PACKET = 512
BULK_TIMEOUT_MS = 5000
MUX_TCP_HEADER = struct.Struct(">IIHHIIBBBBHH")
MUX_VERSION_REQUEST = struct.pack(">IIIII", 0, 20, 2, 0, 0)
MUX_VERSION_REPLY = struct.pack(">IIIII", 0, 20, 1, 0, 0)


class _LibusbDeviceDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bcdUSB", ctypes.c_uint16),
        ("bDeviceClass", ctypes.c_uint8),
        ("bDeviceSubClass", ctypes.c_uint8),
        ("bDeviceProtocol", ctypes.c_uint8),
        ("bMaxPacketSize0", ctypes.c_uint8),
        ("idVendor", ctypes.c_uint16),
        ("idProduct", ctypes.c_uint16),
        ("bcdDevice", ctypes.c_uint16),
        ("iManufacturer", ctypes.c_uint8),
        ("iProduct", ctypes.c_uint8),
        ("iSerialNumber", ctypes.c_uint8),
        ("bNumConfigurations", ctypes.c_uint8),
    ]


def _load_libusb():
    name = ctypes.util.find_library("usb-1.0")
    if not name:
        raise OSError("libusb-1.0 shared library not found")
    lib = ctypes.CDLL(name)
    dev_p = ctypes.c_void_p
    ctx_p = ctypes.c_void_p
    handle_p = ctypes.c_void_p
    lib.libusb_init.argtypes = [ctypes.POINTER(ctx_p)]
    lib.libusb_init.restype = ctypes.c_int
    lib.libusb_exit.argtypes = [ctx_p]
    lib.libusb_exit.restype = None
    lib.libusb_get_device_list.argtypes = [ctx_p, ctypes.POINTER(ctypes.POINTER(dev_p))]
    lib.libusb_get_device_list.restype = ctypes.c_ssize_t
    lib.libusb_free_device_list.argtypes = [ctypes.POINTER(dev_p), ctypes.c_int]
    lib.libusb_free_device_list.restype = None
    lib.libusb_get_device_descriptor.argtypes = [dev_p, ctypes.POINTER(_LibusbDeviceDescriptor)]
    lib.libusb_get_device_descriptor.restype = ctypes.c_int
    lib.libusb_get_bus_number.argtypes = [dev_p]
    lib.libusb_get_bus_number.restype = ctypes.c_uint8
    lib.libusb_get_device_address.argtypes = [dev_p]
    lib.libusb_get_device_address.restype = ctypes.c_uint8
    lib.libusb_get_port_number.argtypes = [dev_p]
    lib.libusb_get_port_number.restype = ctypes.c_uint8
    lib.libusb_open.argtypes = [dev_p, ctypes.POINTER(handle_p)]
    lib.libusb_open.restype = ctypes.c_int
    lib.libusb_close.argtypes = [handle_p]
    lib.libusb_close.restype = None
    lib.libusb_claim_interface.argtypes = [handle_p, ctypes.c_int]
    lib.libusb_claim_interface.restype = ctypes.c_int
    lib.libusb_release_interface.argtypes = [handle_p, ctypes.c_int]
    lib.libusb_release_interface.restype = ctypes.c_int
    lib.libusb_get_max_packet_size.argtypes = [dev_p, ctypes.c_uint8]
    lib.libusb_get_max_packet_size.restype = ctypes.c_int
    lib.libusb_bulk_transfer.argtypes = [
        handle_p, ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.c_uint,
    ]
    lib.libusb_bulk_transfer.restype = ctypes.c_int
    return lib


class _MuxStreamState:
    def __init__(self, source, port, tls):
        self.source = source
        self.port = port
        self.seq = 0x01234567
        self.ack = 0
        self.tls = tls
        self.reading = False


class BulkMuxBus:
    """In-process usbmux-over-bulk framing compatible with WinUSB bridge commands."""

    def __init__(self, pipe, max_packet=HIGH_SPEED_PACKET):
        self.pipe = pipe
        self.max_packet = max_packet if max_packet in (64, 512) else HIGH_SPEED_PACKET
        self.streams = {}
        self.next_port = 0xbfff

    def close(self):
        if self.pipe is not None:
            pipe, self.pipe = self.pipe, None
            pipe.close()

    def negotiate(self):
        self.pipe.write_bulk(MUX_VERSION_REQUEST)
        reply = self.pipe.read_bulk(len(MUX_VERSION_REPLY))
        if reply != MUX_VERSION_REPLY:
            raise IOError("Unexpected usbmux version reply")

    def _send_tcp(self, stream, flags, data=b""):
        frame = MUX_TCP_HEADER.pack(
            6, MUX_TCP_HEADER.size + len(data), stream.source, stream.port,
            stream.seq, stream.ack, 0x50, flags, 2, 0, 0, 0,
        ) + data
        self.pipe.write_bulk(frame)

    def _receive_tcp(self, stream):
        frame = self.pipe.read_bulk(self.max_packet)
        if len(frame) < MUX_TCP_HEADER.size:
            raise IOError("Unexpected usbmux TCP header")
        proto, length, sport, dport, seq, ack, off, flags, _, _, _, _ = MUX_TCP_HEADER.unpack_from(frame)
        if proto != 6 or sport != stream.port or dport != stream.source or off != 0x50:
            raise IOError("Unexpected usbmux TCP header")
        if length < len(frame) or length > 508:
            raise IOError("Unexpected usbmux TCP length")
        while len(frame) < length:
            chunk = self.pipe.read_bulk(length - len(frame))
            if not chunk:
                raise IOError("Incomplete usbmux TCP frame")
            frame += chunk
        return frame, seq, ack, flags

    def _read_response(self, stream, reply_tuple):
        reply, rseq, rack, rflags = reply_tuple
        if (stream.tls and not stream.reading and len(reply) == MUX_TCP_HEADER.size and
                rflags == 0x10 and rseq == stream.ack and rack == stream.seq):
            return b"empty"
        buf = bytearray()
        while True:
            if len(reply) == MUX_TCP_HEADER.size and rflags == 0x14:
                return b"reset"
            size = len(reply) - MUX_TCP_HEADER.size
            if (size <= 0 or size > LOCKDOWN_MESSAGE_MAX - len(buf) or
                    rseq != stream.ack or rack != stream.seq):
                raise IOError("Unexpected Lockdown response segment")
            buf.extend(reply[MUX_TCP_HEADER.size:])
            stream.ack = (stream.ack + size) & 0xffffffff
            if rflags == 0x18:
                break
            if rflags != 0x10:
                raise IOError("Incomplete Lockdown response")
            if stream.tls and len(buf) > LOCKDOWN_MESSAGE_MAX - 480:
                stream.reading = True
                return MORE_PREFIX + base64.b64encode(bytes(buf))
            self._send_tcp(stream, 0x10)
            reply_tuple = self._receive_tcp(stream)
            reply, rseq, rack, rflags = reply_tuple
        stream.reading = False
        data = bytes(buf)
        if not stream.tls and (len(data) <= 4 or LOCKDOWN_HEADER.unpack_from(data)[0] != len(data) - 4):
            raise IOError("Invalid Lockdown response length")
        return base64.b64encode(data)

    def _exchange(self, stream, request):
        if stream.tls:
            valid = (5 <= len(request) <= 18437 and 20 <= request[0] <= 23 and
                     request[1] == 3 and request[2] <= 3 and
                     ((request[3] << 8) | request[4]) == len(request) - 5)
        else:
            valid = (4 < len(request) <= LOCKDOWN_MESSAGE_MAX and
                     LOCKDOWN_HEADER.unpack_from(request)[0] == len(request) - 4)
        if not valid or stream.reading:
            raise IOError("Invalid Lockdown request frame or stream state")
        seg_max = min(self.max_packet - MUX_TCP_HEADER.size, 480)
        reply_tuple = None
        offset = 0
        while offset < len(request):
            size = min(len(request) - offset, seg_max)
            self._send_tcp(stream, 0x18, request[offset:offset + size])
            stream.seq = (stream.seq + size) & 0xffffffff
            offset += size
            reply_tuple = self._receive_tcp(stream)
            reply, rseq, rack, rflags = reply_tuple
            if len(reply) == MUX_TCP_HEADER.size and rflags == 0x14:
                return b"reset"
            if offset < len(request) and (
                len(reply) != MUX_TCP_HEADER.size or rflags != 0x10 or
                rseq != stream.ack or rack != stream.seq
            ):
                raise IOError("Unexpected acknowledgement of the Lockdown request")
        return self._read_response(stream, reply_tuple)

    def command(self, request):
        fields = request.split(b" ", 2)
        if len(fields) < 2:
            raise ValueError("Invalid usbmux bridge command")
        verb = fields[0]
        number = int(fields[1])
        if not 1 <= number <= 65535:
            raise ValueError("Invalid usbmux bridge command port/source")
        if verb == b"P" and len(fields) == 2:
            return b"ready" if self.pipe.alive() else b"missing"
        if verb == b"O" and len(fields) == 2:
            while True:
                self.next_port = 0xc000 if self.next_port == 65535 else self.next_port + 1
                if self.next_port not in self.streams:
                    break
            stream = _MuxStreamState(self.next_port, number, number in SERVICE_PORTS)
            self._send_tcp(stream, 2)
            stream.seq = (stream.seq + 1) & 0xffffffff
            reply, rseq, rack, rflags = self._receive_tcp(stream)
            if len(reply) != MUX_TCP_HEADER.size or rack != stream.seq:
                raise IOError("Unexpected usbmux connection reply")
            if rflags == 0x14:
                return b"refused"
            if rflags != 0x12:
                raise IOError("Unexpected usbmux SYN/ACK")
            stream.ack = (rseq + 1) & 0xffffffff
            self._send_tcp(stream, 0x10)
            self.streams[stream.source] = stream
            return f"connected {stream.source}".encode()
        stream = self.streams.get(number)
        if verb == b"C" and len(fields) == 2:
            if stream is not None:
                self._send_tcp(stream, 4)
                del self.streams[number]
            return b"closed"
        if verb == b"T" and len(fields) == 2 and stream is not None and not stream.tls:
            stream.tls = True
            return b"ok"
        if verb == b"D" and len(fields) == 3 and stream is not None:
            reply = self._exchange(stream, base64.b64decode(fields[2], validate=True))
            if reply == b"reset":
                self.streams.pop(number, None)
            return reply
        if (len(fields) == 2 and stream is not None and
                ((verb == b"R" and stream.reading) or
                 (verb == b"L" and stream.port == SYSLOG_PORT and not stream.reading))):
            self._send_tcp(stream, 0x10)
            reply = self._read_response(stream, self._receive_tcp(stream))
            if reply == b"reset":
                self.streams.pop(number, None)
            return reply
        raise ValueError("Unsupported usbmux bridge command")


class _LibUSBPipe:
    def __init__(self, lib, ctx, handle, location):
        self.lib = lib
        self.ctx = ctx
        self.handle = handle
        self.location = location

    def close(self):
        if self.handle:
            self.lib.libusb_release_interface(self.handle, 0)
            self.lib.libusb_close(self.handle)
            self.handle = None

    def alive(self):
        return self.handle is not None and LibUSB._find_location(self.lib, self.ctx, self.location) is not None

    def write_bulk(self, data):
        buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
        transferred = ctypes.c_int(0)
        rc = self.lib.libusb_bulk_transfer(
            self.handle, EP_BULK_OUT, buf, len(data), ctypes.byref(transferred), BULK_TIMEOUT_MS,
        )
        if rc == -7:
            raise TimeoutError("USB bulk OUT timed out")
        if rc != 0 or transferred.value != len(data):
            raise OSError(errno.EIO, f"USB bulk OUT failed ({rc}, transferred={transferred.value})")

    def read_bulk(self, length):
        buf = (ctypes.c_uint8 * length)()
        transferred = ctypes.c_int(0)
        rc = self.lib.libusb_bulk_transfer(
            self.handle, EP_BULK_IN, buf, length, ctypes.byref(transferred), BULK_TIMEOUT_MS,
        )
        if rc == -7:
            raise TimeoutError("USB bulk IN timed out")
        if rc != 0:
            raise OSError(errno.EIO, f"USB bulk IN failed ({rc})")
        return bytes(buf[:transferred.value])


class LibUSB:
    """Native Linux libusb-1.0 transport for the thyme usbmux USB gadget."""

    def __init__(self):
        self.lib = _load_libusb()
        self.ctx = ctypes.c_void_p()
        rc = self.lib.libusb_init(ctypes.byref(self.ctx))
        if rc != 0:
            raise OSError(errno.EIO, f"libusb_init failed ({rc})")
        self.wire = threading.Lock()
        self.bus = None
        self.location = None

    @staticmethod
    def _location_for(lib, dev):
        bus = lib.libusb_get_bus_number(dev)
        port = lib.libusb_get_port_number(dev) or lib.libusb_get_device_address(dev)
        return hashlib.sha256(f"libusb:{bus:03d}:{port:03d}".encode()).hexdigest()

    @classmethod
    def _find_location(cls, lib, ctx, expected=None):
        devs = ctypes.POINTER(ctypes.c_void_p)()
        count = lib.libusb_get_device_list(ctx, ctypes.byref(devs))
        if count < 0:
            raise OSError(errno.EIO, f"libusb_get_device_list failed ({count})")
        matches = []
        try:
            for i in range(count):
                desc = _LibusbDeviceDescriptor()
                if lib.libusb_get_device_descriptor(devs[i], ctypes.byref(desc)) != 0:
                    continue
                if (desc.idVendor == THYME_VID and desc.idProduct == THYME_PID and
                        desc.bcdDevice == THYME_USBMUX_BCD):
                    loc = cls._location_for(lib, devs[i])
                    if expected is None or loc == expected:
                        matches.append(loc)
        finally:
            lib.libusb_free_device_list(devs, 1)
        if len(matches) > 1:
            raise ValueError("more than one thyme development USB device attached")
        return matches[0] if matches else None

    def probe(self):
        with self.wire:
            if self.bus:
                try:
                    if self.transact_locked(self.bus, b"P 1") == b"ready":
                        return self.location
                except (OSError, ValueError):
                    pass
                self.close_locked()
            return self._find_location(self.lib, self.ctx)

    def close_locked(self):
        bus, self.bus = self.bus, None
        self.location = None
        if bus:
            bus.close()

    def close(self):
        with self.wire:
            self.close_locked()
            if self.ctx:
                ctx, self.ctx = self.ctx, None
                self.lib.libusb_exit(ctx)

    def open_locked(self, location):
        if self.bus and self.location != location:
            self.close_locked()
        if self.bus:
            return b"ready"
        devs = ctypes.POINTER(ctypes.c_void_p)()
        count = self.lib.libusb_get_device_list(self.ctx, ctypes.byref(devs))
        if count < 0:
            raise OSError(errno.EIO, f"libusb_get_device_list failed ({count})")
        handle = ctypes.c_void_p()
        max_packet = HIGH_SPEED_PACKET
        found_bus_addr = None
        try:
            target = None
            for i in range(count):
                desc = _LibusbDeviceDescriptor()
                if self.lib.libusb_get_device_descriptor(devs[i], ctypes.byref(desc)) != 0:
                    continue
                if (desc.idVendor == THYME_VID and desc.idProduct == THYME_PID and
                        desc.bcdDevice == THYME_USBMUX_BCD and
                        self._location_for(self.lib, devs[i]) == location):
                    target = devs[i]
                    found_bus_addr = (
                        self.lib.libusb_get_bus_number(target),
                        self.lib.libusb_get_device_address(target),
                    )
                    max_packet = self.lib.libusb_get_max_packet_size(target, EP_BULK_OUT)
                    break
            if target is None:
                return b"missing"
            rc = self.lib.libusb_open(target, ctypes.byref(handle))
            if rc == -3:
                bus_n, addr_n = found_bus_addr
                raise PermissionError(
                    f"permission denied opening /dev/bus/usb/{bus_n:03d}/{addr_n:03d} (1209:0001)"
                )
            if rc == -6:
                return b"busy"
            if rc == -4 or rc == -5:
                return b"missing"
            if rc != 0:
                raise OSError(errno.EIO, f"libusb_open failed ({rc})")
            rc = self.lib.libusb_claim_interface(handle, 0)
            if rc == -6:
                self.lib.libusb_close(handle)
                return b"busy"
            if rc != 0:
                self.lib.libusb_close(handle)
                raise OSError(errno.EIO, f"libusb_claim_interface failed ({rc})")
        finally:
            self.lib.libusb_free_device_list(devs, 1)
        pipe = _LibUSBPipe(self.lib, self.ctx, handle, location)
        bus = BulkMuxBus(pipe, max_packet=max_packet)
        try:
            bus.negotiate()
        except Exception:
            bus.close()
            raise
        self.bus = bus
        self.location = location
        return b"ready"

    def transact_locked(self, bus, request):
        if bus is not self.bus:
            raise ConnectionResetError("USB carrier changed")
        try:
            return bus.command(request)
        except (OSError, ValueError):
            self.close_locked()
            raise

    def transact(self, bus, request):
        with self.wire:
            return self.transact_locked(bus, request)

    @contextmanager
    def connect(self, port, location):
        if not re.fullmatch(r"[a-f0-9]{64}", location):
            raise ValueError("invalid USB location")
        session = None
        with self.wire:
            for attempt in range(3):
                try:
                    state = self.open_locked(location)
                    if state == b"ready":
                        reply = self.transact_locked(self.bus, f"O {port}".encode())
                        match = re.fullmatch(rb"connected ([0-9]{1,5})", reply)
                        if match:
                            session = WinUSBSession(self, self.bus, int(match[1]), port)
                            state = b"connected"
                        elif reply == b"refused":
                            state = reply
                        else:
                            self.close_locked()
                            raise ValueError("unexpected USB connection result")
                    elif state == b"busy":
                        state = b"refused"
                    if state != b"missing" or attempt == 2:
                        break
                except PermissionError:
                    raise
                except (OSError, ValueError):
                    if attempt == 2:
                        raise
                time.sleep(0.5)
        try:
            yield state, session
        finally:
            if session:
                with self.wire:
                    if session.bus is self.bus:
                        try:
                            if self.transact_locked(session.bus, session.command(b"C")) != b"closed":
                                self.close_locked()
                        except (OSError, ValueError):
                            pass


def _is_wsl():
    if os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP"):
        return True
    try:
        return "microsoft" in Path("/proc/version").read_text(errors="ignore").lower()
    except OSError:
        return False


def select_transport():
    if sys.platform == "win32" or _is_wsl():
        return WinUSB()
    return LibUSB()


class WinUSB:
    def __init__(self):
        self.path = str(PROBE) if sys.platform == "win32" else subprocess.check_output(
            ["wslpath", "-aw", str(PROBE)], text=True,
        ).strip()
        self.wire = threading.Lock()
        self.bus = None
        self.location = None

    def argv(self, options):
        quoted = self.path.replace("'", "''")
        command = (
            "$ErrorActionPreference='Stop'; $ProgressPreference='SilentlyContinue'; "
            f"$p=[ScriptBlock]::Create((Get-Content -Raw -LiteralPath '{quoted}')); "
            f"& $p {options}"
        )
        encoded = base64.b64encode(command.encode("utf-16le")).decode("ascii")
        return ["powershell.exe", "-NoProfile", "-NonInteractive", "-EncodedCommand", encoded]

    def probe(self):
        with self.wire:
            if self.bus:
                try:
                    if self.transact_locked(self.bus, b"P 1") == b"ready":
                        return self.location
                except (OSError, ValueError, subprocess.SubprocessError):
                    pass  # The stale handle has been released.
                self.close_locked()
            result = subprocess.run(
                self.argv("-BridgePort 0"), capture_output=True, text=True, check=True, timeout=10,
            )
            value = result.stdout.strip() or None
            if value and not re.fullmatch(r"[a-f0-9]{64}", value):
                raise ValueError("unexpected WinUSB probe response")
            return value

    def close_locked(self):
        bus, self.bus = self.bus, None
        self.location = None
        if bus:
            bus.close()

    def close(self):
        with self.wire:
            self.close_locked()

    def open_locked(self, location):
        if self.bus and self.location != location:
            self.close_locked()
        if self.bus:
            return b"ready"
        options = f"-BridgeBus -BridgeLocation {location}"
        process = subprocess.Popen(self.argv(options), stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.bus = WinUSBBus(process)
        self.location = location
        try:
            status = self.bus.line(10)
            if status == b"ready":
                return status
            if status not in (b"missing", b"busy"):
                raise ValueError("unexpected WinUSB carrier status")
            self.close_locked()
            return status
        except (OSError, ValueError, subprocess.SubprocessError):
            self.close_locked()
            raise

    def transact_locked(self, bus, request):
        if bus is not self.bus:
            raise ConnectionResetError("WinUSB carrier changed")
        try:
            bus.process.stdin.write(request + b"\n")
            bus.process.stdin.flush()
            return bus.line(10)
        except (OSError, ValueError, subprocess.SubprocessError):
            self.close_locked()
            raise

    def transact(self, bus, request):
        with self.wire:
            return self.transact_locked(bus, request)

    @contextmanager
    def connect(self, port, location):
        if not re.fullmatch(r"[a-f0-9]{64}", location):
            raise ValueError("invalid WinUSB location")
        session = None
        with self.wire:
            for attempt in range(3):
                try:
                    state = self.open_locked(location)
                    if state == b"ready":
                        reply = self.transact_locked(self.bus, f"O {port}".encode())
                        match = re.fullmatch(rb"connected ([0-9]{1,5})", reply)
                        if match:
                            session = WinUSBSession(self, self.bus, int(match[1]), port)
                            state = b"connected"
                        elif reply == b"refused":
                            state = reply
                        else:
                            self.close_locked()
                            raise ValueError("unexpected WinUSB connection result")
                    elif state == b"busy":
                        state = b"refused"
                    if state != b"missing" or attempt == 2:
                        break
                except (OSError, ValueError, subprocess.SubprocessError):
                    if attempt == 2:
                        raise
                # Windows can expose the device path before WinUSB can open
                # the descriptor. Retry only socket setup, never client data.
                time.sleep(0.5)
        try:
            yield state, session
        finally:
            if session:
                with self.wire:
                    if session.bus is self.bus:
                        try:
                            if self.transact_locked(session.bus, session.command(b"C")) != b"closed":
                                self.close_locked()
                        except (OSError, ValueError, subprocess.SubprocessError):
                            pass


class WinUSBBus:
    def __init__(self, process):
        self.process = process

    def close(self):
        try:
            self.process.stdin.close()
            self.process.wait(timeout=3)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            self.process.kill()
            self.process.wait()
        finally:
            self.process.stdout.close()

    def line(self, timeout):
        if sys.platform == "win32":
            # Windows select() only accepts sockets. A timed-out read is
            # unblocked when the carrier closes the child process.
            result = queue.SimpleQueue()
            def read():
                try:
                    result.put(self.process.stdout.readline(MAX_ENCODED_LINE))
                except OSError as error:
                    result.put(error)
            threading.Thread(target=read, daemon=True).start()
            try:
                line = result.get(timeout=timeout)
            except queue.Empty as error:
                raise TimeoutError("WinUSB session timed out") from error
            if isinstance(line, OSError):
                raise line
        else:
            if not select.select([self.process.stdout], [], [], timeout)[0]:
                raise TimeoutError("WinUSB session timed out")
            line = self.process.stdout.readline(MAX_ENCODED_LINE)
        if not line.endswith(b"\n"):
            raise ValueError("incomplete WinUSB response")
        return line.strip()

class WinUSBSession:
    def __init__(self, transport, bus, source, port):
        self.transport = transport
        self.bus = bus
        self.source = str(source).encode()
        self.tls = port in SERVICE_PORTS

    def command(self, verb):
        return verb + b" " + self.source

    def start_tls(self):
        if self.transport.transact(self.bus, self.command(b"T")) != b"ok":
            raise ValueError("unexpected WinUSB TLS state")
        self.tls = True

    def exchange(self, request):
        line = self.transport.transact(self.bus, self.command(b"D") + b" " + base64.b64encode(request))
        if line == b"reset":
            raise ConnectionResetError("usbmux peer closed the stream")
        reply = base64.b64decode(line, validate=True)
        if not LOCKDOWN_HEADER.size < len(reply) <= LOCKDOWN_MESSAGE_MAX:
            raise ValueError("unexpected Lockdown response length")
        if LOCKDOWN_HEADER.unpack_from(reply)[0] != len(reply) - LOCKDOWN_HEADER.size:
            raise ValueError("incomplete Lockdown response")
        return reply

    def exchange_chunks(self, request):
        line = self.transport.transact(self.bus, self.command(b"D") + b" " + base64.b64encode(request))
        yield from self.read_chunks(line)

    def poll_log(self):
        yield from self.read_chunks(self.transport.transact(self.bus, self.command(b"L")))

    def read_chunks(self, line):
        if line == b"empty":
            return
        total = 0
        while True:
            if line == b"reset":
                raise ConnectionResetError("usbmux peer closed the stream")
            more = line.startswith(MORE_PREFIX)
            reply = base64.b64decode(line[len(MORE_PREFIX):] if more else line, validate=True)
            total += len(reply)
            if not 0 < len(reply) <= LOCKDOWN_MESSAGE_MAX or total > TLS_REPLY_MAX:
                raise ValueError("unexpected TLS response length")
            yield reply
            if not more:
                return
            line = self.transport.transact(self.bus, self.command(b"R"))


def attached(location):
    # The plist API calls this field SerialNumber. It is a development
    # locator derived from the actual Windows interface path.
    identifier = (int(location[:8], 16) & 0x7fffffff) or 1
    props = {
        "DeviceID": identifier,
        "ProductID": 1,  # The private test PID checked by the WinUSB probe.
        "SerialNumber": "thyme-usb-" + location[:20],
        "ConnectionType": "USB",
    }
    return {"DeviceID": identifier, "MessageType": "Attached", "Properties": props}


def result(number):
    return {"MessageType": "Result", "Number": number}


def read_pair_record(path, locator):
    if path is None:
        return None
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC)
        with os.fdopen(fd, "rb") as source:
            attributes = os.fstat(source.fileno())
            if (not stat.S_ISREG(attributes.st_mode) or attributes.st_uid != os.geteuid() or
                    attributes.st_mode & 0o077 or not 0 < attributes.st_size <= PAIR_RECORD_MAX):
                return None
            data = source.read(PAIR_RECORD_MAX + 1)
        if not 0 < len(data) <= PAIR_RECORD_MAX:
            return None
        record = plistlib.loads(data)
        if not isinstance(record, dict) or record.get("PairRecordID") != locator:
            return None
        for name in ("HostID", "SystemBUID"):
            value = record.get(name)
            if not isinstance(value, str) or len(value) != 36 or uuid.UUID(value).int == 0:
                return None
        for name in ("RootCertificate", "RootPrivateKey", "HostCertificate", "DeviceCertificate"):
            value = record.get(name)
            if not isinstance(value, bytes) or not value:
                return None
        return data, record["SystemBUID"]
    except (OSError, ValueError, OverflowError, ExpatError):
        return None


# The socket adapter is only constructed inside WSL. Native Windows
# imports this program for direct WinUSB discovery.
class MuxServer(getattr(socketserver, "ThreadingUnixStreamServer", socketserver.BaseServer)):
    daemon_threads = True

    def __init__(self, address, transport, pair_record=None):
        self.transport = transport
        self.pair_record = pair_record
        self.location = None
        self.buid = str(uuid.uuid4()).upper()
        super().__init__(address, Client)


class Client(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(15)
        try:
            while True:
                header = self.rfile.read(HEADER.size)
                if len(header) != HEADER.size:
                    return
                length, version, message, tag = HEADER.unpack(header)
                if not HEADER.size < length <= MAX_MESSAGE:
                    return
                payload = self.rfile.read(length - HEADER.size)
                if len(payload) != length - HEADER.size:
                    return
                if version != CLIENT_VERSION:
                    reply = result(BAD_VERSION)
                elif message != PLIST_PACKET:
                    reply = result(BAD_COMMAND)
                else:
                    try:
                        request = plistlib.loads(payload)
                    except (ValueError, OverflowError, ExpatError):
                        reply = result(BAD_COMMAND)
                    else:
                        if isinstance(request, dict):
                            command = request.get("MessageType")
                            if command == "Connect":
                                self.connect(request, tag)
                                return
                            if command == "Listen":
                                self.listen(tag)
                                return
                        reply = self.dispatch(request)
                self.reply(reply, tag)
        except (OSError, TimeoutError):
            return

    def reply(self, reply, tag):
        body = plistlib.dumps(reply)
        self.wfile.write(HEADER.pack(HEADER.size + len(body), CLIENT_VERSION, PLIST_PACKET, tag) + body)

    def dispatch(self, request):
        if not isinstance(request, dict):
            return result(BAD_COMMAND)
        command = request.get("MessageType")
        if command in ("ReadBUID", "ReadPairRecord"):
            location = self.server.location
            locator = attached(location)["Properties"]["SerialNumber"] if location else None
            if command == "ReadPairRecord" and (not locator or request.get("PairRecordID") != locator):
                return result(BAD_DEVICE)
            pair = read_pair_record(self.server.pair_record, locator) if locator else None
            if command == "ReadBUID":
                return {"BUID": pair[1] if pair else self.server.buid}
            return {"PairRecordData": pair[0]} if pair else result(errno.ENOENT)
        if command != "ListDevices":
            return result(BAD_COMMAND)
        location = self.device_location()
        return {"DeviceList": [attached(location)] if location else []}

    def device_location(self):
        try:
            location = self.server.transport.probe()
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print("WinUSB probe failed (" + type(error).__name__ + ")", file=sys.stderr)
            location = None
        self.server.location = location
        return location

    def listen(self, tag):
        self.reply(result(0), tag)
        previous = None
        while True:
            location = self.device_location()
            if location != previous:
                if previous:
                    self.reply({"MessageType": "Detached", "DeviceID": attached(previous)["DeviceID"]}, 0)
                if location:
                    self.reply(attached(location), 0)
                previous = location
            if select.select([self.connection], [], [], 0.5)[0]:
                return  # A Listen connection sends no further commands.

    def connect(self, request, tag):
        raw_port = request.get("PortNumber")
        identifier = request.get("DeviceID")
        if type(raw_port) is not int or not 1 <= raw_port <= 65535 or type(identifier) is not int:
            self.reply(result(BAD_COMMAND), tag)
            return
        expected = self.server.location
        if not expected or attached(expected)["DeviceID"] != identifier:
            self.reply(result(BAD_DEVICE), tag)
            return
        connected = False
        port = socket.ntohs(raw_port)
        try:
            with self.server.transport.connect(port, expected) as (state, session):
                if state == b"missing":
                    self.server.location = None
                    self.reply(result(BAD_DEVICE), tag)
                    return
                if state == b"refused":
                    self.reply(result(CONNECTION_REFUSED), tag)
                    return
                connected = True
                self.connection.settimeout(None)
                self.reply(result(0), tag)
                if port == SYSLOG_PORT:
                    self.relay_syslog(session)
                elif port in SERVICE_PORTS:
                    self.relay_tls(session)
                else:
                    self.relay_lockdown(session)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print("WinUSB connection ended (" + type(error).__name__ + ")", file=sys.stderr)
            if not connected:
                self.server.location = None
                self.reply(result(BAD_DEVICE), tag)

    def relay_lockdown(self, session):
        while True:
            header = self.rfile.read(LOCKDOWN_HEADER.size)
            if len(header) != LOCKDOWN_HEADER.size:
                return
            size, = LOCKDOWN_HEADER.unpack(header)
            if not 0 < size <= LOCKDOWN_MESSAGE_MAX - len(header):
                return
            payload = self.rfile.read(size)
            if len(payload) != size:
                return
            reply = session.exchange(header + payload)
            # Only a successful StartSession reply changes the record framing.
            if b"StartSession" in payload:
                request = plistlib.loads(payload)
                response = plistlib.loads(reply[len(header):])
                if (isinstance(request, dict) and request.get("Request") == "StartSession" and
                        isinstance(response, dict) and response.get("Request") == "StartSession" and
                        response.get("EnableSessionSSL") is True and "Error" not in response):
                    session.start_tls()
                    self.wfile.write(reply)
                    self.relay_tls(session)
                    return
            self.wfile.write(reply)

    def tls_records(self):
        while True:
            header = self.rfile.read(TLS_HEADER.size)
            if len(header) != TLS_HEADER.size:
                return
            kind, major, minor, size = TLS_HEADER.unpack(header)
            if not 20 <= kind <= 23 or major != 3 or minor > 3 or size > TLS_PAYLOAD_MAX:
                return
            payload = self.rfile.read(size)
            if len(payload) != size:
                return
            yield header + payload

    def relay_tls(self, session):
        for record in self.tls_records():
            for reply in session.exchange_chunks(record):
                self.wfile.write(reply)

    def relay_syslog(self, session):
        incoming = queue.Queue(maxsize=4)
        reader_done = threading.Event()
        shutdown = threading.Event()

        def receive():
            try:
                for record in self.tls_records():
                    if shutdown.is_set():
                        return
                    incoming.put(record, timeout=1)
            except (OSError, queue.Full):
                pass
            finally:
                reader_done.set()

        reader = threading.Thread(target=receive)
        reader.start()
        started = False
        interval = 0.25
        try:
            while not reader_done.is_set() or not incoming.empty():
                try:
                    record = incoming.get(timeout=interval)
                except queue.Empty:
                    interval = 0.25
                    if started and not reader_done.is_set():
                        for reply in session.poll_log():
                            self.wfile.write(reply)
                            interval = 0
                    continue
                started = True
                interval = 0.25
                for reply in session.exchange_chunks(record):
                    self.wfile.write(reply)
        finally:
            shutdown.set()
            try:
                self.connection.shutdown(socket.SHUT_RD)
            except OSError:
                pass
            reader.join()


def ssh_address(transport):
    location = transport.probe()
    if location is None:
        raise ValueError("no thyme development WinUSB device found")
    body = plistlib.dumps({"Request": "GetValue", "Domain": "com.hakios.debug", "Key": "SSHAddress"})
    with transport.connect(62078, location) as (state, session):
        if state != b"connected":
            raise ValueError("the thyme development Lockdown service is unavailable")
        reply = session.exchange(LOCKDOWN_HEADER.pack(len(body)) + body)
    response = plistlib.loads(reply[LOCKDOWN_HEADER.size:])
    address = response.get("Value") if isinstance(response, dict) else None
    if not isinstance(address, str):
        raise ValueError("the development scene did not report a Wi-Fi address")
    return str(ipaddress.IPv4Address(address))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pair-record", type=Path, help="read a private local pair record for the attached device")
    parser.add_argument("--ssh-address", action="store_true", help="query the HDB Wi-Fi address directly over WinUSB")
    parser.add_argument("command", nargs=argparse.REMAINDER, help="WSL client command to run with the private socket")
    args = parser.parse_args()
    command = args.command
    if command and command[0] == "--":
        command = command[1:]
    if args.ssh_address:
        if command or args.pair_record:
            parser.error("--ssh-address does not take a client command or pair record")
        transport = None
        try:
            transport = select_transport()
            print(ssh_address(transport))
        except (OSError, ValueError, ExpatError, subprocess.SubprocessError) as error:
            parser.exit(1, f"WinUSB discovery failed: {error}\n")
        finally:
            if transport:
                transport.close()
        return 0
    if sys.platform == "win32":
        parser.error("use --ssh-address on native Windows or run the socket bridge within WSL")
    if not command:
        parser.error("supply a client command after --")

    transport = select_transport()
    with tempfile.TemporaryDirectory(prefix="hakios-usbmux-") as directory:
        address = str(Path(directory) / "mux.sock")
        with MuxServer(address, transport, args.pair_record) as server:
            worker = threading.Thread(target=server.serve_forever)
            worker.start()
            try:
                env = dict(os.environ, USBMUXD_SOCKET_ADDRESS="UNIX:" + address)
                return subprocess.run(command, env=env).returncode
            finally:
                server.shutdown()
                worker.join()
                transport.close()


if __name__ == "__main__":
    raise SystemExit(main())
