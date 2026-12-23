#!/usr/bin/env python3
# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0
"""Relay H4 packets between a DSP GLINK channel and the WCN3988.

Run as root on the UNO Q once the Zephyr DSP image is running:

    hci_glink_relay.py [--rproc remoteproc0] [--hci 0] [--channel bt-hci]
                       [--led unoq:user-blue1]

The kernel keeps loading the controller firmware; bluetoothd is stopped
and the controller is handed to the DSP through an HCI user channel.
The LED is lit while the controller reports an open connection.
"""
import argparse
import ctypes
import glob
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import time

AF_BLUETOOTH = 31
BTPROTO_HCI = 1
HCI_CHANNEL_USER = 1

H4_EVT = 0x04
EVT_CONN_COMPLETE = 0x03
EVT_DISCONN_COMPLETE = 0x05
EVT_LE_META = 0x3E
LE_CONN_COMPLETE = (0x01, 0x0A)


class ConnLed:
    """Track connection handles from controller events and show them on an LED."""

    def __init__(self, name):
        self.path = f'/sys/class/leds/{name}' if name else None
        self.handles = set()
        if self.path:
            self._write('trigger', 'none')
            self._show()

    def _write(self, attr, val):
        try:
            with open(os.path.join(self.path, attr), 'w') as f:
                f.write(val)
        except OSError as e:
            print(f'{self.path}/{attr}: {e}', file=sys.stderr, flush=True)

    def _show(self):
        if self.path:
            self._write('brightness', '1' if self.handles else '0')

    def event(self, pkt):
        if len(pkt) < 3 or pkt[0] != H4_EVT:
            return
        code, par = pkt[1], pkt[3:]
        if code == EVT_LE_META and len(par) >= 4 and par[0] in LE_CONN_COMPLETE:
            status, handle = par[1], struct.unpack_from('<H', par, 2)[0]
        elif code in (EVT_CONN_COMPLETE, EVT_DISCONN_COMPLETE) and len(par) >= 3:
            status, handle = par[0], struct.unpack_from('<H', par, 1)[0]
        else:
            return
        if status != 0:
            return
        if code == EVT_DISCONN_COMPLETE:
            self.handles.discard(handle)
        else:
            self.handles.add(handle)
        print(f'connections: {len(self.handles)}', flush=True)
        self._show()

    def off(self):
        self.handles.clear()
        self._show()


def find_channel(rproc, name):
    for dev in glob.glob(f'/sys/bus/rpmsg/devices/*.{name}.*'):
        if f'/{rproc}/' in os.path.realpath(dev):
            return dev
    sys.exit(f'{rproc} has not offered channel {name}')


def open_channel(dev):
    """Bind rpmsg_chrdev to the channel the DSP offered.

    Binding the channel device, rather than creating an endpoint on the
    control device, makes the kernel announce receive intents.
    """
    rpdev = os.path.basename(dev)
    with open(os.path.join(dev, 'driver_override'), 'w') as f:
        f.write('rpmsg_chrdev')
    if not os.path.exists(os.path.join(dev, 'driver')):
        with open('/sys/bus/rpmsg/drivers/rpmsg_chrdev/bind', 'w') as f:
            f.write(rpdev)
    for _ in range(50):
        for node in glob.glob(os.path.join(dev, 'rpmsg', 'rpmsg[0-9]*')):
            return os.open('/dev/' + os.path.basename(node), os.O_RDWR)
        time.sleep(0.1)
    sys.exit('endpoint device did not appear')


def open_user_channel(hci):
    subprocess.run(['systemctl', 'stop', 'bluetooth'], check=False)
    subprocess.run(['hciconfig', f'hci{hci}', 'down'], check=False)
    libc = ctypes.CDLL(None, use_errno=True)
    fd = libc.socket(AF_BLUETOOTH, socket.SOCK_RAW | socket.SOCK_CLOEXEC, BTPROTO_HCI)
    if fd < 0:
        sys.exit(f'socket: {os.strerror(ctypes.get_errno())}')
    addr = struct.pack('HHH', AF_BLUETOOTH, hci, HCI_CHANNEL_USER)
    if libc.bind(fd, addr, len(addr)) < 0:
        sys.exit(f'bind hci{hci}: {os.strerror(ctypes.get_errno())}')
    return fd


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--rproc', default='remoteproc0',
                   help='remoteproc0 = MPSS, remoteproc1 = ADSP')
    p.add_argument('--hci', type=int, default=0)
    p.add_argument('--channel', default='bt-hci')
    p.add_argument('--led', default='unoq:user-blue1',
                   help='LED lit while connected, empty for none')
    p.add_argument('-v', '--verbose', action='store_true')
    a = p.parse_args()

    led = ConnLed(a.led)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    hci = open_user_channel(a.hci)
    ept = open_channel(find_channel(a.rproc, a.channel))
    print(f'relaying hci{a.hci} <-> {a.rproc}/{a.channel}', flush=True)
    names = {hci: 'ctl->dsp', ept: 'dsp->ctl'}
    peer = {hci: ept, ept: hci}
    try:
        while True:
            for fd in select.select([hci, ept], [], [])[0]:
                pkt = os.read(fd, 4096)
                if not pkt:
                    sys.exit(f'{names[fd]}: closed')
                if a.verbose:
                    print(names[fd], pkt.hex(), flush=True)
                if fd == hci:
                    led.event(pkt)
                os.write(peer[fd], pkt)
    finally:
        led.off()


if __name__ == '__main__':
    main()
