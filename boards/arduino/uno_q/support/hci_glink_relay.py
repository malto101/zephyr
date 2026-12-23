#!/usr/bin/env python3
# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0
"""Relay H4 packets between a DSP GLINK channel and the WCN3988.

Run as root on the UNO Q once the Zephyr DSP image is running:

    hci_glink_relay.py [--rproc remoteproc0] [--hci 0] [--channel bt-hci]

The kernel keeps loading the controller firmware; bluetoothd is stopped
and the controller is handed to the DSP through an HCI user channel.
"""
import argparse
import ctypes
import glob
import os
import select
import socket
import struct
import subprocess
import sys
import time

AF_BLUETOOTH = 31
BTPROTO_HCI = 1
HCI_CHANNEL_USER = 1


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
    p.add_argument('-v', '--verbose', action='store_true')
    a = p.parse_args()

    hci = open_user_channel(a.hci)
    ept = open_channel(find_channel(a.rproc, a.channel))
    print(f'relaying hci{a.hci} <-> {a.rproc}/{a.channel}', flush=True)
    names = {hci: 'ctl->dsp', ept: 'dsp->ctl'}
    peer = {hci: ept, ept: hci}
    while True:
        for fd in select.select([hci, ept], [], [])[0]:
            pkt = os.read(fd, 4096)
            if not pkt:
                sys.exit(f'{names[fd]}: closed')
            if a.verbose:
                print(names[fd], pkt.hex(), flush=True)
            os.write(peer[fd], pkt)


if __name__ == '__main__':
    main()
