# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

'''
Debug the target with LLDB over the GDB stub: breakpoints, stepping,
register writes, threads, watchpoints, faults and Ctrl-C.

QEMU is started here rather than by the harness: its only UART carries
the GDB remote protocol, so it is served on a TCP port for LLDB.
'''

import logging
import re
import shlex
import shutil
import socket
import subprocess
import time
from pathlib import Path

import pytest
from twister_harness import DeviceAdapter

logger = logging.getLogger(__name__)

LLDB_TIMEOUT = 150


def qemu_command(build_dir: Path, port: int) -> list[str]:
    '''The "run" target command, with the UART on a TCP server.'''
    ninja = (build_dir / 'build.ninja').read_text()
    line = next(
        line
        for line in ninja.splitlines()
        if 'qemu-system-' in line and '-pidfile' in line and ' -S ' not in line
    )
    args = shlex.split(line.split('&&')[-1])
    cmd = []
    skip = False
    for arg in args:
        if skip:
            skip = False
        elif arg in ('-chardev', '-serial', '-mon', '-pidfile'):
            skip = True
        elif arg != '-nographic':
            cmd.append(arg)
    return cmd + [
        '-display',
        'none',
        '-monitor',
        'none',
        '-serial',
        f'tcp:127.0.0.1:{port},server=on,wait=on',
    ]


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def wait_listen(port: int, proc: subprocess.Popen) -> None:
    '''Wait for QEMU to listen without taking its only connection.'''
    entry = f':{port:04X} '
    for _ in range(100):
        assert proc.poll() is None, 'QEMU exited'
        for line in Path('/proc/net/tcp').read_text().splitlines()[1:]:
            fields = line.split()
            if (fields[1] + ' ').endswith(entry) and fields[3] == '0A':
                return
        time.sleep(0.1)
    pytest.fail('QEMU does not listen')


def lldb_script(port: int, cmds_py: Path, mmu: bool) -> str:
    cmds = [
        'settings set target.process.disable-memory-cache true',
        f'command script import {cmds_py}',
        f'gdb-remote 127.0.0.1:{port}',
        # Breakpoints, threads and registers
        'breakpoint set -n test_add',
        'continue',
        'thread list',
        'extrainfo',
        'thread backtrace all',
        'register read gelr gsr',
        'register write r28 0xcafe0028',
        'register write m1 0x55',
        'thread step-inst',
        'register read r28 m1',
        'breakpoint delete -f',
    ]
    # Watchpoints need the MMU
    if mmu:
        cmds += [
            'watchpoint set variable watched.val',
            'continue',
            'print watched.val',
            'continue',
            'print watched.val',
            'watchpoint delete -f',
        ]
    else:
        # A failing command would end the script
        cmds += ['script lldb.debugger.HandleCommand("watchpoint set variable watched.val")']
    cmds += [
        # Fault in test_fault(): return 9 from it
        'continue',
        'thread return 9',
        'register write r0 9',
        'breakpoint set -n test_spin',
        'continue',
        'breakpoint delete -f',
        'print fault_result',
        # Stop the spinning target
        'ctrlc',
        'print spin_done=1',
        # k_panic()
        'continue',
        'process kill',
    ]
    return '\n'.join(cmds) + '\n'


def expected(mmu: bool) -> list[str]:
    exp = [
        r'stop reason = breakpoint 1\.1\s+frame #0: \S+ zephyr\.elf`test_add',
        r"thread #\d+: tid = 0x[0-9a-f]+, .* name = 'idle'",
        r"thread #\d+: tid = 0x[0-9a-f]+, .* name = 'worker_thread'",
        r'zephyr\.elf`worker\(.*\) at main\.c',
        r'extrainfo: main 0x[0-9a-f]+ stopped',
        r'extrainfo: worker_thread 0x[0-9a-f]+ pending',
        r'extrainfo: idle 0x[0-9a-f]+ ready',
        r'extrainfo: unknown E01',
        r'gsr = 0x',
        r'stop reason = instruction step into',
        r'r28 = 0xcafe0028',
        r'm1 = 0x00000055',
    ]
    if mmu:
        exp += [
            r'stop reason = watchpoint 1',
            r'\(volatile uint32_t\) 1\b',
            r'\(volatile uint32_t\) 2\b',
        ]
    else:
        exp += [r'error: Watchpoint creation failed']
    exp += [
        r'stop reason = SIGBUS: cause 0x20, badva 0x[0-9a-f]+\s+'
        r'frame #0: \S+ zephyr\.elf`test_fault',
        r'stop reason = breakpoint 2\.1\s+frame #0: \S+ zephyr\.elf`test_spin',
        r'\(volatile uint32_t\) 9\b',
        r'stop reason = signal SIGINT\s+frame #0: \S+ zephyr\.elf`test_spin',
        r'ctrlc: state 5 signal SIGINT',
        r'stop reason = SIGABRT: fatal error 4',
        r'Process \d+ exited with status = 9',
    ]
    return exp


def test_gdbstub_lldb(unlaunched_dut: DeviceAdapter):
    lldb = shutil.which('lldb')
    if lldb is None:
        pytest.skip('lldb not found')

    build_dir = Path(unlaunched_dut.device_config.build_dir)
    config = (build_dir / 'zephyr' / '.config').read_text()
    mmu = 'CONFIG_HEXAGON_MMU=y' in config.splitlines()
    port = free_port()
    script = build_dir / 'gdbstub.lldb'
    script.write_text(lldb_script(port, Path(__file__).parent / 'lldb_cmds.py', mmu))

    qemu_cmd = qemu_command(build_dir, port)
    logger.info(f'Run QEMU: {shlex.join(qemu_cmd)}')
    with open(build_dir / 'qemu.log', 'w') as qemu_log:
        qemu = subprocess.Popen(qemu_cmd, cwd=build_dir, stdout=qemu_log, stderr=subprocess.STDOUT)
    try:
        wait_listen(port, qemu)
        cmd = [lldb, '-b', '-s', str(script), str(build_dir / 'zephyr' / 'zephyr.elf')]
        logger.info(f'Run LLDB: {shlex.join(cmd)}')
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=LLDB_TIMEOUT)
    finally:
        qemu.kill()
        qemu.wait()

    (build_dir / 'lldb.log').write_text(result.stdout + result.stderr)
    logger.debug(f'LLDB output:\n{result.stdout}\n{result.stderr}')
    assert result.returncode == 0
    output = result.stdout + result.stderr
    missing = [exp for exp in expected(mmu) if re.search(exp, output) is None]
    assert not missing, f'LLDB output lacks {missing}'
