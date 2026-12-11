# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

'''
Debug the target with LLDB over the GDB stub: breakpoints, stepping,
register writes, watchpoints, faults and fatal errors. The stub has no
register queries, so LLDB takes the layout from a target definition.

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
TARGET_DEFINITION = (
    Path(__file__).resolve().parents[5] / 'arch' / 'hexagon' / 'core' / 'lldb_target_definition.py'
)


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


def lldb_script(port: int, mmu: bool) -> str:
    cmds = [
        'settings set target.process.disable-memory-cache true',
        f'settings set plugin.process.gdb-remote.target-definition-file {TARGET_DEFINITION}',
        f'gdb-remote 127.0.0.1:{port}',
        # Resume from faults with 'c': the stub has no 'C'
        'process handle -p false SIGILL SIGEMT SIGSEGV SIGABRT',
        # Breakpoints and registers
        'breakpoint set -n test_add',
        'continue',
        'register read gelr gsr',
        'register write r28 0xcafe0028',
        'register write m1 0x55',
        'thread step-inst',
        'register read r28 m1',
        'bt',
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
        # k_panic()
        'continue',
        'print fault_result',
    ]
    return '\n'.join(cmds) + '\n'


def expected(mmu: bool) -> list[str]:
    exp = [
        r'stop reason = breakpoint 1\.1\s+frame #0: \S+ zephyr\.elf`test_add',
        r'gsr = 0x',
        r'stop reason = instruction step into',
        r'r28 = 0xcafe0028',
        r'm1 = 0x00000055',
        r'frame #1: \S+ zephyr\.elf`main at main\.c',
    ]
    if mmu:
        # The stop reply does not tell a watchpoint from a breakpoint
        exp += [
            r'stop reason = signal SIGTRAP\s+frame #0: \S+ zephyr\.elf`test_watch',
            r'\(volatile uint32_t\) 0\b',
            r'\(volatile uint32_t\) 1\b',
        ]
    else:
        exp += [r'error: Watchpoint creation failed']
    exp += [
        # GDB_EXCEPTION_MEMORY_FAULT is signal 7, SIGEMT
        r'stop reason = signal SIGEMT\s+frame #0: \S+ zephyr\.elf`test_fault',
        r'stop reason = signal SIGABRT\s+frame #0: \S+ zephyr\.elf`z_hexagon_gdb_abort',
        r'\(volatile uint32_t\) 9\b',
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
    script.write_text(lldb_script(port, mmu))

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
