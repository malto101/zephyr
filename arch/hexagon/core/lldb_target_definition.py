# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

"""LLDB register layout of the Hexagon GDB stub.

The stub answers no qRegisterInfo or target.xml queries, so LLDB reads
the layout from here:

  (lldb) settings set plugin.process.gdb-remote.target-definition-file \\
         $ZEPHYR_BASE/arch/hexagon/core/lldb_target_definition.py
  (lldb) target create build/zephyr/zephyr.elf
  (lldb) gdb-remote <host>:<port>

The order follows enum hexagon_gdb_reg in
include/zephyr/arch/hexagon/gdbstub.h.
"""

import lldb

REG_BYTES = 4
NUM_GPRS = 32

SETS = ["General Purpose Registers", "Control Registers", "Guest Registers"]
SET_GPR = 0
SET_CTRL = 1
SET_GUEST = 2

GENERIC = {
    "r29": lldb.LLDB_REGNUM_GENERIC_SP,
    "r30": lldb.LLDB_REGNUM_GENERIC_FP,
    "r31": lldb.LLDB_REGNUM_GENERIC_RA,
    "pc": lldb.LLDB_REGNUM_GENERIC_PC,
}

ALT_NAMES = {"r29": "sp", "r30": "fp", "r31": "lr"}

# Name, register set and DWARF number of the registers after r0-r31
OTHER_REGS = [
    ("pc", SET_GPR, 76),
    ("p3_0", SET_CTRL, 71),
    ("sa0", SET_CTRL, 67),
    ("lc0", SET_CTRL, 68),
    ("sa1", SET_CTRL, 69),
    ("lc1", SET_CTRL, 70),
    ("m0", SET_CTRL, 73),
    ("m1", SET_CTRL, 74),
    ("usr", SET_CTRL, 75),
    ("ugp", SET_CTRL, 77),
    ("gp", SET_CTRL, 78),
    ("cs0", SET_CTRL, 79),
    ("cs1", SET_CTRL, 80),
    ("upcyclelo", SET_CTRL, 81),
    ("upcyclehi", SET_CTRL, 82),
    ("framelimit", SET_CTRL, 83),
    ("framekey", SET_CTRL, 84),
    ("pktcountlo", SET_CTRL, 85),
    ("pktcounthi", SET_CTRL, 86),
    ("utimerlo", SET_CTRL, 97),
    ("utimerhi", SET_CTRL, 98),
    ("gelr", SET_GUEST, 220),
    ("gsr", SET_GUEST, 221),
    ("gosp", SET_GUEST, 222),
    ("gbadva", SET_GUEST, 223),
]


def _registers():
    regs = [(f"r{n}", SET_GPR, n) for n in range(NUM_GPRS)] + OTHER_REGS
    infos = []

    for regno, (name, reg_set, dwarf) in enumerate(regs):
        info = {
            "name": name,
            "set": reg_set,
            "bitsize": REG_BYTES * 8,
            "offset": regno * REG_BYTES,
            "encoding": lldb.eEncodingUint,
            "format": lldb.eFormatHex,
            "dwarf": dwarf,
        }
        if name in GENERIC:
            info["generic"] = GENERIC[name]
        if name in ALT_NAMES:
            info["alt-name"] = ALT_NAMES[name]
        infos.append(info)

    return infos


def get_target_definition():
    regs = _registers()

    return {
        "sets": SETS,
        "registers": regs,
        "host-info": {
            "triple": "hexagon-unknown-unknown-elf",
            "endian": lldb.eByteOrderLittle,
            "ptrsize": REG_BYTES,
        },
        "g-packet-size": len(regs) * REG_BYTES,
    }


def get_dynamic_setting(target, setting_name):
    """Entry point LLDB calls for the target definition."""
    if setting_name == "gdb-server-target-definition":
        return get_target_definition()
    return None
