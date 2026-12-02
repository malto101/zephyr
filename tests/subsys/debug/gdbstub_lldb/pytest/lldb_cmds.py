# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

'''
LLDB commands for the test script:

ctrlc: resume the target, then interrupt it as Ctrl-C does. In batch mode
a plain "continue" would wait for a stop that never comes.

extrainfo: send qThreadExtraInfo for every thread and for an unknown
thread ID, and print the decoded replies.
'''

import re
import time

import lldb

UNKNOWN_TID = 0xDEAD0000


def ctrlc(debugger, command, result, internal_dict):
    process = debugger.GetSelectedTarget().GetProcess()
    debugger.SetAsync(True)
    process.Continue()
    time.sleep(2)
    process.SendAsyncInterrupt()
    for _ in range(300):
        if process.GetState() == lldb.eStateStopped:
            break
        time.sleep(0.1)
    debugger.SetAsync(False)
    thread = process.GetSelectedThread()
    result.AppendMessage(f'ctrlc: state {process.GetState()} {thread.GetStopDescription(100)}')


def send_packet(debugger, packet):
    ret = lldb.SBCommandReturnObject()
    debugger.GetCommandInterpreter().HandleCommand(f'process plugin packet send "{packet}"', ret)
    match = re.search(r'response: (\S*)', ret.GetOutput() or '')
    return match.group(1) if match else ''


def extrainfo(debugger, command, result, internal_dict):
    process = debugger.GetSelectedTarget().GetProcess()
    for thread in process:
        reply = send_packet(debugger, f'qThreadExtraInfo,{thread.GetThreadID():x}')
        try:
            text = bytes.fromhex(reply).decode()
        except ValueError:
            text = f'bad reply {reply}'
        result.AppendMessage(f'extrainfo: {thread.GetName()} 0x{thread.GetThreadID():x} {text}')
    reply = send_packet(debugger, f'qThreadExtraInfo,{UNKNOWN_TID:x}')
    result.AppendMessage(f'extrainfo: unknown {reply}')


def __lldb_init_module(debugger, internal_dict):
    debugger.HandleCommand(f'command script add -f {__name__}.ctrlc ctrlc')
    debugger.HandleCommand(f'command script add -f {__name__}.extrainfo extrainfo')
