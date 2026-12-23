.. zephyr:code-sample:: uno_q_bt_shell
   :name: Shell over Bluetooth on the UNO Q DSPs
   :relevant-api: bluetooth shell_api

   Run the Zephyr shell over a Bluetooth Classic serial port from a Hexagon DSP.

Overview
********

The Zephyr Bluetooth host runs on the MPSS or ADSP of the Arduino UNO Q and
serves the shell over the Serial Port Profile (RFCOMM). The WCN3988 controller
sits on a host UART, so the host relays H4 packets between the ``bt-hci``
GLINK channel and its HCI user channel with
:zephyr_file:`boards/arduino/uno_q/support/hci_glink_relay.py`. The relay
lights the ``unoq:user-blue1`` LED while a peer is connected.

Besides the stock ``kernel`` and ``device`` commands, the sample adds
``board`` and ``link``, which prints the peer address, security level and
connection time.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/boards/arduino/uno_q/bt_shell
   :board: arduino_uno_q/qrb2210/mpss
   :goals: build
   :compact:

Load the signed image through remoteproc, then start the relay as root on the
host:

.. code-block:: console

   # python3 hci_glink_relay.py --rproc remoteproc0

Pair with "Zephyr on Hexagon" from the PC. On Windows the pairing creates an
outgoing "Standard Serial over Bluetooth link" COM port; open it with any
terminal program:

.. code-block:: console

   uart:~$ board
   arduino_uno_q/qrb2210/mpss, hexagon
   uart:~$ link
   peer F4:28:9D:57:48:78, security level 2, up 66 s
