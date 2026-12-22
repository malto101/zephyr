.. zephyr:board:: arduino_uno_q

Overview
********

The Arduino UNO Q is a development board featuring a Qualcomm QRB2210
processor (Quad core ARM Cortex-A53) and an STM32U585 microcontroller.
The board is designed around the Arduino form factor and is compatible
with traditional Arduino shields and accessories.
Zephyr runs on two targets of the board:

================================  ============================================
Target                            Core
================================  ============================================
``arduino_uno_q/stm32u585xx``     STM32U585 microcontroller
``arduino_uno_q/qrb2210/adsp``    Hexagon v66 audio DSP (LPASS) of the QRB2210
``arduino_uno_q/qrb2210/mpss``    Hexagon v67 modem DSP (MPSS) of the QRB2210
================================  ============================================

Hardware
********

- Qualcomm QRB2210 Processor (Quad core ARM Cortex-A53)
- STM32U585 Microcontroller (ARM Cortex-M33 at 160 MHz)
- 2 Mbyte of Flash memory and 786 Kbytes of RAM
- 2 RGB user LEDs
- One 13x8 LED Matrix
- Internal UART and SPI buses connected to the QRB2210
- Built-in CMSIS-DAP debug adapter (through QRB2210)

Supported Features
==================

.. zephyr:board-supported-hw::

Programming and debugging
*************************

.. zephyr:board-supported-runners::

Debug adapter
=============

The QRB2210 microprocessor can act as an SWD debug adapter for the STM32U585.
This is supported by the ``openocd`` binary available in the board, and its
functionality can be made available to the computer via ``adb`` port forwarding
commands.

This interface is not yet integrated with the ``west flash`` command, but
debugging is supported.

Debugging
=========

Debugging can be done with the usual ``west debug`` command after starting the
debug server on the board. The following commands, run from an USB-connected
computer, allow to debug the :zephyr:code-sample:`blinky` application on the
Uno Q board:

.. code-block:: console

   adb forward tcp:3333 tcp:3333 && adb shell arduino-debug
   # in a different shell
   west build -b arduino_uno_q/stm32u585xx samples/basic/blinky
   west debug -r openocd

Restoring the Arduino sketch loader
===================================

The Arduino UNO Q comes with a pre-installed application that acts as a loader
for user sketches, and is shipped as part of the Arduino Zephyr cores. If you
overwrite this application, you can restore it later by issuing the following
command from an USB-connected computer:

.. code-block:: console

   adb shell arduino-cli burn-bootloader -b arduino:zephyr:unoq -P jlink

The same ``arduino-cli`` command can also be directly used on the board, when
in standalone mode:

.. code-block:: console

   arduino-cli burn-bootloader -b arduino:zephyr:unoq -P jlink

QRB2210 audio DSP
*****************

The ``arduino_uno_q/qrb2210/adsp`` target runs Zephyr on the Hexagon v66 audio
DSP as a guest of the Hexagon Virtual Machine (HVM). The application processors
act as the host: they load the DSP image and start it. The steps below use the
Debian image shipped with the board and its remoteproc driver.

Supported features:

- HVM timer and interrupts
- Hexagon MMU, with uncached mappings for devices and SMEM
- RAM console (64 KiB), which the host can read from a coredump
- Mailbox over the QDSP6SS IPC register (``qcom,q6ss-ipc``) and hardware
  spinlock (``qcom,hwspinlock``)
- SMEM and SMP2P
- Console over RPMsg (GLINK) to the host
- Boot handshake with the host: ready and handover at boot, and an
  acknowledgment when the host asks the DSP to stop

The host reserves a 28 MiB carveout at 0x51a00000. HVM (4 MiB) starts at
0x51c00000, Zephyr (16 MiB) at 0x52000000 and the RAM console at 0x53000000.
HVM and Zephyr must start on a 4 MiB boundary.

Build HVM's loadlinux with ``H2K_LOAD_ADDR=0x51c00000``,
``LINUX_LINK_ADDR=0x52000000`` and ``ARCHV=66``, and point
``HEXAGON_H2_LOADLINUX`` at it. The build then also writes
``zephyr/zephyr_hvm.elf``, HVM and Zephyr merged into one image entering HVM.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: arduino_uno_q/qrb2210/adsp
   :goals: build

Sign the image as MBN v6 with ``qtestsign`` and load it under a new name
rather than replacing the stock firmware. Stopping the ADSP waits for every
user of the sound card to close it, so stop PipeWire first, for every logged
in user including the display manager::

   qtestsign.py -v6 adsp -o zephyr-adsp.mbn build/zephyr/zephyr_hvm.elf
   cp zephyr-adsp.mbn /lib/firmware/
   echo stop > /sys/class/remoteproc/remoteproc1/state
   echo zephyr-adsp.mbn > /sys/class/remoteproc/remoteproc1/firmware
   echo start > /sys/class/remoteproc/remoteproc1/state

``remoteproc1`` is the one whose ``name`` reads ``adsp``. The console is the
``rpmsg-raw`` GLINK channel to the host, which appears as an RPMsg character
device such as ``/dev/rpmsg0``::

   cat /dev/rpmsg0

QRB2210 modem DSP
*****************

The ``arduino_uno_q/qrb2210/mpss`` target runs Zephyr on the Hexagon v67 modem
DSP the same way, with the features of the audio DSP target. The stock modem
DSP firmware also runs the WLAN firmware, so Wi-Fi is down while Zephyr runs
there. Loading the stock firmware again brings it back.

The host reserves a 105 MiB carveout at 0x4ab00000. HVM (4 MiB) starts at
0x4ac00000, Zephyr (16 MiB) at 0x4b000000 and the RAM console at 0x4c000000.

The doorbells from the host are L2VIC lines 336 and 338. HVM's loadlinux must
hand at least the first 371 interrupts to the guest (``TOTAL_INTS``). The QDSP6SS
private registers of the modem DSP start on the 1 MiB page after the public
ones, so HVM must map the page holding the private base for its L2VIC and
timer accesses. Build loadlinux with ``H2K_LOAD_ADDR=0x4ac00000``,
``LINUX_LINK_ADDR=0x4b000000`` and ``ARCHV=67``.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: arduino_uno_q/qrb2210/mpss
   :goals: build

Sign the image for the modem and load it on the remoteproc whose ``name``
reads ``modem``, usually ``remoteproc0``::

   qtestsign.py -v6 modem -o zephyr-mpss.mbn build/zephyr/zephyr_hvm.elf
   cp zephyr-mpss.mbn /lib/firmware/
   echo stop > /sys/class/remoteproc/remoteproc0/state
   echo zephyr-mpss.mbn > /sys/class/remoteproc/remoteproc0/firmware
   echo start > /sys/class/remoteproc/remoteproc0/state

Stopping the modem DSP waits a few seconds for a subsystem control service
that Zephyr does not provide, then completes.
