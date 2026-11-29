.. zephyr:board:: iq9075_evk

Overview
********

The Qualcomm IQ-9075 EVK carries the SA8775P (Lemans) SoC. Zephyr runs on
compute DSP 0 (``iq9075_evk/sa8775p/cdsp0``) or compute DSP 1
(``iq9075_evk/sa8775p/cdsp1``), both Hexagon v73, as a guest of the Hexagon
Virtual Machine (HVM). The application processors act as the host.
They load the DSP image and start it. The steps below use the stock Linux
image and its remoteproc driver, but any host that follows the same boot
handshake works.

Supported features
==================

- HVM timer and interrupts
- Hexagon MMU, with uncached mappings for devices and SMEM
- RAM console at 0x9d000000 (64 KiB), which the host can read from a coredump
- Mailbox (``qcom,mbox``) and hardware spinlock (``qcom,hwspinlock``)
- SMEM and SMP2P
- Boot handshake with the host: ready and handover at boot, and an
  acknowledgment when the host asks the DSP to stop

Memory map
==========

The host reserves the cdsp0 carveout at 0x9b500000 (30 MiB):

=============  ==========  ==================
Address        Size        Use
=============  ==========  ==================
0x9b800000     8 MiB       HVM
0x9c000000     16 MiB      Zephyr image
0x9d000000     64 KiB      RAM console
=============  ==========  ==================

The cdsp1 carveout is at 0x9d400000 (30 MiB):

=============  ==========  ==================
Address        Size        Use
=============  ==========  ==================
0x9d800000     8 MiB       HVM
0x9e000000     16 MiB      Zephyr image
0x9f000000     64 KiB      RAM console
=============  ==========  ==================

HVM and Zephyr must start on a 4 MiB boundary.

Building
********

Build HVM's loadlinux for this DSP (H2K_LOAD_ADDR=0x9b800000,
LINUX_LINK_ADDR=0x9c000000, ARCHV=73) and point ``HEXAGON_H2_LOADLINUX`` at
it. The build then also writes ``zephyr/zephyr_hvm.elf``, HVM and Zephyr
merged into one image entering HVM. For cdsp1, use H2K_LOAD_ADDR=0x9d800000
and LINUX_LINK_ADDR=0x9e000000.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: iq9075_evk/sa8775p/cdsp0
   :goals: build

Flashing
********

The SoC profile asks for MBN v6 with SHA384 hashes, CDSP0 SW ID 0x17. On
parts without secure boot, ``qtestsign`` produces that::

   qtestsign.py -v6 cdsp -o cdsp0.mbn build/zephyr/zephyr_hvm.elf

The image is not relocatable, so the cdsp0 carveout must start at
0x9b500000 and reach 0x9d011000. For cdsp1 (SW ID 0x44), sign with
``qtestsign.py -v6 cdsp1``; its carveout starts at 0x9d400000. With Linux as the host, load it under a new
name rather than replacing the stock firmware::

   cp cdsp0.mbn /lib/firmware/zephyr-cdsp0.mbn
   grep . /sys/class/remoteproc/*/name     # find N for cdsp0
   echo stop > /sys/class/remoteproc/remoteprocN/state
   echo zephyr-cdsp0.mbn > /sys/class/remoteproc/remoteprocN/firmware
   echo start > /sys/class/remoteproc/remoteprocN/state

``running`` in ``state`` means remoteproc saw the SMP2P ready bit.

Console
*******

The RAM console sits in the carveout, which the host does not map. With
Linux, a remoteproc coredump holds every loaded segment, the console
included::

   echo enabled > /sys/class/remoteproc/remoteprocN/coredump
   echo crash > /sys/kernel/debug/remoteproc/remoteprocN/crash

The dump appears under ``/sys/class/devcoredump/``. Some images hand it to a
ramdump service instead, which writes it to ``/var/spool/crash``. The console
is the PT_LOAD segment at 0x9d000000, NUL padded. Recovery restarts the DSP.
