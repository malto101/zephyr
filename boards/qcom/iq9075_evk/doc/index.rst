.. zephyr:board:: iq9075_evk

Overview
********

The Qualcomm IQ-9075 EVK carries the SA8775P (Lemans) SoC. Zephyr runs on its
Hexagon DSPs (v66 ADSP, v73 others) as a guest of the Hexagon Virtual Machine (HVM):

=============================  =========================================
Target                         DSP
=============================  =========================================
``iq9075_evk/sa8775p/adsp``    Audio DSP (LPASS), no HVX
``iq9075_evk/sa8775p/cdsp0``   Compute DSP 0
``iq9075_evk/sa8775p/cdsp1``   Compute DSP 1
``iq9075_evk/sa8775p/gpdsp0``  General purpose DSP 0
``iq9075_evk/sa8775p/gpdsp1``  General purpose DSP 1
=============================  =========================================
 The application processors act as the host.
They load the DSP image and start it. The steps below use the stock Linux
image and its remoteproc driver, but any host that follows the same boot
handshake works.

Supported features
==================

- HVM timer and interrupts
- Hexagon MMU, with uncached mappings for devices and SMEM
- RAM console (64 KiB), which the host can read from a coredump
- Mailbox (``qcom,mbox``) and hardware spinlock (``qcom,hwspinlock``)
- SMEM and SMP2P
- Console over RPMsg (GLINK) to the host
- Boot handshake with the host: ready and handover at boot, and an
  acknowledgment when the host asks the DSP to stop

Memory map
==========

The host reserves a 30 MiB carveout per DSP. Zephyr places HVM (8 MiB), its
own image (16 MiB) and the RAM console (64 KiB) in it:

========  ==========  ==========  ==========  ===========
DSP       Carveout    HVM         Zephyr      RAM console
========  ==========  ==========  ==========  ===========
adsp      0x95900000  0x95c00000  0x96400000  0x97400000
gpdsp0    0x97800000  0x97800000  0x98000000  0x99000000
gpdsp1    0x99600000  0x99800000  0x9a000000  0x9b000000
cdsp0     0x9b500000  0x9b800000  0x9c000000  0x9d000000
cdsp1     0x9d400000  0x9d800000  0x9e000000  0x9f000000
========  ==========  ==========  ==========  ===========

HVM and Zephyr must start on a 4 MiB boundary.

Building
********

Build HVM's loadlinux for the DSP, with H2K_LOAD_ADDR at its HVM address,
LINUX_LINK_ADDR at its Zephyr address and ARCHV=73 (ARCHV=66 for the ADSP), and point
``HEXAGON_H2_LOADLINUX`` at it. The build then also writes
``zephyr/zephyr_hvm.elf``, HVM and Zephyr merged into one image entering HVM.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: iq9075_evk/sa8775p/cdsp0
   :goals: build

Flashing
********

The SoC profile asks for MBN v6 with SHA384 hashes. On parts without secure
boot, ``qtestsign`` produces that, with the firmware type of the DSP
(``adsp``, ``cdsp``, ``cdsp1``, ``gpdsp0`` or ``gpdsp1``)::

   qtestsign.py -v6 cdsp -o zephyr-cdsp0.mbn build/zephyr/zephyr_hvm.elf

The image is not relocatable, so the carveout must start where the table
above says. With Linux as the host, stop the FastRPC daemon of the DSP and
load the image under a new name rather than replacing the stock firmware::

   cp zephyr-cdsp0.mbn /lib/firmware/
   grep . /sys/class/remoteproc/*/name     # 26300000.remoteproc is cdsp0
   echo stop > /sys/class/remoteproc/remoteprocN/state
   echo zephyr-cdsp0.mbn > /sys/class/remoteproc/remoteprocN/firmware
   echo start > /sys/class/remoteproc/remoteprocN/state

``running`` in ``state`` means remoteproc saw the SMP2P ready bit.

On the stock image, stopping the ADSP waits for every user of the sound card
to close it, so stop PipeWire first.

Console
*******

The console is the ``rpmsg-raw`` GLINK channel to the host. With Linux it
appears as ``/dev/rpmsg/<edge>/rpmsg-raw``, where the edge is ``lpass``,
``cdsp``, ``cdsp1``, ``gdsp0`` or ``gdsp1``::

   cat /dev/rpmsg/cdsp/rpmsg-raw

Output written before the host opens the channel is buffered, up to 4 KiB.

The RAM console sits in the carveout, which the host does not map. With
Linux, a remoteproc coredump holds every loaded segment, the console
included::

   echo enabled > /sys/class/remoteproc/remoteprocN/coredump
   echo crash > /sys/kernel/debug/remoteproc/remoteprocN/crash

The dump appears under ``/sys/class/devcoredump/``. Some images hand it to a
ramdump service instead, which writes it to ``/var/spool/crash``. The console
is the PT_LOAD segment at the RAM console address, NUL padded. Recovery restarts the DSP.
