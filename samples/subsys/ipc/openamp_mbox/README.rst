.. zephyr:code-sample:: openamp_mbox
   :name: OpenAMP over a mailbox and shared memory
   :relevant-api: mbox_interface

   Exchange RPMsg messages between two processors with OpenAMP, using a
   mailbox for the kicks.

Overview
********

The two sides share a memory region and a mailbox. The virtio driver side
(``CONFIG_SAMPLE_OPENAMP_HOST=y``) clears the region, sets up the buffer pool
and waits. The device side announces an ``ampping`` endpoint, then the two
exchange counters and print the round trip time.

The region holds the virtio status at offset 0, the buffer pool from 0x400
and the two vrings at the end. Each side kicks the other through the ``tx``
mailbox channel and receives kicks on ``rx``.

Unlike :zephyr:code-sample:`openamp`, the region does not need a fixed
address: it can also be a Qualcomm SMEM item allocated at runtime.

Configuration
*************

A ``zephyr,openamp-mbox-sample`` node describes the peer:

.. code-block:: devicetree

   openamp-mbox {
           compatible = "zephyr,openamp-mbox-sample";
           mboxes = <&mbox 0x120003>, <&mbox 0x120003>;
           mbox-names = "tx", "rx";
           /* Either a fixed region */
           memory-region = <&shm>;
           /* or an SMEM item */
           smem = <&smem>;
           smem-host = <0xfffe>;
           smem-item = <1001>;
           smem-size = <0x10000>;
   };

The ``boards`` directory has pairs for the IQ-9075 EVK:

=========================  ==========================  ==========================
Host                       Device                      Shared memory
=========================  ==========================  ==========================
iq9075_evk/sa8775p/cdsp0   iq9075_evk/sa8775p/cdsp1    SMEM global partition
iq9075_evk/sa8775p/gpdsp0  iq9075_evk/sa8775p/gpdsp1   SMEM GPDSP0/GPDSP1 partition
=========================  ==========================  ==========================

For another board, add an overlay with the node and a ``.conf`` that sets
``CONFIG_SAMPLE_OPENAMP_HOST=y`` on one side.

Building and Running
********************

Build the sample for both sides:

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/ipc/openamp_mbox
   :board: iq9075_evk/sa8775p/cdsp0
   :goals: build

.. zephyr-app-commands::
   :zephyr-app: samples/subsys/ipc/openamp_mbox
   :board: iq9075_evk/sa8775p/cdsp1
   :goals: build

Start the host first, since it clears the region, then the device. The host
prints:

.. code-block:: console

   openamp host on iq9075_evk/sa8775p/cdsp0
   shm 0x90912f08 size 0x10000
   waiting for remote
   ns bind ampping dest 1024: 0
   rpmsg 0
   done rx 1000 bad 0 kicks 1001, 105963 us (105 us/round)
