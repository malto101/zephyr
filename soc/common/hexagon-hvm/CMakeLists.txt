# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

zephyr_sources_ifdef(CONFIG_PM power.c)
zephyr_sources_ifdef(CONFIG_REBOOT reboot.c)

if(CONFIG_HEXAGON_HVM_MERGED_IMAGE)
  zephyr_get(HEXAGON_H2_LOADLINUX)
  if(HEXAGON_H2_LOADLINUX)
    set(merged ${ZEPHYR_BINARY_DIR}/${KERNEL_NAME}_hvm.elf)
    set_property(GLOBAL APPEND PROPERTY extra_post_build_commands
      COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/merge_elf.py
        --hvm ${HEXAGON_H2_LOADLINUX}
        --guest ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME}
        -o ${merged}
    )
    set_property(GLOBAL APPEND PROPERTY extra_post_build_byproducts ${merged})
  else()
    message(STATUS "HEXAGON_H2_LOADLINUX is not set, skipping ${KERNEL_NAME}_hvm.elf")
  endif()
endif()
