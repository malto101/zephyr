# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/hexagon/linker.ld CACHE INTERNAL "")

if(CONFIG_SOC_QRB2210_ADSP)
  zephyr_compile_options(-mv66)
  zephyr_link_libraries(-mv66)
elseif(CONFIG_SOC_QRB2210_MPSS)
  zephyr_compile_options(-mv67)
  zephyr_link_libraries(-mv67)
endif()
