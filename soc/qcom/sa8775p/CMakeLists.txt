# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: Apache-2.0

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/hexagon/linker.ld CACHE INTERNAL "")

# The ADSP is a v66 core, the other DSPs are v73.
if(CONFIG_SOC_SA8775P_ADSP)
  zephyr_compile_options(-mv66)
  zephyr_link_libraries(-mv66)
endif()
