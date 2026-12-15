# SPDX-License-Identifier: Apache-2.0

if(CONFIG_ZEPHYR_CMSIS_MODULE AND NOT CONFIG_ZEPHYR_CMSIS_6_MODULE)
  # The legacy Cortex-M3 CMSIS header names the SCB priority array SHP.
  set_property(SOURCE "${ZEPHYR_BASE}/arch/arm/core/cortex_m/scb.c"
    TARGET_DIRECTORY arch__arm__core__cortex_m
    APPEND PROPERTY COMPILE_DEFINITIONS SHPR=SHP)
endif()
