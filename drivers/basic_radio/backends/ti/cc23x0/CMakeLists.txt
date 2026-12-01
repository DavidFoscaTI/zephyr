# Copyright (c) 2026 Texas Instruments Incorporated
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(basic_radio_cc23x0.c)

# Certified PHY catalog, one file per device. To add a device, add its
# basic_radio_cc23x0_phy_catalog_<soc>.c below and its SoC to
# BASIC_RADIO_CC23X0_PHY_CATALOG in Kconfig.
zephyr_library_sources_ifdef(CONFIG_SOC_CC2340R5 basic_radio_cc23x0_phy_catalog_cc2340r5.c)

zephyr_library_include_directories(.)
