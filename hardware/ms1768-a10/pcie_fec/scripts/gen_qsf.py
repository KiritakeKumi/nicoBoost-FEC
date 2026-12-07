#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Generate pcie_fec.qsf for MS1768 Arria 10 (10AXF40AA) PCIe#1 + FEC accelerator.

Self-contained pin table verified on Microsoft 1768 (Catapult v3 / Longs Peak)
for PCIe Gen3 x4/x8 DMA and dual-channel 72-bit ECC DDR4-2133 operation.

Run from hardware/ms1768-a10/pcie_fec:
    python scripts/gen_qsf.py
"""
from __future__ import annotations
import glob
import re
from pathlib import Path

# Verified MS1768 (10AXF40AA) pinout for clk_u59, LEDs[8:0], and PCIe#1 (edge lanes 1-8).
PINS = {
    "clk_u59": "PIN_AP20",
    "leds[0]": "PIN_AM17",
    "leds[1]": "PIN_AH18",  # Shared with AS DATA0 -> RESERVE_DATA0_AFTER_CONFIGURATION required!
    "leds[2]": "PIN_AJ18",
    "leds[3]": "PIN_AH17",
    "leds[4]": "PIN_AJ16",
    "leds[5]": "PIN_AK17",
    "leds[6]": "PIN_AK16",
    "leds[7]": "PIN_AK18",
    "leds[8]": "PIN_AL18",
    "clk_pcie1": "PIN_AN29",
    "pcie1_perstn": "PIN_AW16",
    "pcie1_rx[0]": "PIN_AN33",
    "pcie1_tx[0]": "PIN_AU37",
    "pcie1_rx[1]": "PIN_AM31",
    "pcie1_tx[1]": "PIN_AT35",
    "pcie1_rx[2]": "PIN_AM35",
    "pcie1_tx[2]": "PIN_AT39",
    "pcie1_rx[3]": "PIN_AL33",
    "pcie1_tx[3]": "PIN_AR37",
    "pcie1_rx[4]": "PIN_AK31",
    "pcie1_tx[4]": "PIN_AP35",
    "pcie1_rx[5]": "PIN_AK35",
    "pcie1_tx[5]": "PIN_AP39",
    "pcie1_rx[6]": "PIN_AJ33",
    "pcie1_tx[6]": "PIN_AN37",
    "pcie1_rx[7]": "PIN_AH31",
    "pcie1_tx[7]": "PIN_AM39",
}


# Verified MS1768 (10AXF40AA) dual-channel DDR4-2133 (72-bit ECC) pinout
DDR4_PINS = [
    'set_location_assignment PIN_AN3 -to emif_bot_mem_mem_a[0]',
    'set_location_assignment PIN_AM4 -to emif_bot_mem_mem_a[1]',
    'set_location_assignment PIN_AL3 -to emif_bot_mem_mem_a[2]',
    'set_location_assignment PIN_AL4 -to emif_bot_mem_mem_a[3]',
    'set_location_assignment PIN_AL5 -to emif_bot_mem_mem_a[4]',
    'set_location_assignment PIN_AK5 -to emif_bot_mem_mem_a[5]',
    'set_location_assignment PIN_AK6 -to emif_bot_mem_mem_a[6]',
    'set_location_assignment PIN_AJ6 -to emif_bot_mem_mem_a[7]',
    'set_location_assignment PIN_AK3 -to emif_bot_mem_mem_a[8]',
    'set_location_assignment PIN_AJ4 -to emif_bot_mem_mem_a[9]',
    'set_location_assignment PIN_AJ5 -to emif_bot_mem_mem_a[10]',
    'set_location_assignment PIN_AH6 -to emif_bot_mem_mem_a[11]',
    'set_location_assignment PIN_AG7 -to emif_bot_mem_mem_a[12]',
    'set_location_assignment PIN_AJ3 -to emif_bot_mem_mem_a[13]',
    'set_location_assignment PIN_AH3 -to emif_bot_mem_mem_a[14]',
    'set_location_assignment PIN_AF7 -to emif_bot_mem_mem_a[15]',
    'set_location_assignment PIN_AE7 -to emif_bot_mem_mem_a[16]',
    'set_location_assignment PIN_AB1 -to emif_bot_mem_mem_dq[0]',
    'set_location_assignment PIN_AA4 -to emif_bot_mem_mem_dq[1]',
    'set_location_assignment PIN_AB2 -to emif_bot_mem_mem_dq[2]',
    'set_location_assignment PIN_Y1 -to emif_bot_mem_mem_dq[3]',
    'set_location_assignment PIN_AC3 -to emif_bot_mem_mem_dq[4]',
    'set_location_assignment PIN_Y2 -to emif_bot_mem_mem_dq[5]',
    'set_location_assignment PIN_AC4 -to emif_bot_mem_mem_dq[6]',
    'set_location_assignment PIN_W1 -to emif_bot_mem_mem_dq[7]',
    'set_location_assignment PIN_AN2 -to emif_bot_mem_mem_reset_n[0]',
    'set_location_assignment PIN_AH2 -to emif_bot_mem_mem_par[0]',
    'set_location_assignment PIN_AR1 -to emif_bot_mem_mem_odt[0]',
    'set_location_assignment PIN_AH4 -to emif_bot_mem_mem_ba[1]',
    'set_location_assignment PIN_AG4 -to emif_bot_mem_mem_bg[0]',
    'set_location_assignment PIN_AL2 -to emif_bot_mem_mem_act_n[0]',
    'set_location_assignment PIN_AM2 -to emif_bot_mem_mem_cs_n[0]',
    'set_location_assignment PIN_AK1 -to emif_bot_mem_mem_ck[0]',
    'set_location_assignment PIN_AK2 -to emif_bot_mem_mem_ck_n[0]',
    'set_location_assignment PIN_AM1 -to emif_bot_mem_mem_cke[0]',
    'set_location_assignment PIN_AA2 -to emif_bot_mem_mem_dqs[0]',
    'set_location_assignment PIN_AA3 -to emif_bot_mem_mem_dqs_n[0]',
    'set_location_assignment PIN_AB4 -to emif_bot_mem_mem_dbi_n[0]',
    'set_location_assignment PIN_AH7 -to emif_bot_oct_oct_rzqin',
    'set_location_assignment PIN_Y3 -to emif_bot_mem_mem_alert_n[0]',
    'set_location_assignment PIN_AF5 -to emif_bot_mem_mem_ba[0]',
    'set_location_assignment PIN_AB6 -to emif_bot_mem_mem_dbi_n[1]',
    'set_location_assignment PIN_AE5 -to emif_bot_mem_mem_dqs[1]',
    'set_location_assignment PIN_AE6 -to emif_bot_mem_mem_dqs_n[1]',
    'set_location_assignment PIN_AD6 -to emif_bot_mem_mem_dq[8]',
    'set_location_assignment PIN_Y7 -to emif_bot_mem_mem_dq[9]',
    'set_location_assignment PIN_AD5 -to emif_bot_mem_mem_dq[10]',
    'set_location_assignment PIN_Y6 -to emif_bot_mem_mem_dq[11]',
    'set_location_assignment PIN_AC6 -to emif_bot_mem_mem_dq[12]',
    'set_location_assignment PIN_AA5 -to emif_bot_mem_mem_dq[13]',
    'set_location_assignment PIN_AD4 -to emif_bot_mem_mem_dq[14]',
    'set_location_assignment PIN_Y5 -to emif_bot_mem_mem_dq[15]',
    'set_location_assignment PIN_AA10 -to emif_bot_mem_mem_dbi_n[2]',
    'set_location_assignment PIN_AF10 -to emif_bot_mem_mem_dbi_n[3]',
    'set_location_assignment PIN_AA7 -to emif_bot_mem_mem_dqs[2]',
    'set_location_assignment PIN_AA8 -to emif_bot_mem_mem_dqs_n[2]',
    'set_location_assignment PIN_AF8 -to emif_bot_mem_mem_dqs[3]',
    'set_location_assignment PIN_AE8 -to emif_bot_mem_mem_dqs_n[3]',
    'set_location_assignment PIN_AB9 -to emif_bot_mem_mem_dq[16]',
    'set_location_assignment PIN_Y10 -to emif_bot_mem_mem_dq[17]',
    'set_location_assignment PIN_AA9 -to emif_bot_mem_mem_dq[18]',
    'set_location_assignment PIN_Y8 -to emif_bot_mem_mem_dq[19]',
    'set_location_assignment PIN_AB11 -to emif_bot_mem_mem_dq[20]',
    'set_location_assignment PIN_W8 -to emif_bot_mem_mem_dq[21]',
    'set_location_assignment PIN_AB10 -to emif_bot_mem_mem_dq[22]',
    'set_location_assignment PIN_AB7 -to emif_bot_mem_mem_dq[23]',
    'set_location_assignment PIN_AE10 -to emif_bot_mem_mem_dq[24]',
    'set_location_assignment PIN_AD9 -to emif_bot_mem_mem_dq[25]',
    'set_location_assignment PIN_AE11 -to emif_bot_mem_mem_dq[26]',
    'set_location_assignment PIN_AC9 -to emif_bot_mem_mem_dq[27]',
    'set_location_assignment PIN_AD8 -to emif_bot_mem_mem_dq[28]',
    'set_location_assignment PIN_AC8 -to emif_bot_mem_mem_dq[29]',
    'set_location_assignment PIN_AD10 -to emif_bot_mem_mem_dq[30]',
    'set_location_assignment PIN_AC11 -to emif_bot_mem_mem_dq[31]',
    'set_location_assignment PIN_AH8 -to emif_bot_mem_mem_dbi_n[4]',
    'set_location_assignment PIN_AL9 -to emif_bot_mem_mem_dbi_n[5]',
    'set_location_assignment PIN_AG9 -to emif_bot_mem_mem_dqs[4]',
    'set_location_assignment PIN_AG10 -to emif_bot_mem_mem_dqs_n[4]',
    'set_location_assignment PIN_AN7 -to emif_bot_mem_mem_dqs[5]',
    'set_location_assignment PIN_AM7 -to emif_bot_mem_mem_dqs_n[5]',
    'set_location_assignment PIN_AH11 -to emif_bot_mem_mem_dq[32]',
    'set_location_assignment PIN_AJ8 -to emif_bot_mem_mem_dq[33]',
    'set_location_assignment PIN_AJ11 -to emif_bot_mem_mem_dq[34]',
    'set_location_assignment PIN_AJ9 -to emif_bot_mem_mem_dq[35]',
    'set_location_assignment PIN_AF12 -to emif_bot_mem_mem_dq[36]',
    'set_location_assignment PIN_AH9 -to emif_bot_mem_mem_dq[37]',
    'set_location_assignment PIN_AG12 -to emif_bot_mem_mem_dq[38]',
    'set_location_assignment PIN_AG11 -to emif_bot_mem_mem_dq[39]',
    'set_location_assignment PIN_AK10 -to emif_bot_mem_mem_dq[40]',
    'set_location_assignment PIN_AM6 -to emif_bot_mem_mem_dq[41]',
    'set_location_assignment PIN_AK8 -to emif_bot_mem_mem_dq[42]',
    'set_location_assignment PIN_AN6 -to emif_bot_mem_mem_dq[43]',
    'set_location_assignment PIN_AL8 -to emif_bot_mem_mem_dq[44]',
    'set_location_assignment PIN_AL7 -to emif_bot_mem_mem_dq[45]',
    'set_location_assignment PIN_AM9 -to emif_bot_mem_mem_dq[46]',
    'set_location_assignment PIN_AK7 -to emif_bot_mem_mem_dq[47]',
    'set_location_assignment PIN_AP3 -to emif_bot_mem_mem_dbi_n[6]',
    'set_location_assignment PIN_AU6 -to emif_bot_mem_mem_dbi_n[7]',
    'set_location_assignment PIN_AU1 -to emif_bot_mem_mem_dq[48]',
    'set_location_assignment PIN_AR3 -to emif_bot_mem_mem_dq[49]',
    'set_location_assignment PIN_AT2 -to emif_bot_mem_mem_dq[50]',
    'set_location_assignment PIN_AP4 -to emif_bot_mem_mem_dq[51]',
    'set_location_assignment PIN_AU2 -to emif_bot_mem_mem_dq[52]',
    'set_location_assignment PIN_AN4 -to emif_bot_mem_mem_dq[53]',
    'set_location_assignment PIN_AT3 -to emif_bot_mem_mem_dq[54]',
    'set_location_assignment PIN_AP5 -to emif_bot_mem_mem_dq[55]',
    'set_location_assignment PIN_AU5 -to emif_bot_mem_mem_dq[56]',
    'set_location_assignment PIN_AU4 -to emif_bot_mem_mem_dq[57]',
    'set_location_assignment PIN_AR7 -to emif_bot_mem_mem_dq[58]',
    'set_location_assignment PIN_AT4 -to emif_bot_mem_mem_dq[59]',
    'set_location_assignment PIN_AV4 -to emif_bot_mem_mem_dq[60]',
    'set_location_assignment PIN_AR6 -to emif_bot_mem_mem_dq[61]',
    'set_location_assignment PIN_AW5 -to emif_bot_mem_mem_dq[62]',
    'set_location_assignment PIN_AW4 -to emif_bot_mem_mem_dq[63]',
    'set_location_assignment PIN_AR5 -to emif_bot_mem_mem_dqs[6]',
    'set_location_assignment PIN_AP6 -to emif_bot_mem_mem_dqs_n[6]',
    'set_location_assignment PIN_AW6 -to emif_bot_mem_mem_dqs[7]',
    'set_location_assignment PIN_AV6 -to emif_bot_mem_mem_dqs_n[7]',
    'set_location_assignment PIN_AF3 -to emif_bot_mem_mem_dq[71]',
    'set_location_assignment PIN_AG2 -to emif_bot_mem_mem_dq[70]',
    'set_location_assignment PIN_AE3 -to emif_bot_mem_mem_dq[69]',
    'set_location_assignment PIN_AD1 -to emif_bot_mem_mem_dq[68]',
    'set_location_assignment PIN_AE2 -to emif_bot_mem_mem_dq[67]',
    'set_location_assignment PIN_AF2 -to emif_bot_mem_mem_dq[66]',
    'set_location_assignment PIN_AD3 -to emif_bot_mem_mem_dq[65]',
    'set_location_assignment PIN_AE1 -to emif_bot_mem_mem_dq[64]',
    'set_location_assignment PIN_AC2 -to emif_bot_mem_mem_dbi_n[8]',
    'set_location_assignment PIN_AH1 -to emif_bot_mem_mem_dqs[8]',
    'set_location_assignment PIN_AG1 -to emif_bot_mem_mem_dqs_n[8]',
    'set_location_assignment PIN_L5 -to emif_top_mem_mem_a[0]',
    'set_location_assignment PIN_M5 -to emif_top_mem_mem_a[1]',
    'set_location_assignment PIN_L4 -to emif_top_mem_mem_a[2]',
    'set_location_assignment PIN_M4 -to emif_top_mem_mem_a[3]',
    'set_location_assignment PIN_M6 -to emif_top_mem_mem_a[4]',
    'set_location_assignment PIN_M7 -to emif_top_mem_mem_a[5]',
    'set_location_assignment PIN_K7 -to emif_top_mem_mem_a[6]',
    'set_location_assignment PIN_L7 -to emif_top_mem_mem_a[7]',
    'set_location_assignment PIN_K5 -to emif_top_mem_mem_a[8]',
    'set_location_assignment PIN_K6 -to emif_top_mem_mem_a[9]',
    'set_location_assignment PIN_N6 -to emif_top_mem_mem_a[10]',
    'set_location_assignment PIN_N7 -to emif_top_mem_mem_a[11]',
    'set_location_assignment PIN_L3 -to emif_top_mem_mem_a[12]',
    'set_location_assignment PIN_K1 -to emif_top_mem_mem_a[13]',
    'set_location_assignment PIN_K2 -to emif_top_mem_mem_a[14]',
    'set_location_assignment PIN_H3 -to emif_top_mem_mem_a[15]',
    'set_location_assignment PIN_H4 -to emif_top_mem_mem_a[16]',
    'set_location_assignment PIN_R11 -to emif_top_mem_mem_act_n[0]',
    'set_location_assignment PIN_E5 -to emif_top_mem_mem_alert_n[0]',
    'set_location_assignment PIN_P11 -to emif_top_mem_mem_cs_n[0]',
    'set_location_assignment PIN_J1 -to emif_top_mem_mem_ba[0]',
    'set_location_assignment PIN_J4 -to emif_top_mem_mem_ba[1]',
    'set_location_assignment PIN_J5 -to emif_top_mem_mem_bg[0]',
    'set_location_assignment PIN_N8 -to emif_top_mem_mem_ck[0]',
    'set_location_assignment PIN_M9 -to emif_top_mem_mem_ck_n[0]',
    'set_location_assignment PIN_P9 -to emif_top_mem_mem_cke[0]',
    'set_location_assignment PIN_E6 -to emif_top_mem_mem_dbi_n[0]',
    'set_location_assignment PIN_C8 -to emif_top_mem_mem_dbi_n[1]',
    'set_location_assignment PIN_E2 -to emif_top_mem_mem_dbi_n[2]',
    'set_location_assignment PIN_J8 -to emif_top_mem_mem_dbi_n[3]',
    'set_location_assignment PIN_J10 -to emif_top_mem_mem_dbi_n[4]',
    'set_location_assignment PIN_M1 -to emif_top_mem_mem_dbi_n[5]',
    'set_location_assignment PIN_V7 -to emif_top_mem_mem_dbi_n[6]',
    'set_location_assignment PIN_T4 -to emif_top_mem_mem_dbi_n[7]',
    'set_location_assignment PIN_V11 -to emif_top_mem_mem_dbi_n[8]',
    'set_location_assignment PIN_F5 -to emif_top_mem_mem_dq[0]',
    'set_location_assignment PIN_C4 -to emif_top_mem_mem_dq[1]',
    'set_location_assignment PIN_C3 -to emif_top_mem_mem_dq[2]',
    'set_location_assignment PIN_D3 -to emif_top_mem_mem_dq[3]',
    'set_location_assignment PIN_C2 -to emif_top_mem_mem_dq[4]',
    'set_location_assignment PIN_F7 -to emif_top_mem_mem_dq[5]',
    'set_location_assignment PIN_E7 -to emif_top_mem_mem_dq[6]',
    'set_location_assignment PIN_D6 -to emif_top_mem_mem_dq[7]',
    'set_location_assignment PIN_C7 -to emif_top_mem_mem_dq[8]',
    'set_location_assignment PIN_D8 -to emif_top_mem_mem_dq[9]',
    'set_location_assignment PIN_B7 -to emif_top_mem_mem_dq[10]',
    'set_location_assignment PIN_B5 -to emif_top_mem_mem_dq[11]',
    'set_location_assignment PIN_F8 -to emif_top_mem_mem_dq[12]',
    'set_location_assignment PIN_B4 -to emif_top_mem_mem_dq[13]',
    'set_location_assignment PIN_A5 -to emif_top_mem_mem_dq[14]',
    'set_location_assignment PIN_E8 -to emif_top_mem_mem_dq[15]',
    'set_location_assignment PIN_D1 -to emif_top_mem_mem_dq[16]',
    'set_location_assignment PIN_G1 -to emif_top_mem_mem_dq[17]',
    'set_location_assignment PIN_C1 -to emif_top_mem_mem_dq[18]',
    'set_location_assignment PIN_G2 -to emif_top_mem_mem_dq[19]',
    'set_location_assignment PIN_E1 -to emif_top_mem_mem_dq[20]',
    'set_location_assignment PIN_F4 -to emif_top_mem_mem_dq[21]',
    'set_location_assignment PIN_F2 -to emif_top_mem_mem_dq[22]',
    'set_location_assignment PIN_H2 -to emif_top_mem_mem_dq[23]',
    'set_location_assignment PIN_K8 -to emif_top_mem_mem_dq[24]',
    'set_location_assignment PIN_G7 -to emif_top_mem_mem_dq[25]',
    'set_location_assignment PIN_G9 -to emif_top_mem_mem_dq[26]',
    'set_location_assignment PIN_J6 -to emif_top_mem_mem_dq[27]',
    'set_location_assignment PIN_H8 -to emif_top_mem_mem_dq[28]',
    'set_location_assignment PIN_F9 -to emif_top_mem_mem_dq[29]',
    'set_location_assignment PIN_H7 -to emif_top_mem_mem_dq[30]',
    'set_location_assignment PIN_H6 -to emif_top_mem_mem_dq[31]',
    'set_location_assignment PIN_J9 -to emif_top_mem_mem_dq[32]',
    'set_location_assignment PIN_K11 -to emif_top_mem_mem_dq[33]',
    'set_location_assignment PIN_J11 -to emif_top_mem_mem_dq[34]',
    'set_location_assignment PIN_N13 -to emif_top_mem_mem_dq[35]',
    'set_location_assignment PIN_M12 -to emif_top_mem_mem_dq[36]',
    'set_location_assignment PIN_K10 -to emif_top_mem_mem_dq[37]',
    'set_location_assignment PIN_N12 -to emif_top_mem_mem_dq[38]',
    'set_location_assignment PIN_M11 -to emif_top_mem_mem_dq[39]',
    'set_location_assignment PIN_P4 -to emif_top_mem_mem_dq[40]',
    'set_location_assignment PIN_P1 -to emif_top_mem_mem_dq[41]',
    'set_location_assignment PIN_N3 -to emif_top_mem_mem_dq[42]',
    'set_location_assignment PIN_R3 -to emif_top_mem_mem_dq[43]',
    'set_location_assignment PIN_N4 -to emif_top_mem_mem_dq[44]',
    'set_location_assignment PIN_R2 -to emif_top_mem_mem_dq[45]',
    'set_location_assignment PIN_M2 -to emif_top_mem_mem_dq[46]',
    'set_location_assignment PIN_R1 -to emif_top_mem_mem_dq[47]',
    'set_location_assignment PIN_R5 -to emif_top_mem_mem_dq[48]',
    'set_location_assignment PIN_U7 -to emif_top_mem_mem_dq[49]',
    'set_location_assignment PIN_T5 -to emif_top_mem_mem_dq[50]',
    'set_location_assignment PIN_T7 -to emif_top_mem_mem_dq[51]',
    'set_location_assignment PIN_P5 -to emif_top_mem_mem_dq[52]',
    'set_location_assignment PIN_W6 -to emif_top_mem_mem_dq[53]',
    'set_location_assignment PIN_P6 -to emif_top_mem_mem_dq[54]',
    'set_location_assignment PIN_W5 -to emif_top_mem_mem_dq[55]',
    'set_location_assignment PIN_U4 -to emif_top_mem_mem_dq[56]',
    'set_location_assignment PIN_W4 -to emif_top_mem_mem_dq[57]',
    'set_location_assignment PIN_T2 -to emif_top_mem_mem_dq[58]',
    'set_location_assignment PIN_V4 -to emif_top_mem_mem_dq[59]',
    'set_location_assignment PIN_U2 -to emif_top_mem_mem_dq[60]',
    'set_location_assignment PIN_U1 -to emif_top_mem_mem_dq[61]',
    'set_location_assignment PIN_T3 -to emif_top_mem_mem_dq[62]',
    'set_location_assignment PIN_W3 -to emif_top_mem_mem_dq[63]',
    'set_location_assignment PIN_R7 -to emif_top_mem_mem_dq[64]',
    'set_location_assignment PIN_V8 -to emif_top_mem_mem_dq[65]',
    'set_location_assignment PIN_T8 -to emif_top_mem_mem_dq[66]',
    'set_location_assignment PIN_U9 -to emif_top_mem_mem_dq[67]',
    'set_location_assignment PIN_T9 -to emif_top_mem_mem_dq[68]',
    'set_location_assignment PIN_V9 -to emif_top_mem_mem_dq[69]',
    'set_location_assignment PIN_U11 -to emif_top_mem_mem_dq[70]',
    'set_location_assignment PIN_R6 -to emif_top_mem_mem_dq[71]',
    'set_location_assignment PIN_D4 -to emif_top_mem_mem_dqs[0]',
    'set_location_assignment PIN_D5 -to emif_top_mem_mem_dqs_n[0]',
    'set_location_assignment PIN_B6 -to emif_top_mem_mem_dqs[1]',
    'set_location_assignment PIN_C6 -to emif_top_mem_mem_dqs_n[1]',
    'set_location_assignment PIN_E3 -to emif_top_mem_mem_dqs[2]',
    'set_location_assignment PIN_F3 -to emif_top_mem_mem_dqs_n[2]',
    'set_location_assignment PIN_G5 -to emif_top_mem_mem_dqs[3]',
    'set_location_assignment PIN_G6 -to emif_top_mem_mem_dqs_n[3]',
    'set_location_assignment PIN_M10 -to emif_top_mem_mem_dqs[4]',
    'set_location_assignment PIN_N11 -to emif_top_mem_mem_dqs_n[4]',
    'set_location_assignment PIN_N1 -to emif_top_mem_mem_dqs[5]',
    'set_location_assignment PIN_N2 -to emif_top_mem_mem_dqs_n[5]',
    'set_location_assignment PIN_U5 -to emif_top_mem_mem_dqs[6]',
    'set_location_assignment PIN_U6 -to emif_top_mem_mem_dqs_n[6]',
    'set_location_assignment PIN_V1 -to emif_top_mem_mem_dqs[7]',
    'set_location_assignment PIN_V2 -to emif_top_mem_mem_dqs_n[7]',
    'set_location_assignment PIN_W9 -to emif_top_mem_mem_dqs[8]',
    'set_location_assignment PIN_W10 -to emif_top_mem_mem_dqs_n[8]',
    'set_location_assignment PIN_P8 -to emif_top_mem_mem_odt[0]',
    'set_location_assignment PIN_P10 -to emif_top_mem_mem_par[0]',
    'set_location_assignment PIN_L9 -to emif_top_mem_mem_reset_n[0]',
    'set_location_assignment PIN_L2 -to emif_top_oct_oct_rzqin',
]


def build_qsf(project_dir: Path) -> str:
    lines = [
        "# MS1768 Arria 10 PCIe#1 + DMA-first FEC accelerator (generated by scripts/gen_qsf.py)",
        'set_global_assignment -name FAMILY "Arria 10"',
        "set_global_assignment -name DEVICE 10AXF40AA",
        "set_global_assignment -name TOP_LEVEL_ENTITY ms1768_pcie_fec_top",
        "set_global_assignment -name PROJECT_OUTPUT_DIRECTORY output_files",
        "set_global_assignment -name NUM_PARALLEL_PROCESSORS 8",
        'set_global_assignment -name OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"',
        # Prevent 250 MHz synchronous reset nets (e.g. u_sys|rst_controller|r_sync_rst) from being
        # promoted to a Global Clock spine (~6.7 ns insertion delay -> -3.4 ns Recovery at 250 MHz),
        # unblocking automatic local high-fanout register duplication instead!
        "set_global_assignment -name AUTO_GLOBAL_REGISTER_CONTROLS OFF",
        'set_instance_assignment -name GLOBAL_SIGNAL OFF -to "u_sys|rst_controller*|r_sync_rst"',
        "set_global_assignment -name MIN_CORE_JUNCTION_TEMP 0",
        "set_global_assignment -name MAX_CORE_JUNCTION_TEMP 100",
        'set_global_assignment -name POWER_PRESET_COOLING_SOLUTION "23 MM HEAT SINK WITH 200 LFPM AIRFLOW"',
        'set_global_assignment -name POWER_BOARD_THERMAL_MODEL "NONE (CONSERVATIVE)"',
        'set_global_assignment -name STRATIXV_CONFIGURATION_SCHEME "ACTIVE SERIAL X4"',
        "set_global_assignment -name USE_CONFIGURATION_DEVICE ON",
        "set_global_assignment -name ACTIVE_SERIAL_CLOCK FREQ_100MHZ",
        "set_global_assignment -name ENABLE_CONFIGURATION_PINS OFF",
        "set_global_assignment -name ENABLE_BOOT_SEL_PIN OFF",
        "set_global_assignment -name AUTO_RESERVE_CLKUSR_FOR_CALIBRATION OFF",
        "set_global_assignment -name ENABLE_OCT_DONE OFF",
        "set_global_assignment -name CRC_ERROR_OPEN_DRAIN ON",
        "# leds[1] (AH18) shares the AS DATA0 pin: release it to user I/O after configuration",
        'set_global_assignment -name RESERVE_DATA0_AFTER_CONFIGURATION "USE AS REGULAR IO"',
        'set_global_assignment -name RESERVE_ALL_UNUSED_PINS_WEAK_PULLUP "AS INPUT TRI-STATED"',
        # Shared FEC ABI v1.1 protocol header & NR LDPC + Phase 5 Upper-PHY search path
        "set_global_assignment -name SEARCH_PATH ../../../rtl",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_fp24_ops.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_gold_prg.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_qam_modulator.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_qam_demapper.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_mimo_equalizer.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_dmrs_ch_est.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_pdsch_precoder.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_crc24b.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_ldpc_encoder_full.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_rate_matcher.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_ldpc_encode_chain.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_rate_dematcher.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../../../rtl/nr_ldpc_decoder_full.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE ../ddr4_harq/rtl/harq_ddr4_mgr.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE rtl/fec_pipe_slices.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE rtl/fec_avmm_engine.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE rtl/fec_ldpc_enc_worker.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE rtl/fec_ldpc_dec_worker.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE rtl/fec_phase5_worker.sv",
        "set_global_assignment -name SYSTEMVERILOG_FILE rtl/fec_unified_worker.sv",
        "set_global_assignment -name VERILOG_FILE rtl/pcie_diag.v",
        "set_global_assignment -name VERILOG_FILE rtl/ms1768_pcie_fec_top.v",
        "set_global_assignment -name IP_FILE ip/issp_pcie/issp_pcie.ip",
        "set_global_assignment -name SDC_FILE ms1768_pcie_fec.sdc",
        'set_global_assignment -name VERILOG_MACRO "USE_PCIE1=1"',
        "set_global_assignment -name QSYS_FILE pcie_sys_a.qsys",
    ]

    # Include only Platform Designer IP files actually referenced by pcie_sys_a.qsys
    qsys_file = project_dir / "pcie_sys_a.qsys"
    if qsys_file.exists():
        qsys_txt = qsys_file.read_text(encoding="utf-8", errors="ignore")
        ip_rels = sorted(set(re.findall(r"ip/pcie_sys_a/[A-Za-z0-9_]+\.ip", qsys_txt)))
    else:
        ip_rels = [
            Path(ip).relative_to(project_dir).as_posix()
            for ip in sorted(glob.glob(str(project_dir / "ip" / "pcie_sys_a" / "*.ip")))
        ]
    for rel in ip_rels:
        if (project_dir / rel).exists():
            lines.append(f"set_global_assignment -name IP_FILE {rel}")

    # Board clock & LEDs
    lines.append(f'set_location_assignment {PINS["clk_u59"]} -to clk_u59')
    lines.append('set_instance_assignment -name IO_STANDARD "1.8 V" -to clk_u59')
    for i in range(9):
        sig = f"leds[{i}]"
        lines.append(f"set_location_assignment {PINS[sig]} -to {sig}")
        lines.append(f'set_instance_assignment -name IO_STANDARD "1.8 V" -to {sig}')
        for edge in ("-rise", "-fall"):
            lines.append(f'set_instance_assignment -name OUTPUT_IO_TIMING_NEAR_END_VMEAS "HALF VCCIO" {edge} -to {sig}')
            lines.append(f'set_instance_assignment -name OUTPUT_IO_TIMING_FAR_END_VMEAS "HALF SIGNAL SWING" {edge} -to {sig}')

    # PCIe#1 edge-connector lanes 1-8, refclk, PERST#
    lines.append(f'set_location_assignment {PINS["clk_pcie1"]} -to clk_pcie1')
    lines.append("set_instance_assignment -name IO_STANDARD LVDS -to clk_pcie1")
    lines.append(f'set_location_assignment {PINS["pcie1_perstn"]} -to pcie1_perstn')
    lines.append('set_instance_assignment -name IO_STANDARD "1.8 V" -to pcie1_perstn')
    for lane in range(8):
        for direction in ("rx", "tx"):
            sig = f"pcie1_{direction}[{lane}]"
            lines.append(f"set_location_assignment {PINS[sig]} -to {sig}")
            lines.append(f'set_instance_assignment -name IO_STANDARD "HIGH SPEED DIFFERENTIAL I/O" -to {sig}')


    # Dual-Channel DDR4-2133 refclks (TOP=clk_y4 J3/K3, BOT=clk_y3 AG5/AG6) & 258 verified pins
    lines.append("set_location_assignment PIN_J3 -to clk_y4")
    lines.append('set_location_assignment PIN_K3 -to "clk_y4(n)"')
    lines.append("set_instance_assignment -name IO_STANDARD LVDS -to clk_y4")
    lines.append("set_location_assignment PIN_AG5 -to clk_y3")
    lines.append('set_location_assignment PIN_AG6 -to "clk_y3(n)"')
    lines.append("set_instance_assignment -name IO_STANDARD LVDS -to clk_y3")
    lines.extend(DDR4_PINS)

    lines.append('set_global_assignment -name LAST_QUARTUS_VERSION "26.3.0 Pro Edition"')
    return "\n".join(lines) + "\n"


def ensure_issp_ip(project_dir: Path) -> None:
    """Create ip/issp_pcie/issp_pcie.ip if absent (ip/ is gitignored)."""
    issp_path = project_dir / "ip" / "issp_pcie" / "issp_pcie.ip"
    if issp_path.exists():
        return
    issp_path.parent.mkdir(parents=True, exist_ok=True)
    issp_xml = """<?xml version="1.0" ?>
<ipxact:component xmlns:altera="http://www.altera.com/XMLSchema/IPXact2014/extensions" xmlns:ipxact="http://www.accellera.org/XMLSchema/IPXACT/1685-2014">
  <ipxact:vendor>Altera</ipxact:vendor>
  <ipxact:library>issp_pcie</ipxact:library>
  <ipxact:name>issp_pcie</ipxact:name>
  <ipxact:version>19.3.0</ipxact:version>
  <ipxact:busInterfaces>
    <ipxact:busInterface>
      <ipxact:name>probes</ipxact:name>
      <ipxact:busType vendor="intel" library="intel" name="conduit" version="26.3"></ipxact:busType>
      <ipxact:abstractionTypes>
        <ipxact:abstractionType>
          <ipxact:abstractionRef vendor="intel" library="intel" name="conduit" version="26.3"></ipxact:abstractionRef>
          <ipxact:portMaps>
            <ipxact:portMap>
              <ipxact:logicalPort><ipxact:name>probe</ipxact:name></ipxact:logicalPort>
              <ipxact:physicalPort><ipxact:name>probe</ipxact:name></ipxact:physicalPort>
            </ipxact:portMap>
          </ipxact:portMaps>
        </ipxact:abstractionType>
      </ipxact:abstractionTypes>
      <ipxact:slave></ipxact:slave>
    </ipxact:busInterface>
  </ipxact:busInterfaces>
  <ipxact:model>
    <ipxact:views><ipxact:view><ipxact:name>QUARTUS_SYNTH</ipxact:name><ipxact:envIdentifier>:quartus.altera.com:</ipxact:envIdentifier><ipxact:componentInstantiationRef>QUARTUS_SYNTH</ipxact:componentInstantiationRef></ipxact:view></ipxact:views>
    <ipxact:instantiations><ipxact:componentInstantiation><ipxact:name>QUARTUS_SYNTH</ipxact:name><ipxact:moduleName>altera_in_system_sources_probes</ipxact:moduleName><ipxact:fileSetRef><ipxact:localName>QUARTUS_SYNTH</ipxact:localName></ipxact:fileSetRef></ipxact:componentInstantiation></ipxact:instantiations>
    <ipxact:ports><ipxact:port><ipxact:name>probe</ipxact:name><ipxact:wire><ipxact:direction>in</ipxact:direction><ipxact:vectors><ipxact:vector><ipxact:left>0</ipxact:left><ipxact:right>127</ipxact:right></ipxact:vector></ipxact:vectors><ipxact:wireTypeDefs><ipxact:wireTypeDef><ipxact:typeName>STD_LOGIC_VECTOR</ipxact:typeName><ipxact:viewRef>QUARTUS_SYNTH</ipxact:viewRef></ipxact:wireTypeDef></ipxact:wireTypeDefs></ipxact:wire></ipxact:port></ipxact:ports>
  </ipxact:model>
  <ipxact:vendorExtensions>
    <altera:entity_info><ipxact:vendor>Altera</ipxact:vendor><ipxact:library>issp_pcie</ipxact:library><ipxact:name>altera_in_system_sources_probes</ipxact:name><ipxact:version>19.3.0</ipxact:version></altera:entity_info>
    <altera:altera_module_parameters><ipxact:parameters>
      <ipxact:parameter parameterId="device_family" type="string"><ipxact:name>device_family</ipxact:name><ipxact:value>Arria 10</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="gui_use_auto_index" type="bit"><ipxact:name>gui_use_auto_index</ipxact:name><ipxact:value>true</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="sld_instance_index" type="int"><ipxact:name>sld_instance_index</ipxact:name><ipxact:value>0</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="instance_id" type="string"><ipxact:name>instance_id</ipxact:name><ipxact:value>PCIE</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="probe_width" type="int"><ipxact:name>probe_width</ipxact:name><ipxact:value>128</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="source_width" type="int"><ipxact:name>source_width</ipxact:name><ipxact:value>0</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="source_initial_value" type="string"><ipxact:name>source_initial_value</ipxact:name><ipxact:value>0</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="create_source_clock" type="bit"><ipxact:name>create_source_clock</ipxact:name><ipxact:value>false</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="create_source_clock_enable" type="bit"><ipxact:name>create_source_clock_enable</ipxact:name><ipxact:value>false</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="reset_source" type="bit"><ipxact:name>reset_source</ipxact:name><ipxact:value>false</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="active_low_reset" type="int"><ipxact:name>active_low_reset</ipxact:name><ipxact:value>0</ipxact:value></ipxact:parameter>
    </ipxact:parameters></altera:altera_module_parameters>
    <altera:altera_system_parameters><ipxact:parameters>
      <ipxact:parameter parameterId="device" type="string"><ipxact:name>device</ipxact:name><ipxact:value>10AXF40AA</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="deviceFamily" type="string"><ipxact:name>deviceFamily</ipxact:name><ipxact:value>Arria 10</ipxact:value></ipxact:parameter>
      <ipxact:parameter parameterId="deviceSpeedGrade" type="string"><ipxact:name>deviceSpeedGrade</ipxact:name><ipxact:value>2</ipxact:value></ipxact:parameter>
    </ipxact:parameters></altera:altera_system_parameters>
    <altera:altera_interface_boundary>
      <altera:interface_mapping altera:name="probes" altera:internal="issp_pcie.probes" altera:type="conduit" altera:dir="end">
        <altera:port_mapping altera:name="probe" altera:internal="probe"></altera:port_mapping>
      </altera:interface_mapping>
    </altera:altera_interface_boundary>
  </ipxact:vendorExtensions>
</ipxact:component>
"""
    with open(issp_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(issp_xml)
    print(f"Wrote {issp_path}")


def main() -> None:
    project_dir = Path(__file__).resolve().parent.parent
    ensure_issp_ip(project_dir)
    qsf_path = project_dir / "pcie_fec.qsf"
    with open(qsf_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(build_qsf(project_dir))
    print(f"Wrote {qsf_path}")


if __name__ == "__main__":
    main()
