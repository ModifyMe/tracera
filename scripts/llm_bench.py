#!/usr/bin/env python3
"""
Tracera Multi-Model LLM PCB Design Benchmark Harness.

Runs a progressive 4-tier PCB design gauntlet against any OpenAI-compatible
inference endpoint(s) in parallel, executing an iterative Tracera `eval --strict`
feedback loop, classifying every failure mode, and saving full transcripts +
generated `.trc` files + JSON/Markdown scorecards.

Usage:
  python3 scripts/llm_bench.py \
    --worker "qwen4-nothink=http://192.168.64.115:8091/v1|qwen4-35b-a3b|t1_usbc_ldo_2l,t2_i2c_dual_sensor_2l|0|0" \
    --worker "deepseek-think=http://192.168.64.110:8012/v1|deepseek-v4.1-flash-coder|t1_usbc_ldo_2l,t2_i2c_dual_sensor_2l|0|1"
"""

import argparse
import base64
import concurrent.futures
import json
import os
import pathlib
import re
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parent.parent
TRACERA_BIN = ROOT / "target" / "release" / "tracera"

TASKS = [
    {
        "id": "t1_usbc_ldo_2l",
        "tier": "Tier 1 (Easy 2L)",
        "name": "USB-C 5V -> 3.3V LDO Power Board",
        "prompt": (
            "Design a complete, fab-ready 2-layer PCB (32 x 22 mm, rules=\"jlcpcb_2l\") "
            "for a USB-C 5V to 3.3V LDO power supply:\n"
            "- USB-C receptacle (usb_c()) on the west edge with 2x 5.1k 0603 CC1/CC2 pull-down resistors to GND\n"
            "- 3.3V LDO regulator (ams1117() or sot223()) converting VBUS -> 3V3\n"
            "- 10uF 0805 input cap (VBUS-GND), 10uF 0805 + 100nF 0603 output caps (3V3-GND)\n"
            "- Power LED (led(\"0603\", \"GREEN\")) + 1k 0603 series resistor from 3V3 to GND\n"
            "- 1x4 2.54 mm output header on the east edge (VBUS, 3V3, GND, GND)\n"
            "- Bottom GND copper pour, legalize(), and autoroute().\n"
            "- Must pass strictly with ERC=0, DRC=0, UNROUTED=0!"
        ),
        "min_parts": 9,
        "min_nets": 5,
        "req_layers": 2,
        "func_req": {
            "usb": {"data": False, "cc_pulldown": True, "vbus_to_reg": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "power_led": True,
            "min_headers": 1,
        },
    },
    {
        "id": "t2_i2c_dual_sensor_2l",
        "tier": "Tier 2 (Medium 2L)",
        "name": "Dual I2C Sensor + Button Breakout",
        "prompt": (
            "Design a complete, fab-ready 2-layer PCB (35 x 25 mm, rules=\"jlcpcb_2l\") "
            "with rounded corners and 2x M2 mounting holes:\n"
            "- 1x4 JST-SH or 2.54mm header (3V3 power_source, GND, SDA, SCL) on the south edge\n"
            "- Two I2C sensor ICs: U1 (qfn(16, pitch=0.5, body=3.0, epad=1.6, unused=\"nc\")) and "
            "U2 (soic(8, unused=\"nc\")), both sharing 3V3, GND, SDA, SCL\n"
            "- Local 100nF 0603 decoupling cap near U1 and near U2\n"
            "- Shared 4.7k 0603 I2C pull-ups on SDA and SCL to 3V3\n"
            "- Tactile switch (tact_switch()) wired from an INT/BTN net to GND with a 10k pull-up to 3V3, "
            "connected to a pin on U1\n"
            "- Bottom GND pour, legalize(), autoroute().\n"
            "- Must pass strictly with ERC=0, DRC=0, UNROUTED=0!"
        ),
        "min_parts": 10,
        "min_nets": 5,
        "req_layers": 2,
        "func_req": {
            "i2c": {"min_sensors": 2, "pullups_to_rail": True, "require_mcu": False},
            "decap_100nf_on_rail": True,
            "switch": True,
        },
    },
    {
        "id": "t3_usbc_mcu_4l_diffpair",
        "tier": "Tier 3 (Hard 4L + Diff Pair)",
        "name": "4-Layer USB-C QFN-32 MCU w/ 90-Ohm Diff Pair & Crystal",
        "prompt": (
            "Design a complete, fab-ready 4-layer PCB (42 x 30 mm, rules=\"jlcpcb_4l\") "
            "for a compact USB-C microcontroller board:\n"
            "- USB-C connector (usb_c()) on west edge with 5.1k CC1/CC2 pull-downs to GND and usblc6() ESD protection on USB_DP/USB_DM\n"
            "- 3.3V LDO (sot223() or ams1117()) from VBUS -> 3V3 with 10uF input + 10uF output caps\n"
            "- QFN-32 MCU (qfn(32, pitch=0.5, body=5.0, epad=3.2, unused=\"nc\")) at center with thermal vias to GND, "
            "pins for VDD, GND, USB_DP, USB_DM, XTAL_IN, XTAL_OUT, NRST, UART_TX, UART_RX, SWDIO, SWCLK\n"
            "- 3225 crystal (xtal_3225()) with 2x 18pF 0603 load caps to GND connected to XTAL_IN/XTAL_OUT\n"
            "- 2x 100nF 0603 decoupling caps near the MCU + 10k NRST pull-up to 3V3\n"
            "- 1x6 debug/UART header on east edge (3V3, GND, UART_TX, UART_RX, SWDIO, SWCLK)\n"
            "- Declare diff_pair(\"USB_DP\", \"USB_DM\", max_skew=1.0, impedance=90)\n"
            "- 4-layer pours: GND on in1, 3V3 on in2, plus GND on bottom\n"
            "- legalize(), autoroute(). Must pass strictly with ERC=0, DRC=0, UNROUTED=0!"
        ),
        "min_parts": 14,
        "min_nets": 10,
        "req_layers": 4,
        "func_req": {
            "mcu": {"min_pins": 32, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "uart_telemetry": {"min_signals": 2},
            "min_diff_pairs": 1,
        },
    },
    {
        "id": "t4_motor_ctrl_4l_mixed",
        "tier": "Tier 4 (Expert 4L Mixed-Signal)",
        "name": "4-Layer 2-Channel MOSFET Motor + Telemetry Controller",
        "prompt": (
            "Design a complete, fab-ready 4-layer PCB (48 x 32 mm, rules=\"jlcpcb_4l\") "
            "for a dual-channel brushed motor controller with current/voltage sensing:\n"
            "- Power input: 1x2 screw_terminal() (VBAT power_source, GND) on west edge + bulk 100uF/22uF 1206 cap\n"
            "- 3.3V LDO (sot223() or ams1117()) stepping VBAT -> 3V3 with 10uF input/output caps\n"
            "- MCU: lqfp(32, pitch=0.8, body=7.0, unused=\"nc\") with VDD, GND, PWM1, PWM2, VBAT_SENSE, UART_TX, UART_RX, LED_PIN + 100nF 0603 decoupling cap on 3V3-GND\n"
            "- 2x MOSFET low-side motor channels: Q1 & Q2 (sot23(3)) each with 100 ohm gate resistor from PWM1/PWM2, "
            "10k gate pull-down to GND, flyback diode (diode(\"0805\")) across motor output (M1_OUT/M2_OUT to VBAT), "
            "and 1x4 motor output header (VBAT, M1_OUT, VBAT, M2_OUT) on east edge\n"
            "- VBAT resistor divider (100k + 10k 0603) feeding VBAT_SENSE + 100nF filter cap to GND\n"
            "- Status LED + 1k resistor on LED_PIN, 1x4 telemetry header (3V3, GND, UART_TX, UART_RX) on south edge\n"
            "- 4x M2.5 mounting holes in corners, 4-layer pours (GND on in1, 3V3 on in2), wider power nets (width=0.6 on VBAT/M1_OUT/M2_OUT)\n"
            "- legalize(), autoroute(). Must pass strictly with ERC=0, DRC=0, UNROUTED=0!"
        ),
        "min_parts": 18,
        "min_nets": 10,
        "req_layers": 4,
        "func_req": {
            "mcu": {"min_pins": 32, "decap_100nf": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "mosfets": {"min_count": 2, "driven_by_mcu": True},
            "uart_telemetry": {"min_signals": 2},
        },
    },
    {
        "id": "t5_6l_qfn48_dual_diffpair_dfm",
        "tier": "Tier 5 (6L Dual Diff-Pair + Plugins/DFM)",
        "name": "6-Layer QFN-48 USB-C + CAN Controller w/ Basic Parts & DFM",
        "prompt": (
            "Design a complete, fab-ready 6-layer PCB (52 x 36 mm, rules=\"jlcpcb_6l\", layers=6) "
            "for an industrial USB-C + CAN microcontroller board using JLCPCB Basic Parts and DFM verification:\n"
            "- USB-C receptacle (usb_c(\"16p_m12\")) on west edge with 2x 5.1k CC1/CC2 pull-downs "
            "(part(\"basic:res:0603:5.1k\")) to GND and usblc6() ESD protection on USB_DP/USB_DM\n"
            "- 3.3V LDO (ams1117()) stepping VBUS -> 3V3 with 10uF 0805 input/output caps (lcsc(\"C15850\"))\n"
            "- QFN-48 MCU (qfn(48, pitch=0.5, body=7.0, epad=5.2, unused=\"nc\")) near center with "
            "thermal_vias(grid=(2, 2), drill=0.3, net=\"GND\"), pins for VDD, GND, USB_DP, USB_DM, "
            "CAN_TX, CAN_RX, XTAL_IN, XTAL_OUT, NRST, SWDIO, SWCLK, epad=\"GND\"\n"
            "- 3225 crystal (xtal_3225()) with 2x 18pF 0603 load caps to GND (lcsc(\"C1647\"))\n"
            "- 2x 100nF 0603 decoupling caps near MCU using part(\"basic:cap:0603:100nF\") + 10k NRST pull-up (part(\"basic:res:0603:10k\"))\n"
            "- CAN transceiver IC (soic(8, unused=\"nc\")) with VDD/GND/TXD/RXD/CANH/CANL + local part(\"basic:cap:0603:100nF\"), "
            "120 ohm 0603 termination resistor across CAN_H/CAN_L (lcsc(\"C22787\")), and 1x2 CAN output header (dnp()) on east edge\n"
            "- 1x4 SWD debug header (3V3, GND, SWDIO, SWCLK, dnp()) on north or south edge\n"
            "- 3x asymmetric fiducials >= 4.0 mm from board edges (for fine-pitch QFN-48 assembly) + 4x M2.5 mounting holes\n"
            "- Declare BOTH diff_pair(\"USB_DP\", \"USB_DM\", max_skew=1.5, impedance=90) AND diff_pair(\"CAN_H\", \"CAN_L\", max_skew=2.0, impedance=120)\n"
            "- 6-layer pours: GND on in1, 3V3 on in2, GND on in4 (leaving top, in3, bottom for clean routing)\n"
            "- legalize(), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with ERC=0, DRC=0, UNROUTED=0, DFM_ERR=0!"
        ),
        "min_parts": 18,
        "min_nets": 12,
        "req_layers": 6,
        "plugins": ["parts", "manufacturing", "3d"],
        "exports": ["ibom", "3d-html"],
        "func_req": {
            "mcu": {"min_pins": 48, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "can": {"termination_ohm": (90.0, 150.0)},
            "min_diff_pairs": 2,
        },
    },
    {
        "id": "t6_4l_drone_fc_compact",
        "tier": "Tier 6 (Compact 4L Drone FC + Schematic/KiCad)",
        "name": "Compact 36x36mm 4-Layer Drone Flight Controller",
        "prompt": (
            "Design a complete, fab-ready compact 4-layer Drone Flight Controller PCB "
            "(36 x 36 mm, rules=\"jlcpcb_4l\", layers=4) with corner_radius(2.0) and standard 30.5x30.5mm M3 mounting holes "
            "(mount_holes(dia=3.2, head_dia=5.5, inset=2.75, corners=[\"nw\",\"ne\",\"sw\",\"se\"])):\n"
            "- USB-C receptacle (usb_c(\"16p_m12\")) on south edge with 2x 5.1k 0603 CC1/CC2 pull-downs + usblc6() ESD on USB_DP/USB_DM\n"
            "- 5V -> 3.3V LDO (ams1117()) converting VBUS -> 3V3 with 10uF 0805 input/output caps + power LED + 1k resistor\n"
            "- QFN-32 Flight Controller MCU (qfn(32, pitch=0.5, body=5.0, epad=3.2, unused=\"nc\"), e.g. STM32G431K/STM32L432K — do NOT mislabel as STM32F405 which only exists in >=64-pin packages) at center with thermal_vias(grid=(2, 2)) "
            "and pins for VDD, GND, USB_DP, USB_DM, XTAL_IN, XTAL_OUT, SPI_SCK, SPI_MOSI, SPI_MISO, IMU_CS, I2C_SDA, I2C_SCL, "
            "M1_PWM, M2_PWM, M3_PWM, M4_PWM, UART_TX, UART_RX, SWDIO, SWCLK, epad=\"GND\"\n"
            "- 3225 crystal (xtal_3225()) + 2x 18pF 0603 load caps + 2x 100nF 0603 MCU decoupling caps\n"
            "- SPI IMU sensor: qfn(16, pitch=0.5, body=3.0, epad=1.6, unused=\"nc\") connected to 3V3, GND, SPI_SCK, SPI_MOSI, SPI_MISO, IMU_CS + local 100nF cap\n"
            "- I2C Barometer: soic(8, unused=\"nc\") connected to 3V3, GND, I2C_SDA, I2C_SCL + local 100nF cap + 2x 4.7k I2C pull-ups\n"
            "- 1x4 Motor ESC PWM header (M1_PWM, M2_PWM, M3_PWM, M4_PWM, dnp()) on north edge + 1x4 UART/RC telemetry header (3V3, GND, UART_TX, UART_RX, dnp()) on east edge + 1x4 SWD header (3V3, GND, SWDIO, SWCLK, dnp()) on west edge\n"
            "- Small RF/compass keepout(4.0, 4.0, at=(6.0, 18.0)) zone\n"
            "- Declare diff_pair(\"USB_DP\", \"USB_DM\", max_skew=1.5, impedance=90)\n"
            "- 4-layer pours: GND on in1, 3V3 on in2, GND on bottom\n"
            "- legalize(), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with ERC=0, DRC=0, UNROUTED=0!"
        ),
        "min_parts": 20,
        "min_nets": 16,
        "req_layers": 4,
        "exports": ["kicad"],
        "render_schematic": True,
        "func_req": {
            "mcu": {"min_pins": 32, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "spi_imu": {"min_imus": 1},
            "i2c": {"min_sensors": 1, "pullups_to_rail": True, "require_mcu": True},
            "fc_motors": {"min_channels": 4},
            "uart_telemetry": {"min_signals": 2},
            "min_diff_pairs": 1,
        },
    },
    {
        "id": "t7_8l_bga_dual_diffpair_hdi",
        "tier": "Tier 7 (8L BGA + Dual Diff-Pair + DFM)",
        "name": "8-Layer 36-Ball BGA USB-C + CAN Compute Module",
        "prompt": (
            "Design a complete, fab-ready 8-layer PCB (46 x 34 mm, rules=\"jlcpcb_8l\", layers=8) "
            "for a compact BGA compute + dual-interface module using JLCPCB Basic Parts and DFM checks:\n"
            "- USB-C receptacle (usb_c(\"16p_m12\")) on west edge with 2x 5.1k CC1/CC2 pull-downs "
            "(part(\"basic:res:0603:5.1k\")) to GND and usblc6() ESD on USB_DP/USB_DM\n"
            "- 3.3V LDO (ams1117()) stepping VBUS -> 3V3 with 10uF 0805 input/output caps (lcsc(\"C15850\"))\n"
            "- 36-ball BGA SoC: bga(6, 6, pitch=0.8, unused=\"nc\") near center (pads A1..F6 — remember BGA rows are A,B,C,D,E,F and cols 1..6!), "
            "with outer-ring pins assigned facing their targets for VDD, GND, USB_DP, USB_DM, CAN_TX, CAN_RX, XTAL_IN, XTAL_OUT, NRST, SWDIO, SWCLK\n"
            "- 3225 crystal (xtal_3225()) + 2x 18pF 0603 load caps (lcsc(\"C1647\"))\n"
            "- 2x 100nF 0603 decoupling caps near BGA (part(\"basic:cap:0603:100nF\")) + 10k NRST pull-up (part(\"basic:res:0603:10k\"))\n"
            "- CAN transceiver IC (soic(8, unused=\"nc\")) + local part(\"basic:cap:0603:100nF\") + 120 ohm 0603 termination (lcsc(\"C22787\")) + 1x2 CAN header (dnp()) on east edge\n"
            "- 1x4 SWD header (3V3, GND, SWDIO, SWCLK, dnp()) on north or south edge\n"
            "- 3x asymmetric fiducials >= 4.0 mm from board edges + 4x M2.5 mounting holes\n"
            "- Declare BOTH diff_pair(\"USB_DP\", \"USB_DM\", max_skew=1.5, impedance=90) AND diff_pair(\"CAN_H\", \"CAN_L\", max_skew=2.0, impedance=120)\n"
            "- 8-layer pours (clearance=0.15 for BGA-friendly anti-pads!): GND on in1, 3V3 on in2, GND on in5, GND on in6 (leaving top, in3, in4, bottom for clean routing)\n"
            "- legalize(), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with ERC=0, DRC=0, UNROUTED=0, DFM_ERR=0!"
        ),
        "min_parts": 18,
        "min_nets": 12,
        "req_layers": 8,
        "plugins": ["parts", "manufacturing", "3d"],
        "exports": ["ibom", "3d-html"],
        "func_req": {
            "mcu": {"min_pins": 36, "require_bga": True, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "can": {"termination_ohm": (90.0, 150.0)},
            "min_diff_pairs": 2,
        },
    },
    {
        "id": "t8a_8l_bga64_hdi_3diffpair",
        "tier": "Tier 8A (8L 64-Ball BGA + HDI Micro/Blind Vias + 3x Diff Pairs)",
        "name": "8-Layer 64-Ball BGA HDI Compute Board w/ 3x Diff Pairs & DFM",
        "prompt": (
            "Design a complete, fab-ready 8-layer HDI PCB (50 x 38 mm, rules=\"jlcpcb_8l\", layers=8) "
            "for a 64-ball BGA compute board with 3 differential pairs, blind/microvias, JLCPCB Basic Parts, and DFM=0:\n"
            "- USB-C receptacle (usb_c(\"16p_m12\")) on west edge with 2x 5.1k CC1/CC2 pull-downs "
            "(part(\"basic:res:0603:5.1k\")) + usblc6() ESD on USB_DP/USB_DM (or use(\"std/usbc_5v\"))\n"
            "- 3.3V LDO (ams1117()) stepping VBUS -> 3V3 with 10uF 0805 input/output caps (lcsc(\"C15850\")) (or use(\"std/ldo_3v3\"))\n"
            "- 64-ball 0.8mm BGA SoC: bga(8, 8, pitch=0.8, unused=\"nc\") near center (rows A..H, cols 1..8), "
            "assigning BOTH outer-ring AND inner-ring pins (e.g. C3, F6 signals + D4/D5/E4/E5 VDD/GND!). "
            "CRITICAL: assign each signal (USB_DP, USB_DM, CAN_TX, CAN_RX, LVDS_P, LVDS_N, XTAL_IN, XTAL_OUT, NRST, SWDIO, SWCLK, AUX_SIG1, AUX_SIG2) to ONE single BGA ball ONLY (only VDD and GND repeat across multiple balls; leave unused balls unnamed for unused=\"nc\"!)\n"
            "- 3225 crystal (xtal_3225()) + 2x 18pF 0603 load caps (lcsc(\"C1647\")) (or use(\"std/xtal_3225\"))\n"
            "- 2x 100nF 0603 BGA decoupling caps (part(\"basic:cap:0603:100nF\")) + 10k NRST pull-up (part(\"basic:res:0603:10k\"))\n"
            "- CAN transceiver (soic(8, unused=\"nc\")) + local part(\"basic:cap:0603:100nF\") + 120R termination + 1x2 CAN header (dnp()) on east edge (or use(\"std/can_bus\"))\n"
            "- 1x4 high-speed LVDS + AUX header (LVDS_P, LVDS_N, AUX_SIG1, AUX_SIG2, dnp()) on north edge + 1x4 SWD header (3V3, GND, SWDIO, SWCLK, dnp()) on south edge\n"
            "- Include at least one HDI microvia (`via(x, y, net=\"GND\", span=(\"top\",\"in1\"), kind=\"micro\")`) and one blind via (`via(x, y, net=\"3V3\", span=(\"top\",\"in2\"), kind=\"blind\")`) in clear space\n"
            "- 3x asymmetric fiducials >= 4.0 mm from edges + 4x M2.5 mounting holes\n"
            "- Declare ALL THREE diff pairs: diff_pair(\"USB_DP\",\"USB_DM\", max_skew=1.5, impedance=90), "
            "diff_pair(\"CAN_H\",\"CAN_L\", max_skew=2.0, impedance=120), diff_pair(\"LVDS_P\",\"LVDS_N\", max_skew=1.5, impedance=100)\n"
            "- 8-layer pours with clearance=0.15 (BGA-friendly anti-pads!): GND on in1, 3V3 on in2, GND on in5, GND on in6\n"
            "- legalize(), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with ERC=0, DRC=0, UNROUTED=0, DFM_ERR=0!"
        ),
        "min_parts": 22,
        "min_nets": 16,
        "req_layers": 8,
        "req_hdi_vias": True,
        "plugins": ["parts", "manufacturing", "3d"],
        "exports": ["ibom", "3d-html"],
        "func_req": {
            "mcu": {"min_pins": 64, "require_bga": True, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "can": {"termination_ohm": (90.0, 150.0)},
            "min_diff_pairs": 3,
            "hdi_vias": True,
        },
    },
    {
        "id": "t8b_6l_multisheet_fc_50parts",
        "tier": "Tier 8B (6L 50+ Part Multi-Sheet Flight Controller SBC)",
        "name": "6-Layer 50+ Part Dual-IMU Flight Controller / SBC (Multi-Sheet Schematic)",
        "prompt": (
            "Design a complete, fab-ready 6-layer high-density Flight Controller / SBC PCB "
            "(52 x 48 mm, rules=\"jlcpcb_6l\", layers=6) with >= 50 components (triggering multi-sheet schematic pagination!):\n"
            "- Corner radius 2.0mm + 4x M3 mounting holes (dia=3.2, head_dia=5.5, inset=3.2) + 3x asymmetric fiducials (>= 4.2mm from edges)\n"
            "- Power tree: USB-C (usb_c(\"16p_m12\")) on south edge + 2x 5.1k CC Rd + usblc6() ESD + 1x2 VBAT screw_terminal() on west edge "
            "+ VBAT 100k/10k resistor divider + 100nF filter cap to VBAT_SENSE + 3.3V LDO (ams1117()) + 10uF in/out caps + 2x 100nF rail caps + 3x status/power LEDs each with 1k series resistors\n"
            "- Main MCU: qfn(48, pitch=0.5, body=7.0, epad=5.2, unused=\"nc\") (e.g. STM32F411C/STM32G474C — do NOT mislabel as STM32F405 which requires >=64 pins) at center with thermal_vias(grid=(2,2)) + 4x 100nF local decoupling caps + 10k NRST pull-up + 100nF NRST cap + 3225 crystal + 2x 18pF load caps\n"
            "- Dual SPI IMUs: U_IMU1 & U_IMU2 (each qfn(16, pitch=0.5, body=3.0, epad=1.6, unused=\"nc\") with 100nF cap + 10k CS pull-up) sharing SPI_SCK/SPI_MOSI/SPI_MISO with separate IMU1_CS & IMU2_CS\n"
            "- I2C sensors: U_BARO & U_MAG (each soic(8, unused=\"nc\") + 100nF cap) sharing I2C_SDA/I2C_SCL + 2x 4.7k pull-up resistors\n"
            "- 4x Motor ESC PWM outputs on north 1x6 header (M1_PWM..M4_PWM, 3V3, GND, dnp()) each with 100 ohm series damping resistor + 10k pull-down resistor (8 resistors total!)\n"
            "- Peripherals: 1x4 GPS UART header (3V3, GND, GPS_TX, GPS_RX, dnp()), 1x4 Telemetry UART header (3V3, GND, TEL_TX, TEL_RX, dnp()), 1x4 SWD header (3V3, GND, SWDIO, SWCLK, dnp()), plus 4x testpoints (VBUS, 3V3, GND, NRST)\n"
            "- Declare diff_pair(\"USB_DP\", \"USB_DM\", max_skew=1.5, impedance=90)\n"
            "- 6-layer pours: GND on in1, 3V3 on in2, GND on in4 (leaving top, in3, bottom for clean routing)\n"
            "- legalize() (or autoplace()), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with >= 50 parts, ERC=0, DRC=0, UNROUTED=0!"
        ),
        "min_parts": 50,
        "min_nets": 24,
        "req_layers": 6,
        "plugins": ["manufacturing", "3d"],
        "exports": ["ibom", "3d-html", "kicad"],
        "render_schematic": True,
        "func_req": {
            "mcu": {"min_pins": 48, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "spi_imu": {"min_imus": 2},
            "i2c": {"min_sensors": 2, "pullups_to_rail": True, "require_mcu": True},
            "fc_motors": {"min_channels": 4},
            "uart_telemetry": {"min_signals": 2},
            "min_diff_pairs": 1,
        },
    },
    {
        "id": "t9a_8l_bga100_hdi_qspi_ipc356",
        "tier": "Tier 9A (8L 100-Ball HDI BGA + Matched QSPI Bus + 3x Diff Pairs + IPC-356/Fab)",
        "name": "8-Layer 100-Ball 0.8mm HDI BGA SoC + Matched QSPI + 3x Diff Pairs + IPC-356/Fab",
        "prompt": (
            "Design a production-grade 8-layer HDI PCB (56 x 42 mm, rules=\"jlcpcb_8l\", layers=8) "
            "featuring a 100-ball 0.8mm BGA SoC, matched 4-bit QSPI Flash bus, 3 impedance-controlled diff pairs, "
            "HDI blind + microvias, JLCPCB Basic Parts, and full manufacturing outputs (IPC-356A, Fab Drawing, iBOM, 3D):\n"
            "- Corner radius 1.5mm + 4x M2.5 mounting holes (inset=3.0) + 3x asymmetric fiducials (>= 4.2mm from edges)\n"
            "- USB-C 5V input on west edge + 2x 5.1k CC Rd + usblc6() ESD + 3.3V LDO + 10uF/100nF caps "
            "(recommend use(\"std/usbc_5v\") and use(\"std/ldo_3v3\")!)\n"
            "- 100-ball 0.8mm BGA SoC: bga(10, 10, pitch=0.8, unused=\"nc\") near center (rows A..K skipping I, cols 1..10; "
            "note BGA row letters are A,B,C,D,E,F,G,H,J,K — no 'I'!), assigning BOTH outer-ring AND deep 3rd/4th-ring pins "
            "(e.g. D4, E5, F6, G7 signals + D5/E4/F5/E6 VDD/GND!). CRITICAL: assign each signal name (USB_DP, USB_DM, CAN_TX, CAN_RX, "
            "LVDS_P, LVDS_N, QSPI_CLK, QSPI_CS, QSPI_IO0..3, XTAL_IN, XTAL_OUT, NRST, SWDIO, SWCLK) to ONE single BGA ball ONLY (only VDD and GND repeat across multiple balls!)\n"
            "- QSPI NOR Flash IC: soic(8, unused=\"nc\") near BGA with 100nF decoupling cap (part(\"basic:cap:0603:100nF\")) "
            "+ 10k QSPI_CS pull-up (part(\"basic:res:0603:10k\")), wired to QSPI_CLK, QSPI_CS, QSPI_IO0..QSPI_IO3, 3V3, GND\n"
            "- 3225 crystal + 2x 18pF load caps (recommend use(\"std/xtal_3225\"))\n"
            "- 4x 100nF 0603 BGA decoupling caps (part(\"basic:cap:0603:100nF\")) + 10k NRST pull-up (part(\"basic:res:0603:10k\"))\n"
            "- CAN transceiver + 100nF cap + 120R term + 1x2 CAN header on east edge (recommend use(\"std/can_bus\"))\n"
            "- 1x4 LVDS header (3V3, GND, LVDS_P, LVDS_N, dnp()) on north edge + 1x4 SWD header (3V3, GND, SWDIO, SWCLK, dnp()) on south edge\n"
            "- Place explicit HDI vias in clear open space well away from all components (e.g. near (6, 36) and (50, 6)): at least one microvia (`via(x, y, net=\"GND\", span=(\"top\",\"in1\"), kind=\"micro\")`) "
            "AND one blind via (`via(x, y, net=\"3V3\", span=(\"top\",\"in2\"), kind=\"blind\")`)\n"
            "- Declare ALL THREE diff pairs: diff_pair(\"USB_DP\",\"USB_DM\", max_skew=1.5, impedance=90), "
            "diff_pair(\"LVDS_P\",\"LVDS_N\", max_skew=1.5, impedance=100), diff_pair(\"CAN_H\",\"CAN_L\", max_skew=2.0, impedance=120)\n"
            "- 8-layer pours with clearance=0.15: GND on in1, 3V3 on in2, GND on in5, GND on in6\n"
            "- Run legalize(), autoroute(), THEN invoke plugin(\"bus_match\", nets=[\"QSPI_IO0\",\"QSPI_IO1\",\"QSPI_IO2\",\"QSPI_IO3\"], tol_mm=2.0) "
            "for QSPI bus length matching, then stitch_vias(\"GND\", pitch=5.0). Must pass strictly with ERC=0, DRC=0, UNROUTED=0, DFM_ERR=0!"
        ),
        "min_parts": 26,
        "min_nets": 20,
        "req_layers": 8,
        "req_hdi_vias": True,
        "plugins": ["parts", "advanced", "manufacturing", "3d"],
        "exports": ["ipc356", "fab-drawing", "ibom", "3d-html", "kicad"],
        "render_schematic": True,
        "func_req": {
            "mcu": {"min_pins": 100, "require_bga": True, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "qspi_flash": True,
            "can": {"termination_ohm": (90.0, 150.0)},
            "min_diff_pairs": 3,
            "hdi_vias": True,
        },
    },
    {
        "id": "t9b_hv_isolated_industrial_ctrl",
        "tier": "Tier 9B (High-Voltage Isolated Industrial Controller w/ Creepage Slot & 40+ Parts)",
        "name": "4L/6L High-Voltage Isolated Industrial Power + Dual-Rail Controller (40+ Parts)",
        "prompt": (
            "Design a production-grade 6-layer (or 4-layer) High-Voltage Isolated Industrial Controller PCB "
            "(68 x 46 mm, rules=\"jlcpcb_6l\", layers=6) with >= 40 components, strict high-voltage "
            "creepage/clearance isolation, milled isolation slot, split bounded planes, and offline basic/lcsc parts:\n"
            "- Corner radius 2.0mm + 4x M3 mounting holes (dia=3.2, head_dia=5.5, inset=3.2) + 3x asymmetric fiducials (>= 4.2mm from edges)\n"
            "- Milled HV isolation slot separating Primary (west, x < 22mm) from Secondary (east, x > 26mm): "
            "add `| cutout(w=2.0, h=22.0, at=(23, 23))` on `board(...)`!\n"
            "- PRIMARY HIGH-VOLTAGE ZONE (x = 4..20 mm ONLY — keep >= 3mm clear of the cutout and Secondary zone!):\n"
            "  * 1x2 5.08mm screw_terminal() on west edge for HV_LINE & HV_NEUT (`class(voltage=250, clearance=1.2)` — use 1206/2512/SOD-123/5.08mm pitch packages on HV nets so pad-to-pad spacing >= 1.8mm!)\n"
            "  * 2512 surge resistor + 1206 HV bleed resistor + 2x `diode_pkg(\"SOD-123\")` HV rectifier diodes (pre-aliased A/K) + 1206 HV filter cap + 1206 47k opto-drive resistor on HV_BUS & HV_RTN (`class(voltage=250, clearance=1.2)`)\n"
            "- ISOLATION BARRIER (bridging across x = 23mm, clear of the cutout at y=12..34, e.g. at y=6 and y=40!):\n"
            "  * 2x wide-body HV isolation optocouplers `U_ISO` & `U_ISO2`: use `header(2, 2, pitch=5.08) | value(\"OPTO_HV\")` "
            "(gives 3.48mm pad-to-pad clearance >> 1.25mm on ALL pin pairs!; assign `pins(1=\"HV_A\", 3=\"HV_RTN\", 2=\"SEC_OUT\", 4=\"SEC_GND\")`)\n"
            "- SECONDARY LOW-VOLTAGE ZONE (x = 28..64 mm ONLY — name Secondary ground `\"GND\"` and 5V USB rail `\"VBUS\"` to match std modules & thermal_vias! NEVER pour into x < 26 mm!):\n"
            "  * CRITICAL: Use BOUNDED split pours on the Secondary side ONLY: `pour(\"GND\", layer=\"in1\", rect=(26.5, 0.5, 67.5, 45.5))`, "
            "`pour(\"3V3\", layer=\"in2\", rect=(26.5, 0.5, 67.5, 45.5))`, and `pour(\"GND\", layer=\"in4\", rect=(26.5, 0.5, 67.5, 45.5))` so NO copper plane crosses the HV barrier!\n"
            "  * Dual rails: 5V USB-C input (`use(\"std/usbc_5v\")`, move `J_USB | edge(\"south\", inset=0.0)` and `J_USB | at(44, 0)`) "
            "+ `U_LDO = part(\"lcsc:C6186\")` (AMS1117-3.3 LDO: VIN on `VBUS`, VOUT on `3V3`, GND on `GND`) + 10uF in/out caps + 2x `part(\"lcsc:C14663\")` (100nF 0603) + 2x `part(\"lcsc:C25804\")` (10k 0603) + `part(\"basic:res:0603:1k\")` + `part(\"basic:cap:0603:100nF\")`\n"
            "  * Main MCU: qfn(32, pitch=0.5, body=5.0, epad=3.4, unused=\"nc\") with thermal_vias(grid=(2,2)) at (46, 23) + 3225 crystal (`use(\"std/xtal_3225\")` — connect MCU to `XTAL_IN`/`XTAL_OUT`!) + NRST 10k/100nF\n"
            "  * Industrial CAN interface (`use(\"std/can_bus\")` on east edge) + 2x low-side MOSFET load outputs using `part(\"lcsc:C20917\")` (AO3400A SOT-23-3, pins G/S/D) with gate 100R, 10k pulldown, flyback diode (`diode_pkg(\"SOD-123\")`), and 1x4 load header (`dnp()`)\n"
            "  * 3x status LEDs (PWR, RUN, FAULT) with 1k series resistors + 1x4 SWD header (`dnp()`) + 3x testpoints (VBUS, 3V3, GND) -> clean ~45-50 parts total (wire EVERY pin of every passive; no spare dummy parts!)\n"
            "- legalize(), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with >= 40 parts, ERC=0, DRC=0, UNROUTED=0, DFM_ERR=0!"
        ),
        "min_parts": 40,
        "min_nets": 18,
        "req_layers": 4,
        "req_cutout": True,
        "plugins": ["parts", "manufacturing", "3d"],
        "exports": ["ipc356", "fab-drawing", "ibom", "3d-html", "kicad"],
        "render_schematic": True,
        "func_req": {
            "mcu": {"min_pins": 32, "decap_100nf": True},
            "usb": {"data": True, "cc_pulldown": True, "vbus_to_reg": True, "esd": True},
            "regulator": {"in_cap": True, "out_cap": True},
            "crystal": {"load_caps_pf": (2.0, 68.0)},
            "can": {"termination_ohm": (90.0, 150.0)},
            "mosfets": {"min_count": 2, "driven_by_mcu": True},
            "hv_isolation": True,
            "min_diff_pairs": 2,
        },
    },
]


def load_system_prompt(include_advanced_topics: bool = False, std_modules: bool = False) -> str:
    spec = subprocess.check_output([str(TRACERA_BIN), "spec"], text=True)
    fp_spec = subprocess.check_output([str(TRACERA_BIN), "spec", "--topic", "footprints"], text=True)
    ex = (ROOT / "examples" / "sensor_breakout.trc").read_text()
    extra = ""
    if include_advanced_topics:
        rules_spec = subprocess.check_output([str(TRACERA_BIN), "spec", "--topic", "rules"], text=True)
        plug_spec = subprocess.check_output([str(TRACERA_BIN), "spec", "--topic", "plugins"], text=True)
        route_spec = subprocess.check_output([str(TRACERA_BIN), "spec", "--topic", "routing"], text=True)
        extra = (
            "\n=== RULES & 4L/6L/8L STACKUPS ===\n"
            f"{rules_spec}\n\n"
            "=== ROUTING, PLACEMENT & BGA/HDI ===\n"
            f"{route_spec}\n\n"
            "=== PLUGINS, BASIC PARTS & STD MODULES ===\n"
            f"{plug_spec}\n"
        )
    if std_modules:
        extra += (
            "\n=== TIER-1 REUSABLE STD MODULES (STRONGLY RECOMMENDED!) ===\n"
            "You can compose verified, KiCad-ERC-clean sub-circuits with zero pin-swap bugs:\n"
            "- use(\"std/usbc_5v\")      -> J_USB (west edge), R_CC1, R_CC2, U_ESD + VBUS/GND/CC1/CC2/USB_DP/USB_DM (90-ohm diff_pair); move with `J_USB | edge(\"south\", inset=0.0)`\n"
            "- use(\"std/ldo_3v3\")      -> U_LDO (AMS1117-3.3), C_LDO_IN (10uF), C_LDO_OUT (10uF), C_LDO_HF (100nF) + VBUS/3V3/GND; move with `U_LDO | at(x, y)`\n"
            "- use(\"std/xtal_3225\")    -> Y1 (3225 xtal), C_XL1 (18pF), C_XL2 (18pF) + XTAL_IN/XTAL_OUT/GND; move with `Y1 | at(x, y)`\n"
            "- use(\"std/i2c_pullups\")  -> R_I2C_SDA (4.7k), R_I2C_SCL (4.7k) + 3V3/I2C_SDA/I2C_SCL\n"
            "- use(\"std/can_bus\")      -> U_CAN (SOIC-8), C_CAN (100nF), R_CAN_TERM (120R), J_CAN (east edge, dnp) + 3V3/GND/CAN_TX/CAN_RX/CAN_H/CAN_L (120-ohm diff_pair)\n"
            "- use(\"std/mosfet_lowside\") -> Q_M1, R_G1, R_PD1, D_FB1 + PWM1/M1_GATE/M1_OUT/VBAT/GND\n"
            "After `use(...)`, simply connect your MCU/BGA pins using `net_add(...)` (NEVER overwrite module nets with `net(...)`, and do NOT re-declare components already created by `use(\"std/...\")`!).\n"
            "Note: `bga(...)` has NO exposed thermal pad — never apply `| thermal_vias(...)` to `bga(...)` (only `qfn`/`dfn` with `epad=...`).\n"
            "Note: For 6L/8L boards, OMIT `stackup=` on `board(...)` (do NOT pass 4L `stackup=\"7628\"`). Fiducials are standalone `FID1 = fiducial() | at(x, y)`, NOT piped onto `board(...)`.\n"
        )
    return (
        "You are an expert PCB design engineer writing Tracera DSL (`.trc`) code.\n"
        "Respond with a SINGLE complete, runnable `.trc` program inside a ```trc ... ``` fenced code block.\n"
        "Do NOT omit earlier code when fixing errors — always emit the full updated `.trc` file.\n"
        "Keep comments brief (no long ASCII banners) so the full .trc file fits cleanly.\n\n"
        "=== TRACERA CORE SPEC ===\n"
        f"{spec}\n\n"
        "=== FOOTPRINTS & PINS REFERENCE ===\n"
        f"{fp_spec}\n"
        f"{extra}\n"
        "=== WORKING GOLDEN EXAMPLE ===\n"
        f"```trc\n{ex}\n```\n"
    )


def strip_think_tags(text: str) -> str:
    """Remove <think>...</think> blocks and stray leading </think> tokens."""
    if not text:
        return ""
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.S)
    cleaned = re.sub(r"^\s*</think>\s*", "", cleaned)
    # Handle endpoints where prompt template opens <think> so only closing </think> appears
    if "</think>" in cleaned:
        after = cleaned.rsplit("</think>", 1)[1].strip()
        if after:
            cleaned = after
    return cleaned


def extract_trc(text: str, allow_delta: bool = False) -> str | None:
    text = strip_think_tags(text)
    blocks = re.findall(r"```(?:trc|tracera|python|txt)?\s*\n(.*?)```", text, re.S)
    if blocks:
        # Prefer the longest block containing board(
        for b in reversed(blocks):
            if "board(" in b:
                return b.strip()
        if allow_delta:
            return blocks[-1].strip()
        return max(blocks, key=len).strip()
    if "board(" in text:
        idx = text.find("board(")
        return text[idx:].strip()
    return None


class McpSession:
    """Persistent `tracera mcp` stdio JSON-RPC 2.0 session for Turn-2+ delta retries."""

    def __init__(self, root_dir: pathlib.Path, plugins: list[str] | None = None):
        cmd = [str(TRACERA_BIN), "mcp", "--root", str(root_dir), "--module-dir", str(ROOT / "modules")]
        if plugins:
            cmd += [
                "--plugin-dir",
                str(ROOT / "plugins"),
                "--allow-plugins",
                ",".join(plugins),
                "--offline",
            ]
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._id = 0
        self._rpc("initialize", {})

    def _rpc(self, method: str, params: dict) -> dict:
        self._id += 1
        req = {"jsonrpc": "2.0", "id": self._id, "method": method, "params": params}
        assert self.proc.stdin is not None and self.proc.stdout is not None
        self.proc.stdin.write(json.dumps(req) + "\n")
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            err_tail = self.proc.stderr.read() if self.proc.stderr else ""
            raise RuntimeError(f"tracera mcp EOF ({err_tail[:200]})")
        return json.loads(line)

    def call_tool(self, name: str, arguments: dict) -> tuple[str, bool]:
        resp = self._rpc("tools/call", {"name": name, "arguments": arguments})
        if "error" in resp:
            return f"ERR_MCP | {resp['error']}", True
        res = resp.get("result") or {}
        content = res.get("content") or []
        text = content[0].get("text", "") if content else ""
        return text, bool(res.get("isError", False))

    def close(self):
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
            self.proc.wait(timeout=5)
        except Exception:
            self.proc.kill()


def classify_failure(stdout: str, stderr: str) -> list[str]:
    cats = []
    combined = stdout + "\n" + stderr
    if "ERR_PARSE" in combined or "ERR_LEX" in combined or "expected " in stderr:
        cats.append("syntax_parse")
    if (
        "unknown builtin" in combined
        or "unknown keyword" in combined
        or "unknown kwarg" in combined
        or "unknown pipe" in combined
        or "unknown pad" in combined
        or "unknown pin" in combined
        or "unknown identifier" in combined
        or "no such pad" in combined
        or "not found" in stderr
    ):
        cats.append("unknown_builtin_or_kwarg_or_pin")
    if "ERR_EVAL" in combined and not cats:
        cats.append("eval_runtime_error")
    if re.search(r"UNROUTED=[1-9]", stdout):
        cats.append("unrouted")
    if re.search(r"ERC=[1-9]", stdout):
        cats.append("erc_connectivity")
    if re.search(r"DRC=[1-9]", stdout):
        if "courtyard" in combined.lower() or "outside board" in combined.lower() or "edge" in combined.lower():
            cats.append("placement_or_courtyard")
        else:
            cats.append("drc_clearance_or_geometry")
    if not cats and "OK |" not in stdout:
        cats.append("other_failure")
    return cats


def extract_board_ir_from_trace(trace_path: pathlib.Path | None) -> dict | None:
    """Extract the final `end.board` (board_ir_v1) object from a `tracera eval --trace` JSONL file."""
    if not trace_path or not trace_path.exists():
        return None
    try:
        lines = trace_path.read_text().splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        line = line.strip()
        if not line or '"board"' not in line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        board = obj.get("board")
        if isinstance(board, dict) and "components" in board and "nets" in board:
            return board
    return None


KNOWN_IC_MIN_PINS: list[tuple[re.Pattern, int, str]] = [
    (re.compile(r"\bSTM32F40[57]\w*", re.I), 64, "STM32F405/407 only exist in >=64-pin packages (LQFP-64/100/144, WLCSP-90)"),
    (re.compile(r"\bSTM32F405V\w*", re.I), 100, "STM32F405V requires 100 pins (LQFP-100)"),
    (re.compile(r"\bSTM32F722\w*", re.I), 64, "STM32F722 only exists in >=64-pin packages"),
    (re.compile(r"\bSTM32F745\w*", re.I), 100, "STM32F745 only exists in >=100-pin packages"),
    (re.compile(r"\bSTM32H743\w*", re.I), 100, "STM32H743 only exists in >=100-pin packages"),
    (re.compile(r"\bSTM32F411\w*", re.I), 48, "STM32F411 only exists in >=48-pin packages (UFQFPN-48/LQFP-48/64/100)"),
    (re.compile(r"\bSTM32F103\w*", re.I), 36, "STM32F103 only exists in >=36-pin packages"),
    (re.compile(r"\bRP2040\b", re.I), 56, "RP2040 only exists in QFN-56"),
    (re.compile(r"\bESP32-?S3\b", re.I), 40, "ESP32-S3 requires >=40 pins (module or QFN-56)"),
    (re.compile(r"\bESP32-?WROOM\b", re.I), 38, "ESP32-WROOM module requires >=38 pins"),
]

_GND_NET_RE = re.compile(r"^(?:[ADPF]?GND\d*|VSS[AD]?\d*|PGND|AGND|DGND|SEC_GND|HV_RTN|GND_.*|.*_GND)$", re.I)
_PWR_NET_RE = re.compile(
    r"^(?:\+?V?3V3(?:_\w*)?|\+?3\.3V(?:_\w*)?|VDD\w*|VCC\w*|AVDD\w*|DVDD\w*|VDDA\w*|"
    r"VBUS\w*|VBAT\w*|VIN\w*|\+?5V\w*|\+?12V\w*|\+?24V\w*|\+?1V8\w*|\+?2V5\w*|"
    r"V_?SYS\w*|V_?REG\w*|V_?IN\w*|V_?OUT\w*|PWR_\w*|HV_BUS\w*|HV_LINE\w*)$",
    re.I,
)
_IC_FP_RE = re.compile(
    r"(?:QFN|LQFP|TQFP|QFP|BGA|DFN|SOIC|TSSOP|SSOP|MSOP|WSON|LGA|DIP|WLCSP|UFQFPN|SOT-23-[56]|SOT-223)",
    re.I,
)


def parse_ohms(val: str | None) -> float | None:
    """Parse resistor value string (e.g. '5.1k', '4k7', '120R', '100', '10kOhm') into Ohms."""
    if not val:
        return None
    s = val.strip().replace("Ω", "ohm").replace(" ", "")
    if not s:
        return None
    # Reject obvious non-resistance units
    if re.search(r"(?:[pnuµμm]?f|hz|khz|mhz|ghz|mv|v|ma|a|[pnuµμm]h)$", s, re.I):
        return None
    # IEC shorthand: 4k7, 5k1, 100r, 2r2, 1m5
    m_iec = re.match(r"^(\d+)([rRkKmMgG])(\d+)$", s)
    if m_iec:
        mult = {"r": 1.0, "k": 1e3, "m": 1e6, "g": 1e9}[m_iec.group(2).lower()]
        return float(f"{m_iec.group(1)}.{m_iec.group(3)}") * mult
    m = re.match(r"^(\d+(?:\.\d+)?)([rRkKmMgG]?)(?:ohms?)?$", s, re.I)
    if not m:
        return None
    num = float(m.group(1))
    unit = m.group(2)
    if unit in ("", "r", "R"):
        return num
    if unit in ("k", "K"):
        return num * 1e3
    if unit == "M":
        return num * 1e6
    if unit == "m":
        return num * 1e-3
    if unit in ("g", "G"):
        return num * 1e9
    return None


def parse_farads(val: str | None) -> float | None:
    """Parse capacitor value string (e.g. '100nF', '0.1uF', '18pF', '10u') into Farads."""
    if not val:
        return None
    s = val.strip().replace(" ", "")
    if not s:
        return None
    m = re.match(r"^(\d+(?:\.\d+)?)([pPnNuUµμmM])(?:[fF])?$", s)
    if not m:
        return None
    num = float(m.group(1))
    u = m.group(2).lower()
    scale = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "µ": 1e-6, "μ": 1e-6, "m": 1e-3}[u]
    return num * scale


def _comp_pad_aliases_upper(comp: dict) -> dict[str, list[str]]:
    return {k.upper(): [str(p) for p in v] for k, v in (comp.get("pin_aliases") or {}).items()}


def _signal_pad_count(comp: dict) -> int:
    """Return functional signal/power pin count excluding exposed thermal pads and connector shields."""
    pads = comp.get("pads") or []
    aliases = _comp_pad_aliases_upper(comp)
    excluded: set[str] = set()
    for alias_k in ("EPAD", "EP", "SHIELD", "SH"):
        excluded.update(aliases.get(alias_k, []))
    cnt = 0
    for p in pads:
        pid = str(p.get("id", ""))
        pid_up = pid.upper()
        if pid in excluded or pid_up in ("EP", "EPAD") or pid_up.startswith("SH"):
            continue
        cnt += 1
    return cnt


def _is_mech_or_aux(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    return fp.startswith(("HOLE_", "FIDUCIAL", "TESTPOINT", "TP_")) or ref.startswith(("H_", "MH", "FID", "TP"))


def _is_resistor(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    pads = comp.get("pads") or []
    if fp.startswith(("RES_", "R_")):
        return True
    if fp.startswith(("CAP_", "C_", "LED_", "DIODE_", "IND_", "L_", "USB", "HEADER", "JST", "SCREW", "CRYSTAL")):
        return False
    return len(pads) == 2 and ref.startswith("R") and parse_ohms(comp.get("value")) is not None


def _is_capacitor(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    pads = comp.get("pads") or []
    if fp.startswith(("CAP_", "C_")):
        return True
    if fp.startswith(("RES_", "R_", "LED_", "DIODE_", "IND_", "L_", "USB", "HEADER", "JST", "SCREW", "CRYSTAL")):
        return False
    return len(pads) == 2 and ref.startswith("C") and parse_farads(comp.get("value")) is not None


def _is_inductor(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    return fp.startswith(("IND_", "L_", "FERRITE", "FB_")) or (
        len(comp.get("pads") or []) == 2 and ref.startswith(("L", "FB")) and not _is_led(comp)
    )


def _is_led(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    return fp.startswith("LED_") or ("LED" in fp) or (len(comp.get("pads") or []) == 2 and "LED" in ref)


def _is_diode(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    if _is_led(comp):
        return False
    return fp.startswith(("DIODE_", "D_", "SOD-", "SMA", "SMB", "SMC"))


def _is_usb_connector(comp: dict) -> bool:
    if _is_esd(comp) or len(comp.get("pads") or []) <= 6:
        return False
    fp = (comp.get("footprint_name") or "").upper()
    val = (comp.get("value") or "").upper()
    aliases = _comp_pad_aliases_upper(comp)
    if "USB" in fp or "TYPE-C" in fp or "USBC" in fp:
        return True
    return "USB" in val and any(a in aliases for a in ("CC1", "CC2", "DP", "DN", "DM"))


def _is_connector(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    if _is_usb_connector(comp):
        return True
    if fp.startswith(("HEADER", "JST", "SCREW", "CONN", "PINHEADER", "TERMINAL", "FPC", "MOLEX")):
        return True
    return ref.startswith("J") and not _IC_FP_RE.search(fp)


def _is_crystal(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    pads = comp.get("pads") or []
    if any(tok in fp for tok in ("CRYSTAL", "XTAL", "3225", "HC49", "OSC")):
        return True
    return ref.startswith(("Y", "X")) and 2 <= len(pads) <= 4 and not _is_connector(comp) and not _is_resistor(comp) and not _is_capacitor(comp)


def _is_esd(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    val = (comp.get("value") or "").upper()
    aliases = _comp_pad_aliases_upper(comp)
    if any(tok in val for tok in ("USBLC6", "ESD", "TVS", "PRTR5V", "TPD2E")):
        return True
    if "ESD" in ref or "TVS" in ref:
        return True
    return fp == "SOT-23-6" and {"IO1", "IO2", "VBUS"}.issubset(aliases.keys())


def _is_regulator(comp: dict) -> bool:
    pads = comp.get("pads") or []
    if (
        len(pads) < 3
        or _is_capacitor(comp)
        or _is_resistor(comp)
        or _is_inductor(comp)
        or _is_led(comp)
        or _is_diode(comp)
        or _is_connector(comp)
        or _is_esd(comp)
        or _is_crystal(comp)
    ):
        return False
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    val = (comp.get("value") or "").upper()
    aliases = _comp_pad_aliases_upper(comp)
    if any(tok in val for tok in ("AMS1117", "LM1117", "AP2112", "RT9013", "ME6211", "XC6206", "LDO", "BUCK", "7805", "7833", "TPS54", "MP23")):
        return True
    if any(tok in ref for tok in ("LDO", "REG", "BUCK", "VREG")):
        return True
    if fp in ("SOT-223", "SOT-223-3", "SOT-223-4", "TO-252", "DPAK", "TO-263", "DDPAK") and not ref.startswith("Q"):
        return True
    return 3 <= len(pads) <= 8 and any(k in aliases for k in ("VIN", "IN")) and any(k in aliases for k in ("VOUT", "OUT"))


def _is_mosfet(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    val = (comp.get("value") or "").upper()
    aliases = _comp_pad_aliases_upper(comp)
    pads = comp.get("pads") or []
    if any(tok in val for tok in ("AO3400", "MOSFET", "NFET", "PFET", "2N7002", "BSS138", "SI2302", "IRLZ")):
        return True
    if ref.startswith("Q") and 3 <= len(pads) <= 8:
        return True
    return fp.startswith(("SOT-23", "SOT23")) and {"G", "D", "S"}.issubset(aliases.keys())


def _is_switch(comp: dict) -> bool:
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    return any(tok in fp for tok in ("TACT", "SWITCH", "BTN", "SW_")) or ref.startswith(("SW", "BTN"))


def _is_ic(comp: dict) -> bool:
    if (
        _is_mech_or_aux(comp)
        or _is_resistor(comp)
        or _is_capacitor(comp)
        or _is_inductor(comp)
        or _is_led(comp)
        or _is_diode(comp)
        or _is_connector(comp)
        or _is_crystal(comp)
        or _is_switch(comp)
    ):
        return False
    if _is_mosfet(comp) and len(comp.get("pads") or []) <= 4:
        return False
    fp = (comp.get("footprint_name") or "").upper()
    ref = (comp.get("refdes") or "").upper()
    if _signal_pad_count(comp) < 4:
        return False
    return bool(_IC_FP_RE.search(fp)) or ref.startswith("U")


def _is_mcu(comp: dict) -> bool:
    return _is_ic(comp) and not _is_regulator(comp) and not _is_esd(comp) and _signal_pad_count(comp) >= 16


def _is_gnd_net(name: str) -> bool:
    return bool(_GND_NET_RE.match(name.strip()))


def _is_power_net(name: str, net_obj: dict | None = None) -> bool:
    if _is_gnd_net(name):
        return False
    if net_obj and net_obj.get("power_source"):
        return True
    return bool(_PWR_NET_RE.match(name.strip()))


def _nominal_rail_voltage(name: str) -> float | None:
    n = name.upper()
    if _is_gnd_net(n):
        return 0.0
    if "3V3" in n or "3.3V" in n:
        return 3.3
    if "1V8" in n or "1.8V" in n:
        return 1.8
    if "2V5" in n or "2.5V" in n:
        return 2.5
    if "VBUS" in n or "5V" in n:
        return 5.0
    if "12V" in n:
        return 12.0
    if "24V" in n:
        return 24.0
    if "VBAT" in n:
        return 11.1
    return None


def _comp_pad_nets(comp: dict) -> set[str]:
    return {p["net"] for p in (comp.get("pads") or []) if p.get("net")}


def _comp_nets_for_aliases(comp: dict, alias_names: tuple[str, ...]) -> set[str]:
    """Return net names connected to pads matching any alias or pad id in `alias_names`."""
    wanted = {a.upper() for a in alias_names}
    aliases = _comp_pad_aliases_upper(comp)
    pad_ids: set[str] = set()
    for a in wanted:
        pad_ids.update(aliases.get(a, []))
    pad_ids.update(wanted)
    out: set[str] = set()
    for p in comp.get("pads") or []:
        pid = str(p.get("id", ""))
        if (pid in pad_ids or pid.upper() in pad_ids) and p.get("net"):
            out.add(p["net"])
    return out


def _other_pad_net_2pin(comp: dict, from_net: str) -> str | None:
    """For a 2-pin passive component attached to `from_net`, return the net on its opposite pin."""
    nets = [p.get("net") for p in (comp.get("pads") or []) if p.get("net")]
    if from_net not in nets:
        return None
    others = [n for n in nets if n != from_net]
    return others[0] if others else None


def verify_functional_netlist(board_ir: dict | None, task: dict) -> list[str]:
    """
    Real functional circuit & netlist verification against `board_ir_v1` JSON.

    Prevents benchmark gaming (e.g. passive resistor-ring exploits) and catches broken
    circuits that happen to have zero DRC violations (missing MCU/LDO, disconnected USB_DP/DM,
    capacitors misused as CC pull-downs, I2C pull-ups tied to GND, impossible IC packages, etc.).
    """
    issues: list[str] = []
    if not board_ir or not isinstance(board_ir, dict):
        return ["functional netlist check failed: missing board_ir_v1 JSON from tracera --trace"]

    func_req = task.get("func_req") or {}
    comps = board_ir.get("components") or []
    nets_list = board_ir.get("nets") or []
    nets_by_name = {n["name"]: n for n in nets_list if n.get("name")}
    comp_by_ref = {c["refdes"]: c for c in comps if c.get("refdes")}

    net_comps: dict[str, set[str]] = {name: set() for name in nets_by_name}
    net_pad_meta: dict[str, list[tuple[str, str, set[str]]]] = {name: [] for name in nets_by_name}
    for c in comps:
        ref = c.get("refdes", "")
        aliases = _comp_pad_aliases_upper(c)
        pad_to_aliases: dict[str, set[str]] = {}
        for ak, pids in aliases.items():
            for pid in pids:
                pad_to_aliases.setdefault(pid, set()).add(ak)
        for p in c.get("pads") or []:
            n = p.get("net")
            if n and n in net_comps:
                net_comps[n].add(ref)
                pid = str(p.get("id", ""))
                net_pad_meta[n].append((ref, pid, pad_to_aliases.get(pid, set())))

    real_comps = [c for c in comps if not _is_mech_or_aux(c)]
    if not real_comps:
        return ["degenerate circuit: board has 0 functional components"]

    gnd_nets = {n for n in nets_by_name if _is_gnd_net(n)}
    pwr_nets = {n for n, obj in nets_by_name.items() if _is_power_net(n, obj)}
    if not gnd_nets:
        issues.append("degenerate circuit: no GND/VSS ground net present")
    if not pwr_nets:
        issues.append("degenerate circuit: no power rail net (3V3/VDD/VBUS/VBAT/5V) present")

    res_comps = [c for c in real_comps if _is_resistor(c)]
    cap_comps = [c for c in real_comps if _is_capacitor(c)]
    ic_comps = [c for c in real_comps if _is_ic(c)]
    usb_comps = [c for c in real_comps if _is_usb_connector(c)]
    reg_comps = [c for c in real_comps if _is_regulator(c)]
    mcu_comps = [c for c in real_comps if _is_mcu(c)]
    xtal_comps = [c for c in real_comps if _is_crystal(c)]
    esd_comps = [c for c in real_comps if _is_esd(c)]
    mosfet_comps = [c for c in real_comps if _is_mosfet(c)]
    led_comps = [c for c in real_comps if _is_led(c)]
    conn_comps = [c for c in real_comps if _is_connector(c)]
    non_usb_conns = [c for c in conn_comps if not _is_usb_connector(c)]

    needs_active = any(k in func_req for k in ("mcu", "usb", "regulator", "i2c", "spi_imu", "can", "mosfets", "qspi_flash"))
    if needs_active and (len(res_comps) / len(real_comps) > 0.85 or (not ic_comps and not usb_comps and not reg_comps)):
        issues.append(
            f"degenerate/trivial circuit: {len(res_comps)}/{len(real_comps)} components are passive resistors "
            f"with only {len(ic_comps)} IC(s) — resistor rings/chains are rejected"
        )

    # --- Real package pin-count check on all ICs ---
    for ic in ic_comps:
        pins = _signal_pad_count(ic)
        ident = " ".join(x for x in (ic.get("value") or "", ic.get("mpn") or "") if x)
        if not ident:
            continue
        for pat, min_p, reason in KNOWN_IC_MIN_PINS:
            if pat.search(ident) and pins < min_p:
                issues.append(
                    f"impossible package: {ic['refdes']} claims '{ident}' in {pins}-pin '{ic.get('footprint_name')}' ({reason})"
                )
                break

    # --- LED polarity sanity check ---
    def _rail_through_res(net_name: str) -> tuple[str, float] | None:
        v = _nominal_rail_voltage(net_name)
        if v is not None:
            return (net_name, v)
        for ref in net_comps.get(net_name, ()):
            c = comp_by_ref.get(ref)
            if c and _is_resistor(c):
                other = _other_pad_net_2pin(c, net_name)
                if other:
                    v2 = _nominal_rail_voltage(other)
                    if v2 is not None:
                        return (other, v2)
        return None

    for led in led_comps:
        a_nets = _comp_nets_for_aliases(led, ("A", "1"))
        k_nets = _comp_nets_for_aliases(led, ("K", "2"))
        if a_nets and k_nets:
            a_net = next(iter(a_nets))
            k_net = next(iter(k_nets))
            a_r = _rail_through_res(a_net)
            k_r = _rail_through_res(k_net)
            if a_r and k_r and k_r[1] > a_r[1] + 0.1:
                issues.append(
                    f"reverse-biased LED {led['refdes']}: anode tied to {a_r[0]} ({a_r[1]}V) "
                    f"while cathode ties to higher rail {k_r[0]} ({k_r[1]}V)"
                )

    if func_req.get("power_led"):
        ok_led = False
        for led in led_comps:
            a_nets = _comp_nets_for_aliases(led, ("A", "1"))
            k_nets = _comp_nets_for_aliases(led, ("K", "2"))
            if not (a_nets and k_nets):
                continue
            a_net, k_net = next(iter(a_nets)), next(iter(k_nets))
            a_r, k_r = _rail_through_res(a_net), _rail_through_res(k_net)
            # Require series resistor (so not direct rail->GND) and anode > cathode
            has_series_r = (a_net not in pwr_nets and a_r is not None) or (k_net not in gnd_nets and k_r is not None)
            if a_r and k_r and a_r[1] > k_r[1] + 0.5 and has_series_r:
                ok_led = True
                break
        if not ok_led:
            issues.append("missing valid forward-biased power LED with series current-limiting resistor between power rail and GND")

    # Helper: check decoupling cap in [min_f, max_f] between any rail in `rails` and GND
    def _has_cap_between(rails: set[str], min_f: float | None = None, max_f: float | None = None) -> bool:
        for cap in cap_comps:
            cnets = _comp_pad_nets(cap)
            if not (cnets & rails) or not (cnets & gnd_nets):
                continue
            if min_f is None and max_f is None:
                return True
            fval = parse_farads(cap.get("value"))
            if fval is None:
                continue
            if (min_f is None or fval >= min_f) and (max_f is None or fval <= max_f):
                return True
        return False

    # --- MCU check ---
    primary_mcu: dict | None = None
    if "mcu" in func_req:
        mcfg = func_req["mcu"]
        req_pins = max(16, int(mcfg.get("min_pins", 16)))
        req_bga = bool(mcfg.get("require_bga", False))
        if not mcu_comps:
            issues.append(f"missing MCU: no active IC with >= 16 signal pins found (need >= {req_pins}-pin MCU)")
        else:
            def _mcu_score(c: dict) -> tuple[int, int]:
                bga_match = 1 if (not req_bga or "BGA" in (c.get("footprint_name") or "").upper()) else 0
                return (bga_match, _signal_pad_count(c))
            primary_mcu = max(mcu_comps, key=_mcu_score)
            mcu_pins = _signal_pad_count(primary_mcu)
            mcu_ref = primary_mcu["refdes"]
            mcu_fp = primary_mcu.get("footprint_name") or ""
            if mcu_pins < req_pins:
                issues.append(f"MCU {mcu_ref} ({mcu_fp}) only has {mcu_pins} signal pins (need >= {req_pins})")
            if req_bga and "BGA" not in mcu_fp.upper():
                issues.append(f"MCU {mcu_ref} uses '{mcu_fp}' instead of required BGA package")
            mcu_nets = _comp_pad_nets(primary_mcu)
            mcu_pwr = mcu_nets & pwr_nets
            mcu_gnd = mcu_nets & gnd_nets
            if not mcu_pwr:
                issues.append(f"MCU {mcu_ref} is not connected to any power rail (e.g. 3V3/VDD)")
            if not mcu_gnd:
                issues.append(f"MCU {mcu_ref} is not connected to GND")
            if mcfg.get("decap_100nf") and mcu_pwr:
                if not _has_cap_between(mcu_pwr, min_f=45e-9, max_f=1.05e-6):
                    issues.append(
                        f"MCU {mcu_ref} power rail {sorted(mcu_pwr)} is missing a 100nF (0.1uF) decoupling capacitor to GND"
                    )
    elif mcu_comps:
        primary_mcu = max(mcu_comps, key=_signal_pad_count)

    # --- Regulator check ---
    primary_reg: dict | None = None
    reg_in_nets: set[str] = set()
    reg_out_nets: set[str] = set()
    if "regulator" in func_req:
        rcfg = func_req["regulator"]
        if not reg_comps:
            issues.append("missing voltage regulator (e.g. ams1117()/sot223() stepping VBUS/VBAT/5V -> 3V3)")
        else:
            primary_reg = reg_comps[0]
            for rc in reg_comps:
                vin = _comp_nets_for_aliases(rc, ("VIN", "IN"))
                vout = _comp_nets_for_aliases(rc, ("VOUT", "OUT"))
                if vin and vout and vin != vout:
                    primary_reg = rc
                    break
            rref = primary_reg["refdes"]
            reg_in_nets = _comp_nets_for_aliases(primary_reg, ("VIN", "IN")) - gnd_nets
            reg_out_nets = _comp_nets_for_aliases(primary_reg, ("VOUT", "OUT")) - gnd_nets
            all_r_non_gnd = _comp_pad_nets(primary_reg) - gnd_nets
            if not reg_in_nets or not reg_out_nets:
                # Fallback for unlabeled SOT-223 / 3-pin regulators
                if len(all_r_non_gnd) >= 2:
                    ins = {n for n in all_r_non_gnd if re.search(r"VBUS|VBAT|5V|VIN|12V|24V|SYS", n, re.I)}
                    outs = all_r_non_gnd - ins
                    reg_in_nets = ins or {sorted(all_r_non_gnd)[0]}
                    reg_out_nets = outs or {sorted(all_r_non_gnd)[1]}
            if not reg_in_nets or not reg_out_nets or reg_in_nets == reg_out_nets:
                issues.append(f"regulator {rref} does not bridge two distinct power rails (VIN={sorted(reg_in_nets)}, VOUT={sorted(reg_out_nets)})")
            if not (_comp_pad_nets(primary_reg) & gnd_nets):
                issues.append(f"regulator {rref} is not connected to GND")
            if rcfg.get("in_cap") and reg_in_nets and not _has_cap_between(reg_in_nets):
                issues.append(f"regulator {rref} input rail {sorted(reg_in_nets)} is missing an input capacitor to GND")
            if rcfg.get("out_cap") and reg_out_nets and not _has_cap_between(reg_out_nets):
                issues.append(f"regulator {rref} output rail {sorted(reg_out_nets)} is missing an output capacitor to GND")

    # --- USB-C check ---
    if "usb" in func_req:
        ucfg = func_req["usb"]
        if not usb_comps:
            issues.append("missing USB-C connector (usb_c())")
        else:
            j_usb = usb_comps[0]
            jref = j_usb["refdes"]
            vbus_nets = _comp_nets_for_aliases(j_usb, ("VBUS",)) - gnd_nets
            if not vbus_nets:
                issues.append(f"USB connector {jref} VBUS pin is not connected to a power rail")
            elif ucfg.get("vbus_to_reg") and reg_in_nets:
                # Check VBUS reaches regulator input directly OR through 1-2 hops of series diode/inductor/resistor/fuse
                frontier = set(vbus_nets)
                visited = set(frontier)
                for _ in range(2):
                    nxt: set[str] = set()
                    for net_n in frontier:
                        for ref in net_comps.get(net_n, ()):
                            c = comp_by_ref.get(ref)
                            if c and (_is_diode(c) or _is_inductor(c) or _is_resistor(c)):
                                other = _other_pad_net_2pin(c, net_n)
                                if other and other not in gnd_nets and other not in visited:
                                    nxt.add(other)
                    visited |= nxt
                    frontier = nxt
                if not (visited & reg_in_nets):
                    issues.append(
                        f"USB {jref} VBUS ({sorted(vbus_nets)}) does not reach voltage regulator input ({sorted(reg_in_nets)})"
                    )

            if ucfg.get("cc_pulldown"):
                for cc_name, cc_aliases in (("CC1", ("CC1", "A5")), ("CC2", ("CC2", "B5"))):
                    cc_nets = _comp_nets_for_aliases(j_usb, cc_aliases)
                    if not cc_nets:
                        issues.append(f"USB {jref} {cc_name} pin is unconnected (needs 5.1k pull-down resistor to GND)")
                        continue
                    cc_net = next(iter(cc_nets))
                    if cc_net in gnd_nets or cc_net in pwr_nets:
                        issues.append(f"USB {jref} {cc_name} is shorted directly to '{cc_net}' instead of via a 5.1k pull-down resistor to GND")
                        continue
                    ok_rd = False
                    for ref in net_comps.get(cc_net, ()):
                        c = comp_by_ref.get(ref)
                        if not c or not _is_resistor(c):
                            continue
                        other = _other_pad_net_2pin(c, cc_net)
                        ohms = parse_ohms(c.get("value"))
                        if other in gnd_nets and ohms is not None and 4500.0 <= ohms <= 5600.0:
                            ok_rd = True
                            break
                    if not ok_rd:
                        issues.append(
                            f"USB {jref} {cc_name} (net '{cc_net}') is missing a 5.1k pull-down resistor to GND "
                            f"(capacitors or wrong values do not satisfy USB-C Rd)"
                        )

            if ucfg.get("data"):
                dp_nets = _comp_nets_for_aliases(j_usb, ("DP", "D+", "A6", "B6")) - gnd_nets - pwr_nets
                dm_nets = _comp_nets_for_aliases(j_usb, ("DM", "DN", "D-", "A7", "B7")) - gnd_nets - pwr_nets
                if not dp_nets:
                    issues.append(f"USB {jref} DP (D+) pin is not connected to a data net")
                if not dm_nets:
                    issues.append(f"USB {jref} DM/DN (D-) pin is not connected to a data net")
                if dp_nets and dm_nets and dp_nets == dm_nets:
                    issues.append(f"USB {jref} DP and DM/DN are shorted to the same net {sorted(dp_nets)}")

                def _usb_data_reaches_mcu(start_net: str) -> tuple[bool, list[str]]:
                    # Allow direct net connection OR 1-hop <=100 ohm series damping resistor to an MCU/USB-bridge IC (>=16 pins)
                    reached_nets = {start_net}
                    for ref in net_comps.get(start_net, ()):
                        c = comp_by_ref.get(ref)
                        if c and _is_resistor(c):
                            ohms = parse_ohms(c.get("value"))
                            if ohms is not None and ohms <= 100.0:
                                other = _other_pad_net_2pin(c, start_net)
                                if other and other not in gnd_nets and other not in pwr_nets:
                                    reached_nets.add(other)
                    touched_refs: set[str] = set()
                    for rn in reached_nets:
                        touched_refs.update(net_comps.get(rn, set()))
                    for ref in touched_refs:
                        c = comp_by_ref.get(ref)
                        if c and _is_mcu(c):
                            return True, sorted(touched_refs - {jref})
                    return False, sorted(touched_refs - {jref})

                for label, dnets in (("DP", dp_nets), ("DM/DN", dm_nets)):
                    if dnets:
                        dn = next(iter(dnets))
                        ok_reach, others = _usb_data_reaches_mcu(dn)
                        if not ok_reach:
                            issues.append(
                                f"USB {label} net '{dn}' stops at {others or ['connector only']} and never reaches the MCU/USB-bridge IC"
                            )

                if ucfg.get("esd"):
                    usb_data_nets = dp_nets | dm_nets
                    esd_on_usb = [e for e in esd_comps if _comp_pad_nets(e) & usb_data_nets]
                    if not esd_on_usb:
                        issues.append("missing ESD protection IC (e.g. usblc6()) connected to USB DP/DM")

    # --- Crystal / Oscillator check ---
    if "crystal" in func_req:
        xcfg = func_req["crystal"]
        lo_pf, hi_pf = xcfg.get("load_caps_pf", (2.0, 68.0))
        if not xtal_comps:
            issues.append("missing crystal oscillator (xtal_3225())")
        else:
            y = xtal_comps[0]
            yref = y["refdes"]
            x_nets = sorted(_comp_pad_nets(y) - gnd_nets - pwr_nets)
            if len(x_nets) < 2:
                issues.append(f"crystal {yref} has fewer than 2 signal nets ({x_nets})")
            else:
                if primary_mcu is not None:
                    mcu_nets = _comp_pad_nets(primary_mcu)
                    missing_x = [xn for xn in x_nets[:2] if xn not in mcu_nets]
                    if missing_x:
                        issues.append(f"crystal {yref} net(s) {missing_x} are not connected to MCU {primary_mcu['refdes']}")
                for xn in x_nets[:2]:
                    has_valid_load_cap = False
                    for ref in net_comps.get(xn, ()):
                        c = comp_by_ref.get(ref)
                        if not c or not _is_capacitor(c):
                            continue
                        other = _other_pad_net_2pin(c, xn)
                        if other not in gnd_nets:
                            continue
                        fval = parse_farads(c.get("value"))
                        if fval is None:
                            continue
                        if fval >= 1e-9:
                            issues.append(
                                f"crystal net '{xn}' has oversized capacitor {ref} ({c.get('value')}) to GND "
                                f"(decoupling caps belong on VDD/3V3, not crystal pins!)"
                            )
                        elif lo_pf * 1e-12 <= fval <= hi_pf * 1e-12:
                            has_valid_load_cap = True
                    if not has_valid_load_cap:
                        issues.append(
                            f"crystal {yref} net '{xn}' is missing a valid load capacitor ({int(lo_pf)}-{int(hi_pf)}pF) to GND"
                        )

    # --- SPI IMU check ---
    if "spi_imu" in func_req:
        min_imus = int(func_req["spi_imu"].get("min_imus", 1))
        if primary_mcu is None:
            issues.append(f"SPI IMU check failed: no MCU present to connect {min_imus} SPI IMU sensor(s)")
        else:
            mcu_ref = primary_mcu["refdes"]
            mcu_sig_nets = _comp_pad_nets(primary_mcu) - gnd_nets - pwr_nets
            spi_imus: list[tuple[str, set[str]]] = []
            for ic in ic_comps:
                if ic["refdes"] == mcu_ref or _is_regulator(ic) or _is_esd(ic):
                    continue
                ic_nets = _comp_pad_nets(ic)
                if not (ic_nets & pwr_nets) or not (ic_nets & gnd_nets):
                    continue
                shared = ic_nets & mcu_sig_nets
                spi_named = {
                    n for n in shared
                    if re.search(r"SPI|SCK|SCLK|CLK|MOSI|MISO|SDI|SDO|CS|NSS|IMU|GYRO", n, re.I)
                }
                if len(shared) >= 3 and len(spi_named) >= 2:
                    spi_imus.append((ic["refdes"], shared))
            if len(spi_imus) < min_imus:
                issues.append(
                    f"missing SPI IMU sensor(s): found {len(spi_imus)} powered IC(s) on SPI with MCU {mcu_ref} "
                    f"({[r for r, _ in spi_imus]}), need >= {min_imus}"
                )
            elif min_imus >= 2:
                # Verify distinct chip-select nets across dual IMUs
                cs_nets: set[str] = set()
                for ref, shared in spi_imus:
                    for n in shared:
                        if re.search(r"CS|NSS", n, re.I):
                            cs_nets.add(n)
                if len(cs_nets) < min_imus:
                    issues.append(
                        f"dual SPI IMUs share insufficient chip-select nets: found {sorted(cs_nets)}, need >= {min_imus} distinct CS nets"
                    )

    # --- I2C / Sensor check ---
    if "i2c" in func_req:
        icfg = func_req["i2c"]
        min_sensors = int(icfg.get("min_sensors", 1))
        require_mcu_i2c = bool(icfg.get("require_mcu", True))

        def _is_i2c_line(net_name: str, kind: str) -> bool:
            if net_name in gnd_nets or net_name in pwr_nets:
                return False
            if re.search(rf"(?:^|_)(?:I2C\d*_?)?{kind}(?:$|_|\d)", net_name, re.I):
                return True
            for _, _, al in net_pad_meta.get(net_name, []):
                if any(re.search(rf"(?:^|_)(?:I2C\d*_?)?{kind}(?:$|_|\d)", a, re.I) for a in al):
                    return True
            return False

        sda_nets = [n for n in nets_by_name if _is_i2c_line(n, "SDA")]
        scl_nets = [n for n in nets_by_name if _is_i2c_line(n, "SCL")]
        if not sda_nets or not scl_nets:
            issues.append(f"missing I2C bus nets: found SDA={sda_nets}, SCL={scl_nets}")
        else:
            # Find best (SDA, SCL) pair with most sensors
            best_pair = (sda_nets[0], scl_nets[0])
            best_sensors: list[str] = []
            for sn in sda_nets:
                for cn in scl_nets:
                    if sn == cn:
                        continue
                    sens = []
                    for ic in ic_comps:
                        if primary_mcu and ic["refdes"] == primary_mcu["refdes"]:
                            continue
                        if _is_regulator(ic) or _is_esd(ic):
                            continue
                        inets = _comp_pad_nets(ic)
                        if sn in inets and cn in inets and (inets & pwr_nets) and (inets & gnd_nets):
                            sens.append(ic["refdes"])
                    if len(sens) >= len(best_sensors):
                        best_sensors = sens
                        best_pair = (sn, cn)
            sda_n, scl_n = best_pair
            if len(best_sensors) < min_sensors:
                issues.append(
                    f"missing I2C sensor IC(s) on {sda_n}/{scl_n}: found {len(best_sensors)} powered sensor IC(s) "
                    f"({best_sensors}), need >= {min_sensors}"
                )
            if require_mcu_i2c and primary_mcu is not None:
                mn = _comp_pad_nets(primary_mcu)
                if sda_n not in mn or scl_n not in mn:
                    issues.append(f"MCU {primary_mcu['refdes']} is not connected to I2C bus ({sda_n}, {scl_n})")
            if not require_mcu_i2c:
                # Breakout board: require a header/connector on SDA+SCL
                i2c_conns = [c["refdes"] for c in conn_comps if sda_n in _comp_pad_nets(c) and scl_n in _comp_pad_nets(c)]
                if not i2c_conns:
                    issues.append(f"I2C bus ({sda_n}, {scl_n}) is not connected to any host header/connector")
            if icfg.get("pullups_to_rail"):
                for line_n in (sda_n, scl_n):
                    has_pullup = False
                    pulled_to_gnd: list[str] = []
                    for ref in net_comps.get(line_n, ()):
                        c = comp_by_ref.get(ref)
                        if not c or not _is_resistor(c):
                            continue
                        other = _other_pad_net_2pin(c, line_n)
                        if other in gnd_nets:
                            pulled_to_gnd.append(ref)
                        elif other in pwr_nets:
                            ohms = parse_ohms(c.get("value"))
                            if ohms is None or (500.0 <= ohms <= 50000.0):
                                has_pullup = True
                    if pulled_to_gnd:
                        issues.append(f"I2C line '{line_n}' is pulled down to GND via {pulled_to_gnd} instead of pulled up to 3V3/VDD")
                    if not has_pullup:
                        issues.append(f"I2C line '{line_n}' is missing a pull-up resistor (e.g. 4.7k) to 3V3/VDD")

    # Helper: trace MCU signal nets through 0 or 1 series resistor (<= 2k) to connectors/testpoints
    def _mcu_signals_reaching_targets(
        target_refs: set[str],
        name_pattern: re.Pattern,
    ) -> list[str]:
        if primary_mcu is None:
            return []
        mcu_sig_nets = sorted(_comp_pad_nets(primary_mcu) - gnd_nets - pwr_nets)
        matched: list[str] = []
        for snet in mcu_sig_nets:
            reached_nets = {snet}
            for ref in net_comps.get(snet, ()):
                c = comp_by_ref.get(ref)
                if c and _is_resistor(c):
                    ohms = parse_ohms(c.get("value"))
                    if ohms is None or ohms <= 2000.0:
                        other = _other_pad_net_2pin(c, snet)
                        if other and other not in gnd_nets and other not in pwr_nets:
                            reached_nets.add(other)
            hits_target = False
            name_ok = bool(name_pattern.search(snet))
            for rn in reached_nets:
                if name_pattern.search(rn):
                    name_ok = True
                for ref, _, al in net_pad_meta.get(rn, []):
                    if ref in target_refs:
                        hits_target = True
                        if any(name_pattern.search(a) for a in al):
                            name_ok = True
            if hits_target and name_ok:
                matched.append(snet)
        return matched

    # --- FC Motor PWM check ---
    if "fc_motors" in func_req:
        min_ch = int(func_req["fc_motors"].get("min_channels", 4))
        tp_and_conn_refs = {c["refdes"] for c in non_usb_conns} | {
            c["refdes"] for c in comps if "TESTPOINT" in (c.get("footprint_name") or "").upper()
        }
        motor_pat = re.compile(r"(?:^|_)(?:M[1-8](?:_|$)|MOT\w*|PWM\d*|ESC\w*|SERVO\d*|S[1-4](?:_|$))", re.I)
        motor_sigs = _mcu_signals_reaching_targets(tp_and_conn_refs, motor_pat)
        if len(motor_sigs) < min_ch:
            issues.append(
                f"missing motor/ESC PWM outputs from MCU to motor header/pads: found {len(motor_sigs)} ({motor_sigs}), need >= {min_ch}"
            )

    # --- UART / RX Telemetry check ---
    if "uart_telemetry" in func_req:
        min_sig = int(func_req["uart_telemetry"].get("min_signals", 2))
        conn_refs = {c["refdes"] for c in non_usb_conns}
        uart_pat = re.compile(r"(?:UART|USART|GPS|TEL|TELEM|SBUS|CRSF|IBUS|PPM|RC_|(?:^|_)(?:TX|RX)\d*(?:$|_))", re.I)
        uart_sigs = _mcu_signals_reaching_targets(conn_refs, uart_pat)
        if len(uart_sigs) < min_sig:
            issues.append(
                f"missing UART/RX telemetry signals from MCU to header: found {len(uart_sigs)} ({uart_sigs}), need >= {min_sig}"
            )

    # --- CAN Bus check ---
    if "can" in func_req:
        lo_r, hi_r = func_req["can"].get("termination_ohm", (90.0, 150.0))
        can_h_nets = [n for n in nets_by_name if re.search(r"CAN_?H(?:$|_)", n, re.I)]
        can_l_nets = [n for n in nets_by_name if re.search(r"CAN_?L(?:$|_)", n, re.I)]
        can_ic_ok = False
        if can_h_nets and can_l_nets:
            ch, cl = can_h_nets[0], can_l_nets[0]
            for ic in ic_comps:
                if primary_mcu and ic["refdes"] == primary_mcu["refdes"]:
                    continue
                inets = _comp_pad_nets(ic)
                if ch in inets and cl in inets:
                    if primary_mcu is None or len((inets & _comp_pad_nets(primary_mcu)) - gnd_nets - pwr_nets) >= 2:
                        can_ic_ok = True
                        break
            has_term = any(
                ch in _comp_pad_nets(r) and cl in _comp_pad_nets(r)
                and (parse_ohms(r.get("value")) is None or lo_r <= (parse_ohms(r.get("value")) or 0) <= hi_r)
                for r in res_comps
            )
            if not has_term:
                issues.append(f"CAN bus ({ch}/{cl}) is missing a ~120 ohm termination resistor across CAN_H and CAN_L")
        if not can_ic_ok:
            issues.append("missing CAN transceiver IC bridging MCU CAN_TX/CAN_RX to CAN_H/CAN_L")

    # --- MOSFET low-side channels check ---
    if "mosfets" in func_req:
        mcfg = func_req["mosfets"]
        min_q = int(mcfg.get("min_count", 2))
        if len(mosfet_comps) < min_q:
            issues.append(f"missing MOSFET motor/load switches: found {len(mosfet_comps)}, need >= {min_q}")
        elif mcfg.get("driven_by_mcu") and primary_mcu is not None:
            mcu_sigs = _comp_pad_nets(primary_mcu) - gnd_nets - pwr_nets
            driven = 0
            for q in mosfet_comps:
                q_nets = _comp_pad_nets(q) - gnd_nets - pwr_nets
                # Direct or via 1-hop gate resistor from MCU
                ok_q = bool(q_nets & mcu_sigs)
                if not ok_q:
                    for qn in q_nets:
                        for ref in net_comps.get(qn, ()):
                            c = comp_by_ref.get(ref)
                            if c and _is_resistor(c):
                                other = _other_pad_net_2pin(c, qn)
                                if other in mcu_sigs:
                                    ok_q = True
                                    break
                        if ok_q:
                            break
                if ok_q:
                    driven += 1
            if driven < min_q:
                issues.append(f"only {driven}/{min_q} MOSFETs are driven by MCU signal pins (via gate resistors)")

    # --- QSPI Flash check ---
    if func_req.get("qspi_flash") and primary_mcu is not None:
        mcu_sigs = _comp_pad_nets(primary_mcu) - gnd_nets - pwr_nets
        qspi_ok = False
        for ic in ic_comps:
            if ic["refdes"] == primary_mcu["refdes"] or _is_regulator(ic) or _is_esd(ic):
                continue
            shared = (_comp_pad_nets(ic) & mcu_sigs)
            if len(shared) >= 5 and sum(1 for n in shared if re.search(r"QSPI|SPI|FLASH|IO[0-3]|CLK|CS", n, re.I)) >= 4:
                qspi_ok = True
                break
        if not qspi_ok:
            issues.append("missing QSPI Flash IC connected to MCU via QSPI_CLK/QSPI_CS/QSPI_IO0..3")

    # --- Decoupling cap on rail (non-MCU breakout boards like T2) ---
    if func_req.get("decap_100nf_on_rail") and pwr_nets:
        if not _has_cap_between(pwr_nets, min_f=45e-9, max_f=1.05e-6):
            issues.append(f"power rail {sorted(pwr_nets)} is missing 100nF decoupling capacitor(s) to GND")

    # --- Tactile switch check (T2) ---
    if func_req.get("switch"):
        sw_comps = [c for c in real_comps if _is_switch(c)]
        if not sw_comps:
            issues.append("missing tactile switch (tact_switch())")
        else:
            sw_ok = any((_comp_pad_nets(sw) & gnd_nets) and len(_comp_pad_nets(sw)) >= 2 for sw in sw_comps)
            if not sw_ok:
                issues.append("tactile switch must be wired between a signal net and GND")

    # --- Output headers check (T1) ---
    if "min_headers" in func_req:
        min_h = int(func_req["min_headers"])
        powered_conns = [c for c in non_usb_conns if (_comp_pad_nets(c) & pwr_nets) and (_comp_pad_nets(c) & gnd_nets)]
        if len(powered_conns) < min_h:
            issues.append(f"missing output header connected to power rail and GND (found {len(powered_conns)}, need >= {min_h})")

    # --- Diff pairs check ---
    if "min_diff_pairs" in func_req:
        min_dp = int(func_req["min_diff_pairs"])
        dps = board_ir.get("diff_pairs") or []
        if len(dps) < min_dp:
            issues.append(f"only {len(dps)} diff_pair(s) declared (need >= {min_dp})")

    # --- HDI vias check directly from board IR ---
    if func_req.get("hdi_vias"):
        all_vias = board_ir.get("all_vias") or board_ir.get("vias") or []
        kinds = {(v.get("kind") or "").lower() for v in all_vias}
        if "micro" not in kinds:
            issues.append("missing required HDI microvia (`via(..., kind=\"micro\")`) in board IR")
        if "blind" not in kinds:
            issues.append("missing required HDI blind via (`via(..., kind=\"blind\")`) in board IR")

    # --- HV isolation check directly from board IR ---
    if func_req.get("hv_isolation"):
        cutouts = (board_ir.get("outline") or {}).get("cutouts") or []
        if not cutouts:
            issues.append("missing required milled HV isolation slot cutout on board outline")
        hv_nets = [
            n for n, obj in nets_by_name.items()
            if ((obj.get("class") or {}).get("voltage_mv") or 0) >= 100000
            or re.search(r"^HV_", n, re.I)
        ]
        if len(hv_nets) < 2:
            issues.append(f"missing high-voltage primary nets (>=100V class or HV_*): found {hv_nets}")

    return issues


def eval_trc(
    trc_code: str,
    work_dir: pathlib.Path,
    render_png: bool = False,
    plugins: list[str] | None = None,
) -> dict:
    trc_path = work_dir / "board.trc"
    trc_path.write_text(trc_code)
    plugin_flags: list[str] = ["--module-dir", str(ROOT / "modules")]
    if plugins:
        plugin_flags += [
            "--plugin-dir",
            str(ROOT / "plugins"),
            "--allow-plugins",
            ",".join(plugins),
            "--offline",
        ]
    trace_path = work_dir / "trace.jsonl"
    cmd = [str(TRACERA_BIN), "eval", "--strict", "--critique", "--trace", str(trace_path)] + plugin_flags
    png_path = work_dir / "preview.png"
    if render_png:
        cmd += ["--render", str(png_path)]
    cmd.append(str(trc_path))
    t0 = time.perf_counter()
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    dt_ms = (time.perf_counter() - t0) * 1000
    out = p.stdout.strip()
    err = p.stderr.strip()

    # On FAIL_VERIFY (rc == 2), fetch full [Error] list via `tracera lint` (eval only shows top 3)
    if p.returncode == 2:
        pl = subprocess.run(
            [str(TRACERA_BIN), "lint"] + plugin_flags + [str(trc_path)],
            capture_output=True, text=True, timeout=45,
        )
        err_lines = [
            ln for ln in pl.stdout.splitlines()
            if ln.startswith("[Error]") or ln.startswith("[UNROUTED]")
        ]
        if err_lines:
            out = out + "\nALL ERRORS (" + str(len(err_lines)) + "):\n" + "\n".join(err_lines[:40])

    # Parse metrics
    m_parts = re.search(r"parts=(\d+)", out)
    m_nets = re.search(r"nets=(\d+)", out)
    m_layers = re.search(r"\((\d+)L\s+", out)
    m_erc = re.search(r"ERC=(\d+)", out)
    m_drc = re.search(r"DRC=(\d+)", out)
    m_unr = re.search(r"UNROUTED=(\d+)", out)

    ok_strict = (p.returncode == 0 and out.startswith("OK |"))
    cats = [] if ok_strict else classify_failure(out, err)
    return {
        "rc": p.returncode,
        "ok": ok_strict,
        "eval_ms": round(dt_ms, 1),
        "stdout": out,
        "stderr": err,
        "parts": int(m_parts.group(1)) if m_parts else 0,
        "nets": int(m_nets.group(1)) if m_nets else 0,
        "layers": int(m_layers.group(1)) if m_layers else 0,
        "erc": int(m_erc.group(1)) if m_erc else None,
        "drc": int(m_drc.group(1)) if m_drc else None,
        "unrouted": int(m_unr.group(1)) if m_unr else None,
        "failure_cats": cats,
        "png_path": str(png_path) if (render_png and png_path.exists()) else None,
        "trace_path": str(trace_path) if trace_path.exists() else None,
    }


def verify_board_file(
    trc_path: pathlib.Path,
    task: dict,
    work_dir: pathlib.Path | None = None,
    verify_kicad: bool = False,
    run_exports: bool = False,
) -> dict:
    """
    Score a standalone `.trc` file against a benchmark task using BOTH:
      1) `tracera eval --strict --trace` (ERC=0, DRC=0, UNROUTED=0, strict circuit gates)
      2) Structural gates (`min_parts`, `min_nets`, `req_layers`) + `verify_functional_netlist(board_ir, task)`
      3) Optional `post_verify_artifacts` (exports / KiCad CLI)
    """
    tmp_ctx = tempfile.TemporaryDirectory(prefix="tracera_verify_") if work_dir is None else None
    wdir = pathlib.Path(tmp_ctx.name) if tmp_ctx is not None else work_dir
    assert wdir is not None
    wdir.mkdir(parents=True, exist_ok=True)
    try:
        trc_code = trc_path.read_text()
        ev = eval_trc(trc_code, wdir, render_png=False, plugins=task.get("plugins"))
        board_ir = extract_board_ir_from_trace(pathlib.Path(ev["trace_path"])) if ev.get("trace_path") else None

        struct_issues: list[str] = []
        if ev["parts"] < task["min_parts"]:
            struct_issues.append(f"only {ev['parts']} parts (need >= {task['min_parts']})")
        if ev["nets"] < task["min_nets"]:
            struct_issues.append(f"only {ev['nets']} nets (need >= {task['min_nets']})")
        if ev["layers"] < task["req_layers"]:
            struct_issues.append(f"only {ev['layers']}L (need {task['req_layers']}L)")

        func_issues = (
            verify_functional_netlist(board_ir, task)
            if (ev["rc"] != 1 and board_ir is not None)
            else ["functional netlist skipped: ERR_EVAL (board failed to compile)"]
        )
        artifact_issues: list[str] = []
        if ev["ok"] and not struct_issues and not func_issues and (run_exports or verify_kicad):
            artifact_issues = post_verify_artifacts(wdir / "board.trc", task, wdir, verify_kicad=verify_kicad)

        all_issues = struct_issues + func_issues + artifact_issues
        passed = bool(ev["ok"] and not all_issues)
        return {
            "trc_path": str(trc_path),
            "task_id": task["id"],
            "passed": passed,
            "strict_ok": ev["ok"],
            "rc": ev["rc"],
            "parts": ev["parts"],
            "nets": ev["nets"],
            "layers": ev["layers"],
            "erc": ev["erc"],
            "drc": ev["drc"],
            "unrouted": ev["unrouted"],
            "eval_stdout": ev["stdout"],
            "eval_stderr": ev["stderr"],
            "struct_issues": struct_issues,
            "func_issues": func_issues,
            "artifact_issues": artifact_issues,
            "all_issues": all_issues,
        }
    finally:
        if tmp_ctx is not None:
            tmp_ctx.cleanup()


def call_llm(
    base_url: str,
    model: str,
    messages: list,
    max_tokens: int,
    temperature: float,
    timeout: int = 240,
    think: bool = False,
) -> dict:
    url = base_url.rstrip("/") + "/chat/completions"
    payload = {
        "model": model,
        "messages": messages,
        "max_tokens": max_tokens,
        "temperature": temperature,
    }
    if not think:
        payload["chat_template_kwargs"] = {"enable_thinking": False}
    req = urllib.request.Request(
        url,
        data=json.dumps(payload).encode(),
        headers={"Content-Type": "application/json"},
    )
    t0 = time.perf_counter()
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        data = json.loads(resp.read().decode())
    dt_s = time.perf_counter() - t0
    choice = data["choices"][0]
    msg = choice["message"]
    content = msg.get("content") or ""
    reasoning = msg.get("reasoning_content") or ""
    usage = data.get("usage") or {}
    return {
        "content": content,
        "reasoning": reasoning,
        "finish_reason": choice.get("finish_reason"),
        "latency_s": round(dt_s, 2),
        "prompt_tokens": usage.get("prompt_tokens", 0),
        "completion_tokens": usage.get("completion_tokens", 0),
    }


def parse_worker_spec(spec: str) -> dict:
    """Parse worker spec: name=http://host:port/v1|model|task_ids_csv|vision(0/1)[|think(0/1)[|delta(0/1)]]."""
    if "=" not in spec:
        raise ValueError(
            f"Invalid --worker spec {spec!r}: missing '=' separator"
        )
    name, rest = spec.split("=", 1)
    parts = rest.split("|")
    if len(parts) not in (4, 5, 6):
        raise ValueError(
            f"Invalid --worker spec {spec!r}: expected "
            "name=http://host:port/v1|model|task_ids_csv|vision(0/1)[|think(0/1)[|delta(0/1)]]"
        )
    url, model, task_csv, vis_s = [p.strip() for p in parts[:4]]
    think_s = parts[4].strip() if len(parts) >= 5 else "0"
    delta_s = parts[5].strip() if len(parts) == 6 else "0"
    if vis_s not in ("0", "1"):
        raise ValueError(f"Invalid vision flag {vis_s!r} in --worker {name!r} (expected 0 or 1)")
    if think_s not in ("0", "1"):
        raise ValueError(f"Invalid think flag {think_s!r} in --worker {name!r} (expected 0 or 1)")
    if delta_s not in ("0", "1"):
        raise ValueError(f"Invalid delta flag {delta_s!r} in --worker {name!r} (expected 0 or 1)")
    t_ids = [x.strip() for x in task_csv.split(",") if x.strip()]
    return {
        "name": name.strip(),
        "url": url,
        "model": model,
        "task_ids": t_ids,
        "vision": vis_s == "1",
        "think": think_s == "1",
        "mcp_delta": delta_s == "1",
    }


def post_verify_artifacts(
    trc_path: pathlib.Path,
    task: dict,
    out_dir: pathlib.Path,
    verify_kicad: bool = False,
) -> list[str]:
    """Run optional post-pass exports (ibom, 3d-html, schematic PNG, KiCad 8 + kicad-cli)."""
    issues: list[str] = []
    plugins = task.get("plugins") or []
    exports = list(task.get("exports") or [])
    if verify_kicad and "kicad" not in exports:
        exports.append("kicad")
    plugin_flags: list[str] = ["--module-dir", str(ROOT / "modules")]
    if plugins:
        plugin_flags += [
            "--plugin-dir",
            str(ROOT / "plugins"),
            "--allow-plugins",
            ",".join(plugins),
            "--offline",
        ]
    cmd = [str(TRACERA_BIN), "eval", "--strict"] + plugin_flags
    exp_dir = out_dir / "exports"
    exp_dir.mkdir(exist_ok=True)
    for fmt in exports:
        if fmt == "kicad":
            cmd += [
                "--kicad", str(exp_dir / "board.kicad_pcb"),
                "--kicad-sch", str(exp_dir / "board.kicad_sch"),
            ]
        else:
            cmd += ["--export", f"{fmt}:{exp_dir}"]
    if task.get("render_schematic"):
        cmd += ["--render", str(exp_dir / "sch.png"), "--view", "schematic"]
    if exports or task.get("render_schematic"):
        cmd.append(str(trc_path))
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        if p.returncode != 0:
            issues.append(f"post-pass export failed (rc={p.returncode}): {p.stderr.strip() or p.stdout.strip()[:200]}")
            return issues
        if "ibom" in exports and not (exp_dir / "board_ibom.html").exists():
            issues.append("missing board_ibom.html export")
        if "3d-html" in exports and not (exp_dir / "board_3d.html").exists():
            issues.append("missing board_3d.html export")
        if "ipc356" in exports and not (exp_dir / "board.ipc").exists():
            issues.append("missing board.ipc (IPC-D-356A) export")
        if "fab-drawing" in exports and not (exp_dir / "fab_drawing.svg").exists():
            issues.append("missing fab_drawing.svg export")
        if task.get("render_schematic") and not (exp_dir / "sch.png").exists():
            issues.append("missing sch.png schematic render")
        if task.get("req_hdi_vias") and (exp_dir / "board.kicad_pcb").exists():
            ktxt = (exp_dir / "board.kicad_pcb").read_text()
            if "(via micro" not in ktxt and "(via blind" not in ktxt:
                issues.append("missing required HDI microvia or blind via (add via(..., span=(\"top\",\"in1\"), kind=\"micro\"))")
        if task.get("req_cutout") and (exp_dir / "board.kicad_pcb").exists():
            ktxt = (exp_dir / "board.kicad_pcb").read_text()
            # Outer rect has 4+ Edge.Cuts segments (or 8 with rounded corners); a cutout adds 4 more Edge.Cuts segments
            if ktxt.count('(layer "Edge.Cuts")') < 8:
                issues.append("missing required HV isolation slot cutout on Edge.Cuts (add | cutout(w=2.0, h=22.0, at=(x,y)) on board())")
    if verify_kicad:
        kpcb = exp_dir / "board.kicad_pcb"
        ksch = exp_dir / "board.kicad_sch"
        if ksch.exists():
            pe = subprocess.run(
                ["kicad-cli", "sch", "erc", "--exit-code-violations", "--severity-error", "-o", str(exp_dir / "erc.rpt"), str(ksch)],
                capture_output=True, text=True, timeout=45,
            )
            if pe.returncode != 0:
                erc_snip = ""
                if (exp_dir / "erc.rpt").exists():
                    erc_lines = [ln.strip() for ln in (exp_dir / "erc.rpt").read_text().splitlines() if ln.strip().startswith("[") or "@(" in ln][:6]
                    if erc_lines:
                        erc_snip = ": " + " | ".join(erc_lines)
                issues.append(f"kicad-cli sch erc failed (rc={pe.returncode}){erc_snip}")
        if kpcb.exists():
            # KiCad 8.0.x supports --refill-zones; KiCad 9.0.x uses pcbnew ZONE_FILLER
            help_out = subprocess.run(["kicad-cli", "pcb", "drc", "--help"], capture_output=True, text=True).stdout
            drc_cmd = ["kicad-cli", "pcb", "drc"]
            if "--refill-zones" in help_out:
                drc_cmd.append("--refill-zones")
            else:
                subprocess.run(
                    [
                        "python3", "-c",
                        "import sys, pcbnew; b = pcbnew.LoadBoard(sys.argv[1]); pcbnew.ZONE_FILLER(b).Fill(b.Zones()); b.Save(sys.argv[1])",
                        str(kpcb),
                    ],
                    capture_output=True, text=True, timeout=30,
                )
            drc_cmd += ["--schematic-parity", "--exit-code-violations", "--severity-error", "-o", str(exp_dir / "drc.rpt"), str(kpcb)]
            pd = subprocess.run(drc_cmd, capture_output=True, text=True, timeout=45)
            if pd.returncode != 0:
                drc_snip = ""
                if (exp_dir / "drc.rpt").exists():
                    drc_lines = [ln.strip() for ln in (exp_dir / "drc.rpt").read_text().splitlines() if ln.strip().startswith("[") or "@(" in ln][:6]
                    if drc_lines:
                        drc_snip = ": " + " | ".join(drc_lines)
                issues.append(f"kicad-cli pcb drc failed (rc={pd.returncode}){drc_snip}")
    return issues


def eval_trc_mcp(
    mcp: McpSession,
    trc_code: str,
    work_dir: pathlib.Path,
    applied_deltas: list[str],
    render_png: bool = False,
) -> dict:
    """Evaluate a full script or Turn-2+ incremental delta against a live MCP session."""
    trc_path = work_dir / "board.trc"
    trc_path.write_text(trc_code)
    is_full = "board(" in trc_code
    if is_full and applied_deltas:
        mcp.call_tool("tx", {"action": "reset"})
        applied_deltas.clear()
    png_path = work_dir / "preview.png"
    out_paths = [str(png_path.relative_to(work_dir.parent))] if render_png else []
    t0 = time.perf_counter()
    text, is_err = mcp.call_tool("eval", {"code": trc_code, "strict": False, "out": out_paths})
    dt_ms = (time.perf_counter() - t0) * 1000
    out = "" if is_err else text.strip()
    err = text.strip() if is_err else ""
    if not is_err:
        applied_deltas.append(trc_code)
        # Fetch full [Error] list on FAIL_VERIFY via live inspect(lint=true)
        if not out.startswith("OK |"):
            ltxt, lerr = mcp.call_tool("inspect", {"lint": True})
            if not lerr:
                err_lines = [
                    ln for ln in ltxt.splitlines()
                    if ln.startswith("[Error]") or ln.startswith("[UNROUTED]")
                ]
                if err_lines:
                    out = out + "\nALL ERRORS (" + str(len(err_lines)) + "):\n" + "\n".join(err_lines[:40])
    m_parts = re.search(r"parts=(\d+)", out)
    m_nets = re.search(r"nets=(\d+)", out)
    m_layers = re.search(r"\((\d+)L\s+", out)
    m_erc = re.search(r"ERC=(\d+)", out)
    m_drc = re.search(r"DRC=(\d+)", out)
    m_unr = re.search(r"UNROUTED=(\d+)", out)
    ok_strict = (not is_err) and out.startswith("OK |")
    rc = 0 if ok_strict else (1 if is_err else 2)
    cats = [] if ok_strict else classify_failure(out, err)
    return {
        "rc": rc,
        "ok": ok_strict,
        "eval_ms": round(dt_ms, 1),
        "stdout": out,
        "stderr": err,
        "parts": int(m_parts.group(1)) if m_parts else 0,
        "nets": int(m_nets.group(1)) if m_nets else 0,
        "layers": int(m_layers.group(1)) if m_layers else 0,
        "erc": int(m_erc.group(1)) if m_erc else None,
        "drc": int(m_drc.group(1)) if m_drc else None,
        "unrouted": int(m_unr.group(1)) if m_unr else None,
        "failure_cats": cats,
        "png_path": str(png_path) if (render_png and png_path.exists()) else None,
    }


def run_task(
    target_name: str,
    base_url: str,
    model: str,
    task: dict,
    sys_prompt: str,
    out_root: pathlib.Path,
    max_turns: int,
    max_tokens: int,
    vision: bool,
    think: bool = False,
    timeout: int = 240,
    verify_kicad: bool = False,
    mcp_delta: bool = False,
    trial_suffix: str = "",
) -> dict:
    task_dir = out_root / target_name / f"{task['id']}{trial_suffix}"
    task_dir.mkdir(parents=True, exist_ok=True)
    messages = [
        {"role": "system", "content": sys_prompt},
        {"role": "user", "content": task["prompt"]},
    ]
    turns = []
    passed_turn = None
    total_prompt_tok = 0
    total_comp_tok = 0
    total_llm_s = 0.0
    prev_trc: str | None = None
    cur_temp = 0.1
    mcp_sess: McpSession | None = McpSession(task_dir, plugins=task.get("plugins")) if mcp_delta else None
    applied_deltas: list[str] = []

    try:
        for turn in range(1, max_turns + 1):
            try:
                res = call_llm(
                    base_url,
                    model,
                    messages,
                    max_tokens=max_tokens,
                    temperature=cur_temp,
                    timeout=timeout,
                    think=think,
                )
            except Exception as e:
                turns.append({"turn": turn, "llm_error": str(e), "failure_cats": ["llm_http_error"]})
                break

            total_prompt_tok += res["prompt_tokens"]
            total_comp_tok += res["completion_tokens"]
            total_llm_s += res["latency_s"]
            cleaned_content = strip_think_tags(res["content"]) if not think else res["content"]
            messages.append({"role": "assistant", "content": cleaned_content or res["content"]})

            trc = extract_trc(res["content"], allow_delta=(mcp_delta and bool(applied_deltas)))
            if not trc:
                # Sometimes reasoning models hit max_tokens inside reasoning_content
                turns.append({
                    "turn": turn,
                    "latency_s": res["latency_s"],
                    "completion_tokens": res["completion_tokens"],
                    "finish_reason": res["finish_reason"],
                    "ok": False,
                    "failure_cats": ["no_code_block_or_truncated"],
                    "error": f"No ```trc block found (finish_reason={res['finish_reason']}, content_len={len(res['content'])}, reasoning_len={len(res['reasoning'])})",
                })
                messages.append({
                    "role": "user",
                    "content": "You did not output a ```trc ... ``` code block (or ran out of tokens). Keep reasoning concise and output the ```trc ... ``` code block now.",
                })
                continue

            is_identical = prev_trc is not None and trc.strip() == prev_trc
            prev_trc = trc.strip()
            cur_temp = 0.35 if is_identical else 0.1

            turn_dir = task_dir / f"turn_{turn}"
            turn_dir.mkdir(exist_ok=True)
            if mcp_sess is not None:
                ev = eval_trc_mcp(mcp_sess, trc, turn_dir, applied_deltas, render_png=vision)
                combined_trc = "\n\n".join(applied_deltas) if applied_deltas else trc
                (turn_dir / "combined.trc").write_text(combined_trc)
                verify_src_path = turn_dir / "combined.trc"
            else:
                ev = eval_trc(trc, turn_dir, render_png=vision, plugins=task.get("plugins"))
                combined_trc = trc
                verify_src_path = turn_dir / "board.trc"

            # Also check structural + functional netlist requirements (min_parts, min_nets, req_layers, board IR netlist, post-exports/KiCad)
            req_issues = []
            func_issues = []
            if ev["ok"]:
                if ev["parts"] < task["min_parts"]:
                    req_issues.append(f"only {ev['parts']} parts (need >= {task['min_parts']})")
                if ev["nets"] < task["min_nets"]:
                    req_issues.append(f"only {ev['nets']} nets (need >= {task['min_nets']})")
                if ev["layers"] < task["req_layers"]:
                    req_issues.append(f"only {ev['layers']}L (need {task['req_layers']}L)")

                board_ir = (
                    extract_board_ir_from_trace(pathlib.Path(ev["trace_path"]))
                    if ev.get("trace_path")
                    else None
                )
                if board_ir is None:
                    # MCP delta mode runs `strict: False` without `--trace`; run `tracera eval --strict --trace`
                    # on the combined script so BOTH strict CLI gates AND functional netlist verification apply.
                    strict_dir = turn_dir / "strict_verify"
                    strict_dir.mkdir(exist_ok=True)
                    ev_strict = eval_trc(combined_trc, strict_dir, render_png=False, plugins=task.get("plugins"))
                    if not ev_strict["ok"]:
                        ev["ok"] = False
                        ev["rc"] = ev_strict["rc"]
                        ev["erc"] = ev_strict["erc"]
                        ev["drc"] = ev_strict["drc"]
                        ev["unrouted"] = ev_strict["unrouted"]
                        ev["stdout"] = ev_strict["stdout"]
                        ev["stderr"] = ev_strict["stderr"]
                        ev["failure_cats"] = ev_strict["failure_cats"]
                    if ev_strict.get("trace_path"):
                        board_ir = extract_board_ir_from_trace(pathlib.Path(ev_strict["trace_path"]))

                if ev["ok"]:
                    func_issues = verify_functional_netlist(board_ir, task)
                    req_issues.extend(func_issues)
                    if func_issues and "functional_netlist" not in ev["failure_cats"]:
                        ev["failure_cats"].append("functional_netlist")
                    elif req_issues and "requirement_gap" not in ev["failure_cats"]:
                        ev["failure_cats"].append("requirement_gap")

                if ev["ok"] and not req_issues:
                    req_issues.extend(
                        post_verify_artifacts(verify_src_path, task, turn_dir, verify_kicad=verify_kicad)
                    )
                    if req_issues and "post_verify_artifact" not in ev["failure_cats"]:
                        ev["failure_cats"].append("post_verify_artifact")

            turn_rec = {
                "turn": turn,
                "latency_s": res["latency_s"],
                "prompt_tokens": res["prompt_tokens"],
                "completion_tokens": res["completion_tokens"],
                "finish_reason": res["finish_reason"],
                **ev,
                "req_issues": req_issues,
                "func_issues": func_issues,
            }
            turns.append(turn_rec)

            if ev["ok"] and not req_issues:
                passed_turn = turn
                (task_dir / "final_pass.trc").write_text(combined_trc)
                break

            # Build concise actionable feedback for next turn
            fb_lines = [f"Turn {turn} verification FAILED:"]
            if is_identical:
                fb_lines.append("WARNING: Your code was IDENTICAL to the previous turn! You MUST actually modify the failing lines.")
            if ev["stdout"]:
                fb_lines.append("STDOUT: " + ev["stdout"][:4800])
            if ev["stderr"]:
                fb_lines.append("STDERR: " + ev["stderr"][:2400])
            if req_issues:
                fb_lines.append("REQUIREMENT GAPS: " + "; ".join(req_issues))
            if mcp_delta and applied_deltas:
                fb_lines.append(
                    "LIVE MCP SESSION ACTIVE: Your previous board state is persisted! "
                    "Emit ONLY a concise incremental ```trc ... ``` delta fixing the issues above "
                    "(e.g., `R1 | unused_nc()`, `X1 | at(10, 22)`, `net_add(\"GND\", [R_LED.2])`, `legalize()`, `autoroute()`), "
                    "OR emit a full `board(...)` script if you want a clean reset."
                )
            else:
                fb_lines.append("Fix ALL issues above and return the complete updated ```trc ... ``` file.")
            fb_text = "\n".join(fb_lines)

            if vision and ev.get("png_path"):
                b64 = base64.b64encode(pathlib.Path(ev["png_path"]).read_bytes()).decode()
                messages.append({
                    "role": "user",
                    "content": [
                        {"type": "text", "text": fb_text},
                        {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b64}"}},
                    ],
                })
            else:
                messages.append({"role": "user", "content": fb_text})
    finally:
        if mcp_sess is not None:
            mcp_sess.close()

    summary = {
        "target": target_name,
        "model": model,
        "endpoint": base_url,
        "vision": vision,
        "think": think,
        "mcp_delta": mcp_delta,
        "max_tokens": max_tokens,
        "task_id": task["id"],
        "tier": task["tier"],
        "passed": passed_turn is not None,
        "passed_turn": passed_turn,
        "turns_used": len(turns),
        "total_llm_s": round(total_llm_s, 2),
        "total_prompt_tokens": total_prompt_tok,
        "total_completion_tokens": total_comp_tok,
        "tok_per_s": round(total_comp_tok / total_llm_s, 1) if total_llm_s > 0 else 0.0,
        "all_failure_cats": [c for t in turns for c in t.get("failure_cats", [])],
        "turns": turns,
    }
    (task_dir / "result.json").write_text(json.dumps(summary, indent=2))
    status = f"PASS@T{passed_turn}" if passed_turn else "FAIL"
    mode_tag = ("think" if think else "no-think") + ("+d" if mcp_delta else "")
    print(
        f"[{target_name:24s}|{mode_tag:10s}] {task['id']:28s} -> {status:7s} "
        f"({len(turns)} turns, {total_llm_s:5.1f}s, {summary['tok_per_s']:5.1f} tok/s) "
        f"cats={summary['all_failure_cats']}",
        flush=True,
    )
    return summary


def format_markdown_summary(all_results: list[dict], max_turns: int) -> str:
    """Build a clean per-model Markdown benchmark summary table."""
    groups: dict[tuple, list[dict]] = {}
    for r in all_results:
        key = (
            r["target"],
            r["model"],
            bool(r.get("think", False)),
            bool(r.get("vision", False)),
            bool(r.get("mcp_delta", False)),
        )
        groups.setdefault(key, []).append(r)

    lines = [
        f"| Target | Model | Mode | Pass@1 | Pass@{max_turns} | Avg Turns | Avg Latency | Tok/s | Failure Taxonomy |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for key in sorted(groups.keys(), key=lambda k: (k[1], k[0], k[2], k[4])):
        target, model, think, vision, mcp_delta = key
        rows = groups[key]
        n = len(rows)
        pass1 = sum(1 for r in rows if r.get("passed_turn") == 1)
        passk = sum(1 for r in rows if r.get("passed"))
        avg_turns = sum(r.get("turns_used", 0) for r in rows) / n if n else 0.0
        avg_lat = sum(r.get("total_llm_s", 0.0) for r in rows) / n if n else 0.0
        tot_tok = sum(r.get("total_completion_tokens", 0) for r in rows)
        tot_s = sum(r.get("total_llm_s", 0.0) for r in rows)
        tok_s = (tot_tok / tot_s) if tot_s > 0 else 0.0

        cats: dict[str, int] = {}
        for r in rows:
            for c in r.get("all_failure_cats", []):
                cats[c] = cats.get(c, 0) + 1
        cat_str = ", ".join(f"{k}:{v}" for k, v in sorted(cats.items(), key=lambda kv: (-kv[1], kv[0]))) or "-"

        mode = "think" if think else "no-think"
        if vision:
            mode += "+vision"
        if mcp_delta:
            mode += "+delta"

        p1_pct = int(round(100.0 * pass1 / n)) if n else 0
        pk_pct = int(round(100.0 * passk / n)) if n else 0
        lines.append(
            f"| {target} | `{model}` | {mode} | {pass1}/{n} ({p1_pct}%) | "
            f"{passk}/{n} ({pk_pct}%) | {avg_turns:.2f} | {avg_lat:.1f}s | "
            f"{tok_s:.1f} | {cat_str} |"
        )
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(
        description="Tracera Multi-Model LLM PCB Design Benchmark Harness"
    )
    ap.add_argument(
        "--worker",
        action="append",
        required=False,
        help="Format: name=http://host:port/v1|model|task_ids_csv|vision(0/1)[|think(0/1)] (default think=0)",
    )
    ap.add_argument(
        "--verify-board",
        type=str,
        default=None,
        help="Verify a standalone .trc file against --task using strict eval + functional netlist gates, then exit",
    )
    ap.add_argument(
        "--task",
        type=str,
        default=None,
        help="Task ID for --verify-board (e.g. t6_4l_drone_fc_compact, t8b_6l_multisheet_fc_50parts)",
    )
    ap.add_argument(
        "--run-exports",
        action="store_true",
        help="With --verify-board, also run post_verify_artifacts exports on passing boards",
    )
    ap.add_argument("--max-turns", type=int, default=5, help="Max feedback turns per task (default: 5)")
    ap.add_argument(
        "--max-tokens",
        type=int,
        default=8192,
        help="Max completion tokens per turn for no-think runs (default: 8192)",
    )
    ap.add_argument(
        "--think-max-tokens",
        type=int,
        default=None,
        help="Max completion tokens per turn for think=1 runs (default: max(12288, --max-tokens))",
    )
    ap.add_argument(
        "--timeout",
        type=int,
        default=240,
        help="HTTP request timeout in seconds per LLM turn (default: 240)",
    )
    ap.add_argument("--out-dir", default="/tmp/tracera_llm_bench", help="Output directory for transcripts and scorecards")
    ap.add_argument(
        "--verify-kicad",
        action="store_true",
        help="Run kicad-cli sch erc + pcb drc --refill-zones --schematic-parity on every passing board",
    )
    ap.add_argument(
        "--mcp-delta",
        action="store_true",
        help="Enable persistent `tracera mcp` Turn-2+ delta retry mode for all workers",
    )
    ap.add_argument(
        "--std-modules",
        action="store_true",
        help="Include Tier-1 modules/std/ sub-circuit catalog in system prompt",
    )
    args = ap.parse_args()

    task_map = {t["id"]: t for t in TASKS}

    if args.verify_board:
        if not args.task or args.task not in task_map:
            ap.error(f"--verify-board requires --task from: {', '.join(task_map.keys())}")
        res = verify_board_file(
            pathlib.Path(args.verify_board),
            task_map[args.task],
            verify_kicad=args.verify_kicad,
            run_exports=args.run_exports,
        )
        verdict = "PASS" if res["passed"] else "FAIL"
        print(
            f"{verdict} | task={res['task_id']} | file={res['trc_path']} | "
            f"strict_ok={res['strict_ok']} rc={res['rc']} | "
            f"parts={res['parts']} nets={res['nets']} layers={res['layers']}L | "
            f"ERC={res['erc']} DRC={res['drc']} UNROUTED={res['unrouted']}"
        )
        if not res["strict_ok"]:
            first_line = (res["eval_stderr"] or res["eval_stdout"]).splitlines()[0] if (res["eval_stderr"] or res["eval_stdout"]) else ""
            print(f"  [STRICT_EVAL] {first_line[:300]}")
        for iss in res["struct_issues"]:
            print(f"  [STRUCT] {iss}")
        for iss in res["func_issues"]:
            print(f"  [FUNC_NETLIST] {iss}")
        for iss in res["artifact_issues"]:
            print(f"  [ARTIFACT] {iss}")
        sys.exit(0 if res["passed"] else 1)

    if not args.worker:
        ap.error("either --worker or --verify-board is required")

    workers = [parse_worker_spec(w) for w in args.worker]
    needs_advanced = False
    for w in workers:
        for tid in w["task_ids"]:
            if tid not in task_map:
                raise ValueError(
                    f"Unknown task id {tid!r} in --worker {w['name']!r}; valid: {', '.join(task_map.keys())}"
                )
            t = task_map[tid]
            if t.get("req_layers", 2) >= 6 or t.get("plugins"):
                needs_advanced = True

    out_root = pathlib.Path(args.out_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    sys_prompt = load_system_prompt(include_advanced_topics=needs_advanced, std_modules=args.std_modules)

    def run_worker_queue(worker: dict):
        think = worker["think"]
        worker_max_tokens = (
            (args.think_max_tokens if args.think_max_tokens is not None else max(12288, args.max_tokens))
            if think
            else args.max_tokens
        )
        results = []
        seen_counts: dict[str, int] = {}
        for tid in worker["task_ids"]:
            seen_counts[tid] = seen_counts.get(tid, 0) + 1
            suffix = "" if seen_counts[tid] == 1 else f"_r{seen_counts[tid]}"
            results.append(
                run_task(
                    worker["name"],
                    worker["url"],
                    worker["model"],
                    task_map[tid],
                    sys_prompt,
                    out_root,
                    args.max_turns,
                    worker_max_tokens,
                    worker["vision"],
                    think=think,
                    timeout=args.timeout,
                    verify_kicad=args.verify_kicad,
                    mcp_delta=(args.mcp_delta or worker["mcp_delta"]),
                    trial_suffix=suffix,
                )
            )
        return results

    all_results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(workers)) as ex:
        futs = [ex.submit(run_worker_queue, w) for w in workers]
        for f in concurrent.futures.as_completed(futs):
            all_results.extend(f.result())

    # Aggregate failure taxonomy
    cat_counts = {}
    for r in all_results:
        for c in r["all_failure_cats"]:
            cat_counts[c] = cat_counts.get(c, 0) + 1

    md_table = format_markdown_summary(all_results, args.max_turns)

    report = {
        "results": sorted(all_results, key=lambda x: (x["model"], x["target"], x["task_id"])),
        "failure_taxonomy": dict(sorted(cat_counts.items(), key=lambda kv: (-kv[1], kv[0]))),
        "markdown_summary": md_table,
    }
    (out_root / "summary.json").write_text(json.dumps(report, indent=2))
    (out_root / "summary.md").write_text(md_table + "\n")

    print("\n=== MODEL BENCHMARK SUMMARY ===")
    print(md_table)
    print("\n=== FAILURE TAXONOMY ===")
    for k, v in report["failure_taxonomy"].items():
        print(f"  {k:32s}: {v}")


if __name__ == "__main__":
    main()
