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
            "- MCU: lqfp(32, pitch=0.8, body=7.0, unused=\"nc\") with VDD, GND, PWM1, PWM2, VBAT_SENSE, UART_TX, UART_RX, LED_PIN\n"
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
            "- QFN-32 Flight Controller MCU (qfn(32, pitch=0.5, body=5.0, epad=3.2, unused=\"nc\")) at center with thermal_vias(grid=(2, 2)) "
            "and pins for VDD, GND, USB_DP, USB_DM, XTAL_IN, XTAL_OUT, SPI_SCK, SPI_MOSI, SPI_MISO, IMU_CS, I2C_SDA, I2C_SCL, "
            "M1_PWM, M2_PWM, M3_PWM, M4_PWM, SWDIO, SWCLK, epad=\"GND\"\n"
            "- 3225 crystal (xtal_3225()) + 2x 18pF 0603 load caps + 2x 100nF 0603 MCU decoupling caps\n"
            "- SPI IMU sensor: qfn(16, pitch=0.5, body=3.0, epad=1.6, unused=\"nc\") connected to 3V3, GND, SPI_SCK, SPI_MOSI, SPI_MISO, IMU_CS + local 100nF cap\n"
            "- I2C Barometer: soic(8, unused=\"nc\") connected to 3V3, GND, I2C_SDA, I2C_SCL + local 100nF cap + 2x 4.7k I2C pull-ups\n"
            "- 1x4 Motor ESC PWM header (M1_PWM, M2_PWM, M3_PWM, M4_PWM, dnp()) on north edge + 1x4 SWD header (3V3, GND, SWDIO, SWCLK, dnp()) on east or west edge\n"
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
            "- Main MCU: qfn(48, pitch=0.5, body=7.0, epad=5.2, unused=\"nc\") at center with thermal_vias(grid=(2,2)) + 4x 100nF local decoupling caps + 10k NRST pull-up + 100nF NRST cap + 3225 crystal + 2x 18pF load caps\n"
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
    },
    {
        "id": "t9b_hv_isolated_industrial_ctrl",
        "tier": "Tier 9B (High-Voltage Isolated Industrial Controller w/ Creepage Slot & 40+ Parts)",
        "name": "4L/6L High-Voltage Isolated Industrial Power + Dual-Rail Controller (40+ Parts)",
        "prompt": (
            "Design a production-grade 4-layer (or 6-layer) High-Voltage Isolated Industrial Controller PCB "
            "(68 x 46 mm, rules=\"jlcpcb_4l\" or \"jlcpcb_6l\", layers=4 or 6) with >= 40 components, strict high-voltage "
            "creepage/clearance isolation, milled isolation slot, split bounded planes, and offline basic/lcsc parts:\n"
            "- Corner radius 2.0mm + 4x M3 mounting holes (dia=3.2, head_dia=5.5, inset=3.2) + 3x asymmetric fiducials (>= 4.2mm from edges)\n"
            "- Milled HV isolation slot separating Primary (west, x < 22mm) from Secondary (east, x > 26mm): "
            "add `| cutout(w=2.0, h=22.0, at=(23, 23))` on `board(...)`!\n"
            "- PRIMARY HIGH-VOLTAGE ZONE (x = 4..20 mm ONLY — keep >= 3mm clear of the cutout and Secondary zone!):\n"
            "  * 1x2 5.08mm screw_terminal() on west edge for HV_LINE & HV_NEUT (`class(voltage=250, clearance=1.2)` — note: use 1206/2512/SOD-123/5.08mm pitch packages on HV nets so pad-to-pad spacing >= 1.8mm!)\n"
            "  * 2512 surge/current-limit resistor + 1206 HV bleed resistor + 2x `diode_pkg(\"SOD-123\")` HV rectifier diodes (already pre-aliased A/K — no pins() needed!) + 1206 HV filter cap + HV_BUS & HV_RTN nets (`class(voltage=250, clearance=1.2)`)\n"
            "  * Primary-side optocoupler driver resistor (1206, 47k) feeding the primary optocoupler LED\n"
            "- ISOLATION BARRIER (bridging across x = 23mm, clear of the cutout at y=12..34, e.g. at y=6 and y=40!):\n"
            "  * 2x wide-body HV isolation optocouplers `U_ISO` & `U_ISO2`: use `header(2, 2, pitch=5.08) | value(\"OPTO_HV\")` "
            "(2x2 5.08mm-pitch THT optocoupler footprint — gives 3.48mm pad-to-pad clearance >> 1.25mm on ALL pin pairs with zero unused NC pins!; "
            "assign `pins(1=\"HV_A\", 3=\"HV_RTN\", 2=\"SEC_OUT\", 4=\"SEC_GND\")` so west pads face Primary and east pads face Secondary!)\n"
            "- SECONDARY LOW-VOLTAGE ZONE (x = 28..64 mm ONLY — name Secondary ground `\"GND\"` and 5V USB rail `\"VBUS\"` to match std modules & thermal_vias! NEVER pour into x < 26 mm!):\n"
            "  * CRITICAL: Use BOUNDED split pours on the Secondary side ONLY: `pour(\"GND\", layer=\"in1\", rect=(26.5, 0.5, 67.5, 45.5))` "
            "and `pour(\"3V3\", layer=\"in2\", rect=(26.5, 0.5, 67.5, 45.5))` so NO copper plane crosses the HV barrier!\n"
            "  * Dual rails: 5V USB-C input (`use(\"std/usbc_5v\")`, move `J_USB | edge(\"south\", inset=0.0)` and `J_USB | at(44, 0)` or `edge(\"east\")`) "
            "+ `part(\"lcsc:C6186\")` (AMS1117-3.3 LDO, VIN on `VBUS`, VOUT on `3V3`, GND on `GND`) + 10uF in/out caps + 4x `part(\"lcsc:C14663\")` (100nF 0603) + 4x `part(\"lcsc:C25804\")` (10k 0603) + `part(\"basic:res:0603:1k\")` + `part(\"basic:cap:0603:100nF\")`\n"
            "  * Main MCU: qfn(32, pitch=0.5, body=5.0, epad=3.4, unused=\"nc\") with thermal_vias(grid=(2,2)) at (46, 23) + 3225 crystal (`use(\"std/xtal_3225\")`) + NRST 10k/100nF\n"
            "  * Industrial CAN interface (`use(\"std/can_bus\")` on east edge) + 2x low-side MOSFET relay/load outputs using `part(\"lcsc:C20917\")` (AO3400A SOT-23-3) with gate 100R, 10k pulldown, flyback diode (`diode_pkg(\"SOD-123\")`), and 1x4 load header (`dnp()`)\n"
            "  * 3x status LEDs (PWR, RUN, FAULT) with 1k series resistors + 1x4 SWD header (`dnp()`) + 3x testpoints (5V, 3V3, GND) -> total >= 40 parts!\n"
            "- legalize(), autoroute(), stitch_vias(\"GND\", pitch=5.0). Must pass strictly with >= 40 parts, ERC=0, DRC=0, UNROUTED=0, DFM_ERR=0!"
        ),
        "min_parts": 40,
        "min_nets": 18,
        "req_layers": 4,
        "req_cutout": True,
        "plugins": ["parts", "manufacturing", "3d"],
        "exports": ["ipc356", "fab-drawing", "ibom", "3d-html", "kicad"],
        "render_schematic": True,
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
    cmd = [str(TRACERA_BIN), "eval", "--strict", "--critique"] + plugin_flags
    png_path = work_dir / "preview.png"
    if render_png:
        cmd += ["--render", str(png_path)]
    cmd.append(str(trc_path))
    t0 = time.perf_counter()
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=45)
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
    }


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

            # Also check structural requirements (min_parts, min_nets, req_layers, post-exports/KiCad)
            req_issues = []
            if ev["ok"]:
                if ev["parts"] < task["min_parts"]:
                    req_issues.append(f"only {ev['parts']} parts (need >= {task['min_parts']})")
                if ev["nets"] < task["min_nets"]:
                    req_issues.append(f"only {ev['nets']} nets (need >= {task['min_nets']})")
                if ev["layers"] < task["req_layers"]:
                    req_issues.append(f"only {ev['layers']}L (need {task['req_layers']}L)")
                if not req_issues:
                    req_issues.extend(
                        post_verify_artifacts(verify_src_path, task, turn_dir, verify_kicad=verify_kicad)
                    )

            turn_rec = {
                "turn": turn,
                "latency_s": res["latency_s"],
                "prompt_tokens": res["prompt_tokens"],
                "completion_tokens": res["completion_tokens"],
                "finish_reason": res["finish_reason"],
                **ev,
                "req_issues": req_issues,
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
                fb_lines.append("STDOUT: " + ev["stdout"][:1800])
            if ev["stderr"]:
                fb_lines.append("STDERR: " + ev["stderr"][:1800])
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
        required=True,
        help="Format: name=http://host:port/v1|model|task_ids_csv|vision(0/1)[|think(0/1)] (default think=0)",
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
