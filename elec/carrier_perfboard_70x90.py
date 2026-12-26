#!/usr/bin/env python3
"""Parametric 70x90 mm FR-4 double-sided perfboard carrier generator & verifier.

Single source of truth for Yantra X Autonomous Akhada carrier board:
- Parses all PIN_* constants directly from firmware/include/pins.h
- Checks zero forbidden ESP32-S3-N16R8 GPIOs and zero duplicate pin assignments
- Places all components on a 27x35 hole (2.54 mm pitch) 70x90 mm grid with zero
  physical millimeter bounding-box overlaps
- Generates:
    elec/carrier_top_1to1.svg     (component-side 1:1 mm silkscreen + 50 mm bar)
    elec/carrier_bottom_1to1.svg  (mirrored solder-side 1:1 mm routing guide)
    elec/netlist.json             (machine-readable netlist & pin map)
- Supports --verify for automated CI checks and --preview-png <path> for visual inspection.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Board & Grid Constants (70x90 mm FR-4, 2.54 mm pitch, 27x35 holes)
# ---------------------------------------------------------------------------
BOARD_W_MM = 70.0
BOARD_H_MM = 90.0
PITCH_MM = 2.54
GRID_COLS = 27  # 0..26 -> span = 26 * 2.54 = 66.04 mm
GRID_ROWS = 35  # 0..34 -> span = 34 * 2.54 = 86.36 mm
GRID_X0_MM = (BOARD_W_MM - (GRID_COLS - 1) * PITCH_MM) / 2.0  # 1.98 mm
GRID_Y0_MM = (BOARD_H_MM - (GRID_ROWS - 1) * PITCH_MM) / 2.0  # 1.82 mm

# ESP32-S3-N16R8 forbidden GPIOs: flash (26-32), octal PSRAM (33-37),
# strapping (0, 3, 45, 46), native USB (19, 20), UART0 (43, 44), RGB LED (38, 48).
FORBIDDEN_GPIOS = frozenset(list(range(26, 38)) + [0, 3, 45, 46, 19, 20, 43, 44, 38, 48])
PSRAM_DNC_GPIOS = frozenset(range(33, 38))

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
PINS_H_PATH = REPO_ROOT / "firmware" / "include" / "pins.h"
ELEC_DIR = pathlib.Path(__file__).resolve().parent


def grid_to_mm(col: float, row: float) -> Tuple[float, float]:
    return (GRID_X0_MM + col * PITCH_MM, GRID_Y0_MM + row * PITCH_MM)


# ---------------------------------------------------------------------------
# pins.h Parser (Single Source of Truth)
# ---------------------------------------------------------------------------
@dataclasses.dataclass(frozen=True)
class FirmwarePinConfig:
    scalar_pins: Dict[str, int]
    tof_xshut: List[int]
    tof_angles_deg: List[float]
    i2c_clock_hz: int
    i2c_addr_pcf8574: int
    tof_base_addr: int

    def all_assigned_pins(self) -> Dict[str, int]:
        out = dict(self.scalar_pins)
        for idx, gpio in enumerate(self.tof_xshut):
            out[f"PIN_TOF_XSHUT[{idx}]"] = gpio
        return out


def parse_pins_h(path: pathlib.Path = PINS_H_PATH) -> FirmwarePinConfig:
    if not path.is_file():
        raise FileNotFoundError(f"Cannot locate firmware pin header: {path}")
    raw_text = path.read_text(encoding="utf-8")
    # Strip // line comments before regex extraction
    text = re.sub(r"//.*", "", raw_text)

    scalar_pins: Dict[str, int] = {}
    for m in re.finditer(r"\bconstexpr\s+int\s+(PIN_[A-Z0-9_]+)\s*=\s*(\d+)\s*;", text):
        scalar_pins[m.group(1)] = int(m.group(2))

    tof_arr_m = re.search(
        r"\bconstexpr\s+int\s+PIN_TOF_XSHUT\s*\[\s*\d+\s*\]\s*=\s*\{([^}]+)\}\s*;",
        text,
        re.S,
    )
    if not tof_arr_m:
        raise ValueError("PIN_TOF_XSHUT array not found in pins.h")
    tof_xshut = [int(x.strip()) for x in tof_arr_m.group(1).split(",") if x.strip()]

    ang_m = re.search(
        r"\bconstexpr\s+float\s+TOF_ANGLE_DEG\s*\[\s*\d+\s*\]\s*=\s*\{([^}]+)\}\s*;",
        text,
        re.S,
    )
    tof_angles: List[float] = []
    if ang_m:
        for tok in ang_m.group(1).split(","):
            tok = tok.strip().rstrip("fF")
            if tok:
                tof_angles.append(float(tok))

    def _int_const(name: str, default: int) -> int:
        m = re.search(rf"\bconstexpr\s+(?:uint\d+_t|int)\s+{name}\s*=\s*(0x[0-9a-fA-F]+|\d+)\s*;", text)
        return int(m.group(1), 0) if m else default

    if not scalar_pins:
        raise ValueError("No scalar PIN_* definitions parsed from pins.h")

    return FirmwarePinConfig(
        scalar_pins=scalar_pins,
        tof_xshut=tof_xshut,
        tof_angles_deg=tof_angles,
        i2c_clock_hz=_int_const("I2C_CLOCK_HZ", 100000),
        i2c_addr_pcf8574=_int_const("I2C_ADDR_PCF8574", 0x20),
        tof_base_addr=_int_const("TOF_BASE_ADDR", 0x30),
    )


def check_firmware_pins(cfg: FirmwarePinConfig) -> Tuple[List[str], List[str]]:
    errors: List[str] = []
    notes: List[str] = []
    assigned = cfg.all_assigned_pins()

    # Check forbidden GPIOs
    for name, gpio in sorted(assigned.items()):
        if gpio in FORBIDDEN_GPIOS:
            errors.append(f"Forbidden N16R8 GPIO assigned: {name} = GPIO{gpio}")

    # Check duplicate GPIOs
    seen: Dict[int, str] = {}
    for name, gpio in sorted(assigned.items()):
        if gpio in seen:
            errors.append(f"Duplicate GPIO{gpio}: {seen[gpio]} and {name}")
        else:
            seen[gpio] = name

    notes.append(
        f"Parsed {len(assigned)} unique PIN_* GPIOs from {PINS_H_PATH.name} "
        f"(0 forbidden, 0 duplicates, I2C={cfg.i2c_clock_hz} Hz, "
        f"PCF8574=0x{cfg.i2c_addr_pcf8574:02X}, ToF=0x{cfg.tof_base_addr:02X}..0x{cfg.tof_base_addr + len(cfg.tof_xshut) - 1:02X})"
    )
    return errors, notes


# ---------------------------------------------------------------------------
# Component & Pin Model
# ---------------------------------------------------------------------------
@dataclasses.dataclass
class Pad:
    pin_id: str        # e.g. "1", "J1.4", "A"
    label: str         # silkscreen short label
    col: int
    row: int
    net: str
    note: str = ""
    is_dnc: bool = False
    is_key: bool = False  # pin-1 polarized square pad

    @property
    def xy_mm(self) -> Tuple[float, float]:
        return grid_to_mm(self.col, self.row)


@dataclasses.dataclass
class Component:
    ref: str
    kind: str           # MCU_SOCKET, DIP_IC, JST_XH, RESISTOR, CAP, BUS
    value: str
    description: str
    pads: List[Pad]
    bbox_mm: Tuple[float, float, float, float]  # (x0, y0, x1, y1) physical outline
    color: str
    label_pos_mm: Optional[Tuple[float, float]] = None
    orientation: str = "H"
    check_overlap: bool = True
    notes: str = ""


# Helper builders
def make_jst_xh(
    ref: str,
    value: str,
    desc: str,
    start_col: int,
    start_row: int,
    orientation: str,  # "H" (col increases) or "V" (row increases)
    pin_specs: Sequence[Tuple[str, str]],  # [(label, net), ...]
    color: str = "#1d4ed8",
    key_side: str = "top",  # which side the JST locking tab faces (visual cue)
    notes: str = "",
) -> Component:
    """Build a polarized JST-XH header (2.5 mm pitch modeled cleanly on 2.54 mm grid)."""
    n = len(pin_specs)
    pads: List[Pad] = []
    for i, (lbl, net) in enumerate(pin_specs):
        c = start_col + (i if orientation == "H" else 0)
        r = start_row + (i if orientation == "V" else 0)
        pads.append(Pad(str(i + 1), lbl, c, r, net, is_key=(i == 0)))

    # Standard JST-XH vertical PCB header housing: length = n*2.5 + 2.4 mm, depth = 5.75 mm
    # Pin row sits slightly off-center (2.35 mm from tab back wall, 3.40 mm from open side).
    xs = [p.xy_mm[0] for p in pads]
    ys = [p.xy_mm[1] for p in pads]
    end_overhang = 2.15  # keeps accurate outer envelope including 2.50->2.54 fit
    if orientation == "H":
        x0 = min(xs) - end_overhang
        x1 = max(xs) + end_overhang
        if key_side == "top":
            y0, y1 = ys[0] - 2.30, ys[0] + 3.40
        else:
            y0, y1 = ys[0] - 3.40, ys[0] + 2.30
    else:
        y0 = min(ys) - end_overhang
        y1 = max(ys) + end_overhang
        if key_side == "left":
            x0, x1 = xs[0] - 2.30, xs[0] + 3.40
        else:
            x0, x1 = xs[0] - 3.40, xs[0] + 2.30

    return Component(
        ref=ref,
        kind="JST_XH",
        value=value,
        description=desc,
        pads=pads,
        bbox_mm=(x0, y0, x1, y1),
        color=color,
        orientation=orientation,
        notes=notes,
    )


def make_dip_ic(
    ref: str,
    value: str,
    desc: str,
    pin1_col: int,
    pin1_row: int,
    pin_count: int,
    pin_nets: Sequence[Tuple[str, str]],  # length == pin_count, IC pin 1..N
    orientation: str = "V",  # "V": pins 1..N/2 go down left col; N/2+1..N go up right col
    color: str = "#334155",
    notes: str = "",
) -> Component:
    """Build standard 300-mil (7.62 mm = 3 pitches) DIP-16 or DIP-20 package."""
    half = pin_count // 2
    assert len(pin_nets) == pin_count
    pads: List[Pad] = []
    for i in range(half):
        lbl, net = pin_nets[i]
        if orientation == "V":
            c, r = pin1_col, pin1_row + i
        else:
            c, r = pin1_col + i, pin1_row
        pads.append(Pad(str(i + 1), lbl, c, r, net, is_key=(i == 0)))
    for i in range(half):
        pin_idx = half + i  # IC pin (half+1)..pin_count
        lbl, net = pin_nets[pin_idx]
        if orientation == "V":
            c, r = pin1_col + 3, pin1_row + (half - 1 - i)
        else:
            c, r = pin1_col + (half - 1 - i), pin1_row + 3
        pads.append(Pad(str(pin_idx + 1), lbl, c, r, net))

    xs = [p.xy_mm[0] for p in pads]
    ys = [p.xy_mm[1] for p in pads]
    if orientation == "V":
        bbox = (min(xs) - 0.9, min(ys) - 1.25, max(xs) + 0.9, max(ys) + 1.25)
    else:
        bbox = (min(xs) - 1.25, min(ys) - 0.9, max(xs) + 1.25, max(ys) + 0.9)

    return Component(
        ref=ref,
        kind="DIP_IC",
        value=value,
        description=desc,
        pads=pads,
        bbox_mm=bbox,
        color=color,
        orientation=orientation,
        notes=notes,
    )


def make_axial(
    ref: str,
    kind: str,
    value: str,
    desc: str,
    c1: int,
    r1: int,
    net1: str,
    c2: int,
    r2: int,
    net2: str,
    lbl1: str = "1",
    lbl2: str = "2",
    color: str = "#b45309",
    notes: str = "",
) -> Component:
    pads = [
        Pad("1", lbl1, c1, r1, net1),
        Pad("2", lbl2, c2, r2, net2),
    ]
    x1, y1 = pads[0].xy_mm
    x2, y2 = pads[1].xy_mm
    orient = "H" if abs(y2 - y1) < 0.01 else "V"
    # Slim axial 1/4 W resistor (body dia 2.3 mm) or radial 100 nF MLCC (2.5 mm thick)
    half_t = 1.15 if kind == "RESISTOR" else 1.25
    if orient == "H":
        bbox = (min(x1, x2) - 0.75, y1 - half_t, max(x1, x2) + 0.75, y1 + half_t)
    else:
        bbox = (x1 - half_t, min(y1, y2) - 0.75, x1 + half_t, max(y1, y2) + 0.75)

    return Component(
        ref=ref,
        kind=kind,
        value=value,
        description=desc,
        pads=pads,
        bbox_mm=bbox,
        color=color,
        orientation=orient,
        notes=notes,
    )


# ---------------------------------------------------------------------------
# Complete 70x90 mm Carrier Board Layout
# ---------------------------------------------------------------------------
def build_board(cfg: FirmwarePinConfig) -> Tuple[List[Component], Dict[str, str]]:
    """Construct all components, nets, and ESP32-S3 pin bindings from pins.h."""
    p = cfg.scalar_pins
    xshut = cfg.tof_xshut

    # Canonical GPIO -> Net mapping driven strictly from pins.h
    gpio_to_net: Dict[int, str] = {
        p["PIN_EDGE_FL"]: "EDGE_FL",
        p["PIN_EDGE_FR"]: "EDGE_FR",
        p["PIN_EDGE_BL"]: "EDGE_BL",
        p["PIN_EDGE_BR"]: "EDGE_BR",
        p["PIN_EDGE_ML"]: "EDGE_ML",
        p["PIN_EDGE_MR"]: "EDGE_MR",
        p["PIN_VBAT_SENSE"]: "VBAT_SENSE",
        p["PIN_I2C_SDA"]: "I2C_SDA",
        p["PIN_I2C_SCL"]: "I2C_SCL",
        xshut[0]: "TOF_XSHUT_0",
        xshut[1]: "TOF_XSHUT_1",
        xshut[2]: "TOF_XSHUT_2",
        xshut[3]: "TOF_XSHUT_3",
        xshut[4]: "TOF_XSHUT_4",
        p["PIN_L_RPWM"]: "L_RPWM_3V3",
        p["PIN_L_LPWM"]: "L_LPWM_3V3",
        p["PIN_R_RPWM"]: "R_RPWM_3V3",
        p["PIN_R_LPWM"]: "R_LPWM_3V3",
        p["PIN_MOT_EN"]: "MOT_EN_3V3",
        p["PIN_START_BTN"]: "START_BTN",
        p["PIN_IR_RX"]: "IR_RX",
        p["PIN_STATUS_LED"]: "STATUS_LED_GPIO",
        p["PIN_BUZZER"]: "BUZZER_CTRL",
    }

    # Verify every parsed GPIO is present in gpio_to_net
    for name, gpio in cfg.all_assigned_pins().items():
        if gpio not in gpio_to_net:
            raise KeyError(f"Parsed pin {name} (GPIO{gpio}) has no net binding in carrier layout")

    # Helper to look up net & DNC status for any ESP32-S3 DevKitC-1 header pin
    def mcu_gpio_entry(gpio: int, fallback_label: str) -> Tuple[str, str, bool]:
        if gpio in gpio_to_net:
            return (f"G{gpio}", gpio_to_net[gpio], False)
        if gpio in PSRAM_DNC_GPIOS:
            return (f"G{gpio}!", f"NC_PSRAM_G{gpio}", True)
        if gpio in FORBIDDEN_GPIOS:
            return (f"G{gpio}X", f"NC_RSVD_G{gpio}", True)
        return (fallback_label, f"NC_G{gpio}", True)

    # Official Espressif ESP32-S3-DevKitC-1 (44-pin) J1 & J3 pin tables
    # Index 0..21 corresponds to pin 1..22 (pin 1 = antenna end, pin 22 = USB-C end)
    j1_specs: List[Tuple[str, str, bool]] = [
        ("3V3", "3V3", False),
        ("3V3", "3V3", False),
        ("EN", "NC_RST", True),
        mcu_gpio_entry(4, "G4"),
        mcu_gpio_entry(5, "G5"),
        mcu_gpio_entry(6, "G6"),
        mcu_gpio_entry(7, "G7"),
        mcu_gpio_entry(15, "G15"),
        mcu_gpio_entry(16, "G16"),
        mcu_gpio_entry(17, "G17"),
        mcu_gpio_entry(18, "G18"),
        mcu_gpio_entry(8, "G8"),
        mcu_gpio_entry(3, "G3"),
        mcu_gpio_entry(46, "G46"),
        mcu_gpio_entry(9, "G9"),
        mcu_gpio_entry(10, "G10"),
        mcu_gpio_entry(11, "G11"),
        mcu_gpio_entry(12, "G12"),
        mcu_gpio_entry(13, "G13"),
        mcu_gpio_entry(14, "G14"),
        ("5V", "5V", False),
        ("GND", "GND", False),
    ]
    j3_specs: List[Tuple[str, str, bool]] = [
        ("GND", "GND", False),
        mcu_gpio_entry(43, "G43"),
        mcu_gpio_entry(44, "G44"),
        mcu_gpio_entry(1, "G1"),
        mcu_gpio_entry(2, "G2"),
        mcu_gpio_entry(42, "G42"),
        mcu_gpio_entry(41, "G41"),
        mcu_gpio_entry(40, "G40"),
        mcu_gpio_entry(39, "G39"),
        mcu_gpio_entry(38, "G38"),
        mcu_gpio_entry(37, "G37"),
        mcu_gpio_entry(36, "G36"),
        mcu_gpio_entry(35, "G35"),
        mcu_gpio_entry(0, "G0"),
        mcu_gpio_entry(45, "G45"),
        mcu_gpio_entry(48, "G48"),
        mcu_gpio_entry(47, "G47"),
        mcu_gpio_entry(21, "G21"),
        mcu_gpio_entry(20, "G20"),
        mcu_gpio_entry(19, "G19"),
        ("GND", "GND", False),
        ("GND", "GND", False),
    ]

    components: List[Component] = []

    # ------------------------------------------------------------------
    # U1: ESP32-S3-DevKitC-1 (Horizontal, cols 2..23, rows 4..14)
    #   Pin 1 (antenna end) on RIGHT (col 23); Pin 22 (USB-C end) on LEFT (col 2)
    #   J3 on top (row 4), J1 on bottom (row 14) -> 10-pitch = 25.4 mm row spacing!
    # ------------------------------------------------------------------
    u1_pads: List[Pad] = []
    for idx, (lbl, net, dnc) in enumerate(j1_specs):
        col = 23 - idx  # pin 1 -> col 23, pin 22 -> col 2
        u1_pads.append(Pad(f"J1.{idx + 1}", lbl, col, 14, net, is_dnc=dnc, is_key=(idx == 0)))
    for idx, (lbl, net, dnc) in enumerate(j3_specs):
        col = 23 - idx  # pin 1 -> col 23, pin 22 -> col 2
        u1_pads.append(Pad(f"J3.{idx + 1}", lbl, col, 4, net, is_dnc=dnc, is_key=(idx == 0)))

    j1_p22_x, j1_y = grid_to_mm(2, 14)
    j1_p1_x, j3_y = grid_to_mm(23, 4)
    # DevKitC-1 outline: ~2.4 mm overhang on USB end (left), ~6.5 mm on antenna end (right),
    # 1.27 mm past header rows top/bottom -> 62.24 mm x 27.94 mm envelope.
    u1 = Component(
        ref="U1",
        kind="MCU_SOCKET",
        value="ESP32-S3-DevKitC-1 (N16R8)",
        description="Dual 22-pin female headers (25.4 mm spacing); antenna right, USB-C left",
        pads=u1_pads,
        bbox_mm=(j1_p22_x - 2.40, j3_y - 1.25, j1_p1_x + 6.50, j1_y + 1.25),
        color="#0f766e",
        orientation="H",
        notes="DO NOT CONNECT GPIO 33-37 (Octal PSRAM). Leave 0,3,19,20,38,43,44,45,46,48 unconnected.",
    )
    components.append(u1)

    # ------------------------------------------------------------------
    # Top Edge (Row 1, facing Front of robot): 3x Front VL53L0X + Power In
    #   J_TOF1 (-26 deg), J_TOF0 (0 deg), J_TOF2 (+26 deg), J_PWR_IN (3-pin)
    # ------------------------------------------------------------------
    components.append(
        make_jst_xh(
            "J_TOF1", "JST-XH-5P", "VL53L0X Front-Left (-26 deg -> 0x31)",
            start_col=1, start_row=1, orientation="H", key_side="top",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("SDA", "I2C_SDA"), ("SCL", "I2C_SCL"), ("XSH", "TOF_XSHUT_1")],
            color="#0284c7",
        )
    )
    components.append(
        make_jst_xh(
            "J_TOF0", "JST-XH-5P", "VL53L0X Front (0 deg -> 0x30)",
            start_col=8, start_row=1, orientation="H", key_side="top",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("SDA", "I2C_SDA"), ("SCL", "I2C_SCL"), ("XSH", "TOF_XSHUT_0")],
            color="#0284c7",
        )
    )
    components.append(
        make_jst_xh(
            "J_TOF2", "JST-XH-5P", "VL53L0X Front-Right (+26 deg -> 0x32)",
            start_col=15, start_row=1, orientation="H", key_side="top",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("SDA", "I2C_SDA"), ("SCL", "I2C_SCL"), ("XSH", "TOF_XSHUT_2")],
            color="#0284c7",
        )
    )
    components.append(
        make_jst_xh(
            "J_PWR_IN", "JST-XH-3P", "Power Input: +VBAT_PWR (sense), 5.00V LM2596, STAR_GND",
            start_col=22, start_row=1, orientation="H", key_side="top",
            pin_specs=[("VB+", "VBAT_PWR"), ("5V", "5V"), ("GND", "GND")],
            color="#dc2626",
            notes="Pre-trim LM2596 to 5.00 V DC BEFORE plugging ESP32-S3! 14 AWG power stays off perfboard.",
        )
    )

    # ------------------------------------------------------------------
    # Left Edge (Col 1, Vertical): Side-Left ToF + Front/Mid Left TCRT5000 (3.3 V!)
    #   (BL moves cleanly to bottom edge row 33 so zero overlap with row-33 drivers)
    # ------------------------------------------------------------------
    components.append(
        make_jst_xh(
            "J_TOF3", "JST-XH-5P", "VL53L0X Side-Left (-65 deg -> 0x33)",
            start_col=1, start_row=17, orientation="V", key_side="left",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("SDA", "I2C_SDA"), ("SCL", "I2C_SCL"), ("XSH", "TOF_XSHUT_3")],
            color="#0284c7",
        )
    )
    components.append(
        make_jst_xh(
            "J_EDGE_FL", "JST-XH-3P", "TCRT5000 Front-Left (3.3 V! -> ADC1_CH0)",
            start_col=1, start_row=23, orientation="V", key_side="left",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("AO", "EDGE_FL")],
            color="#d97706",
            notes="CRITICAL: 3.3 V supply ONLY! 5 V DO destroys ESP32-S3 GPIO.",
        )
    )
    components.append(
        make_jst_xh(
            "J_EDGE_ML", "JST-XH-3P", "TCRT5000 Mid-Left (3.3 V! -> ADC1_CH5)",
            start_col=1, start_row=27, orientation="V", key_side="left",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("AO", "EDGE_ML")],
            color="#d97706",
        )
    )

    # ------------------------------------------------------------------
    # Right Edge (Col 25, Vertical): Side-Right ToF + Front/Mid Right TCRT5000 (3.3 V!)
    # ------------------------------------------------------------------
    components.append(
        make_jst_xh(
            "J_TOF4", "JST-XH-5P", "VL53L0X Side-Right (+65 deg -> 0x34)",
            start_col=25, start_row=17, orientation="V", key_side="right",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("SDA", "I2C_SDA"), ("SCL", "I2C_SCL"), ("XSH", "TOF_XSHUT_4")],
            color="#0284c7",
        )
    )
    components.append(
        make_jst_xh(
            "J_EDGE_FR", "JST-XH-3P", "TCRT5000 Front-Right (3.3 V! -> ADC1_CH1)",
            start_col=25, start_row=23, orientation="V", key_side="right",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("AO", "EDGE_FR")],
            color="#d97706",
        )
    )
    components.append(
        make_jst_xh(
            "J_EDGE_MR", "JST-XH-3P", "TCRT5000 Mid-Right (3.3 V! -> ADC1_CH6)",
            start_col=25, start_row=27, orientation="V", key_side="right",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("AO", "EDGE_MR")],
            color="#d97706",
        )
    )

    # ------------------------------------------------------------------
    # Center Open Zone (Rows 16..25, Cols 5..21): 3x DIP ICs + Support Passives
    #   U2: 74HCT244 DIP-20 (Left BTS7960 3.3->5V buffer)
    #   U3: 74HCT244 DIP-20 (Right BTS7960 3.3->5V buffer)
    #   U4: PCF8574  DIP-16 (0x20 I2C GPIO expander)
    # ------------------------------------------------------------------
    components.append(
        make_dip_ic(
            "U2", "74HCT244", "Left BTS7960 3.3 V -> 5 V TTL Logic Buffer (DIP-20)",
            pin1_col=5, pin1_row=16, pin_count=20, orientation="V",
            pin_nets=[
                ("1OE#", "GND"), ("1A1", "L_RPWM_3V3"), ("2Y4", "NC_U2_3"), ("1A2", "L_LPWM_3V3"),
                ("2Y3", "NC_U2_5"), ("1A3", "MOT_EN_3V3"), ("2Y2", "NC_U2_7"), ("1A4", "MOT_EN_3V3"),
                ("2Y1", "NC_U2_9"), ("GND", "GND"),
                ("2A1", "GND"), ("1Y4", "L_LEN_5V"), ("2A2", "GND"), ("1Y3", "L_REN_5V"),
                ("2A3", "GND"), ("1Y2", "L_LPWM_5V"), ("2A4", "GND"), ("1Y1", "L_RPWM_5V"),
                ("2OE#", "GND"), ("VCC", "5V"),
            ],
            color="#1e293b",
            notes="Unused inputs 2A1..2A4 tied to GND. V_IH(min)=2.0 V @ VCC=5 V.",
        )
    )
    components.append(
        make_dip_ic(
            "U3", "74HCT244", "Right BTS7960 3.3 V -> 5 V TTL Logic Buffer (DIP-20)",
            pin1_col=11, pin1_row=16, pin_count=20, orientation="V",
            pin_nets=[
                ("1OE#", "GND"), ("1A1", "R_RPWM_3V3"), ("2Y4", "NC_U3_3"), ("1A2", "R_LPWM_3V3"),
                ("2Y3", "NC_U3_5"), ("1A3", "MOT_EN_3V3"), ("2Y2", "NC_U3_7"), ("1A4", "MOT_EN_3V3"),
                ("2Y1", "NC_U3_9"), ("GND", "GND"),
                ("2A1", "GND"), ("1Y4", "R_LEN_5V"), ("2A2", "GND"), ("1Y3", "R_REN_5V"),
                ("2A3", "GND"), ("1Y2", "R_LPWM_5V"), ("2A4", "GND"), ("1Y1", "R_RPWM_5V"),
                ("2OE#", "GND"), ("VCC", "5V"),
            ],
            color="#1e293b",
            notes="Unused inputs 2A1..2A4 tied to GND. V_IH(min)=2.0 V @ VCC=5 V.",
        )
    )
    components.append(
        make_dip_ic(
            "U4", "PCF8574", "I2C 8-bit GPIO Expander (Addr 0x20, 100 kHz max, VDD=3.3 V)",
            pin1_col=17, pin1_row=16, pin_count=16, orientation="V",
            pin_nets=[
                ("A0", "GND"), ("A1", "GND"), ("A2", "GND"), ("P0", "DIP_SW0"),
                ("P1", "DIP_SW1"), ("P2", "DIP_SW2"), ("P3", "DIP_SW3"), ("VSS", "GND"),
                ("P4", "NC_P4"), ("P5", "NC_P5"), ("P6", "NC_P6"), ("P7", "NC_P7"),
                ("INT#", "NC_PCF_INT"), ("SCL", "I2C_SCL"), ("SDA", "I2C_SDA"), ("VDD", "3V3"),
            ],
            color="#312e81",
            notes="A0=A1=A2=GND -> 7-bit address 0x20. Powered from 3.3 V for I2C safety.",
        )
    )

    # Decoupling Caps (100 nF ceramic) close to each DIP IC VCC-GND
    components.append(make_axial("C1", "CAP", "100nF", "U2 74HCT244 VCC decoupling", 6, 27, "5V", 8, 27, "GND", "VCC", "GND", "#2563eb"))
    components.append(make_axial("C2", "CAP", "100nF", "U3 74HCT244 VCC decoupling", 12, 27, "5V", 14, 27, "GND", "VCC", "GND", "#2563eb"))
    components.append(make_axial("C3", "CAP", "100nF", "U4 PCF8574 VDD decoupling", 18, 25, "3V3", 20, 25, "GND", "VDD", "GND", "#2563eb"))

    # Passives neatly aligned in lanes between ICs and below U2/U3/U4
    components.append(
        make_axial("R_MOT", "RESISTOR", "10k", "MOT_EN pull-down to GND (motors OFF at boot)",
                   9, 17, "MOT_EN_3V3", 9, 21, "GND", "EN", "GND", "#b45309")
    )
    components.append(
        make_axial("R_LED", "RESISTOR", "240R", "STATUS_LED current limiter (GPIO42 -> ~5.4 mA)",
                   15, 17, "STATUS_LED_GPIO", 15, 21, "LED_ANODE", "G42", "LED+", "#b45309")
    )
    components.append(
        make_axial("R_SDA", "RESISTOR", "4.7k", "I2C_SDA pull-up to 3.3 V (optional if ToF onboard pull-ups suffice)",
                   22, 16, "3V3", 22, 20, "I2C_SDA", "3V3", "SDA", "#b45309",
                   notes="Check combined parallel pull-up resistance across 5x VL53L0X breakouts before populating.")
    )
    components.append(
        make_axial("R_SCL", "RESISTOR", "4.7k", "I2C_SCL pull-up to 3.3 V (optional if ToF onboard pull-ups suffice)",
                   22, 21, "3V3", 22, 24, "I2C_SCL", "3V3", "SCL", "#b45309")
    )
    components.append(
        make_axial("R_VB1", "RESISTOR", "100k", "VBAT_SENSE top divider (VBAT_PWR -> VBAT_SENSE)",
                   5, 29, "VBAT_PWR", 8, 29, "VBAT_SENSE", "VB+", "ADC", "#b45309",
                   notes="12.6 V * 22/(100+22) = 2.27 V; 16.8 V -> 3.03 V (both 3.3 V safe).")
    )
    components.append(
        make_axial("R_VB2", "RESISTOR", "22k", "VBAT_SENSE bottom divider (VBAT_SENSE -> GND)",
                   10, 29, "VBAT_SENSE", 13, 29, "GND", "ADC", "GND", "#b45309")
    )

    # Central Star-Ground Bus Strip (cols 4..9, row 31 — heavy solder-bridged copper bar)
    star_pads = [Pad(f"SG.{i + 1}", "G", 4 + i, 31, "GND", is_key=(i == 0)) for i in range(6)]
    sg_x0, sg_y = grid_to_mm(4, 31)
    sg_x1, _ = grid_to_mm(9, 31)
    components.append(
        Component(
            ref="BUS_SG",
            kind="BUS",
            value="STAR_GND BUS",
            description="Central low-impedance star-ground solder bridge tying LiPo-, BTS7960 B-, LM2596 IN-, and logic GND",
            pads=star_pads,
            bbox_mm=(sg_x0 - 1.1, sg_y - 1.1, sg_x1 + 1.1, sg_y + 1.1),
            color="#065f46",
            orientation="H",
            notes="Solder-bridge all 6 pads with heavy tinned copper / 20 AWG bare bus wire.",
        )
    )

    # Mid-lower panel harness headers (clear of row-33 bottom row & side edge cols)
    components.append(
        make_jst_xh(
            "J_START_CTRL", "JST-XH-8P", "Rear Panel Harness: Start Btn, TSOP38238 IR, 4-pos DIP (PCF8574 P0..P3)",
            start_col=15, start_row=29, orientation="H", key_side="top",
            pin_specs=[
                ("3V3", "3V3"), ("GND", "GND"), ("BTN", "START_BTN"), ("IR", "IR_RX"),
                ("D0", "DIP_SW0"), ("D1", "DIP_SW1"), ("D2", "DIP_SW2"), ("D3", "DIP_SW3"),
            ],
            color="#6d28d9",
            notes="DIP active-LOW to GND; BTN active-LOW INPUT_PULLUP; TSOP38238 powered from 3.3 V.",
        )
    )
    components.append(
        make_jst_xh(
            "J_STAT_LED", "JST-XH-2P", "External Status LED (via 240 ohm R_LED)",
            start_col=21, start_row=27, orientation="H", key_side="bottom",
            pin_specs=[("A+", "LED_ANODE"), ("GND", "GND")],
            color="#15803d",
        )
    )

    # Bottom Edge Row 33 (Full-width clean rear harness row):
    #   BL (3p) | BTS_L (6p) | BTS_R (6p) | BR (3p) | BUZZER (2p)
    components.append(
        make_jst_xh(
            "J_EDGE_BL", "JST-XH-3P", "TCRT5000 Back-Left (3.3 V! -> ADC1_CH3)",
            start_col=1, start_row=33, orientation="H", key_side="bottom",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("AO", "EDGE_BL")],
            color="#d97706",
        )
    )
    components.append(
        make_jst_xh(
            "J_BTS_L", "JST-XH-6P", "Left BTS7960 Driver (5 V buffered via U2)",
            start_col=5, start_row=33, orientation="H", key_side="bottom",
            pin_specs=[
                ("5V", "5V"), ("GND", "GND"), ("RP", "L_RPWM_5V"),
                ("LP", "L_LPWM_5V"), ("RE", "L_REN_5V"), ("LE", "L_LEN_5V"),
            ],
            color="#0f172a",
        )
    )
    components.append(
        make_jst_xh(
            "J_BTS_R", "JST-XH-6P", "Right BTS7960 Driver (5 V buffered via U3)",
            start_col=12, start_row=33, orientation="H", key_side="bottom",
            pin_specs=[
                ("5V", "5V"), ("GND", "GND"), ("RP", "R_RPWM_5V"),
                ("LP", "R_LPWM_5V"), ("RE", "R_REN_5V"), ("LE", "R_LEN_5V"),
            ],
            color="#0f172a",
        )
    )
    components.append(
        make_jst_xh(
            "J_EDGE_BR", "JST-XH-3P", "TCRT5000 Back-Right (3.3 V! -> ADC1_CH4)",
            start_col=19, start_row=33, orientation="H", key_side="bottom",
            pin_specs=[("3V3", "3V3"), ("GND", "GND"), ("AO", "EDGE_BR")],
            color="#d97706",
        )
    )
    components.append(
        make_jst_xh(
            "J_BUZZER", "JST-XH-2P", "Active Piezo Buzzer (3.3 V <= 20 mA or NPN low-side)",
            start_col=23, start_row=33, orientation="H", key_side="bottom",
            pin_specs=[("BZ", "BUZZER_CTRL"), ("GND", "GND")],
            color="#7c2d12",
        )
    )

    return components, {str(k): v for k, v in sorted(gpio_to_net.items())}


# ---------------------------------------------------------------------------
# Verification Suite
# ---------------------------------------------------------------------------
def rect_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float], tol: float = 0.05) -> bool:
    return not (
        a[2] <= b[0] + tol or b[2] <= a[0] + tol or
        a[3] <= b[1] + tol or b[3] <= a[1] + tol
    )


def verify_board(cfg: FirmwarePinConfig, components: List[Component]) -> Tuple[List[str], List[str]]:
    errors: List[str] = []
    notes: List[str] = []

    # 1. Firmware pins.h check
    pin_errs, pin_notes = check_firmware_pins(cfg)
    errors.extend(pin_errs)
    notes.extend(pin_notes)

    # 2. Board bounds & grid check
    pad_owner: Dict[Tuple[int, int], str] = {}
    for comp in components:
        x0, y0, x1, y1 = comp.bbox_mm
        if x0 < -0.05 or y0 < -0.05 or x1 > BOARD_W_MM + 0.05 or y1 > BOARD_H_MM + 0.05:
            errors.append(
                f"Component {comp.ref} bbox ({x0:.2f}, {y0:.2f}, {x1:.2f}, {y1:.2f}) exceeds {BOARD_W_MM}x{BOARD_H_MM} mm board"
            )
        for pad in comp.pads:
            if not (0 <= pad.col < GRID_COLS and 0 <= pad.row < GRID_ROWS):
                errors.append(f"Pad {comp.ref}.{pad.pin_id} at ({pad.col},{pad.row}) outside {GRID_COLS}x{GRID_ROWS} grid")
            key = (pad.col, pad.row)
            if key in pad_owner:
                errors.append(f"Shared hole ({pad.col},{pad.row}) between {pad_owner[key]} and {comp.ref}.{pad.pin_id}")
            else:
                pad_owner[key] = f"{comp.ref}.{pad.pin_id}"

    # 3. Pairwise physical footprint overlap check
    checked_pairs = 0
    overlaps = 0
    for i in range(len(components)):
        a = components[i]
        if not a.check_overlap:
            continue
        for j in range(i + 1, len(components)):
            b = components[j]
            if not b.check_overlap:
                continue
            checked_pairs += 1
            if rect_overlap(a.bbox_mm, b.bbox_mm):
                overlaps += 1
                errors.append(
                    f"Footprint overlap: {a.ref} {tuple(round(v, 2) for v in a.bbox_mm)} "
                    f"<-> {b.ref} {tuple(round(v, 2) for v in b.bbox_mm)}"
                )
    notes.append(f"Footprint checks: {len(components)} components, {checked_pairs} pairs, {overlaps} overlaps, {len(pad_owner)} unique holes")

    # 4. Netlist connectivity & electrical safety invariants
    nets: Dict[str, List[str]] = {}
    for comp in components:
        for pad in comp.pads:
            nets.setdefault(pad.net, []).append(f"{comp.ref}.{pad.pin_id}")

    # Every non-NC net must connect at least 2 pins
    for net, nodes in sorted(nets.items()):
        if net.startswith("NC_"):
            if len(nodes) != 1:
                errors.append(f"No-connect net {net} unexpectedly connects multiple pins: {nodes}")
        else:
            if len(nodes) < 2:
                errors.append(f"Dangling net {net}: only 1 endpoint {nodes}")

    # Check PSRAM GPIO 33-37 are strictly unconnected
    for g in sorted(PSRAM_DNC_GPIOS):
        nc_key = f"NC_PSRAM_G{g}"
        if nc_key in nets and len(nets[nc_key]) != 1:
            errors.append(f"Octal PSRAM pad GPIO{g} is connected: {nets[nc_key]}")
    u1_dnc_psram = [p.label for p in components[0].pads if p.is_dnc and p.net.startswith("NC_PSRAM_")]
    if len(u1_dnc_psram) < 3:
        errors.append(f"Expected explicit PSRAM DNC pads (GPIO 35-37) on U1, got {u1_dnc_psram}")

    # Verify required functional nets
    required_nets = [
        "3V3", "5V", "GND", "VBAT_PWR", "VBAT_SENSE",
        "EDGE_FL", "EDGE_FR", "EDGE_ML", "EDGE_MR", "EDGE_BL", "EDGE_BR",
        "I2C_SDA", "I2C_SCL",
        "TOF_XSHUT_0", "TOF_XSHUT_1", "TOF_XSHUT_2", "TOF_XSHUT_3", "TOF_XSHUT_4",
        "L_RPWM_3V3", "L_LPWM_3V3", "R_RPWM_3V3", "R_LPWM_3V3", "MOT_EN_3V3",
        "L_RPWM_5V", "L_LPWM_5V", "L_REN_5V", "L_LEN_5V",
        "R_RPWM_5V", "R_LPWM_5V", "R_REN_5V", "R_LEN_5V",
        "START_BTN", "IR_RX", "STATUS_LED_GPIO", "LED_ANODE", "BUZZER_CTRL",
        "DIP_SW0", "DIP_SW1", "DIP_SW2", "DIP_SW3",
    ]
    for rn in required_nets:
        if rn not in nets:
            errors.append(f"Missing required net: {rn}")

    # Check critical safety passives exist on exact nets
    def _has_comp_nets(ref: str, expected: set[str]) -> bool:
        for c in components:
            if c.ref == ref:
                return {p.net for p in c.pads} == expected
        return False

    for ref, expected in [
        ("R_VB1", {"VBAT_PWR", "VBAT_SENSE"}),
        ("R_VB2", {"VBAT_SENSE", "GND"}),
        ("R_MOT", {"MOT_EN_3V3", "GND"}),
        ("R_LED", {"STATUS_LED_GPIO", "LED_ANODE"}),
        ("R_SDA", {"3V3", "I2C_SDA"}),
        ("R_SCL", {"3V3", "I2C_SCL"}),
    ]:
        if not _has_comp_nets(ref, expected):
            errors.append(f"Safety/pull passive {ref} missing or miswired (expected nets {sorted(expected)})")

    # Verify TCRT5000 headers are strictly powered by 3V3 (never 5V!)
    for c in components:
        if c.ref.startswith("J_EDGE_"):
            cnets = {p.net for p in c.pads}
            if "5V" in cnets or "3V3" not in cnets:
                errors.append(f"TCRT5000 header {c.ref} MUST be 3V3 powered (got {sorted(cnets)})")

    # Verify PCF8574 A0-A2 = GND (addr 0x20) and VDD = 3V3
    u4 = next((c for c in components if c.ref == "U4"), None)
    if u4 is None:
        errors.append("Missing PCF8574 (U4)")
    else:
        pmap = {p.label: p.net for p in u4.pads}
        if not (pmap.get("A0") == "GND" and pmap.get("A1") == "GND" and pmap.get("A2") == "GND"):
            errors.append("PCF8574 A0..A2 must all connect to GND for I2C address 0x20")
        if pmap.get("VDD") != "3V3":
            errors.append("PCF8574 VDD must connect to 3V3 for safe I2C levels")

    active_nets = sum(1 for k in nets if not k.startswith("NC_"))
    notes.append(f"Netlist checks: {active_nets} active nets, {len(nets) - active_nets} explicit NC pins, 0 dangling nets")
    return errors, notes


# ---------------------------------------------------------------------------
# Netlist JSON Export
# ---------------------------------------------------------------------------
def build_netlist_json(cfg: FirmwarePinConfig, components: List[Component], gpio_map: Dict[str, str]) -> dict:
    nets: Dict[str, List[dict]] = {}
    comp_entries = []
    for comp in components:
        comp_entries.append({
            "ref": comp.ref,
            "kind": comp.kind,
            "value": comp.value,
            "description": comp.description,
            "orientation": comp.orientation,
            "bbox_mm": [round(v, 2) for v in comp.bbox_mm],
            "notes": comp.notes,
            "pins": [
                {
                    "pin": pad.pin_id,
                    "label": pad.label,
                    "col": pad.col,
                    "row": pad.row,
                    "x_mm": round(pad.xy_mm[0], 2),
                    "y_mm": round(pad.xy_mm[1], 2),
                    "net": pad.net,
                    "dnc": pad.is_dnc,
                }
                for pad in comp.pads
            ],
        })
        for pad in comp.pads:
            if not pad.net.startswith("NC_"):
                nets.setdefault(pad.net, []).append({
                    "ref": comp.ref,
                    "pin": pad.pin_id,
                    "label": pad.label,
                    "col": pad.col,
                    "row": pad.row,
                })

    return {
        "board": {
            "name": "Yantra X Autonomous Akhada — ESP32-S3 Carrier Perfboard",
            "width_mm": BOARD_W_MM,
            "height_mm": BOARD_H_MM,
            "pitch_mm": PITCH_MM,
            "grid_cols": GRID_COLS,
            "grid_rows": GRID_ROWS,
            "origin_mm": [round(GRID_X0_MM, 2), round(GRID_Y0_MM, 2)],
        },
        "source_header": "firmware/include/pins.h",
        "i2c_config": {
            "clock_hz": cfg.i2c_clock_hz,
            "pcf8574_addr_7bit": f"0x{cfg.i2c_addr_pcf8574:02X}",
            "tof_addresses_7bit": [f"0x{cfg.tof_base_addr + i:02X}" for i in range(len(cfg.tof_xshut))],
            "tof_angles_deg": cfg.tof_angles_deg,
        },
        "forbidden_gpios_n16r8": sorted(FORBIDDEN_GPIOS),
        "psram_dnc_gpios": sorted(PSRAM_DNC_GPIOS),
        "gpio_to_net": {f"GPIO{k}": v for k, v in sorted(((int(k), v) for k, v in gpio_map.items()))},
        "components": comp_entries,
        "nets": {k: nets[k] for k in sorted(nets)},
    }


# ---------------------------------------------------------------------------
# Routing Helper (Minimum Spanning Tree per Net for Solder-Side Guide)
# ---------------------------------------------------------------------------
def net_color(net: str) -> str:
    if net == "GND":
        return "#16a34a"
    if net == "3V3":
        return "#ea580c"
    if net == "5V":
        return "#dc2626"
    if net == "VBAT_PWR":
        return "#991b1b"
    if net == "VBAT_SENSE":
        return "#a16207"
    if net in ("I2C_SDA", "I2C_SCL"):
        return "#0284c7"
    if net.startswith("TOF_XSHUT"):
        return "#0891b2"
    if net.startswith("EDGE_"):
        return "#d97706"
    if "PWM" in net or "MOT_EN" in net or "REN" in net or "LEN" in net:
        return "#475569"
    if net.startswith("DIP_SW"):
        return "#7c3aed"
    return "#334155"


def mst_edges(pts: List[Tuple[float, float]]) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Manhattan-length Prim MST for clean point-to-point perfboard wire guide."""
    n = len(pts)
    if n < 2:
        return []
    used = [False] * n
    used[0] = True
    edges: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    for _ in range(n - 1):
        best_d = float("inf")
        best_pair = (0, 0)
        for i in range(n):
            if not used[i]:
                continue
            for j in range(n):
                if used[j]:
                    continue
                d = abs(pts[i][0] - pts[j][0]) + abs(pts[i][1] - pts[j][1])
                if d < best_d:
                    best_d = d
                    best_pair = (i, j)
        used[best_pair[1]] = True
        edges.append((pts[best_pair[0]], pts[best_pair[1]]))
    return edges


# ---------------------------------------------------------------------------
# 1:1 mm SVG Generators (Top Component-Side & Mirrored Bottom Solder-Side)
# ---------------------------------------------------------------------------
def _xml_esc(s: str) -> str:
    return (
        s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def render_svg(
    cfg: FirmwarePinConfig,
    components: List[Component],
    side: str,  # "top" or "bottom"
) -> str:
    mirror = side == "bottom"
    pad_l, pad_t, pad_r, pad_b = 14.0, 16.0, 14.0, 24.0
    total_w = BOARD_W_MM + pad_l + pad_r
    total_h = BOARD_H_MM + pad_t + pad_b

    def bx(x_mm: float) -> float:
        return pad_l + (BOARD_W_MM - x_mm if mirror else x_mm)

    def by(y_mm: float) -> float:
        return pad_t + y_mm

    title = (
        "Yantra X Autonomous Akhada — Carrier Perfboard 70x90 mm (TOP / Component Side, 1:1)"
        if not mirror else
        "Yantra X Autonomous Akhada — Carrier Perfboard 70x90 mm (BOTTOM / Mirrored Solder Side, 1:1)"
    )

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{total_w:.2f}mm" height="{total_h:.2f}mm" '
        f'viewBox="0 0 {total_w:.2f} {total_h:.2f}" role="img" aria-label="{_xml_esc(title)}">',
        f"<title>{_xml_esc(title)}</title>",
        '<rect x="0" y="0" width="100%" height="100%" fill="#ffffff"/>',
        # Header title
        f'<text x="{pad_l:.2f}" y="6.8" font-family="Arial, Helvetica, sans-serif" font-size="3.1" '
        f'font-weight="700" fill="#0f172a">{_xml_esc(title)}</text>',
        f'<text x="{pad_l:.2f}" y="11.2" font-family="Arial, Helvetica, sans-serif" font-size="2.0" fill="#475569">'
        f'FR-4 2.54 mm pitch ({GRID_COLS}x{GRID_ROWS} holes) | Print at 100% scale (NO fit-to-page) | '
        f'{"MIRRORED VIEW: looking directly at solder pads" if mirror else "VIEW FROM ABOVE: component bodies &amp; silkscreen"}'
        f'</text>',
        # Board outline
        f'<rect x="{pad_l:.2f}" y="{pad_t:.2f}" width="{BOARD_W_MM:.2f}" height="{BOARD_H_MM:.2f}" '
        f'rx="1.2" fill="{"#0c3324" if mirror else "#0f4c35"}" stroke="#062c1e" stroke-width="0.45"/>',
        # 4 corner mounting hole marks (3.0 mm clearance visual guide)
    ]
    for mx, my in [(2.2, 2.2), (BOARD_W_MM - 2.2, 2.2), (2.2, BOARD_H_MM - 2.2), (BOARD_W_MM - 2.2, BOARD_H_MM - 2.2)]:
        # Only draw faint ring outside pad holes
        lines.append(
            f'<circle cx="{bx(mx):.2f}" cy="{by(my):.2f}" r="1.1" fill="none" stroke="#94a3b8" '
            f'stroke-width="0.2" stroke-dasharray="0.5,0.4"/>'
        )

    # Grid holes (27x35)
    lines.append('<g id="grid-holes">')
    for r in range(GRID_ROWS):
        for c in range(GRID_COLS):
            gx, gy = grid_to_mm(c, r)
            cx, cy = bx(gx), by(gy)
            lines.append(f'<circle cx="{cx:.2f}" cy="{cy:.2f}" r="0.68" fill="#cbd5e1" fill-opacity="0.25"/>')
            lines.append(f'<circle cx="{cx:.2f}" cy="{by(gy):.2f}" r="0.34" fill="#062016"/>')
    lines.append("</g>")

    # Row / col indices along board perimeter
    lines.append('<g id="grid-indices" font-family="monospace" font-size="1.45" fill="#64748b">')
    for c in range(0, GRID_COLS, 2):
        gx, _ = grid_to_mm(c, 0)
        lines.append(f'<text x="{bx(gx):.2f}" y="{pad_t - 1.4:.2f}" text-anchor="middle">{c}</text>')
        lines.append(f'<text x="{bx(gx):.2f}" y="{pad_t + BOARD_H_MM + 2.6:.2f}" text-anchor="middle">{c}</text>')
    for r in range(0, GRID_ROWS, 2):
        _, gy = grid_to_mm(0, r)
        lines.append(f'<text x="{pad_l - 1.6:.2f}" y="{by(gy) + 0.5:.2f}" text-anchor="end">{r}</text>')
        lines.append(f'<text x="{pad_l + BOARD_W_MM + 1.6:.2f}" y="{by(gy) + 0.5:.2f}" text-anchor="start">{r}</text>')
    lines.append("</g>")

    # Bottom side: point-to-point routing guide (MST wires per net)
    if mirror:
        nets_pts: Dict[str, List[Tuple[float, float]]] = {}
        for comp in components:
            for pad in comp.pads:
                if not pad.net.startswith("NC_"):
                    px, py = pad.xy_mm
                    nets_pts.setdefault(pad.net, []).append((bx(px), by(py)))
        lines.append('<g id="routing-wires" fill="none" stroke-linecap="round">')
        # Draw thicker rails first, then signal wires
        order = sorted(
            nets_pts.keys(),
            key=lambda n: (0 if n == "GND" else 1 if n in ("3V3", "5V", "VBAT_PWR") else 2, n),
        )
        for net in order:
            pts = nets_pts[net]
            col = net_color(net)
            sw = 0.62 if net in ("GND", "5V", "3V3", "VBAT_PWR") else 0.34
            dash = ' stroke-dasharray="1.1,0.5"' if net in ("I2C_SDA", "I2C_SCL") else ""
            for (x1, y1), (x2, y2) in mst_edges(pts):
                # Subtle orthogonal-biased elbow path for readability on perfboard
                xm = (x1 + x2) / 2.0
                if abs(x2 - x1) < 0.1 or abs(y2 - y1) < 0.1:
                    lines.append(
                        f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" '
                        f'stroke="{col}" stroke-width="{sw:.2f}" stroke-opacity="0.88"{dash}/>'
                    )
                else:
                    lines.append(
                        f'<polyline points="{x1:.2f},{y1:.2f} {xm:.2f},{y1:.2f} {xm:.2f},{y2:.2f} {x2:.2f},{y2:.2f}" '
                        f'stroke="{col}" stroke-width="{sw:.2f}" stroke-opacity="0.82"{dash}/>'
                    )
        lines.append("</g>")

    # Component outlines (solid silkscreen on top; faint dashed reference on bottom)
    lines.append('<g id="components">')
    for comp in components:
        x0, y0, x1, y1 = comp.bbox_mm
        rx0 = min(bx(x0), bx(x1))
        rx1 = max(bx(x0), bx(x1))
        ry0, ry1 = by(y0), by(y1)
        rw, rh = rx1 - rx0, ry1 - ry0

        if not mirror:
            fill_op = "0.22" if comp.kind == "MCU_SOCKET" else "0.28" if comp.kind == "DIP_IC" else "0.32"
            lines.append(
                f'<rect x="{rx0:.2f}" y="{ry0:.2f}" width="{rw:.2f}" height="{rh:.2f}" rx="0.6" '
                f'fill="{comp.color}" fill-opacity="{fill_op}" stroke="#f8fafc" stroke-width="0.32"/>'
            )
            # Highlight JST-XH polarization notch / tab side visually
            if comp.kind == "JST_XH":
                p1x, p1y = bx(comp.pads[0].xy_mm[0]), by(comp.pads[0].xy_mm[1])
                lines.append(
                    f'<circle cx="{p1x:.2f}" cy="{p1y:.2f}" r="1.05" fill="none" stroke="#fde047" stroke-width="0.28"/>'
                )
            # Pin-1 notch on DIP ICs
            if comp.kind == "DIP_IC":
                midx = (rx0 + rx1) / 2.0
                lines.append(
                    f'<path d="M {midx - 1.1:.2f} {ry0:.2f} A 1.1 1.1 0 0 0 {midx + 1.1:.2f} {ry0:.2f}" '
                    f'fill="none" stroke="#fde047" stroke-width="0.32"/>'
                )
        else:
            lines.append(
                f'<rect x="{rx0:.2f}" y="{ry0:.2f}" width="{rw:.2f}" height="{rh:.2f}" rx="0.4" '
                f'fill="none" stroke="#e2e8f0" stroke-width="0.18" stroke-dasharray="1.0,0.8" stroke-opacity="0.55"/>'
            )

        # Component ref + value labels (top side prominent; bottom side subtle)
        cx_mid, cy_mid = (rx0 + rx1) / 2.0, (ry0 + ry1) / 2.0
        if comp.kind == "MCU_SOCKET":
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{cy_mid - 2.0:.2f}" text-anchor="middle" font-family="Arial, sans-serif" '
                f'font-size="2.6" font-weight="700" fill="#f8fafc" fill-opacity="{"0.95" if not mirror else "0.45"}">'
                f'U1: ESP32-S3-DevKitC-1 (N16R8)</text>'
            )
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{cy_mid + 1.0:.2f}" text-anchor="middle" font-family="monospace" '
                f'font-size="1.55" fill="#fecaca" fill-opacity="{"0.95" if not mirror else "0.6"}">'
                f'DO NOT CONNECT: GPIO 33-37 (Octal PSRAM)</text>'
            )
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{cy_mid + 3.4:.2f}" text-anchor="middle" font-family="monospace" '
                f'font-size="1.35" fill="#e2e8f0" fill-opacity="{"0.9" if not mirror else "0.5"}">'
                f'{_xml_esc("<- USB-C   |   ANTENNA ->" if not mirror else "<- ANTENNA   |   USB-C ->")}</text>'
            )
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{cy_mid + 5.6:.2f}" text-anchor="middle" font-family="monospace" '
                f'font-size="1.05" fill="#fde68a" fill-opacity="{"0.85" if not mirror else "0.4"}">'
                f'G33-G34 internal/unexposed (DNC if clone exposes)</text>'
            )
        elif comp.kind == "DIP_IC":
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{cy_mid - 0.8:.2f}" text-anchor="middle" font-family="Arial, sans-serif" '
                f'font-size="2.0" font-weight="700" fill="#f8fafc" fill-opacity="{"0.95" if not mirror else "0.55"}">{comp.ref}</text>'
            )
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{cy_mid + 1.4:.2f}" text-anchor="middle" font-family="monospace" '
                f'font-size="1.2" fill="#e2e8f0" fill-opacity="{"0.9" if not mirror else "0.5"}">{comp.value}</text>'
            )
        elif comp.kind == "BUS":
            if mirror:
                # Heavy copper bridge bar on solder side
                p0x, p0y = bx(comp.pads[0].xy_mm[0]), by(comp.pads[0].xy_mm[1])
                p1x, p1y = bx(comp.pads[-1].xy_mm[0]), by(comp.pads[-1].xy_mm[1])
                lines.append(
                    f'<line x1="{p0x:.2f}" y1="{p0y:.2f}" x2="{p1x:.2f}" y2="{p1y:.2f}" '
                    f'stroke="#22c55e" stroke-width="1.45" stroke-linecap="round"/>'
                )
            lines.append(
                f'<text x="{cx_mid:.2f}" y="{ry0 - 0.6:.2f}" text-anchor="middle" font-family="Arial, sans-serif" '
                f'font-size="1.4" font-weight="700" fill="#bbf7d0">{comp.value}</text>'
            )
        elif comp.kind in ("RESISTOR", "CAP"):
            lbl = f"{comp.ref} {comp.value}"
            if comp.orientation == "V":
                lines.append(
                    f'<text x="{cx_mid:.2f}" y="{cy_mid:.2f}" text-anchor="middle" dominant-baseline="middle" '
                    f'font-family="monospace" font-size="1.15" fill="#fef3c7" '
                    f'transform="rotate(-90 {cx_mid:.2f} {cy_mid:.2f})">{_xml_esc(lbl)}</text>'
                )
            else:
                lines.append(
                    f'<text x="{cx_mid:.2f}" y="{ry0 - 0.45:.2f}" text-anchor="middle" font-family="monospace" '
                    f'font-size="1.15" fill="#fef3c7">{_xml_esc(lbl)}</text>'
                )
        elif comp.kind == "JST_XH":
            # Keep ref label cleanly separated from neighboring passives and BUS_SG
            if comp.orientation == "H":
                if y0 < 10 or comp.pads[0].row >= 32:
                    ly = ry1 + 1.60
                else:
                    ly = ry0 - 0.65
                lines.append(
                    f'<text x="{cx_mid:.2f}" y="{ly:.2f}" text-anchor="middle" font-family="Arial, sans-serif" '
                    f'font-size="1.30" font-weight="700" fill="#f8fafc">{_xml_esc(comp.ref)}</text>'
                )
            else:
                is_left_on_view = cx_mid < pad_l + BOARD_W_MM / 2.0
                # Place rotated label in outer clear band of connector housing / edge
                lx = rx0 - 0.90 if is_left_on_view else rx1 + 0.90
                rot = -90 if is_left_on_view else 90
                lines.append(
                    f'<text x="{lx:.2f}" y="{cy_mid:.2f}" text-anchor="middle" dominant-baseline="middle" '
                    f'font-family="Arial, sans-serif" font-size="1.15" font-weight="700" fill="#f8fafc" '
                    f'transform="rotate({rot} {lx:.2f} {cy_mid:.2f})">{_xml_esc(comp.ref)}</text>'
                )
    lines.append("</g>")

    # Pads + Pin Silkscreen Labels + Red X DNC marks
    lines.append('<g id="pads">')
    for comp in components:
        for pad in comp.pads:
            px, py = bx(pad.xy_mm[0]), by(pad.xy_mm[1])
            pcol = "#ef4444" if pad.is_dnc and pad.net.startswith("NC_PSRAM_") else "#fbbf24" if pad.is_key else "#e2e8f0"
            if not mirror and pad.net == "GND":
                pcol = "#4ade80"
            elif not mirror and pad.net == "3V3":
                pcol = "#fb923c"
            elif not mirror and pad.net == "5V":
                pcol = "#f87171"

            if pad.is_key:
                lines.append(
                    f'<rect x="{px - 0.85:.2f}" y="{py - 0.85:.2f}" width="1.70" height="1.70" '
                    f'fill="{pcol}" stroke="#0f172a" stroke-width="0.16"/>'
                )
            else:
                lines.append(
                    f'<circle cx="{px:.2f}" cy="{py:.2f}" r="0.78" fill="{pcol}" stroke="#0f172a" stroke-width="0.16"/>'
                )
            lines.append(f'<circle cx="{px:.2f}" cy="{py:.2f}" r="0.33" fill="#0f172a"/>')

            # Explicit DNC cross on PSRAM (33-37) and forbidden GPIOs
            if pad.is_dnc and pad.net.startswith("NC_PSRAM_"):
                lines.append(
                    f'<path d="M {px - 1.05:.2f} {py - 1.05:.2f} L {px + 1.05:.2f} {py + 1.05:.2f} '
                    f'M {px + 1.05:.2f} {py - 1.05:.2f} L {px - 1.05:.2f} {py + 1.05:.2f}" '
                    f'stroke="#ef4444" stroke-width="0.35"/>'
                )
            elif pad.is_dnc:
                lines.append(
                    f'<path d="M {px - 0.72:.2f} {py - 0.72:.2f} L {px + 0.72:.2f} {py + 0.72:.2f} '
                    f'M {px + 0.72:.2f} {py - 0.72:.2f} L {px - 0.72:.2f} {py + 0.72:.2f}" '
                    f'stroke="#94a3b8" stroke-width="0.22"/>'
                )

            # Tiny legible silkscreen pin label on top view for U1
            if not mirror and comp.kind == "MCU_SOCKET":
                is_j3 = pad.pin_id.startswith("J3.")
                ly = py + 1.85 if is_j3 else py - 1.35
                txt_col = "#fca5a5" if pad.net.startswith("NC_PSRAM_") else "#cbd5e1" if pad.is_dnc else "#f8fafc"
                lines.append(
                    f'<text x="{px:.2f}" y="{ly:.2f}" text-anchor="middle" font-family="monospace" '
                    f'font-size="0.95" fill="{txt_col}">{_xml_esc(pad.label)}</text>'
                )
            elif not mirror and comp.kind == "JST_XH":
                if comp.orientation == "H":
                    ly = py + 1.65 if pad.row < 5 else py - 1.15
                    lines.append(
                        f'<text x="{px:.2f}" y="{ly:.2f}" text-anchor="middle" font-family="monospace" '
                        f'font-size="0.88" fill="#fef08a">{_xml_esc(pad.label)}</text>'
                    )
                else:
                    is_left_pad = pad.col < GRID_COLS // 2
                    lx = px + 1.25 if is_left_pad else px - 1.25
                    anchor = "start" if is_left_pad else "end"
                    lines.append(
                        f'<text x="{lx:.2f}" y="{py + 0.3:.2f}" text-anchor="{anchor}" font-family="monospace" '
                        f'font-size="0.88" fill="#fef08a">{_xml_esc(pad.label)}</text>'
                    )
    lines.append("</g>")

    # ------------------------------------------------------------------
    # Bottom Margin: 50.0 mm Calibration Scale-Check Bar + Color Legend
    # ------------------------------------------------------------------
    sb_x = pad_l
    sb_y = pad_t + BOARD_H_MM + 9.0
    lines.append('<g id="scale-bar">')
    lines.append(f'<line x1="{sb_x:.2f}" y1="{sb_y:.2f}" x2="{sb_x + 50.0:.2f}" y2="{sb_y:.2f}" stroke="#0f172a" stroke-width="0.55"/>')
    for tick in (0, 10, 20, 25, 30, 40, 50):
        th = 2.6 if tick in (0, 25, 50) else 1.5
        lines.append(f'<line x1="{sb_x + tick:.2f}" y1="{sb_y - th / 2:.2f}" x2="{sb_x + tick:.2f}" y2="{sb_y + th / 2:.2f}" stroke="#0f172a" stroke-width="0.4"/>')
        if tick in (0, 25, 50):
            lines.append(f'<text x="{sb_x + tick:.2f}" y="{sb_y + 3.6:.2f}" text-anchor="middle" font-family="monospace" font-size="1.7" fill="#0f172a">{tick}</text>')
    lines.append(
        f'<text x="{sb_x + 25.0:.2f}" y="{sb_y - 2.3:.2f}" text-anchor="middle" font-family="Arial, sans-serif" '
        f'font-size="1.8" font-weight="700" fill="#0f172a">50.0 mm SCALE CHECK BAR (verify with ruler before drilling/soldering)</text>'
    )
    lines.append(
        f'<text x="{sb_x + 53.5:.2f}" y="{sb_y + 0.6:.2f}" font-family="monospace" font-size="1.6" fill="#475569">'
        f'Board: {BOARD_W_MM:.1f} x {BOARD_H_MM:.1f} mm | I2C: {cfg.i2c_clock_hz // 1000} kHz | PCF8574: 0x{cfg.i2c_addr_pcf8574:02X}</text>'
    )
    # Compact legend strip
    leg_y = sb_y + 7.5
    legend_items = [
        ("#16a34a", "GND / STAR_GND"),
        ("#dc2626", "5V (LM2596)"),
        ("#ea580c", "3V3 (TCRT5000/ToF/PCF)"),
        ("#0284c7", "I2C SDA/SCL"),
        ("#d97706", "EDGE ADC1"),
        ("#ef4444", "DNC PSRAM G33-37"),
    ]
    lx = sb_x
    for lcol, ltxt in legend_items:
        lines.append(f'<rect x="{lx:.2f}" y="{leg_y - 1.5:.2f}" width="2.5" height="1.8" fill="{lcol}"/>')
        lines.append(f'<text x="{lx + 3.2:.2f}" y="{leg_y:.2f}" font-family="Arial, sans-serif" font-size="1.5" fill="#0f172a">{_xml_esc(ltxt)}</text>')
        lx += len(ltxt) * 0.85 + 6.5
    lines.append("</g>")

    lines.append("</svg>")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# Pillow Preview PNG Renderer (for visual inspection before commit)
# ---------------------------------------------------------------------------
def render_preview_png(cfg: FirmwarePinConfig, components: List[Component], out_path: pathlib.Path) -> None:
    from PIL import Image, ImageDraw, ImageFont

    px_per_mm = 11.0
    gap_mm = 10.0
    margin_mm = 8.0
    img_w = int((BOARD_W_MM * 2 + gap_mm + margin_mm * 2) * px_per_mm)
    img_h = int((BOARD_H_MM + 24.0) * px_per_mm)

    img = Image.new("RGB", (img_w, img_h), (248, 250, 252))
    draw = ImageDraw.Draw(img)
    try:
        font_sm = ImageFont.truetype("C:/Windows/Fonts/consola.ttf", 12)
        font_md = ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", 16)
        font_lg = ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", 20)
    except OSError:
        font_sm = font_md = font_lg = ImageFont.load_default()

    draw.text((int(margin_mm * px_per_mm), 12), "Yantra X Carrier Perfboard 70x90 mm (Left: TOP Component Side | Right: BOTTOM Mirrored Solder Side)", fill=(15, 23, 42), font=font_lg)

    for side_idx, side in enumerate(("top", "bottom")):
        mirror = side == "bottom"
        ox_mm = margin_mm + side_idx * (BOARD_W_MM + gap_mm)
        oy_mm = 14.0

        def tx(x_mm: float) -> int:
            return int((ox_mm + (BOARD_W_MM - x_mm if mirror else x_mm)) * px_per_mm)

        def ty(y_mm: float) -> int:
            return int((oy_mm + y_mm) * px_per_mm)

        label = "TOP — Component Side (1:1 silkscreen)" if not mirror else "BOTTOM — Mirrored Solder Side (routing)"
        draw.text((int(ox_mm * px_per_mm), int((oy_mm - 3.6) * px_per_mm)), label, fill=(30, 41, 59), font=font_md)

        # FR-4 board
        bx0, by0 = int(ox_mm * px_per_mm), int(oy_mm * px_per_mm)
        bx1, by1 = int((ox_mm + BOARD_W_MM) * px_per_mm), int((oy_mm + BOARD_H_MM) * px_per_mm)
        draw.rectangle([bx0, by0, bx1, by1], fill=(12, 51, 36) if mirror else (15, 76, 53), outline=(6, 44, 30), width=3)

        # Holes
        for r in range(GRID_ROWS):
            for c in range(GRID_COLS):
                gx, gy = grid_to_mm(c, r)
                cx, cy = tx(gx), ty(gy)
                draw.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=(45, 98, 76))
                draw.ellipse([cx - 2, cy - 2, cx + 2, cy + 2], fill=(8, 30, 22))

        # Routing MST on bottom
        if mirror:
            nets_pts: Dict[str, List[Tuple[int, int]]] = {}
            for comp in components:
                for pad in comp.pads:
                    if not pad.net.startswith("NC_"):
                        px, py = pad.xy_mm
                        nets_pts.setdefault(pad.net, []).append((tx(px), ty(py)))
            for net in sorted(nets_pts.keys()):
                col_hex = net_color(net)
                rgb = tuple(int(col_hex[i : i + 2], 16) for i in (1, 3, 5))
                w = 4 if net in ("GND", "5V", "3V3", "VBAT_PWR") else 2
                for p1, p2 in mst_edges([(float(a), float(b)) for a, b in nets_pts[net]]):
                    xm = (p1[0] + p2[0]) / 2.0
                    draw.line([(p1[0], p1[1]), (xm, p1[1]), (xm, p2[1]), (p2[0], p2[1])], fill=rgb, width=w)

        # Components
        for comp in components:
            x0, y0, x1, y1 = comp.bbox_mm
            rx0, rx1 = sorted([tx(x0), tx(x1)])
            ry0, ry1 = sorted([ty(y0), ty(y1)])
            c_rgb = tuple(int(comp.color[i : i + 2], 16) for i in (1, 3, 5))
            if not mirror:
                fill_rgb = tuple(int(c_rgb[k] * 0.55 + 15 * 0.45) for k in range(3))
                draw.rectangle([rx0, ry0, rx1, ry1], fill=fill_rgb, outline=(248, 250, 252), width=2)
            else:
                draw.rectangle([rx0, ry0, rx1, ry1], outline=(203, 213, 225), width=1)
            mx, my = (rx0 + rx1) // 2, (ry0 + ry1) // 2
            if comp.kind == "MCU_SOCKET":
                draw.text((mx, my - 10), "U1: ESP32-S3-DevKitC-1", fill=(255, 255, 255), font=font_md, anchor="mm")
                draw.text((mx, my + 12), "DNC: GPIO 33-37 (PSRAM)", fill=(254, 202, 202), font=font_sm, anchor="mm")
            elif comp.kind == "DIP_IC":
                draw.text((mx, my - 10), comp.ref, fill=(255, 255, 255), font=font_md, anchor="mm")
                draw.text((mx, my + 10), comp.value, fill=(226, 232, 240), font=font_sm, anchor="mm")
            elif comp.kind == "BUS":
                if mirror:
                    draw.line([(tx(comp.pads[0].xy_mm[0]), ty(comp.pads[0].xy_mm[1])),
                               (tx(comp.pads[-1].xy_mm[0]), ty(comp.pads[-1].xy_mm[1]))], fill=(34, 197, 94), width=8)
                draw.text((mx, ry0 - 10), comp.value, fill=(187, 247, 208), font=font_sm, anchor="mm")
            elif comp.kind == "JST_XH" and not mirror:
                if comp.orientation == "H":
                    ly = ry1 + 10 if (y0 < 10 or comp.pads[0].row >= 32) else ry0 - 9
                    draw.text((mx, ly), comp.ref, fill=(248, 250, 252), font=font_sm, anchor="mm")
                else:
                    short = comp.ref.replace("J_", "")
                    is_l = mx < (bx0 + bx1) // 2
                    lx = rx1 + 4 if is_l else rx0 - 4
                    draw.text((lx, my), short, fill=(248, 250, 252), font=font_sm, anchor="lm" if is_l else "rm")
            elif comp.kind in ("RESISTOR", "CAP") and not mirror:
                draw.text((mx, my), comp.ref, fill=(254, 243, 199), font=font_sm, anchor="mm")

        # Pads & red DNC marks
        for comp in components:
            for pad in comp.pads:
                cx, cy = tx(pad.xy_mm[0]), ty(pad.xy_mm[1])
                if pad.is_dnc and pad.net.startswith("NC_PSRAM_"):
                    col = (239, 68, 68)
                elif pad.is_key:
                    col = (251, 191, 36)
                elif not mirror and pad.net == "GND":
                    col = (74, 222, 128)
                elif not mirror and pad.net == "3V3":
                    col = (251, 146, 60)
                elif not mirror and pad.net == "5V":
                    col = (248, 113, 113)
                else:
                    col = (226, 232, 240)
                if pad.is_key:
                    draw.rectangle([cx - 7, cy - 7, cx + 7, cy + 7], fill=col, outline=(15, 23, 42), width=1)
                else:
                    draw.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=col, outline=(15, 23, 42), width=1)
                draw.ellipse([cx - 2, cy - 2, cx + 2, cy + 2], fill=(15, 23, 42))
                if pad.is_dnc and pad.net.startswith("NC_PSRAM_"):
                    draw.line([(cx - 9, cy - 9), (cx + 9, cy + 9)], fill=(239, 68, 68), width=3)
                    draw.line([(cx + 9, cy - 9), (cx - 9, cy + 9)], fill=(239, 68, 68), width=3)

        # 50 mm bar preview
        sy = by1 + 26
        draw.line([(bx0, sy), (bx0 + int(50.0 * px_per_mm), sy)], fill=(15, 23, 42), width=4)
        draw.text((bx0 + int(12 * px_per_mm), sy + 6), "50.0 mm scale-check bar", fill=(15, 23, 42), font=font_sm)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_path)


# ---------------------------------------------------------------------------
# Main CLI
# ---------------------------------------------------------------------------
def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Generate & verify 70x90 mm FR-4 carrier perfboard artifacts.")
    parser.add_argument("--verify", action="store_true", help="Run overlap, forbidden-pin, duplicate-pin, and netlist assertions.")
    parser.add_argument("--no-write", action="store_true", help="Verify only; do not overwrite SVG/JSON files.")
    parser.add_argument("--preview-png", type=pathlib.Path, default=None, help="Optional Pillow preview PNG output path.")
    args = parser.parse_args(argv)

    cfg = parse_pins_h(PINS_H_PATH)
    components, gpio_map = build_board(cfg)
    errors, notes = verify_board(cfg, components)

    for n in notes:
        print(f"[INFO] {n}")
    if errors:
        for e in errors:
            print(f"[FAIL] {e}", file=sys.stderr)
        return 1

    if not args.no_write:
        top_svg = render_svg(cfg, components, "top")
        bot_svg = render_svg(cfg, components, "bottom")
        netlist = build_netlist_json(cfg, components, gpio_map)

        # XML well-formedness self-check before writing
        ET.fromstring(top_svg)
        ET.fromstring(bot_svg)

        (ELEC_DIR / "carrier_top_1to1.svg").write_text(top_svg, encoding="utf-8")
        (ELEC_DIR / "carrier_bottom_1to1.svg").write_text(bot_svg, encoding="utf-8")
        (ELEC_DIR / "netlist.json").write_text(json.dumps(netlist, indent=2) + "\n", encoding="utf-8")
        print("[OK] Generated carrier_top_1to1.svg, carrier_bottom_1to1.svg, netlist.json")

    if args.preview_png is not None:
        render_preview_png(cfg, components, args.preview_png)
        print(f"[OK] Rendered preview PNG: {args.preview_png}")

    # Extra SVG verification when --verify is requested
    if args.verify:
        for svg_name in ("carrier_top_1to1.svg", "carrier_bottom_1to1.svg"):
            sp = ELEC_DIR / svg_name
            if not sp.is_file():
                print(f"[FAIL] Missing {sp}", file=sys.stderr)
                return 1
            txt = sp.read_text(encoding="utf-8")
            ET.fromstring(txt)
            if "50.0 mm" not in txt:
                print(f"[FAIL] {svg_name} missing 50.0 mm scale-check bar", file=sys.stderr)
                return 1
        print("[PASS] All carrier assertions passed (0 overlaps, 0 forbidden pins, 0 duplicates, netlist valid, SVGs OK)")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
