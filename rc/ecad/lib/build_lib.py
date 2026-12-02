#!/usr/bin/env python3
"""Regenerate rc/ecad/lib/{symbols,footprints} for the Apex RC main board (output is committed).

Sources
  DRONE  /home/user/drone-design/ecad/lib: symbols/footprints reused from the NF flight controller
         (ICM-42688-P, USBLC6-2SC6, USB-C 16P, push button, Schottky, AO3400A, ...), copied verbatim
  KFP    KiCad 10 footprint library as shipped in the kicad/kicad:10.0.8 image
         (/usr/share/kicad/footprints; `docker cp` it out and pass --kfp)

Kinds of symbol
  copied   verbatim from drone-design
  authored generated here from the pin tables in PINS (box symbol, pins named as in the datasheet)

Pinout evidence (PINOUT_EVIDENCE): every authored pin table was read from the vendor datasheet PDF
fetched on 2026-12-02 (TI and Espressif sites reachable), except the RGB LED, whose pin order is the
KiCad LED_RGB_5050-6 convention and is marked VERIFY against the part bought.

Usage: python3 lib/build_lib.py --kfp DIR [--drone DIR]
"""
import argparse
import os
import re
import shutil

HERE = os.path.dirname(os.path.abspath(__file__))

PINOUT_EVIDENCE = {
    "ESP32-S3-WROOM-1": "Espressif ESP32-S3-WROOM-1/1U datasheet v1.8, Table 3-1 (41 pads, EPAD = GND)",
    "DRV8701P": "TI SLVSCX5B, section 5 Pin Configuration and Functions (RGE VQFN-24, DRV8701P = PWM IN1/IN2)",
    "LMR33630": "TI SNVSAN3F, Figure 6-1 / Table 6-1 (DDA HSOIC-8, thermal pad = AGND)",
    "CSD17573Q5B": "TI SLPS472, SON 5x6 pinout (1-3 S, 4 G, 5-8 + pad D); KiCad VSONP footprint pads 1=S 2=G 3=D",
    "C_Elec": "generic polarized capacitor: pad 1 = +, pad 2 = - (KiCad CP_Elec footprints)",
    "LED_RGB_6": "VERIFY: KiCad LED_RGB_5050-6 convention, 1/2/3 = R/G/B cathode, 6/5/4 = R/G/B anode",
    "Conn_01x02": "generic", "Conn_01x03": "generic", "Conn_01x05": "generic",
    "WirePad": "single solder pad for a pigtail wire (XT60 / 4 mm bullet leads)",
}

# Authored symbols: name -> (default footprint, datasheet, description, left pins, right pins)
# pins: (number, name, KiCad electrical type)
_esp_left = [("2", "3V3", "power_in"), ("3", "EN", "input"), ("1", "GND", "power_in"), ("40", "GND", "power_in"),
             ("41", "GND", "power_in")] + [(str(n), "IO%d" % g, "bidirectional") for n, g in (
                 (4, 4), (5, 5), (6, 6), (7, 7), (8, 15), (9, 16), (10, 17), (11, 18), (12, 8), (13, 19), (14, 20),
                 (15, 3), (16, 46), (17, 9), (18, 10), (19, 11), (20, 12))]
_esp_right = [(str(n), "IO%d" % g, "bidirectional") for n, g in (
    (21, 13), (22, 14), (23, 21), (24, 47), (25, 48), (26, 45), (27, 0), (28, 35), (29, 36), (30, 37), (31, 38),
    (32, 39), (33, 40), (34, 41), (35, 42), (38, 2), (39, 1))] + [("36", "RXD0", "bidirectional"),
                                                                    ("37", "TXD0", "bidirectional")]

PINS = {
    "ESP32-S3-WROOM-1": (
        "RF_Module:ESP32-S3-WROOM-1",
        "https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf",
        "ESP32-S3 Wi-Fi/BLE module, PCB antenna, 41 pads",
        _esp_left, _esp_right,
    ),
    "DRV8701P": (
        "Package_DFN_QFN:Texas_RGE0024H_VQFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm",
        "https://www.ti.com/lit/ds/symlink/drv8701.pdf",
        "Brushed DC H-bridge gate driver, 5.9-45 V, PWM interface, 20 V/V shunt amp, VQFN-24",
        [("1", "VM", "power_in"), ("15", "IN1", "input"), ("14", "IN2", "input"), ("13", "nSLEEP", "input"),
         ("6", "VREF", "input"), ("12", "IDRIVE", "input"), ("7", "AVDD", "power_out"), ("8", "DVDD", "power_out"),
         ("5", "GND", "power_in"), ("16", "GND", "power_in"), ("25", "GND", "power_in"),
         ("2", "VCP", "passive"), ("3", "CPH", "passive"), ("4", "CPL", "passive")],
        [("17", "GH1", "output"), ("18", "SH1", "input"), ("19", "GL1", "output"), ("24", "GH2", "output"),
         ("23", "SH2", "input"), ("22", "GL2", "output"), ("21", "SP", "input"), ("20", "SN", "input"),
         ("11", "SO", "output"), ("9", "nFAULT", "open_collector"), ("10", "SNSOUT", "open_collector")],
    ),
    "LMR33630": (
        "Package_SO:TI_SO-PowerPAD-8_ThermalVias",
        "https://www.ti.com/lit/ds/symlink/lmr33630.pdf",
        "3.8-36 V 3 A synchronous buck, 400 kHz (A), HSOIC-8 PowerPAD",
        [("2", "VIN", "power_in"), ("3", "EN", "input"), ("1", "PGND", "power_in"), ("9", "AGND", "power_in")],
        [("8", "SW", "power_out"), ("7", "BOOT", "passive"), ("5", "FB", "input"), ("6", "VCC", "power_out"),
         ("4", "PG", "open_collector")],
    ),
    "CSD17573Q5B": (
        "Package_SON:VSONP-8-1EP_5x6_P1.27mm",
        "https://www.ti.com/lit/ds/symlink/csd17573q5b.pdf",
        "30 V 0.84 mohm N-channel NexFET, SON 5x6",
        [("2", "G", "input"), ("1", "S", "passive")],
        [("3", "D", "passive")],
    ),
    "C_Elec": ("Capacitor_SMD:CP_Elec_10x10", "", "Polarized capacitor (pins named for Zener)",
               [("1", "+", "passive")], [("2", "-", "passive")]),
    "LED_RGB_6": ("LED_SMD:LED_RGB_5050-6", "", "RGB LED, 6 pin, separate anodes and cathodes",
                  [("6", "RA", "passive"), ("5", "GA", "passive"), ("4", "BA", "passive")],
                  [("1", "RK", "passive"), ("2", "GK", "passive"), ("3", "BK", "passive")]),
    "Conn_01x02": ("", "", "Connector 1x02", [("1", "1", "passive"), ("2", "2", "passive")], []),
    "Conn_01x03": ("", "", "Connector 1x03", [("1", "1", "passive"), ("2", "2", "passive"), ("3", "3", "passive")], []),
    "Conn_01x05": ("", "", "Connector 1x05", [(str(i), str(i), "passive") for i in range(1, 6)], []),
    "WirePad": ("", "", "Solder pad for a pigtail wire", [("1", "1", "passive")], []),
}

DRONE_SYMBOLS = ["ICM-42688-P", "USBLC6-2SC6", "USB_C_Receptacle_USB2.0_16P", "SW_Push", "D_Schottky_Small",
                 "L_Small", "MountingHole", "AO3400A"]
DRONE_FOOTPRINTS = ["Bosch_LGA-14_3x2.5mm_P0.5mm", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "SW_SPST_TS-1088-xR020",
                    "D_SOD-123", "SOT-23-6", "SOT-23"]
KICAD_FOOTPRINTS = [
    "RF_Module.pretty/ESP32-S3-WROOM-1",
    "Package_DFN_QFN.pretty/Texas_RGE0024H_VQFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm_ThermalVias",
    "Package_SO.pretty/TI_SO-PowerPAD-8_ThermalVias",
    "Package_SON.pretty/VSONP-8-1EP_5x6_P1.27mm",
    "Inductor_SMD.pretty/L_Bourns_SRP7028A_7.3x6.6mm",
    "Capacitor_SMD.pretty/CP_Elec_10x10",
    "LED_SMD.pretty/LED_RGB_5050-6",
    "Diode_SMD.pretty/D_SMB",
    "Connector_Wire.pretty/SolderWire-4sqmm_1x01_D3mm_OD6mm",
    "Connector_PinHeader_2.54mm.pretty/PinHeader_1x02_P2.54mm_Vertical",
    "Connector_PinHeader_2.54mm.pretty/PinHeader_1x03_P2.54mm_Vertical",
    "Connector_PinHeader_2.54mm.pretty/PinHeader_1x05_P2.54mm_Vertical",
    "MountingHole.pretty/MountingHole_3.2mm_M3",
]


# JLCPCB 2-layer: minimum drill 0.3 mm. KiCad's thermal-via footprints use 0.2 mm drills; open them to the
# board via (0.3 mm drill, 0.6 mm pad, 0.15 mm annular ring). Applied to every copied footprint.
MIN_DRILL = 0.3
VIA_PAD = 0.6


def patch_drills(text):
    def fix(m):
        size, drill = float(m.group(2)), float(m.group(4))
        if drill >= MIN_DRILL:
            return m.group(0)
        return "%s%.2f %.2f%s%.2f" % (m.group(1), max(size, VIA_PAD), max(size, VIA_PAD), m.group(3), MIN_DRILL)
    return re.sub(r"(\(size )([0-9.]+) [0-9.]+(\)\s*\(drill )([0-9.]+)", fix, text)


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


HEADER = '(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "kicad_symbol_editor")\n\t(generator_version "10.0")\n'


def lib_of(*bodies):
    return HEADER + "".join(bodies) + ")\n"


def pin_sexpr(ptype, x, y, rot, name, number, hide=False):
    font = "\t\t\t\t\t(effects\n\t\t\t\t\t\t(font\n\t\t\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t\t\t)\n\t\t\t\t\t)\n"
    return (
        "\t\t\t(pin %s line\n\t\t\t\t(at %.2f %.2f %d)\n\t\t\t\t(length 2.54)\n%s"
        '\t\t\t\t(name "%s"\n%s\t\t\t\t)\n\t\t\t\t(number "%s"\n%s\t\t\t\t)\n\t\t\t)\n'
        % (ptype, x, y, rot, "\t\t\t\t(hide yes)\n" if hide else "", name, font, number, font)
    )


def prop_sexpr(key, value, y, hide=True):
    return (
        '\t\t(property "%s" "%s"\n\t\t\t(at 0 %.2f 0)\n%s\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n'
        % (key, value.replace('"', '\\"'), y, "\t\t\t(hide yes)\n" if hide else "")
    )


def author(name, footprint, datasheet, descr, left, right, evidence):
    """Box symbol (redline-engine / drone-design generator). Pins sharing a name stack (extra ones hidden)."""
    rows = max(len({p[1] for p in left}), len({p[1] for p in right}), 1)
    half_h = 2.54 * (rows + 1) / 2
    half_w = 12.7
    body = '\t(symbol "%s"\n\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n' % name
    body += prop_sexpr("Reference", "U", half_h + 2.54, hide=False)
    body += prop_sexpr("Value", name, half_h + 5.08, hide=False)
    body += prop_sexpr("Footprint", footprint, -half_h - 2.54)
    body += prop_sexpr("Datasheet", datasheet, -half_h - 5.08)
    body += prop_sexpr("Description", descr + " [pinout: " + evidence + "]", -half_h - 7.62)
    body += (
        '\t\t(symbol "%s_0_1"\n\t\t\t(rectangle\n\t\t\t\t(start %.2f %.2f)\n\t\t\t\t(end %.2f %.2f)\n'
        "\t\t\t\t(stroke\n\t\t\t\t\t(width 0.254)\n\t\t\t\t\t(type default)\n\t\t\t\t)\n"
        "\t\t\t\t(fill\n\t\t\t\t\t(type background)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n" % (name, -half_w, half_h, half_w, -half_h)
    )
    body += '\t\t(symbol "%s_1_1"\n' % name
    for side, x, rot in ((left, -half_w - 2.54, 0), (right, half_w + 2.54, 180)):
        seen = {}
        for number, pname, ptype in side:
            hide = pname in seen
            if not hide:
                seen[pname] = half_h - 2.54 * (len(seen) + 1)
            body += pin_sexpr("passive" if hide and ptype != "no_connect" else ptype, x, seen[pname], rot, pname, number, hide)
    body += "\t\t)\n\t\t(embedded_fonts no)\n\t)\n"
    return lib_of(body)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kfp", required=True, help="KiCad footprint library root (from the kicad/kicad:10.0.8 image)")
    ap.add_argument("--drone", default="/home/user/drone-design/ecad/lib")
    a = ap.parse_args()
    sym_out = os.path.join(HERE, "symbols")
    fp_out = os.path.join(HERE, "footprints")
    os.makedirs(sym_out, exist_ok=True)
    os.makedirs(fp_out, exist_ok=True)
    for name in DRONE_SYMBOLS:
        shutil.copyfile(os.path.join(a.drone, "symbols", name + ".kicad_sym"), os.path.join(sym_out, name + ".kicad_sym"))
    for name in DRONE_FOOTPRINTS:
        shutil.copyfile(os.path.join(a.drone, "footprints", name + ".kicad_mod"), os.path.join(fp_out, name + ".kicad_mod"))
    for rel in KICAD_FOOTPRINTS:
        src = os.path.join(a.kfp, rel + ".kicad_mod")
        with open(src, encoding="utf-8") as f:
            write(os.path.join(fp_out, os.path.basename(src)), patch_drills(f.read()))
    for name, (fp, ds, descr, left, right) in PINS.items():
        write(os.path.join(sym_out, name + ".kicad_sym"), author(name, fp, ds, descr, left, right, PINOUT_EVIDENCE[name]))
    write(
        os.path.join(HERE, "LICENSE-KiCad.txt"),
        "Symbols and footprints here are copied or derived from the KiCad libraries\n"
        "(https://gitlab.com/kicad/libraries, as shipped in kicad/kicad:10.0.8), licensed CC-BY-SA 4.0\n"
        "with the KiCad library exception, directly or via drone-design/ecad/lib. See build_lib.py for\n"
        "the source of each file. Authored box symbols are original work under the same terms.\n",
    )


if __name__ == "__main__":
    main()
