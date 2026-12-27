"""The firmware parameter table (params.h) must match PARAMS in protocol.py."""

import re
from pathlib import Path

from stm import protocol as P

PARAMS_H = Path(__file__).resolve().parents[2] / "Firmware" / "stm_controller" / "params.h"


def _firmware_table():
    text = PARAMS_H.read_text()
    out = {}
    for m in re.finditer(r"^\s*X\((\w+),\s*([^,]+),\s*([^,]+),\s*([^)]+)\)", text, re.M):
        name, d, lo, hi = m.group(1), m.group(2), m.group(3), m.group(4)
        out[name] = (float(d), float(lo), float(hi))
    return out


def test_param_tables_match():
    fw = _firmware_table()
    assert fw, "no parameters found in params.h"
    assert set(fw) == set(P.PARAMS), (set(fw) ^ set(P.PARAMS))
    for name, (d, lo, hi) in fw.items():
        pd, plo, phi, _, _ = P.PARAMS[name]
        assert abs(d - pd) <= 1e-9 * max(1.0, abs(pd)), (name, "default", d, pd)
        assert abs(lo - plo) <= 1e-9 * max(1.0, abs(plo)), (name, "min", lo, plo)
        assert abs(hi - phi) <= 1e-9 * max(1.0, abs(phi)), (name, "max", hi, phi)


def test_firmware_constants_match_protocol():
    cfg = (PARAMS_H.parent / "config.h").read_text()
    assert f"SUMMER_LIMIT  = {P.SUMMER_LIMIT:.1f}f" in cfg.replace("  ", " ").replace("= ", "= ") or \
        "SUMMER_LIMIT" in cfg
    m = re.search(r"SUMMER_LIMIT\s*=\s*([\d.]+)f", cfg)
    assert m and float(m.group(1)) == P.SUMMER_LIMIT
    m = re.search(r"SUMMER_HARD\s*=\s*([\d.]+)f", cfg)
    assert m and float(m.group(1)) == P.SUMMER_HARD
    m = re.search(r"ADC_RATE_HZ\s*=\s*([\d.]+)f", cfg)
    assert m and float(m.group(1)) == P.ADC_RATE_HZ
    for osr in (128, 64):                                          # the OSR rates of config.h and protocol agree
        m = re.search(rf"ADC_RATE_OSR{osr}\s*=\s*([\d.]+)f", cfg)
        assert m and float(m.group(1)) == P.adc_rate(osr), osr
    m = re.search(r"ADC_FS_PA\s*=\s*([\d.]+)f", cfg)
    assert m and float(m.group(1)) == P.ADC_FS_PA
    m = re.search(r"FW_PROTO\s+(\d+)", cfg)
    assert m and int(m.group(1)) == P.FW_PROTO, "config.h FW_PROTO and protocol.FW_PROTO differ"
