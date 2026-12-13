#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

"""nicodc register map validator and C/SystemVerilog code generator.

Reads spec/regmap/nicodc_regmap.yaml, validates addresses, alignment, access
modes, bitfield bounds/overlaps, and generates:
  - <out-dir>/nicodc_regs.h       (C/C++ header with NICODC_* macros)
  - <out-dir>/nicodc_regs_pkg.sv  (SystemVerilog package nicodc_regs_pkg)

Usage:
  python tools/regmap_gen.py [--spec PATH] [--out-dir DIR] [--emit all|c|sv] [--check-only]
"""
from __future__ import annotations

import argparse
import copy
import os
import sys
from typing import Any, Dict, List, Tuple

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DEFAULT_SPEC = os.path.join(ROOT, "spec", "regmap", "nicodc_regmap.yaml")
DEFAULT_OUT = os.path.join(ROOT, "build", "gen")

VALID_ACCESS = {"RO", "RW", "RW1C", "WO"}


class RegmapError(Exception):
    pass


def _err(msg: str) -> None:
    raise RegmapError(msg)


def load_and_expand(spec_path: str) -> Dict[str, Any]:
    with open(spec_path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        _err("Spec root must be a YAML mapping")
    if data.get("schema_version") != 1:
        _err(f"Unsupported schema_version: {data.get('schema_version')!r}")
    if data.get("prefix") != "NICODC":
        _err(f"Expected prefix 'NICODC', got {data.get('prefix')!r}")
    if data.get("reg_width") != 32:
        _err(f"Expected reg_width 32, got {data.get('reg_width')!r}")

    blocks = data.get("blocks")
    if not isinstance(blocks, list) or not blocks:
        _err("Spec must define a non-empty 'blocks' list")

    by_name: Dict[str, Dict[str, Any]] = {}
    expanded_blocks: List[Dict[str, Any]] = []
    for raw_blk in blocks:
        blk = copy.deepcopy(raw_blk)
        name = blk.get("name")
        if not name or not isinstance(name, str):
            _err("Every block must have a string 'name'")
        if name in by_name:
            _err(f"Duplicate block name: {name}")
        clone_src = blk.get("clone_from")
        if clone_src:
            if clone_src not in by_name:
                _err(f"Block {name}: clone_from unknown block {clone_src!r}")
            regs = copy.deepcopy(by_name[clone_src]["registers"])
            overrides = blk.get("overrides") or {}
            reg_map = {r["name"]: r for r in regs}
            for rname, patch in overrides.items():
                if rname not in reg_map:
                    _err(f"Block {name}: override references unknown register {rname!r}")
                reg_map[rname].update(patch)
            blk["registers"] = regs
        by_name[name] = blk
        expanded_blocks.append(blk)

    data["blocks"] = expanded_blocks
    return data


def validate_spec(data: Dict[str, Any]) -> Tuple[int, int]:
    """Validate blocks, registers, and fields. Returns (num_registers, num_fields)."""
    errs: List[str] = []

    def chk(cond: bool, msg: str) -> None:
        if not cond:
            errs.append(msg)

    seen_addrs: Dict[int, str] = {}
    block_ranges: List[Tuple[int, int, str]] = []
    reg_count = 0
    field_count = 0

    for blk in data["blocks"]:
        bname = blk["name"]
        base = blk.get("base")
        size = blk.get("size")
        chk(isinstance(base, int) and base >= 0, f"{bname}: invalid base {base!r}")
        chk(isinstance(size, int) and size > 0, f"{bname}: invalid size {size!r}")
        if isinstance(base, int) and isinstance(size, int):
            chk(base % 4 == 0, f"{bname}: base 0x{base:X} not 4-byte aligned")
            end = base + size
            for ob, oe, oname in block_ranges:
                if not (end <= ob or base >= oe):
                    errs.append(
                        f"Block {bname} [0x{base:X}, 0x{end:X}) overlaps {oname} [0x{ob:X}, 0x{oe:X})"
                    )
            block_ranges.append((base, end, bname))

        regs = blk.get("registers")
        chk(isinstance(regs, list) and len(regs) > 0, f"{bname}: must define non-empty registers list")
        if not isinstance(regs, list):
            continue

        seen_reg_names = set()
        for reg in regs:
            reg_count += 1
            rname = reg.get("name")
            chk(isinstance(rname, str) and len(rname) > 0, f"{bname}: register missing name")
            if rname in seen_reg_names:
                errs.append(f"{bname}.{rname}: duplicate register name in block")
            seen_reg_names.add(rname)

            off = reg.get("offset")
            chk(isinstance(off, int) and off >= 0, f"{bname}.{rname}: invalid offset {off!r}")
            if isinstance(off, int) and isinstance(base, int) and isinstance(size, int):
                chk(off % 4 == 0, f"{bname}.{rname}: offset 0x{off:X} not 4-byte aligned")
                chk(off + 4 <= size, f"{bname}.{rname}: offset 0x{off:X} exceeds block size 0x{size:X}")
                abs_addr = base + off
                if abs_addr in seen_addrs:
                    errs.append(
                        f"{bname}.{rname}: address 0x{abs_addr:04X} collides with {seen_addrs[abs_addr]}"
                    )
                else:
                    seen_addrs[abs_addr] = f"{bname}.{rname}"

            acc = reg.get("access")
            chk(acc in VALID_ACCESS, f"{bname}.{rname}: invalid access {acc!r}")

            rst = reg.get("reset")
            chk(isinstance(rst, int) and 0 <= rst <= 0xFFFFFFFF, f"{bname}.{rname}: reset out of 32-bit range")

            chk(isinstance(reg.get("shadowed"), bool), f"{bname}.{rname}: 'shadowed' must be boolean")
            chk(isinstance(reg.get("description"), str) and len(reg["description"]) > 0,
                f"{bname}.{rname}: missing description")

            fields = reg.get("fields")
            chk(isinstance(fields, list) and len(fields) > 0, f"{bname}.{rname}: must have >= 1 field")
            if not isinstance(fields, list):
                continue

            used_mask = 0
            seen_fields = set()
            for fld in fields:
                field_count += 1
                fname = fld.get("name")
                chk(isinstance(fname, str) and len(fname) > 0, f"{bname}.{rname}: field missing name")
                if fname in seen_fields:
                    errs.append(f"{bname}.{rname}.{fname}: duplicate field name")
                seen_fields.add(fname)

                msb = fld.get("msb")
                lsb = fld.get("lsb")
                facc = fld.get("access", acc)
                chk(facc in VALID_ACCESS, f"{bname}.{rname}.{fname}: invalid field access {facc!r}")
                chk(
                    isinstance(msb, int) and isinstance(lsb, int) and 0 <= lsb <= msb <= 31,
                    f"{bname}.{rname}.{fname}: invalid bit range [{msb}:{lsb}]",
                )
                if isinstance(msb, int) and isinstance(lsb, int) and 0 <= lsb <= msb <= 31:
                    width = msb - lsb + 1
                    mask = ((1 << width) - 1) << lsb
                    if used_mask & mask:
                        errs.append(f"{bname}.{rname}.{fname}: bits [{msb}:{lsb}] overlap another field")
                    used_mask |= mask

            if isinstance(rst, int) and (rst & ~used_mask) != 0:
                errs.append(
                    f"{bname}.{rname}: reset 0x{rst:08X} sets reserved bits outside defined fields 0x{used_mask:08X}"
                )

    if errs:
        raise RegmapError("\n".join(errs))
    return reg_count, field_count


def render_c_header(data: Dict[str, Any]) -> str:
    prefix = data["prefix"]
    lines: List[str] = [
        "/* SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial */",
        "/* Copyright (c) 2026 Kiritake Kumi */",
        "/* AUTO-GENERATED by tools/regmap_gen.py from spec/regmap/nicodc_regmap.yaml. DO NOT EDIT. */",
        "#pragma once",
        "",
        "#include <stdint.h>",
        "",
        f"#define {prefix}_REGMAP_SPEC_VERSION \"{data['spec_version']}\"",
        f"#define {prefix}_PLANE_BASE_ADDR     0x{data['plane_base']:04X}u",
        f"#define {prefix}_PLANE_STRIDE        0x{data['plane_stride']:04X}u",
        f"#define {prefix}_NUM_PLANES          {data['num_planes']}u",
        f"#define {prefix}_PLANE_BASE(idx)     ({prefix}_PLANE_BASE_ADDR + ((uint32_t)(idx) * {prefix}_PLANE_STRIDE))",
        "",
        "/* Enumerations */",
    ]

    for ename, evals in (data.get("enums") or {}).items():
        up_enum = ename.upper()
        for k, v in evals.items():
            lines.append(f"#define {prefix}_{up_enum}_{k.upper()} {v}u")
        lines.append("")

    # Emit shared relative plane offsets from PLANE0 template
    plane0 = next((b for b in data["blocks"] if b["name"] == "PLANE0"), None)
    if plane0 is not None:
        lines.append("/* Shared Plane Register Relative Offsets */")
        for reg in plane0["registers"]:
            lines.append(f"#define {prefix}_PLANE_OFF_{reg['name']:<20s} 0x{reg['offset']:04X}u")
        lines.append("")

    for blk in data["blocks"]:
        bname = blk["name"]
        base = blk["base"]
        lines.append(f"/* Block {bname} (base 0x{base:04X}, size 0x{blk['size']:04X}) */")
        lines.append(f"#define {prefix}_BLOCK_{bname}_BASE 0x{base:04X}u")
        lines.append(f"#define {prefix}_BLOCK_{bname}_SIZE 0x{blk['size']:04X}u")
        for reg in blk["registers"]:
            rname = reg["name"]
            addr = base + reg["offset"]
            sym = f"{prefix}_{bname}_{rname}"
            lines.append(f"#define {sym:<36s} 0x{addr:04X}u")
            lines.append(f"#define {sym + '_RESET':<36s} 0x{reg['reset']:08X}u")
            lines.append(f"#define {sym + '_SHADOWED':<36s} {1 if reg['shadowed'] else 0}u")
            for fld in reg["fields"]:
                fname = fld["name"]
                lsb = fld["lsb"]
                msb = fld["msb"]
                mask = ((1 << (msb - lsb + 1)) - 1) << lsb
                fsym = f"{sym}_{fname}"
                lines.append(f"#define {fsym + '_SHIFT':<44s} {lsb}u")
                lines.append(f"#define {fsym + '_MASK':<44s} 0x{mask:08X}u")
        lines.append("")

    return "\n".join(lines)


def render_sv_package(data: Dict[str, Any]) -> str:
    prefix = data["prefix"]
    lines: List[str] = [
        "// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial",
        "// Copyright (c) 2026 Kiritake Kumi",
        "// AUTO-GENERATED by tools/regmap_gen.py from spec/regmap/nicodc_regmap.yaml. DO NOT EDIT.",
        "package nicodc_regs_pkg;",
        "",
        f"  localparam logic [31:0] {prefix}_PLANE_BASE_ADDR = 32'h{data['plane_base']:08X};",
        f"  localparam logic [31:0] {prefix}_PLANE_STRIDE    = 32'h{data['plane_stride']:08X};",
        f"  localparam int unsigned {prefix}_NUM_PLANES      = {data['num_planes']};",
        "",
    ]

    for ename, evals in (data.get("enums") or {}).items():
        up_enum = ename.upper()
        for k, v in evals.items():
            lines.append(f"  localparam logic [31:0] {prefix}_{up_enum}_{k.upper()} = 32'd{v};")
        lines.append("")

    plane0 = next((b for b in data["blocks"] if b["name"] == "PLANE0"), None)
    if plane0 is not None:
        lines.append("  // Shared Plane Register Relative Offsets")
        for reg in plane0["registers"]:
            lines.append(f"  localparam logic [31:0] {prefix}_PLANE_OFF_{reg['name']:<20s} = 32'h{reg['offset']:08X};")
        lines.append("")

    for blk in data["blocks"]:
        bname = blk["name"]
        base = blk["base"]
        lines.append(f"  // Block {bname} (base 0x{base:04X}, size 0x{blk['size']:04X})")
        lines.append(f"  localparam logic [31:0] {prefix}_BLOCK_{bname}_BASE = 32'h{base:08X};")
        lines.append(f"  localparam logic [31:0] {prefix}_BLOCK_{bname}_SIZE = 32'h{blk['size']:08X};")
        for reg in blk["registers"]:
            rname = reg["name"]
            addr = base + reg["offset"]
            sym = f"{prefix}_{bname}_{rname}"
            lines.append(f"  localparam logic [31:0] {sym:<36s} = 32'h{addr:08X};")
            lines.append(f"  localparam logic [31:0] {sym + '_RESET':<36s} = 32'h{reg['reset']:08X};")
            lines.append(f"  localparam bit          {sym + '_SHADOWED':<36s} = 1'b{1 if reg['shadowed'] else 0};")
            for fld in reg["fields"]:
                fname = fld["name"]
                lsb = fld["lsb"]
                msb = fld["msb"]
                mask = ((1 << (msb - lsb + 1)) - 1) << lsb
                fsym = f"{sym}_{fname}"
                lines.append(f"  localparam int unsigned {fsym + '_SHIFT':<44s} = {lsb};")
                lines.append(f"  localparam logic [31:0] {fsym + '_MASK':<44s} = 32'h{mask:08X};")
        lines.append("")

    lines.append("endpackage : nicodc_regs_pkg")
    lines.append("")
    return "\n".join(lines)


def write_file(path: str, content: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(content)


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate nicodc regmap YAML and generate C/SV outputs.")
    parser.add_argument("--spec", default=DEFAULT_SPEC, help="Path to nicodc_regmap.yaml")
    parser.add_argument("--out-dir", default=DEFAULT_OUT, help="Output directory for generated files")
    parser.add_argument("--emit", choices=("all", "c", "sv"), default="all", help="Which artifacts to emit")
    parser.add_argument("--check-only", action="store_true", help="Only validate spec without writing files")
    args = parser.parse_args(argv)

    try:
        data = load_and_expand(args.spec)
        reg_count, field_count = validate_spec(data)
    except (OSError, yaml.YAMLError, RegmapError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    print(
        f"OK: validated {args.spec} ({len(data['blocks'])} blocks, {reg_count} registers, {field_count} fields)"
    )

    if args.check_only:
        return 0

    if args.emit in ("all", "c"):
        c_path = os.path.join(args.out_dir, "nicodc_regs.h")
        write_file(c_path, render_c_header(data))
        print(f"WROTE: {c_path}")

    if args.emit in ("all", "sv"):
        sv_path = os.path.join(args.out_dir, "nicodc_regs_pkg.sv")
        write_file(sv_path, render_sv_package(data))
        print(f"WROTE: {sv_path}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
