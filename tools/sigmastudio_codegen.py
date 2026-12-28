#!/usr/bin/env python3
"""Generate a C++ address map from PARAM.h and adjacent ParamAddress.dat."""

import argparse
import json
import re
import sys
from pathlib import Path

INPUT_BANDS_PER_EQ = 8
OUTPUT_BANDS_PER_EQ = 12
ABS_MAX_HOLD_COUNT = 14
IO_MATRIX_ROWS = 8
IO_MATRIX_COLUMNS = 6


def normalize(text):
    """normalize SigmaStudio module names"""
    return re.sub(r"\s+", "", text.strip().upper())


def _macro_definitions(block, prefix):
    """yield (macro name, value) definitions belonging to one module"""
    for line in block.splitlines():
        match = re.match(r"\s*#define\s+(\w+)\s+(.+?)\s*$", line)
        if not match:
            continue

        macro, rhs = match.groups()
        if macro.startswith(prefix):
            yield macro, rhs


def _parse_io_matrix(block, module, row_count, column_count):
    prefix = f"MOD_{module}_"
    coefficients = {}

    pattern = re.compile(r"ALG0_STAGE0_TARGET_(\d+)_(\d+)$")

    for macro, rhs in _macro_definitions(block, prefix):
        if not macro.endswith("_ADDR"):
            continue

        parameter_name = macro[len(prefix):-len("_ADDR")]
        match = pattern.fullmatch(parameter_name)

        if not match:
            continue

        row = int(match.group(1))
        column = int(match.group(2))

        if not 0 <= row < row_count:
            raise ValueError(f"Matrix row {row} outside 0..{row_count - 1}: {macro}")

        if not 0 <= column < column_count:
            raise ValueError(f"Matrix column {column} outside 0..{column_count - 1}: {macro}")

        key = (row, column)

        if key in coefficients:
            raise ValueError(f"Duplicate matrix coefficient address: {macro}")

        coefficients[key] = int(rhs, 0)

    expected = {
        (row, column)
        for row in range(row_count)
        for column in range(column_count)
    }

    missing = sorted(expected - coefficients.keys())

    if missing:
        raise ValueError(f"Invalid IO_MATRIX layout: missing coefficient addresses {missing}")

    slew_mode = _find_single_address(block, module, "SLEW_MODE", "IO matrix slew mode")

    return {
        "slew_mode": slew_mode,
        "coefficients": [
            [
                coefficients[(row, column)]
                for column in range(column_count)
            ]
            for row in range(row_count)
        ],
    }

def _parse_eq_bands(block, module, band_count):
    """read the exported coefficient addresses (5) for each band

    format: TARGB2{band}{coefficient}, e.g. band 10 coefficient 2 = TARGB2101 (2 - 1 = 1, 0-indexed)"""

    prefix = f"MOD_{module}_"
    bands = {}

    for macro, rhs in _macro_definitions(block, prefix):
        if not macro.endswith("_ADDR"):
            continue

        parameter_name = macro[len(prefix):-len("_ADDR")]
        match = re.search(r"TARGB2(\d+)([0-4])$", parameter_name)

        if not match:
            continue

        band_number = int(match.group(1))
        coefficient_index = int(match.group(2))

        if not 1 <= band_number <= band_count:
            raise ValueError(
                f"Band {band_number} outside 1..{band_count} in {module}: {macro}"
            )

        # only store the address of the first coefficient
        if coefficient_index != 0:
            continue

        key = band_number - 1

        if key in bands:
            raise ValueError(f"Duplicate EQ coefficient address: {macro}")

        bands[key] = int(rhs, 0)

    expected = set(range(band_count))

    missing = sorted(expected - bands.keys())

    if missing:
        raise ValueError(
            f"Invalid EQ coefficient layout in {module}: missing first coefficient addresses for bands {missing}")

    return [bands[band] for band in range(band_count)]


def _find_single_address(block, module, suffix, role):
    """find the address macro whose parameter name has the given suffix"""
    prefix = f"MOD_{module}_"
    addresses = []

    for macro, rhs in _macro_definitions(block, prefix):
        if not macro.endswith("_ADDR"):
            continue
        parameter_name = macro[len(prefix):-len("_ADDR")]
        if parameter_name.endswith(suffix):
            addresses.append(int(rhs, 0))

    if len(addresses) != 1:
        raise ValueError(f"Expected one {role} addresses in {module}, found {len(addresses)}")
    return addresses[0]


def _module_role(child, direction):
    """return the logical role for a processing comment"""
    if child == "VOLUME" or child.startswith("VOLUME_"):
        return "volume"
    if child == "USER_MUTE" or child.startswith("USER_MUTE_"):
        return "mute"
    if child == "PEAK_READBACK" or child.startswith("PEAK_READBACK"):
        return "peak_readback"
    if child == "PEQ_A" or child.startswith("PEQ_A_"):
        return "eq_a"
    if child == "PEQ_B" or child.startswith("PEQ_B_"):
        return "eq_b"
    if child == "INVERT" or child.startswith("INVERT_"):
        return "invert"

    return None


def parse_absmax_hold_addresses(path):
    """Read the 14 AbsMaxHoldAlg .heldMax addresses from ParamAddress.dat.
    Prefix: ``S300``, then index. e.g. S3001, ..., S30014"""
    if not path.is_file():
        raise ValueError(f"ParamAddress file not found: {path}")

    addresses = {}
    pattern = re.compile(r"^\s*AbsMaxHoldAlg_S300(1[0-4]|[1-9])\.heldMax\s+([0-9]+)\s*$")

    for line_number, line in enumerate(
            path.read_text(encoding="utf-8-sig", errors="replace").splitlines(), start=1
    ):
        match = pattern.match(line)
        if not match:
            continue

        instance_index = int(match.group(1))
        address = int(match.group(2), 10)

        if instance_index in addresses:
            raise ValueError(
                f"Duplicate AbsMaxHoldAlg_S300{instance_index}.heldMax "
                f"entry in {path.name}"
            )

        if not 0 <= address <= 0xFFFF:
            raise ValueError(
                f"Address {address} out of range for a 16-bit parameter on "
                f"line {line_number} of {path.name}"
            )

        addresses[instance_index] = address

    expected = set(range(1, ABS_MAX_HOLD_COUNT + 1))
    missing = sorted(expected - addresses.keys())
    if missing:
        labels = ", ".join(f"S300{index}" for index in missing)
        raise ValueError(f"Missing AbsMaxHoldAlg .heldMax entries in {path.name}: {labels}")

    return [addresses[index] for index in range(1, ABS_MAX_HOLD_COUNT + 1)]


def parse_param_header(path):
    """read parameter addresses from SigmaStudio header"""
    text = path.read_text(encoding="utf-8", errors="replace")
    groups = {
        "input": {},
        "output": {}
    }
    init_mute = None
    io_matrix = None

    # SigmaStudio starts each module section with a comment
    blocks = re.split(r"(?=/\*\s*Module\s)", text)

    for block in blocks:
        comment = re.search(
            r"/\*\s*Module\s+(.+?)\s+-\s*.*?\*/",
            block,
            re.DOTALL,
        )
        count = re.search(
            r"^\s*#define\s+MOD_([A-Z0-9_]+)_COUNT\b",
            block,
            re.MULTILINE,
        )

        if not comment or not count:
            continue

        child = normalize(comment.group(1))
        module = count.group(1)

        if module == "INIT_MUTE":
            init_mute = _find_single_address(block, module, "_MUTE", "init mute")
            continue

        if module == "IO_MATRIX":
            if io_matrix is not None:
                raise ValueError("Duplicate IO_MATRIX module")

            io_matrix = _parse_io_matrix(block,module,IO_MATRIX_ROWS,IO_MATRIX_COLUMNS,)
            continue

        if module.startswith("INPUT_PROCESSING"):
            direction = "input"
            bands_per_eq = INPUT_BANDS_PER_EQ
        elif module.startswith("OUTPUT_PROCESSING"):
            direction = "output"
            bands_per_eq = OUTPUT_BANDS_PER_EQ
        else:
            continue

        role = _module_role(child, direction)
        if role is None:
            continue

        # remove the child module name to get its parent name
        suffix = "_" + child
        if not module.endswith(suffix):
            continue
        parent = module[:-len(suffix)]

        group = groups[direction].setdefault(parent, {})
        if role in group:
            raise ValueError(f"Duplicate {role} address: {parent}")

        if role == "volume":
            group[role] = _find_single_address(block, module, "TARGET", "volume")
        elif role == "mute":
            group[role] = _find_single_address(block, module, "_MUTE", "mute")
        elif role == "invert":
            group[role] = _find_single_address(block, module, "TARGET", "invert")
        elif role == "peak_readback":
            group[role] = _find_single_address(block, module, "VALUE", "peak readback")
        else:
            group[role] = _parse_eq_bands(block, module, bands_per_eq)

    return groups, init_mute, io_matrix


def sort_key(name):
    match = re.search(r"_(\d+)$", name)
    return int(match.group(1)) if match else 1, name.lower()


def _complete_modules(groups, direction, bands_per_eq):
    required = {"volume", "mute", "invert", "eq_a", "eq_b", "peak_readback"}
    modules = []

    for name, values in groups[direction].items():
        missing = required - values.keys()
        if missing:
            raise ValueError(f"Incomplete {direction} processing module {name}: missing {', '.join(sorted(missing))}")
        for role in ("eq_a", "eq_b"):
            if len(values[role]) != bands_per_eq:
                raise ValueError(f"Expected {bands_per_eq} {role.upper()} bands in {name}, found {len(values[role])}")
        modules.append((name, values))

    modules.sort(key=lambda item: sort_key(item[0]))
    return modules


def _format_module(name, values):
    """Format one channel; EQ_A precedes EQ_B."""
    peq_bands = values["eq_a"] + values["eq_b"]
    refs = ", ".join(f"{{0x{address:04X}}}" for address in peq_bands)

    return [
        "    {",
        f"        {json.dumps(name)},",
        f"        {{0x{values['volume']:04X}}},",
        f"        {{0x{values['mute']:04X}}},",
        f"        {{0x{values['invert']:04X}}},",
        f"        {{0x{values['peak_readback']:04X}}},",
        f"        {{ {refs} }},",
        "    },",
    ]

def _format_io_matrix(values):
    """Format the IO matrix address map."""

    output = [
        "inline constexpr RoutingMatrix<routing_matrix_rows, routing_matrix_columns> io_matrix = {",
        f"    {{0x{values['slew_mode']:04X}}},",
        "    {",
    ]

    for row_index, row in enumerate(values["coefficients"]):
        refs = ", ".join(f"{{0x{address:04X}}}" for address in row)

        output.append(f"        {{ {refs} }},")

    output.extend(["    },", "};", ""])

    return output

def generate(param_header):
    groups, init_mute, io_matrix = parse_param_header(param_header)
    param_address_file = param_header.parent / "ParamAddress.dat"
    absmax_hold_addresses = parse_absmax_hold_addresses(param_address_file)

    input_modules = _complete_modules(groups, "input", INPUT_BANDS_PER_EQ)
    output_modules = _complete_modules(groups, "output", OUTPUT_BANDS_PER_EQ)

    if not input_modules and not output_modules:
        raise ValueError("No input or output processing modules found.")

    input_peq_band_count = INPUT_BANDS_PER_EQ * 2
    output_peq_band_count = OUTPUT_BANDS_PER_EQ * 2

    output = [
        "// Generated by sigmastudio_codegen.py",
        f"// Source: {param_header.name}",
        "// Additional source: ParamAddress.dat",
        "#pragma once",
        "",
        "#include <cstddef>",
        "#include <cstdint>",
        "#include <iterator>",
        "",
        "namespace adau1452 {",
        "",
        "struct ParameterRef {",
        "    std::uint16_t address;",
        "};",
        "",
        f"inline constexpr std::size_t input_eq_a_band_count = {INPUT_BANDS_PER_EQ};",
        f"inline constexpr std::size_t input_eq_b_offset = {INPUT_BANDS_PER_EQ};",
        f"inline constexpr std::size_t input_peq_band_count = {input_peq_band_count};",
        f"inline constexpr std::size_t output_peq_a_band_count = {OUTPUT_BANDS_PER_EQ};",
        f"inline constexpr std::size_t output_peq_b_offset = {OUTPUT_BANDS_PER_EQ};",
        f"inline constexpr std::size_t output_peq_band_count = {output_peq_band_count};",
        f"inline constexpr std::size_t absmax_hold_count = {ABS_MAX_HOLD_COUNT};",
        f"inline constexpr std::size_t routing_matrix_rows = {IO_MATRIX_ROWS};",
        f"inline constexpr std::size_t routing_matrix_columns = {IO_MATRIX_COLUMNS};",
        "",
        "template <std::size_t Rows, std::size_t Columns>",
        "struct RoutingMatrix {",
        "   ParameterRef slew_mode;",
        "   // coefficients[output_index][input_index]",
        "   ParameterRef coefficients[Rows][Columns];",
        "};",
        "",
        "template <std::size_t BandCount>",
        "struct ProcessingModule {",
        "    const char* name;",
        "    ParameterRef volume;",
        "    ParameterRef mute;",
        "    ParameterRef invert;",
        "    ParameterRef peak_readback;",
        "    // [band]; address of the first coefficient",
        "    ParameterRef peq[BandCount];",
        "};",
        "",
        "inline constexpr ParameterRef init_mute =",
        f"    {{0x{init_mute:04X}}};",
        "",
        "// AbsMaxHoldAlg .heldMax addresses",
        "inline constexpr ParameterRef absmax_hold[absmax_hold_count] = {",
        *[
            f"    {{0x{address:04X}}}, // S{30000 + index:05d}"
            for index, address in enumerate(absmax_hold_addresses, start=1)
        ],
        "};",
        "",
    ]

    if io_matrix is not None:
        output.extend(_format_io_matrix(io_matrix))

    for direction, modules, band_count in (
            ("input", input_modules, input_peq_band_count),
            ("output", output_modules, output_peq_band_count),
    ):
        array_name = f"{direction}_processing"

        output.append(f"inline constexpr ProcessingModule<{band_count}> {array_name}[] = {{")
        for name, values in modules:
            output.extend(_format_module(name, values))
        output.extend([
            "};",
            "",
        ])

    output.extend(["} // namespace adau1452", ""])
    return "\n".join(output)


def main():
    parser = argparse.ArgumentParser(
        description="Convert SigmaStudio parameter addresses to a C++ header."
    )

    parser.add_argument(
        "-i",
        "--input",
        type=Path,
        default=Path("./sigmastudio/adau1452-program_PARAM.h"),
        help="SigmaStudio *_PARAM.h file (ParamAddress.dat must be beside it)",
    )

    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("./components/adau1452/include/dsp_mapping.hpp"),
        help="Output C++ header path",
    )

    args = parser.parse_args()

    try:
        result = generate(args.input)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(result, encoding="utf-8", newline="\n")

    except (OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    print(f"Wrote {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
