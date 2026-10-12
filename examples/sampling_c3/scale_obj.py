#!/usr/bin/env python3
"""Utility script to uniformly scale Wavefront OBJ mesh files."""

import argparse
import os
import sys


def scale_obj_file(filepath, scale_factor=2.0, output_path=None):
    """Scales all vertex coordinates (v x y z) in an OBJ file by scale_factor."""
    if not os.path.exists(filepath):
        raise FileNotFoundError(f"File not found: {filepath}")

    with open(filepath, "r", encoding="utf-8", errors="ignore") as f:
        lines = f.readlines()

    scaled_lines = []
    vertex_count = 0
    for line in lines:
        if line.startswith("v "):
            parts = line.strip().split()
            # parts: ['v', 'x', 'y', 'z', optional 'w']
            if len(parts) >= 4:
                try:
                    coords = [float(p) * scale_factor for p in parts[1:]]
                    # Format with high precision matching original precision
                    formatted_coords = [f"{c:.6f}" for c in coords]
                    scaled_line = f"v {' '.join(formatted_coords)}\n"
                    scaled_lines.append(scaled_line)
                    vertex_count += 1
                    continue
                except ValueError:
                    pass
        scaled_lines.append(line)

    dest = output_path if output_path else filepath
    with open(dest, "w", encoding="utf-8") as f:
        f.writelines(scaled_lines)

    print(f"[scale_obj] Scaled {vertex_count} vertices in {filepath} by {scale_factor} -> {dest}")
    return vertex_count


def main():
    parser = argparse.ArgumentParser(description="Scale vertex coordinates in OBJ files.")
    parser.add_argument("files", nargs="+", help="OBJ file paths to scale")
    parser.add_argument(
        "--scale", "-s",
        type=float,
        default=2.0,
        help="Scale factor to multiply vertex coordinates by (default: 2.0)",
    )
    parser.add_argument(
        "--out", "-o",
        type=str,
        default=None,
        help="Output file path (only valid if single input file; defaults to modifying in-place)",
    )

    args = parser.parse_args()

    if args.out and len(args.files) > 1:
        print("[Error] Cannot specify --out when multiple files are provided.", file=sys.stderr)
        sys.exit(1)

    for fpath in args.files:
        scale_obj_file(fpath, scale_factor=args.scale, output_path=args.out)


if __name__ == "__main__":
    main()
