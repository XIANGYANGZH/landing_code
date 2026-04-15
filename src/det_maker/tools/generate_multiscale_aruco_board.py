#!/usr/bin/env python3
import argparse
from pathlib import Path

import cv2
import numpy as np


def draw_marker(dictionary, marker_id, size_px):
    if hasattr(cv2.aruco, "generateImageMarker"):
        image = np.zeros((size_px, size_px), dtype=np.uint8)
        cv2.aruco.generateImageMarker(dictionary, marker_id, size_px, image, 1)
        return image
    return cv2.aruco.drawMarker(dictionary, marker_id, size_px)


def mm_to_px(mm_value, dpi):
    return int(round(mm_value / 25.4 * dpi))


def build_layout(layout_name, marker_id=None, marker_size_mm=90.0):
    if marker_id is not None:
        return [
            {"id": int(marker_id), "size_mm": float(marker_size_mm), "center_x_mm": 0.0, "center_y_mm": 0.0},
        ]
    if layout_name != "landing_zxy":
        raise ValueError(f"Unsupported layout: {layout_name}")
    return [
        {"id": 10, "size_mm": 90.0, "center_x_mm": 0.0, "center_y_mm": 0.0},
    ]


def save_config_snippet(output_path, layout):
    lines = ["parameters:", "  marker_layout:"]
    for entry in layout:
        lines.append(
            "    - { id: %d, size_m: %.3f, target_offset_x_m: 0.000, target_offset_y_m: 0.000, "
            "target_offset_z_m: 0.0, target_yaw_offset_deg: 0.0 }"
            % (
                entry["id"],
                entry["size_mm"] / 1000.0,
            )
        )
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description="Generate the centered AprilTag landing board used by landing_zxy.")
    parser.add_argument("--output-dir", default="generated_board", help="Directory for PNG and YAML outputs")
    parser.add_argument("--dictionary-id", type=int, default=20, help="OpenCV predefined dictionary id")
    parser.add_argument("--layout",
                        default="landing_zxy",
                        choices=["landing_zxy"],
                        help="Marker layout preset")
    parser.add_argument("--board-width-mm", type=float, default=100.0, help="Board width in millimeters")
    parser.add_argument("--board-height-mm", type=float, default=100.0, help="Board height in millimeters")
    parser.add_argument("--marker-id", type=int, default=None,
                        help="Override the layout marker id with a single centered marker.")
    parser.add_argument("--marker-size-mm", type=float, default=90.0,
                        help="Marker size used with --marker-id.")
    parser.add_argument("--dpi", type=float, default=600.0, help="Raster export DPI")
    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    dictionary = cv2.aruco.getPredefinedDictionary(args.dictionary_id)
    layout = build_layout(args.layout, marker_id=args.marker_id, marker_size_mm=args.marker_size_mm)

    width_px = mm_to_px(args.board_width_mm, args.dpi)
    height_px = mm_to_px(args.board_height_mm, args.dpi)
    board = np.full((height_px, width_px), 255, dtype=np.uint8)

    center_x_px = width_px // 2
    center_y_px = height_px // 2

    for entry in layout:
        size_px = mm_to_px(entry["size_mm"], args.dpi)
        marker = draw_marker(dictionary, entry["id"], size_px)

        marker_center_x_px = center_x_px + mm_to_px(entry["center_x_mm"], args.dpi)
        marker_center_y_px = center_y_px + mm_to_px(entry["center_y_mm"], args.dpi)

        x0 = marker_center_x_px - size_px // 2
        y0 = marker_center_y_px - size_px // 2
        x1 = x0 + size_px
        y1 = y0 + size_px

        if x0 < 0 or y0 < 0 or x1 > width_px or y1 > height_px:
            raise ValueError(f"Marker {entry['id']} exceeds board bounds")

        board[y0:y1, x0:x1] = marker

    image_path = output_dir / "multiscale_aruco_board.png"
    config_path = output_dir / "multiscale_aruco_board_config.yaml"

    if not cv2.imwrite(str(image_path), board):
        raise RuntimeError(f"Failed to write {image_path}")
    save_config_snippet(config_path, layout)

    print(f"Board image written to: {image_path}")
    print(f"Config snippet written to: {config_path}")
    print(f"Layout preset: {args.layout}")
    print("Marker layout summary:")
    for entry in layout:
        print(
            "  ID=%d size=%.0fmm center=(%.0f, %.0f)mm"
            % (
                entry["id"],
                entry["size_mm"],
                entry["center_x_mm"],
                entry["center_y_mm"],
            )
        )


if __name__ == "__main__":
    main()
