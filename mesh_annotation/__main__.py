"""Map visible OpenMVS mesh annotations to the project's original laser point cloud."""

import argparse
import struct
from pathlib import Path

from .storage import Dataset, export, restore

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mesh", type=Path, default=ROOT / "mesh/task_456_optimized.glb")
    parser.add_argument("--laser", type=Path, default=ROOT / "outputs/456/pipeline/laser/laser.ply")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/456/mesh_annotations",
                        help="Parent directory for new timestamped runs")
    parser.add_argument("--annotations", type=Path, help="Restore a saved annotations.json")
    parser.add_argument("--export-only", action="store_true", help="Replay annotations without the GUI")
    args = parser.parse_args()
    if args.export_only and not args.annotations:
        parser.error("--export-only requires --annotations")
    print("正在读取网格、纹理和雷达点云，计算表面对应关系…", flush=True)
    try:
        data = Dataset.load(args.mesh, args.laser)
        matches = restore(args.annotations, data) if args.annotations else []
        if args.export_only:
            print(export(args.output, data, matches))
            return
    except (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError, struct.error) as exc:
        parser.exit(2, f"无法处理输入或输出文件：{exc}\n")

    import tkinter as tk
    from .app import Application
    root = tk.Tk()
    Application(root, data, args.output, matches)
    root.mainloop()


if __name__ == "__main__":
    main()
