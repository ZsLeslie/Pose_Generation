"""Exercise the standalone scripts from an unrelated working directory."""

import json
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


class MappingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.data = self.root / "data"
        self.data.mkdir()
        self.laser = self.data / "sample.ply"
        self.laser.write_text(
            "ply\nformat ascii 1.0\nelement vertex 3\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
            "0 0 1 1 2 3\n0 0 2 4 5 6\n0 0 -1 7 8 9\n", encoding="ascii")

    def invoke(self, script, output, *args):
        projecting = script == "project_defects.py"
        command = [sys.executable, "-E", "-s", str(Path(__file__).with_name(script).resolve()),
                   "--data-root", str(self.data)]
        if not projecting:
            command.extend(["--laser", str(self.laser)])
        command.extend(["--output", output, *args])
        subprocess.run(command, cwd=self.root, check=True)
        report = "projection.json" if projecting else "mapping.json"
        return json.loads((self.root / output / report).read_text(encoding="utf-8"))

    def annotation(self, image, points):
        path = self.root / "region.json"
        path.write_text(json.dumps({
            "format": "defect-regions-v1", "imagePath": image, "imageWidth": 9, "imageHeight": 7,
            "shapes": [{"shape_type": "polygon", "label": "mark", "points": points}],
        }), encoding="utf-8")
        return str(path)

    def test_mirrored_side_images_and_batch_depth_selection(self):
        (self.data / "extrinsics").mkdir()
        for side, x in (("left", 2), ("right", 6)):
            with self.subTest(camera=side):
                name = f"{side}_1700000000003.jpg"
                images = self.data / f"{side}_images"
                images.mkdir()
                Image.new("RGB", (9, 7)).save(images / name)
                k = self.data / f"extrinsics/{side}_camera_intrinsic.yaml"
                storage = cv2.FileStorage(str(k), cv2.FILE_STORAGE_WRITE)
                storage.write("image_width", 9)
                storage.write("image_height", 7)
                storage.write("camera_matrix", np.array([[2., 0, 4], [0, 2, 3], [0, 0, 1]]))
                storage.release()
                poses = self.data / f"json/{side}/poses.json"
                poses.parent.mkdir(parents=True)
                matrix = np.eye(4)
                # A 45-degree yaw projects both positive depths onto one pixel.
                c = np.sqrt(0.5)
                s = c if side == "left" else -c
                matrix[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
                frame = {"front_image_name": "front_1700000000000.jpg",
                         "poses": {side: {"camera_from_world": matrix.tolist()}}}
                poses.write_text(json.dumps({"metadata": {"length_unit": "m"}, "frames": [frame]}))
                contour = [[x-1, 2], [x+1, 2], [x+1, 4], [x-1, 4]]
                region = {"uuid": side, "score": 1, "fault_type": 0, "size": {"contour": contour}}
                records = [{side: [region], f"{side}_image_name": name, "distance": 0}]
                (self.data / "json/defect_infos_by_distance.json").write_text(json.dumps(records))
                report = self.invoke("map_side_defects.py", side, "--camera", side, "--overlays")
                match = report["frames"][0]["regions"][0]
                self.assertEqual(match["pixels_xy"], [[x, 3]])
                self.assertEqual(match["laser_vertex_indices_zero_based"], [0])
                self.assertTrue((self.root / side / "overlays" / name).is_file())
                single = self.invoke("map_defects.py", side + "_single", self.annotation(name, contour))
                self.assertEqual(single["camera"], side)
                self.assertEqual(single["regions"][0]["laser_vertex_indices_zero_based"], [0, 1])

                ply = str(self.root / side / "defect_laser.ply")
                # No manual sidecars yet. Both sides must find the batch annotations.
                projected = self.invoke("project_defects.py", side + "_projection", ply, "--camera", side)
                self.assertEqual(projected["camera"], side)
                self.assertEqual(projected["frame_count"], 1)
                projected_frame = projected["frames"][0]
                self.assertEqual(projected_frame["regions"], [{"label": side, "count": 1}])
                self.assertEqual(projected_frame["projected_points"], [{"vertex_index": 0, "x": x, "y": 3}])
                self.assertTrue(projected_frame["horizontal_flip"])
                self.assertTrue((self.root / (side + "_projection") / projected_frame["overlay"]).is_file())

                # A manual sidecar takes precedence and all in-frame depths are retained.
                (self.root / "region.json").replace(images / (name + ".defects.json"))
                manual = self.invoke("project_defects.py", side + "_manual", str(self.laser), "--camera", side)
                self.assertEqual(manual["frames"][0]["regions"], [{"label": "mark", "count": 2}])
                self.assertEqual(manual["frames"][0]["in_frame_count"], 2)
                explicit = self.invoke("project_defects.py", side + "_explicit", ply, "--camera", side,
                                       "--annotations", str(self.data / "json/defect_infos_by_distance.json"))
                self.assertEqual(explicit["frames"], projected["frames"])

    def test_front_depth_selects_near_vertex(self):
        model = self.data / "pipeline/sparse_metric"
        model.mkdir(parents=True)
        (model / "cameras.bin").write_bytes(struct.pack("<QiiQQ4d", 1, 1, 1, 9, 7, 2, 2, 4.5, 3.5))
        (model / "images.txt").write_text("1 1 0 0 0 0 0 0 1 front_1.jpg\n\n")
        (self.data / "depth").mkdir()
        cv2.imencode(".png", np.full((7, 9), 1000, np.uint16))[1].tofile(self.data / "depth/front_1.png")
        annotation = self.annotation("front_1.jpg", [[2, 1], [6, 1], [6, 5], [2, 5]])
        report = self.invoke("map_defects.py", "front", annotation)
        self.assertEqual(report["regions"][0]["laser_vertex_indices_zero_based"], [0])
        self.assertTrue((self.root / "front/defect_depth.ply").is_file())


if __name__ == "__main__":
    unittest.main()
