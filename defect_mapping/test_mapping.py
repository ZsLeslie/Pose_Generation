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
        command = [sys.executable, "-E", "-s", str(Path(__file__).with_name(script).resolve()),
                   "--data-root", str(self.data)]
        if script != "project_defects.py":
            command.extend(["--laser", str(self.laser)])
        command.extend(["--output", output, *args])
        subprocess.run(command, cwd=self.root, check=True)
        report = "projection.json" if script.startswith("project_") else "mapping.json"
        return json.loads((self.root / output / report).read_text(encoding="utf-8"))

    def write_sidecar(self, image, points):
        path = image.with_suffix(image.suffix + ".defects.json")
        path.write_text(json.dumps({
            "format": "defect-regions-v1", "imagePath": image.name, "imageWidth": 9, "imageHeight": 7,
            "shapes": [{"shape_type": "polygon", "label": "mark", "points": points}],
        }), encoding="utf-8")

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
                report = self.invoke("map_defects.py", side, "--camera", side, "--overlays")
                match = report["frames"][0]["regions"][0]
                self.assertEqual(match["pixels_xy"], [[x, 3]])
                self.assertEqual(match["laser_vertex_indices_zero_based"], [0])
                self.assertTrue((self.root / side / "overlays" / name).is_file())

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
                self.write_sidecar(images / name, contour)
                manual = self.invoke("project_defects.py", side + "_manual", str(self.laser), "--camera", side)
                self.assertEqual(manual["frames"][0]["regions"], [{"label": "mark", "count": 2}])
                self.assertEqual(manual["frames"][0]["in_frame_count"], 2)
                explicit = self.invoke("project_defects.py", side + "_explicit", ply, "--camera", side,
                                       "--annotations", str(self.data / "json/defect_infos_by_distance.json"))
                self.assertEqual(explicit["frames"], projected["frames"])

    def prepare_front_model(self, model):
        model.mkdir(parents=True)
        (model / "cameras.bin").write_bytes(struct.pack("<QiiQQ4d", 1, 1, 1, 9, 7, 2, 2, 4.5, 3.5))
        (model / "images.txt").write_text("1 1 0 0 0 0 0 0 1 front_1.jpg\n\n")
        (self.data / "depth").mkdir()
        cv2.imencode(".png", np.full((7, 9), 1000, np.uint16))[1].tofile(self.data / "depth/front_1.png")

    def test_front_mapping_depth_and_vertex_order(self):
        self.prepare_front_model(self.data / "pipeline/sparse_metric")
        images = self.data / "images_undistorted"
        images.mkdir()
        Image.new("RGB", (9, 7)).save(images / "front_1.jpg")
        (self.data / "calib_front.json").write_text(json.dumps({
            "image_width": 9, "image_height": 7,
            "K": [[2, 0, 2], [0, 2, 3], [0, 0, 1]], "D": [0, 0, 0, 0, 0],
        }))
        # Both positive depths project to (6, 3) on the right of the optical axis.
        text = self.laser.read_text().split("end_header")[0]
        self.laser.write_text(text + "end_header\n1 0 1 1 2 3\n2 0 2 4 5 6\n0 0 -1 7 8 9\n")
        defect = {"uuid": "a", "score": 1, "fault_type": 2,
                  "size": {"contour": [[3, 2], [5, 2], [5, 4], [3, 4]]}}
        (self.data / "json").mkdir()
        (self.data / "json/defect_infos_by_distance_labeled.json").write_text(json.dumps([
            {"front_image_name": "front_1.jpg", "distance": 12, "front": [defect, dict(defect, uuid="b")]},
            {"front_image_name": "front_2.jpg", "front": []},
        ]))
        report = self.invoke("map_defects.py", "nearest", "--camera", "front", "--overlays")
        self.assertEqual(report["camera"], "front")
        self.assertFalse(report["horizontal_flip"])
        self.assertEqual(report["frame_count"], 1)
        self.assertEqual(report["matched_region_count"], 2)
        self.assertEqual(report["matched_laser_count"], 1)
        for region in report["frames"][0]["regions"]:
            self.assertEqual(region["pixels_xy"], [[6, 3]])
            self.assertEqual(region["laser_vertex_indices_zero_based"], [0])
        self.assertTrue((self.root / "nearest/overlays/front_1.jpg").is_file())

        depth = self.data / "depth"
        cv2.imencode(".png", np.full((7, 9), 2000, np.uint16))[1].tofile(depth / "front_1.png")
        filtered = self.invoke("map_defects.py", "filtered", "--camera", "front", "--depth-dir", str(depth))
        self.assertEqual(filtered["frames"][0]["regions"][0]["laser_vertex_indices_zero_based"], [1])
        marked = np.loadtxt(self.root / "filtered/laser_marked.ply", skiprows=10)
        np.testing.assert_array_equal(marked[:, 3:], [[1, 2, 3], [255, 0, 0], [7, 8, 9]])
        subset = np.loadtxt(self.root / "filtered/defect_laser.ply", skiprows=10, ndmin=2)
        np.testing.assert_array_equal(subset, marked[[1]])
        direct = self.invoke("map_defects.py", "rectified", "--camera", "front", "--undistorted")
        self.assertEqual(direct["matched_laser_count"], 0)
        self.assertFalse((self.root / "rectified/defect_laser.ply").exists())

    def test_front_projection_in_raw_and_rectified_coordinates(self):
        self.prepare_front_model(self.data / "pipeline/sparse_metric")
        for folder in ("image", "images_undistorted"):
            (self.data / folder).mkdir()
            Image.new("RGB", (9, 7)).save(self.data / folder / "front_1.jpg")
        calibration = self.data / "calib_front.json"
        calibration.write_text(json.dumps({
            "image_width": 9, "image_height": 7,
            "K": [[2, 0, 2], [0, 2, 3], [0, 0, 1]], "D": [-0.05, 0, 0, 0, 0],
        }))
        defect = {"uuid": "front", "score": 1, "fault_type": 2,
                  "size": {"contour": [[1, 2], [3, 2], [3, 4], [1, 4]]}}
        (self.data / "json").mkdir()
        (self.data / "json/defect_infos_by_distance_labeled.json").write_text(json.dumps([
            {"front_image_name": "front_1.jpg", "front": [defect]},
        ]))
        for mode, source, x, extra in [
            ("raw", "left", 2, ["--raw-calibration", str(calibration)]),
            ("undistorted", "right", 4, []),
        ]:
            with self.subTest(mode=mode):
                report = self.invoke("project_front_defects.py", mode, "--camera", source,
                                     "--depth-dir", str(self.data / "depth"), *extra)
                self.assertEqual(report["camera"], "front")
                self.assertEqual(report["source_camera"], source)
                self.assertFalse(report["horizontal_flip"])
                self.assertEqual(report["image_space"], mode)
                frame = report["frames"][0]
                if mode == "undistorted":
                    self.assertEqual(Path(report["annotation_calibration"]), calibration.resolve())
                    self.assertEqual(frame["regions"][0]["contour"], [[3, 2], [6, 2], [6, 5], [3, 5]])
                else:
                    self.assertIsNone(report["annotation_calibration"])
                    self.assertEqual(frame["regions"][0]["contour"], defect["size"]["contour"])
                self.assertEqual(frame["regions"][0]["vertex_indices"], [0, 1])
                self.assertEqual(frame["depth_inside_annotation_count"], 1)
                points = json.loads((self.root / mode / frame["coordinates"]).read_text())
                self.assertEqual(points["pixels_xy"], [[x, 3], [x, 3]])
                self.assertEqual(points["depth_vertex_indices"], [0])
                for folder in ("overlays", "depth_overlays"):
                    self.assertTrue((self.root / mode / folder / "front_1.jpg").is_file())
        model = self.root / "custom_model"
        (self.data / "pipeline/sparse_metric").rename(model)
        direct = self.invoke("project_front_defects.py", "pinhole", "--undistorted", "--model", str(model))
        self.assertEqual(Path(direct["model"]), model.resolve())
        self.assertEqual(direct["frames"][0]["inside_annotation_count"], 0)
        self.assertFalse((self.root / "pinhole/depth_overlays").exists())

    def test_front_task_paths_and_radial_distortion(self):
        base = self.data / "outputs/456"
        self.prepare_front_model(base / "pipeline/sparse_metric")
        laser = base / "defects/left/defect_laser.ply"
        laser.parent.mkdir(parents=True)
        self.laser.rename(laser)
        images = self.root / "task_456/images_undistorted"
        images.mkdir(parents=True)
        Image.new("RGB", (9, 7)).save(images / "front_1.jpg")
        (images.parent / "calib_front.json").write_text(json.dumps({
            "image_width": 9, "image_height": 7,
            "K": [[2, 0, 4.5], [0, 2, 3.5], [0, 0, 1]], "D": [0.2, 0, 0, 0, 0],
        }))
        contour = [[1, 1], [8, 1], [8, 6], [1, 6]]
        (self.data / "json").mkdir()
        labels = self.data / "json/defect_infos_by_distance_labeled.json"
        labels.write_text(json.dumps([{"front_image_name": "front_1.jpg", "front": [
            {"uuid": "a", "score": 1, "fault_type": 2, "size": {"contour": contour}},
        ]}]))
        script = Path(__file__).with_name("project_front_defects.py").resolve()
        subprocess.run([sys.executable, str(script), "--images", str(images)], cwd=self.data, check=True)
        report = json.loads((base / "front_projection/projection.json").read_text(encoding="utf-8"))
        self.assertEqual(Path(report["laser"]), laser.resolve())
        self.assertEqual(report["frames"][0]["regions"][0]["contour"], [[2, 2], [7, 2], [7, 5], [2, 5]])
        complete = base / "pipeline/laser/laser.ply"
        complete.parent.mkdir()
        laser.rename(complete)
        args = ["--camera", "front", "--images", str(images)]
        subprocess.run([sys.executable, str(script.with_name("map_defects.py")), *args], cwd=self.data, check=True)
        mapping = json.loads((base / "front_defects/mapping.json").read_text(encoding="utf-8"))
        self.assertEqual(Path(mapping["laser"]), complete.resolve())
        self.assertEqual(mapping["frames"][0]["regions"][0]["contour"],
                         report["frames"][0]["regions"][0]["contour"])
        subprocess.run([sys.executable, str(script), *args], cwd=self.data, check=True)
        check = json.loads((base / "front_defects_projection/projection.json").read_text(encoding="utf-8"))
        self.assertEqual(check["source_camera"], "front")
        self.assertEqual(check["hit_region_count"], 1)
        self.assertEqual(json.loads(labels.read_text())[0]["front"][0]["size"]["contour"], contour)


if __name__ == "__main__":
    unittest.main()
