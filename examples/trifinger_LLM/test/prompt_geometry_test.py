import copy
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from model import ROOT
from prompt_geometry import compact_obj, compact_object_contexts, compact_robot_urdf


class PromptGeometryTest(unittest.TestCase):
    def test_faces_keep_winding_and_relative_indices_after_vertex_remap(self):
        raw = """# Geometry with duplicate and unused vertices, UVs and normals
v 0.000000000 0 0
v 1.000000000 0 0
v 0 1.000000000 0
v 0 0 0
v 8 8 8
vt 0 0
vn 0 0 1
usemtl red
f 4/1/1 2/1/1 3/1/1
f -3//1 -4//1 -2//1
"""
        compressed = compact_obj(raw)
        self.assertEqual(compressed, "v 1 0 0\nv 0 1 0\nv 0 0 0\nf 3 1 2\nf 2 1 3")
        self.assertLess(len(compressed), len(raw) / 2)

    def test_real_collision_pieces_keep_all_faces_and_vertex_positions(self):
        raw_size = compact_size = 0
        for path in sorted((ROOT / "anything/urdf/bunny").glob("*convex*.obj")):
            raw = path.read_text()
            compressed = compact_obj(raw)
            raw_size += len(raw)
            compact_size += len(compressed)
            before = [line.split() for line in raw.splitlines()]
            after = [line.split() for line in compressed.splitlines()]
            vertices = np.array([list(map(float, row[1:4])) for row in before if row and row[0] == "v"])
            new_vertices = np.array([list(map(float, row[1:4])) for row in after if row and row[0] == "v"])
            faces = [row[1:] for row in before if row and row[0] == "f"]
            new_faces = [row[1:] for row in after if row and row[0] == "f"]
            self.assertEqual(len(faces), len(new_faces))
            for face, new_face in zip(faces, new_faces):
                np.testing.assert_allclose(
                    vertices[[int(v.split("/")[0])-1 for v in face]],
                    new_vertices[[int(v)-1 for v in new_face]], atol=1e-9, rtol=1e-8)
        self.assertGreater(raw_size, 0)
        self.assertLess(compact_size, raw_size)

    def test_context_compression_does_not_mutate_geometry_for_local_checks(self):
        contexts = [{"obj_content": "v 0.0 0 0\nvn 0 0 1", "collision_meshes": [
            {"path": "part.obj", "content": "v 1.0 0 0\nvt 0 0"}]}]
        original = copy.deepcopy(contexts)
        result = compact_object_contexts(contexts)
        self.assertEqual(contexts, original)
        self.assertEqual(result[0]["obj_content"], "v 0 0 0")
        self.assertEqual(result[0]["collision_meshes"][0]["content"], "v 1 0 0")

    def test_robot_preserves_kinematics_collision_and_friction(self):
        raw = (ROOT / "urdf/trifinger.urdf").read_text()
        compressed = compact_robot_urdf(raw)
        original = ET.fromstring(raw.replace('<robot ', '<robot xmlns:drake="http://drake.mit.edu" ', 1))
        result = ET.fromstring(compressed)
        self.assertFalse(result.findall(".//visual"))
        self.assertNotIn("<!--", compressed)
        for tag in ("link", "joint", "collision", "inertial"):
            self.assertEqual(len(original.findall(".//" + tag)), len(result.findall(".//" + tag)))
        for before, after in zip(original.findall("joint"), result.findall("joint")):
            self.assertEqual([(node.tag, node.attrib) for node in before.iter()],
                             [(node.tag, node.attrib) for node in after.iter()])
        self.assertEqual(len(result.findall(".//{http://drake.mit.edu}mu_static")), 3)
        self.assertLess(len(compressed), len(raw) * .7)

    def test_invalid_geometry_is_rejected_instead_of_silently_truncated(self):
        for raw in ("v nan 0 0", "v 0 0 0\nf 0 1 1", "v 0 0 0\nf 1 2 3"):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                compact_obj(raw)


if __name__ == "__main__":
    unittest.main()
