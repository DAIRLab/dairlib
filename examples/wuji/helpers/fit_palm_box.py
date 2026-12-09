"""Fit the minimum-volume wrist box with its top parallel to the real palm.

Only controller geometry loads this calibration. The simulator loads the URDF.
The optimal projected rectangle has one edge parallel to a convex-hull edge.
"""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
import trimesh
from pydrake.all import MultibodyPlant, Parser, RigidTransform, RollPitchYaw

ROOT = Path(__file__).resolve().parents[1]  # examples/wuji


def wrist_collision_vertices(side):
    source = ROOT / f'urdf/wuji/urdf/{side}.urdf'
    config = json.loads((ROOT / f'calibration/{side}_kinematics.json').read_text())
    plant = MultibodyPlant(0.)
    Parser(plant).AddModels(str(source))
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(f'{side[0]}_mount'),
                     RigidTransform(RollPitchYaw(config['mount_rpy']), [0, 0, 0]))
    plant.Finalize()
    context = plant.CreateDefaultContext()
    X_WB = plant.GetBodyByName(f'{side[0]}_wrist').EvalPoseInWorld(context)
    vertices, hashes = [], {}
    for collision in ET.parse(source).findall(f".//link[@name='{side[0]}_wrist']/collision"):
        mesh = collision.find('geometry/mesh')
        path = (source.parent / mesh.get('filename')).resolve()
        points = np.asarray(trimesh.load(path, force='mesh', process=False).vertices)
        points = points * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        origin = collision.find('origin')
        rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
        xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
        vertices.append((X_WB @ RigidTransform(RollPitchYaw(rpy), xyz)).multiply(points.T).T)
        hashes[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    return np.vstack(vertices), hashes


def fit_palm_box(side):
    vertices, hashes = wrist_collision_vertices(side)
    hull = ConvexHull(vertices[:, :2])
    outline = vertices[hull.vertices, :2]
    edges = np.roll(outline, -1, axis=0) - outline
    best = None
    for edge in edges:
        yaw = (np.arctan2(edge[1], edge[0]) + np.pi/4) % (np.pi/2) - np.pi/4
        rotation = RollPitchYaw(0, 0, yaw).ToRotationMatrix().matrix()
        local = vertices @ rotation
        lower, upper = local.min(axis=0), local.max(axis=0)
        size = upper - lower
        volume = np.prod(size)
        if best is None or volume < best[0]:
            best = volume, rotation @ ((lower + upper)/2), size, yaw
    volume, center, size, yaw = best
    return dict(center=center.tolist(), size=size.tolist(), rpy=[0., 0., float(yaw)],
                description='Minimum-volume enclosing wrist box constrained parallel to the calibrated palm face',
                mesh_sha256=hashes, box_volume_m3=float(volume),
                urdf_collision_hull_volume_m3=float(ConvexHull(vertices).volume))


if __name__ == '__main__':
    for side in ('right', 'left'):
        data = fit_palm_box(side)
        path = ROOT / f'calibration/{side}_palm_box.json'
        path.write_text(json.dumps(data, indent=2) + '\n')
        print(side, 'center', data['center'], 'size', data['size'], 'rpy', data['rpy'])
