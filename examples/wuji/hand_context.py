"""Describe the runtime URDF as SDF without changing the simulation assets."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from model import ROOT


def thumb_reach_context(model):
    """Full URDF limits and wristward thumb landmarks for the active hand."""
    thumb = slice(0, 4)
    wristward = np.array([0., -1., 0.])
    if model.world_pose is not None:
        wristward = model.world_pose.rotation() @ wristward
    context = model.plant.CreateDefaultContext()
    distal = model.plant.GetFrameByName(f"{model.hand[0]}_thumb_distal", model.hand_index)
    q = np.asarray(model.config["initial_q"], dtype=float).copy()
    examples = []
    for block in ([0.1, -0.05, 1.45, 1.55], [-0.6, 0.55, 1.45, 1.45], [-0.9, 0.6, 1.5, 1.4]):
        if np.any(block < model.lower[thumb]) or np.any(block > model.upper[thumb]):
            continue
        q[thumb] = block
        model.plant.SetPositions(context, model.hand_index, q)
        tip = model.frames[0].CalcPoseInWorld(context).translation()
        ip = distal.CalcPoseInWorld(context).translation()
        examples.append({
            "thumb_angles_rad": block,
            "urdf_tip_frame_world_xyz_m": tip.round(4).tolist(),
            "ip_to_tip_world_xyz_m": (tip - ip).round(4).tolist(),
        })
    return {
        "joint_order": model.joint_names[thumb],
        "urdf_lower_rad": model.lower[thumb].tolist(),
        "urdf_upper_rad": model.upper[thumb].tolist(),
        "wristward_direction_world": wristward.round(4).tolist(),
        "wristward_fk_examples": examples,
    }


def _rotation(rpy):
    """URDF rpy (fixed-axis roll, pitch, yaw) as a rotation matrix."""
    r, p, y = rpy
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _obj_mesh(path):
    """Vertices (m) and triangles (0-based) of an OBJ file."""
    vertices, faces = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                vertices.append([float(v) for v in line.split()[1:4]])
            elif line.startswith("f "):
                ids = [int(token.split("/")[0]) for token in line.split()[1:]]
                ids = [i - 1 if i > 0 else len(vertices) + i for i in ids]
                faces.extend([ids[0], ids[k], ids[k + 1]] for k in range(1, len(ids) - 1))
    return np.array(vertices), np.array(faces, dtype=int)


# Decimation budget (triangles) per link: fingers, and the large palm/mount.
FINGER_FACES = 64
PALM_FACES = 128


# Decimation budget (triangles) for the manipulated object's collision mesh.
OBJECT_FACES = 96


def _decimate(vertices, faces, target):
    """Quadric edge collapse to about `target` triangles; (vertices, faces)."""
    import pymeshlab
    meshes = pymeshlab.MeshSet()
    meshes.add_mesh(pymeshlab.Mesh(vertices, faces))
    meshes.meshing_merge_close_vertices(threshold=pymeshlab.PercentageValue(0.5))
    meshes.meshing_decimation_quadric_edge_collapse(
        targetfacenum=target, preservenormal=True, planarquadric=True, qualitythr=0.3)
    simplified = meshes.current_mesh()
    v, f = simplified.vertex_matrix(), simplified.face_matrix()
    used = np.unique(f)
    remap = np.zeros(len(v), dtype=int)
    remap[used] = np.arange(len(used))
    return v[used], remap[f]


def _mesh_text(v, f, decimals=1):
    return ("vertices_mm [" + " ".join(f"{x:.{decimals}f},{y:.{decimals}f},{z:.{decimals}f}"
                                      for x, y, z in 1e3 * v)
            + "] triangles [" + " ".join(f"{a},{b},{c}" for a, b, c in f) + "]")


def _sdf_pose(text):
    """SDF <pose> x y z roll pitch yaw as (R, p)."""
    values = [float(x) for x in (text or "0 0 0 0 0 0").split()]
    return _rotation(values[3:6]), np.array(values[:3])


def object_collision_context(sdf_path, kind):
    """The object's SDF collision meshes in its model frame, merged and
    decimated to about OBJECT_FACES triangles, as prompt text (the full
    collision OBJ is a thousand triangles). Primitive collision shapes
    (the jack's capsules) are exact in the SDF itself; None when there is
    no collision mesh."""
    from model import object_signed_distance
    sdf_path = Path(sdf_path)
    root = ET.parse(sdf_path).getroot()
    vertices, faces, names = [], [], []
    for link in root.iter("link"):
        R_link, p_link = _sdf_pose(link.findtext("pose"))
        for shape in link.findall("collision"):
            mesh = shape.find("geometry/mesh")
            if mesh is None:
                continue
            uri = mesh.findtext("uri").strip()
            v, f = _obj_mesh(sdf_path.parent / uri)
            v = v * np.array([float(s) for s in (mesh.findtext("scale") or "1 1 1").split()])
            R, p = _sdf_pose(shape.findtext("pose"))
            faces.append(f + sum(len(x) for x in vertices))
            vertices.append((v @ R.T + p) @ R_link.T + p_link)
            names.append(uri)
    if not vertices:
        return None
    v, f = _decimate(np.vstack(vertices), np.vstack(faces), OBJECT_FACES)
    # Deviation from the true surface: the simplified vertices and face
    # centers against the exact (filleted) object, in mm.
    points = np.vstack([v, v[f].mean(axis=1)])
    error = 1e3 * np.abs(object_signed_distance(kind, points))
    return (f"[Object collision mesh, simplified] The {kind}'s collision mesh ({', '.join(names)}, "
            f"{sum(len(x) for x in faces)} triangles; the SDF above references it) in the object's model "
            f"frame, decimated to {len(f)} triangles: vertices_mm lists vertex coordinates in millimeters "
            "(x,y,z), triangles lists 0-based vertex index triples. Simplified vertices and face centers "
            f"deviate from the true surface by {np.median(error):.1f} mm (median), up to {error.max():.1f} mm. "
            "Place it with the observed object pose.\n" + _mesh_text(v, f))


def object_files_context(object_contexts, kind, env_contexts=None):
    """The first message's object section for the Wuji runners: each
    object's SDF and its simplified collision mesh (object_collision_context)
    in place of the raw OBJ files (a visual mesh, or the full collision mesh)."""
    from llm_query.geometry import DAIRLIB_DIR, format_object_files_context_str
    sections = [format_object_files_context_str(
        [{**c, "obj_content": "", "collision_meshes": []} for c in object_contexts],
        include_obj=False, env_contexts=env_contexts)]
    for c in object_contexts:
        mesh = object_collision_context(Path(DAIRLIB_DIR) / c["sdf_path"], kind)
        if mesh is not None:
            sections.append(mesh)
    return "\n\n".join(sections)


def collision_meshes(source, robot):
    """Per link, its URDF collision meshes in the link frame, merged and
    decimated (quadric edge collapse) to a few dozen triangles, as prompt text."""
    lines, seen = [], {}
    for link in robot.findall("link"):
        vertices, faces = [], []
        for shape in link.findall("collision"):
            mesh = shape.find("geometry/mesh")
            if mesh is None:
                continue
            v, f = _obj_mesh(source.parent / mesh.get("filename"))
            v = v * np.array([float(s) for s in mesh.get("scale", "1 1 1").split()])
            origin = shape.find("origin")
            xyz = np.array([float(x) for x in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()])
            rpy = [float(x) for x in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            faces.append(f + sum(len(x) for x in vertices))
            vertices.append(v @ _rotation(rpy).T + xyz)
        if not vertices:
            continue
        name = link.attrib["name"]
        # Identical geometry (index, middle and ring links share meshes): list once.
        key = np.round(np.vstack(vertices), 6).tobytes()
        if key in seen:
            lines.append(f"{name}: same mesh as {seen[key]} (in its own link frame)")
            continue
        seen[key] = name
        palm = name.endswith(("_wrist", "_mount"))
        v, f = _decimate(np.vstack(vertices), np.vstack(faces), PALM_FACES if palm else FINGER_FACES)
        lines.append(f"{name}: {_mesh_text(v, f)}")
    return ("[Hand collision meshes, simplified] For each link, its URDF collision mesh in that link's own "
            "frame (the SDF link frame below), decimated to a few dozen triangles: vertices_mm lists "
            "vertex coordinates in millimeters (x,y,z), triangles lists 0-based vertex index triples. "
            "On the bare hand, the simplified surface deviates about 0.5 mm from the true collision mesh "
            "(median) and 2 mm (95th percentile) on finger links, up to 6 mm at the worst spots, and "
            "about 3 mm (95th percentile, up to 9 mm) on the palm (wrist) and mount; keep at least 3 mm "
            "between simplified links when checking clearance. Place each link with the joint frames below "
            "(forward kinematics) to check finger-finger and finger-palm clearance.\n" + "\n".join(lines))


def hand_sdf_context(model):
    """Export joint zero frames, geometry, inertias, axes, and hardware limits.

    SDF link frames are the URDF link frames. Each child link's zero pose is
    expressed relative to its parent; joint axes are in the child/joint frame.
    The model pose supplies the same calibrated mount rotation as add_hand.
    """
    source = model.hand_model_path
    robot = ET.parse(source).getroot()
    glove_pieces = {}
    if source.name == f"{model.hand}_glove.urdf":
        manifest = ROOT / "urdf/wuji/meshes" / model.hand / "cover/compliant/compliant.json"
        glove_pieces = {
            name: [ROOT.parents[1] / piece["mesh"] for piece in pieces]
            for name, pieces in json.loads(manifest.read_text())["bodies"].items()
        }
    sdf = ET.Element("sdf", version="1.9")
    hand = ET.SubElement(sdf, "model", name=robot.attrib["name"])

    def element(parent, tag, text, **attributes):
        node = ET.SubElement(parent, tag, attributes)
        node.text = str(text)
        return node

    def pose(origin):
        if origin is None:
            return "0 0 0 0 0 0"
        return origin.get("xyz", "0 0 0") + " " + origin.get("rpy", "0 0 0")

    mount_pose = "0 0 0 " + " ".join(map(str, model.config["mount_rpy"]))
    if getattr(model, "world_pose", None) is not None:  # The table scene's hand pose.
        from pydrake.all import RigidTransform, RollPitchYaw
        X = model.world_pose.multiply(RigidTransform(RollPitchYaw(model.config["mount_rpy"]), [0, 0, 0]))
        mount_pose = " ".join(map(str, [*X.translation(), *RollPitchYaw(X.rotation()).vector()]))
    element(hand, "pose", mount_pose)
    parents = {j.find("child").get("link"): j for j in robot.findall("joint")}
    for link in robot.findall("link"):
        name = link.attrib["name"]
        node = ET.SubElement(hand, "link", name=name)
        if name in parents:
            joint = parents[name]
            element(node, "pose", pose(joint.find("origin")),
                    relative_to=joint.find("parent").get("link"))
        else:
            element(node, "pose", "0 0 0 0 0 0")
        inertia = link.find("inertial")
        if inertia is not None:
            inertial = ET.SubElement(node, "inertial")
            element(inertial, "pose", pose(inertia.find("origin")))
            element(inertial, "mass", inertia.find("mass").get("value"))
            tensor = ET.SubElement(inertial, "inertia")
            for key, value in inertia.find("inertia").attrib.items():
                element(tensor, key, value)
        # Explicit zero inertia preserves massless URDF fingertip frames.
        else:
            inertial = ET.SubElement(node, "inertial")
            element(inertial, "mass", "0")
            tensor = ET.SubElement(inertial, "inertia")
            for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"):
                element(tensor, key, "0")
        for kind in ("visual", "collision"):
            for i, shape in enumerate(link.findall(kind)):
                target = ET.SubElement(node, kind, name=shape.get("name", f"{kind}_{i}"))
                element(target, "pose", pose(shape.find("origin")))
                geometry = ET.SubElement(target, "geometry")
                original = list(shape.find("geometry"))[0]
                primitive = ET.SubElement(geometry, original.tag)
                if original.tag == "mesh":
                    element(primitive, "uri", str((source.parent / original.get("filename")).resolve()))
                    element(primitive, "scale", original.get("scale", "1 1 1"))
                else:
                    for key, value in original.attrib.items():
                        element(primitive, key, value)
                color = shape.find("material/color")
                if color is not None:
                    element(ET.SubElement(target, "material"), "diffuse", color.get("rgba"))
        for i, path in enumerate(glove_pieces.get(name, [])):
            target = ET.SubElement(node, "collision", name=f"glove_object_contact_{i}")
            mesh = ET.SubElement(ET.SubElement(target, "geometry"), "mesh")
            element(mesh, "uri", str(path))
    for joint in robot.findall("joint"):
        node = ET.SubElement(hand, "joint", name=joint.get("name"), type=joint.get("type"))
        element(node, "parent", joint.find("parent").get("link"))
        child = joint.find("child").get("link")
        element(node, "child", child)
        element(node, "pose", "0 0 0 0 0 0", relative_to=child)
        if joint.get("type") != "fixed":
            axis = ET.SubElement(node, "axis")
            original = joint.find("axis")
            element(axis, "xyz", original.get("xyz") if original is not None else "1 0 0")
            limit = ET.SubElement(axis, "limit")
            for key, value in joint.find("limit").attrib.items():
                element(limit, key, value)
            original = joint.find("dynamics")
            if original is not None:
                dynamics = ET.SubElement(axis, "dynamics")
                for key, value in original.attrib.items():
                    element(dynamics, key, value)
    mount = ET.SubElement(hand, "joint", name="world_mount_weld", type="fixed")
    element(mount, "parent", "world")
    element(mount, "child", f"{model.hand[0]}_mount")
    ET.indent(sdf, space="  ")
    if glove_pieces:
        contact_note = (
            "The fixed _cover links carry the glove visuals and mass. The glove_object_contact "
            "meshes are the simulator's palm and finger padding for contact with the object and "
            "table. Use the padding meshes for these contacts on covered links. The original "
            "collision meshes on those links are for hand self-collision. Uncovered links use "
            "their URDF collision meshes. The glove contact pieces are filtered against the hand.\n"
        )
        padding_meshes = ["[Glove object-contact meshes, simplified] Coordinates are in each body frame."]
        for name, paths in glove_pieces.items():
            vertices, faces = [], []
            for path in paths:
                v, f = _obj_mesh(path)
                faces.append(f + sum(len(part) for part in vertices))
                vertices.append(v)
            budget = PALM_FACES if name.endswith("_wrist") else FINGER_FACES
            v, f = _decimate(np.vstack(vertices), np.vstack(faces), budget)
            padding_meshes.append(f"{name}: {_mesh_text(v, f)}")
        padding_context = "\n\n" + "\n".join(padding_meshes)
    else:
        contact_note = "Simulation uses the URDF collision meshes and declared housing filters.\n"
        padding_context = ""
    return (f"[Wuji {model.hand} hand SDF, derived from runtime model {source.name}]\n"
            "Joint angles are radians relative to the joint zero frames below. "
            "Use the supplied ordered joint_names for all twenty-element arrays. "
            "The reduced C3 controller uses fitted link spheres, with local CAD-surface calibration.\n"
            + contact_note + ET.tostring(sdf, encoding="unicode") + "\n\n"
            + collision_meshes(source, robot) + padding_context)
