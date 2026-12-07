"""Load and format model geometry and check sample clearance."""

import xml.etree.ElementTree as ET
import os.path as op
import os
import re

import numpy as np
import yaml

try:
    import trimesh
except ImportError:
    trimesh = None

from .project import DAIRLIB_DIR
from .prompts import DEFAULT_RAMP_ORIENTATION, DEFAULT_RAMP_POSITION


def clean_xml_namespaces(xml_str):
    """Sanitizes undeclared XML namespace prefixes (e.g. drake:tag) so standard xml.etree can parse."""
    prefixes = set(re.findall(r"<([a-zA-Z0-9_]+):[a-zA-Z0-9_]+", xml_str))
    for p in prefixes:
        if f"xmlns:{p}" not in xml_str:
            xml_str = re.sub(r"<sdf\b([^>]*)>", rf'<sdf\1 xmlns:{p}="http://{p}.org">', xml_str, count=1)
    return xml_str


def compact_sdf_content(sdf_content):
    """Extracts essential physical/inertial parameters and geometries from SDF to minimize token usage.
    
    Preserves:
      - Model name and all links (including multi-link models like jack)
      - Link poses and relative orientations
      - Inertial mass, pose, and inertia tensors
      - Collision geometry (primitive shapes: capsule, box, cylinder, sphere, or mesh URIs)
      - Collision poses
      - Friction coefficients (from Drake proximity properties or ODE surface friction)
      - Fixed/connecting joints between links
    
    Strips:
      - Verbose visual meshes and diffuse materials/colors
      - Complex Drake-internal hydroelastic tuning parameters
      - XML comments
    """
    try:
        sanitized = clean_xml_namespaces(sdf_content)
        root = ET.fromstring(sanitized)
        sdf_ver = root.get("version", "1.7")

        # Global friction fallback
        global_mu = "0.3"
        for el in root.iter():
            tag_name = el.tag.split("}")[-1]
            if tag_name in ["mu_dynamic", "mu"] and el.text and el.text.strip():
                global_mu = el.text.strip()
                break

        models = root.findall("model")
        if not models:
            m = root.find("model")
            models = [m] if m is not None else []

        lines = [f'<sdf version="{sdf_ver}">']
        for model in models:
            model_name = model.get("name", "model")
            lines.append(f'  <model name="{model_name}">')

            for link in model.findall("link"):
                link_name = link.get("name", "link")
                lines.append(f'    <link name="{link_name}">')

                link_pose = link.find("pose")
                if link_pose is not None and link_pose.text and link_pose.text.strip():
                    lines.append(f'      <pose>{link_pose.text.strip()}</pose>')

                inertial = link.find("inertial")
                if inertial is not None:
                    lines.append('      <inertial>')
                    in_pose = inertial.find("pose")
                    if in_pose is not None and in_pose.text and in_pose.text.strip():
                        lines.append(f'        <pose>{in_pose.text.strip()}</pose>')
                    mass_elem = inertial.find("mass")
                    mass_val = mass_elem.text.strip() if mass_elem is not None and mass_elem.text else "0.0"
                    lines.append(f'        <mass>{mass_val}</mass>')

                    inertia_elem = inertial.find("inertia")
                    inertia_dict = {}
                    if inertia_elem is not None:
                        for tag in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]:
                            el = inertia_elem.find(tag)
                            if el is not None and el.text and el.text.strip():
                                try:
                                    v = float(el.text.strip())
                                    inertia_dict[tag] = f"{v:.4e}" if abs(v) > 1e-15 else "0.0"
                                except ValueError:
                                    inertia_dict[tag] = el.text.strip()
                            else:
                                inertia_dict[tag] = "0.0"
                    lines.append(
                        f'        <inertia ixx="{inertia_dict.get("ixx", "0.0")}" '
                        f'iyy="{inertia_dict.get("iyy", "0.0")}" '
                        f'izz="{inertia_dict.get("izz", "0.0")}" '
                        f'ixy="{inertia_dict.get("ixy", "0.0")}" '
                        f'ixz="{inertia_dict.get("ixz", "0.0")}" '
                        f'iyz="{inertia_dict.get("iyz", "0.0")}"/>'
                    )
                    lines.append('      </inertial>')

                collisions = link.findall("collision")
                seen_mesh = False
                for coll in collisions:
                    coll_name = coll.get("name", "collision")
                    coll_pose = coll.find("pose")
                    geom = coll.find("geometry")
                    if geom is None or len(geom) == 0:
                        continue

                    child_geom = geom[0]
                    geom_tag = child_geom.tag.split("}")[-1]

                    # Deduplicate convex collision meshes for token efficiency
                    if geom_tag == "mesh":
                        if seen_mesh:
                            continue
                        seen_mesh = True

                    lines.append(f'      <collision name="{coll_name}">')
                    if coll_pose is not None and coll_pose.text and coll_pose.text.strip():
                        lines.append(f'        <pose>{coll_pose.text.strip()}</pose>')

                    if geom_tag == "capsule":
                        rad = child_geom.find("radius")
                        l_elem = child_geom.find("length")
                        rad_val = rad.text.strip() if rad is not None and rad.text else "0.0"
                        len_val = l_elem.text.strip() if l_elem is not None and l_elem.text else "0.0"
                        lines.append(f'        <geometry><capsule><radius>{rad_val}</radius><length>{len_val}</length></capsule></geometry>')
                    elif geom_tag == "box":
                        sz = child_geom.find("size")
                        sz_val = sz.text.strip() if sz is not None and sz.text else ""
                        lines.append(f'        <geometry><box><size>{sz_val}</size></box></geometry>')
                    elif geom_tag == "cylinder":
                        rad = child_geom.find("radius")
                        l_elem = child_geom.find("length")
                        rad_val = rad.text.strip() if rad is not None and rad.text else "0.0"
                        len_val = l_elem.text.strip() if l_elem is not None and l_elem.text else "0.0"
                        lines.append(f'        <geometry><cylinder><radius>{rad_val}</radius><length>{len_val}</length></cylinder></geometry>')
                    elif geom_tag == "sphere":
                        rad = child_geom.find("radius")
                        rad_val = rad.text.strip() if rad is not None and rad.text else "0.0"
                        lines.append(f'        <geometry><sphere><radius>{rad_val}</radius></sphere></geometry>')
                    elif geom_tag == "mesh":
                        uri = child_geom.find("uri")
                        uri_val = uri.text.strip() if uri is not None and uri.text else ""
                        scale = child_geom.find("scale")
                        scale_xml = f'<scale>{scale.text.strip()}</scale>' if scale is not None and scale.text else ""
                        lines.append(f'        <geometry><mesh><uri>{uri_val}</uri>{scale_xml}</mesh></geometry>')
                    else:
                        lines.append(f'        <geometry><{geom_tag}/></geometry>')

                    coll_mu = global_mu
                    for el in coll.iter():
                        t_name = el.tag.split("}")[-1]
                        if t_name in ["mu_dynamic", "mu"] and el.text and el.text.strip():
                            coll_mu = el.text.strip()
                            break
                    lines.append(f'        <surface><friction><ode><mu>{coll_mu}</mu></ode></friction></surface>')
                    lines.append('      </collision>')

                lines.append('    </link>')

            for joint in model.findall("joint"):
                j_name = joint.get("name", "joint")
                j_type = joint.get("type", "fixed")
                parent = joint.find("parent")
                child = joint.find("child")
                p_text = parent.text.strip() if parent is not None and parent.text else ""
                c_text = child.text.strip() if child is not None and child.text else ""
                lines.append(f'    <joint name="{j_name}" type="{j_type}">')
                lines.append(f'      <parent>{p_text}</parent>')
                lines.append(f'      <child>{c_text}</child>')
                j_pose = joint.find("pose")
                if j_pose is not None and j_pose.text and j_pose.text.strip():
                    lines.append(f'      <pose>{j_pose.text.strip()}</pose>')
                lines.append('    </joint>')

            lines.append('  </model>')
        lines.append('</sdf>')
        return '\n'.join(lines)
    except Exception:
        # Fallback regex-based cleaning if XML parsing fails
        clean = re.sub(r"<!--.*?-->", "", sdf_content, flags=re.DOTALL)
        clean = re.sub(r"<visual.*?</visual>", "", clean, flags=re.DOTALL)
        clean = re.sub(r"<drake:compliant_hydroelastic\s*/>", "", clean)
        clean = re.sub(r"<drake:hydroelastic_modulus>.*?</drake:hydroelastic_modulus>", "", clean)
        clean = re.sub(r"<drake:mesh_resolution_hint>.*?</drake:mesh_resolution_hint>", "", clean)
        clean = re.sub(r"<drake:hunt_crossley_dissipation>.*?</drake:hunt_crossley_dissipation>", "", clean)
        clean_lines = [l for l in clean.splitlines() if l.strip()]
        return "\n".join(clean_lines)


def compact_obj_content(lines, max_vertices=50):
    """Computes bounding geometry, centroid, and unique vertices rounded to 4 decimals to save tokens.
    
    Filters out lighting vertex normals (vn), texture coordinates (vt), and duplicate vertices.
    """
    vertices = []
    face_count = 0
    for line in lines:
        if line.startswith("v "):
            parts = line.strip().split()
            if len(parts) >= 4:
                try:
                    vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
                except ValueError:
                    pass
        elif line.startswith("f "):
            face_count += 1

    if not vertices:
        return ""

    v_arr = np.array(vertices)
    min_pt = v_arr.min(axis=0)
    max_pt = v_arr.max(axis=0)
    extents = max_pt - min_pt
    centroid = (min_pt + max_pt) / 2.0

    # Deduplicate vertices with 4-decimal precision (0.1 mm precision)
    unique_verts = []
    seen = set()
    for v in vertices:
        vr = (round(v[0], 4), round(v[1], 4), round(v[2], 4))
        if vr not in seen:
            seen.add(vr)
            unique_verts.append(vr)

    out = [
        f"# 3D Bounds: x=[{min_pt[0]:.4f}, {max_pt[0]:.4f}], y=[{min_pt[1]:.4f}, {max_pt[1]:.4f}], z=[{min_pt[2]:.4f}, {max_pt[2]:.4f}]",
        f"# Dimensions: length(x)={extents[0]:.4f}, width(y)={extents[1]:.4f}, height(z)={extents[2]:.4f}",
        f"# Centroid: [{centroid[0]:.4f}, {centroid[1]:.4f}, {centroid[2]:.4f}]",
        f"# Vertices: {len(vertices)} ({len(unique_verts)} unique), Faces: {face_count}",
    ]

    capped_verts = unique_verts[:max_vertices]
    for v in capped_verts:
        out.append(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}")
    if len(unique_verts) > max_vertices:
        out.append(f"# [... {len(unique_verts) - max_vertices} unique vertices omitted ...]")

    return "\n".join(out)


def load_object_files_context(sim_params_path, max_obj_lines=50, include_collision_meshes=False,
                              require_all_models=False):
    """Loads full text content of SDF and OBJ files referenced in sim_params.yaml.
    
    The primary OBJ excludes convex pieces and controller files. When requested,
    also loads every mesh referenced by an SDF collision, including convex pieces.
    DO NOT PRUNE OBJs: Loads the complete raw OBJ and SDF files so the LLM has
    full geometric information (including all vertices and faces).
    Returns list of dicts with keys: 'object_index', 'object_name', 'sdf_path', 'sdf_content',
    'obj_path', 'obj_content'.
    """
    if not op.exists(sim_params_path):
        raise FileNotFoundError(f"sim_params file not found: {sim_params_path}")

    with open(sim_params_path, "r") as f:
        sim_params = yaml.safe_load(f)

    object_models = sim_params.get("object_models", [])
    contexts = []

    for idx, model_rel_path in enumerate(object_models):
        sdf_path = op.join(DAIRLIB_DIR, model_rel_path) if not op.isabs(model_rel_path) else model_rel_path
        if not op.exists(sdf_path):
            if require_all_models:
                raise FileNotFoundError(f"Configured object {idx} SDF file not found: {sdf_path}")
            print(f"[Warning] SDF file not found: {sdf_path}")
            continue

        model_dir = op.dirname(sdf_path)
        obj_name = op.splitext(op.basename(sdf_path))[0]

        # Read SDF content without pruning
        with open(sdf_path, "r", errors="ignore") as f_sdf:
            raw_sdf = f_sdf.read()
        sdf_content = raw_sdf

        # Locate corresponding OBJ file (not convex, not controller)
        obj_content = ""
        obj_path = None
        if op.exists(model_dir):
            for fname in sorted(os.listdir(model_dir)):
                if fname.endswith(".obj") and "convex" not in fname.lower() and "controller" not in fname.lower():
                    obj_path = op.join(model_dir, fname)
                    with open(obj_path, "r", errors="ignore") as f_obj:
                        obj_content = f_obj.read()
                    break

        collision_meshes = []
        if include_collision_meshes:
            root = ET.fromstring(clean_xml_namespaces(raw_sdf))
            seen_paths = {op.abspath(obj_path)} if obj_path else set()
            for uri_node in root.findall(".//collision/geometry/mesh/uri"):
                uri = (uri_node.text or "").strip()
                if uri.startswith("package://dairlib/"):
                    mesh_path = op.join(DAIRLIB_DIR, uri[len("package://dairlib/"):])
                elif uri.startswith("file://"):
                    mesh_path = uri[len("file://"):]
                elif "://" in uri or not uri:
                    raise ValueError(f"Cannot resolve collision mesh URI {uri!r} in {sdf_path}")
                else:
                    mesh_path = uri if op.isabs(uri) else op.join(model_dir, uri)
                mesh_path = op.abspath(mesh_path)
                if mesh_path in seen_paths:
                    continue
                if not op.isfile(mesh_path):
                    raise FileNotFoundError(f"SDF {sdf_path} references missing collision mesh: {mesh_path}")
                if not mesh_path.lower().endswith(".obj"):
                    raise ValueError(f"Collision mesh cannot be sent as OBJ text: {mesh_path}")
                with open(mesh_path, "r", errors="ignore") as mesh_file:
                    collision_meshes.append({
                        "path": op.relpath(mesh_path, DAIRLIB_DIR),
                        "content": mesh_file.read(),
                    })
                seen_paths.add(mesh_path)

        context = {
            "object_index": idx,
            "object_name": obj_name,
            "sdf_path": op.relpath(sdf_path, DAIRLIB_DIR),
            "sdf_content": sdf_content,
            "obj_path": op.relpath(obj_path, DAIRLIB_DIR) if obj_path else "N/A",
            "obj_content": obj_content,
        }
        if include_collision_meshes:
            context["collision_meshes"] = collision_meshes
        contexts.append(context)

    return contexts


def load_environment_files_context(demo_name):
    """Loads complete text content of fixed environment URDF/SDF and OBJ files.
    
    For 3d_printer, loads new_ramp.urdf and all 14 ramp OBJ files (ramp1.obj through ramp14.obj).
    For T_in_hole and block_ramp, loads the welded fixture SDF, its collision OBJs and its pose.
    DO NOT PRUNE OBJs: Loads full vertices, normals, and faces.
    """
    env_contexts = []
    welded_fixtures = {
        "T_in_hole": ("T_hole", "examples/sampling_c3/T_in_hole/parameters/hole_pose.yaml"),
        "block_ramp": ("ramp", "examples/sampling_c3/block_ramp/parameters/ramp_pose.yaml"),
    }
    if demo_name in welded_fixtures:
        env_name, params_rel = welded_fixtures[demo_name]
        params_path = op.join(DAIRLIB_DIR, params_rel)
        with open(params_path) as stream:
            pose = yaml.safe_load(stream)
        sdf_path = op.join(DAIRLIB_DIR, pose["model"])
        with open(sdf_path) as stream:
            sdf_content = stream.read()
        root = ET.fromstring(clean_xml_namespaces(sdf_content))
        objs = []
        seen = set()
        for node in root.findall(".//collision/geometry/mesh/uri"):
            path = op.normpath(op.join(op.dirname(sdf_path), node.text.strip()))
            if path not in seen:
                with open(path) as stream:
                    objs.append({"path": op.relpath(path, DAIRLIB_DIR), "content": stream.read()})
                seen.add(path)
        env_contexts.append({
            "env_name": env_name, "sdf_path": pose["model"], "sdf_content": sdf_content,
            "objs": objs, "mesh_scale": 1.0,
            "quaternion_wxyz": pose["quaternion_wxyz"], "position_xyz": pose["position_xyz"],
        })
    if demo_name == "3d_printer":
        ramp_dir = op.join(DAIRLIB_DIR, "examples", "sampling_c3", "urdf", "three_d_printer", "ramp")
        urdf_path = op.join(ramp_dir, "new_ramp.urdf")
        urdf_content = ""
        if op.exists(urdf_path):
            with open(urdf_path, "r", errors="ignore") as f:
                urdf_content = f.read()

        # The URDF is the source of truth for collision geometry.  Do not scan
        # the directory: doing so can silently omit a referenced part or add an
        # unrelated OBJ.  Every referenced ramp OBJ is passed through verbatim.
        mesh_names = re.findall(
            r'<mesh\s+[^>]*\bfilename\s*=\s*["\']([^"\']+\.obj)["\']',
            urdf_content,
            flags=re.IGNORECASE,
        )
        unique_mesh_names = []
        for mesh_name in mesh_names:
            if mesh_name not in unique_mesh_names:
                unique_mesh_names.append(mesh_name)

        ramp_objs = []
        missing_meshes = []
        for mesh_name in unique_mesh_names:
            obj_path = op.join(ramp_dir, mesh_name)
            if not op.isfile(obj_path):
                missing_meshes.append(mesh_name)
                continue
            with open(obj_path, "r", errors="ignore") as f:
                obj_text = f.read()
            ramp_objs.append({
                "name": mesh_name,
                "path": op.relpath(obj_path, DAIRLIB_DIR),
                "content": obj_text,
            })

        if missing_meshes:
            raise FileNotFoundError(
                "Ramp URDF references OBJ file(s) that could not be included in "
                f"the LLM context: {', '.join(missing_meshes)}"
            )

        env_contexts.append({
            "env_name": "ramp",
            "urdf_path": op.relpath(urdf_path, DAIRLIB_DIR) if op.exists(urdf_path) else "new_ramp.urdf",
            "urdf_content": urdf_content,
            "objs": ramp_objs,
        })
    return env_contexts


def format_object_files_context_str(object_contexts, include_obj=True, env_contexts=None):
    """Formats the object file contexts into a context section.

    Includes complete unpruned SDF and OBJ mesh geometries and fixed environment URDF/OBJs.
    """
    sections = []
    for ctx in object_contexts:
        obj_sec = [f"[Object {ctx['object_index']}: {ctx['object_name']}]"]
        if ctx.get("sdf_content"):
            obj_sec.append(f"SDF ({ctx['sdf_path']}):\n{ctx['sdf_content'].strip()}")
        if include_obj and ctx.get("obj_content"):
            obj_sec.append(f"OBJ Geometry ({ctx['obj_path']}):\n{ctx['obj_content'].strip()}")
        if include_obj:
            for mesh in ctx.get("collision_meshes", []):
                obj_sec.append(f"Collision OBJ Geometry ({mesh['path']}):\n{mesh['content'].strip()}")
        sections.append("\n".join(obj_sec))

    if env_contexts:
        for env in env_contexts:
            env_sec = [f"[Fixed Environment: {env['env_name']}]"]
            if env.get("sdf_content"):
                env_sec.append(f"SDF ({env['sdf_path']}):\n{env['sdf_content'].strip()}")
            if "position_xyz" in env:
                env_sec.append(f"Welded world pose: quaternion [w,x,y,z] {env['quaternion_wxyz']}, position [x,y,z] {env['position_xyz']}. Mesh coordinates are in meters.")
            if env.get("urdf_content"):
                env_sec.append(f"URDF ({env['urdf_path']}):\n{env['urdf_content'].strip()}")
            if include_obj and env.get("objs"):
                for obj in env["objs"]:
                    env_sec.append(f"OBJ Geometry ({obj['path']}):\n{obj['content'].strip()}")
            sections.append("\n".join(env_sec))

    return "\n\n".join(sections)



def quat_to_rot_matrix(q_wxyz):
    """Converts a normalized quaternion [qw, qx, qy, qz] into a 3x3 rotation matrix."""
    q = np.array(q_wxyz, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm > 1e-12:
        q = q / norm
    else:
        q = np.array([1.0, 0.0, 0.0, 0.0])
    w, x, y, z = q[0], q[1], q[2], q[3]
    return np.array([
        [1.0 - 2.0 * (y**2 + z**2), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x**2 + z**2), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x**2 + y**2)],
    ], dtype=np.float64)


def fallback_parse_obj(filepath):
    """Fallback OBJ parser to extract triangle vertex arrays if trimesh is unavailable."""
    verts = []
    faces = []
    with open(filepath, "r", errors="ignore") as f:
        for line in f:
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == "v" and len(parts) >= 4:
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
            elif parts[0] == "f" and len(parts) >= 4:
                idx_list = [int(p.split("/")[0]) - 1 for p in parts[1:]]
                for k in range(1, len(idx_list) - 1):
                    faces.append([idx_list[0], idx_list[k], idx_list[k + 1]])
    V = np.array(verts, dtype=np.float64)
    F = np.array(faces, dtype=np.int32)
    if len(F) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    return V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]


def rpy_to_rot_matrix(roll, pitch, yaw):
    """Converts roll, pitch, yaw angles (in radians, intrinsic/extrinsic Drake convention) into a 3x3 rotation matrix."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr]
    ], dtype=np.float64)


def pose_str_to_transform(pose_str):
    """Converts an SDF/URDF pose string 'x y z [r p y]' into a 4x4 homogenous transformation matrix."""
    T = np.eye(4, dtype=np.float64)
    if not pose_str:
        return T
    parts = [float(x) for x in pose_str.strip().split()]
    if len(parts) >= 3:
        T[:3, 3] = parts[:3]
    if len(parts) >= 6:
        T[:3, :3] = rpy_to_rot_matrix(parts[3], parts[4], parts[5])
    return T


def sdf_to_trimesh(sdf_path):
    """Parses collision geometries from an SDF file and reconstructs a combined 3D trimesh.
    
    Supports primitive shapes (<capsule>, <box>, <cylinder>, <sphere>) and mesh URIs
    transformed by their link and collision poses.
    """
    if not op.exists(sdf_path) or trimesh is None:
        return None
    try:
        with open(sdf_path, "r", errors="ignore") as f:
            text = f.read()
        sanitized = clean_xml_namespaces(text)
        root = ET.fromstring(sanitized)
        sdf_dir = op.dirname(sdf_path)

        sub_meshes = []
        for model in root.iter("model"):
            for link in model.findall("link"):
                link_pose_str = link.findtext("pose")
                link_T = pose_str_to_transform(link_pose_str)
                for coll in link.findall("collision"):
                    coll_pose_str = coll.findtext("pose")
                    coll_T = pose_str_to_transform(coll_pose_str)
                    T = link_T @ coll_T

                    geom = coll.find("geometry")
                    if geom is None or len(geom) == 0:
                        continue
                    child = geom[0]
                    tag = child.tag.split("}")[-1]
                    m = None
                    if tag == "capsule":
                        rad = float(child.findtext("radius", "0.025"))
                        length = float(child.findtext("length", "0.125"))
                        m = trimesh.creation.capsule(height=length, radius=rad, count=[8, 8])
                    elif tag == "box":
                        sz_str = child.findtext("size", "0.1 0.1 0.1")
                        sz = [float(x) for x in sz_str.strip().split()]
                        m = trimesh.creation.box(extents=sz)
                    elif tag == "cylinder":
                        rad = float(child.findtext("radius", "0.025"))
                        length = float(child.findtext("length", "0.125"))
                        m = trimesh.creation.cylinder(radius=rad, height=length, sections=16)
                    elif tag == "sphere":
                        rad = float(child.findtext("radius", "0.025"))
                        m = trimesh.creation.icosphere(subdivisions=2, radius=rad)
                    elif tag == "mesh":
                        uri = child.findtext("uri", "")
                        mesh_file = op.join(sdf_dir, uri) if not op.isabs(uri) else uri
                        if op.exists(mesh_file):
                            # force="mesh": a multi-material OBJ loads as a Scene.
                            m = trimesh.load(mesh_file, process=False, force="mesh")
                            scale_str = child.findtext("scale")
                            if scale_str:
                                scale = [float(x) for x in scale_str.strip().split()]
                                m.apply_scale(scale)

                    if m is not None:
                        m.apply_transform(T)
                        sub_meshes.append(m)

        if sub_meshes:
            if len(sub_meshes) == 1:
                return sub_meshes[0]
            return trimesh.util.concatenate(sub_meshes)
    except Exception as e:
        print(f"[Warning] Failed to construct mesh from SDF {sdf_path}: {e}")
    return None


def load_object_meshes(object_contexts):
    """Preloads 3D triangle data from OBJ meshes or SDF collision geometries for distance queries.
    
    Returns:
        dict mapping object_index -> {
            'name': object_name,
            'v0': (N, 3) ndarray,
            'v1': (N, 3) ndarray,
            'v2': (N, 3) ndarray,
        }
    """
    meshes = {}
    for ctx in object_contexts:
        idx = ctx.get("object_index")
        name = ctx.get("object_name", f"object_{idx}")
        rel_obj = ctx.get("obj_path")
        m = None

        # 1. Try loading from OBJ file
        if rel_obj and rel_obj != "N/A":
            abs_obj = op.join(DAIRLIB_DIR, rel_obj) if not op.isabs(rel_obj) else rel_obj
            if op.exists(abs_obj):
                try:
                    if trimesh is not None:
                        # force="mesh": a multi-material OBJ (e.g. the lettered
                        # cube's textured faces + fillets) loads as a Scene.
                        m = trimesh.load(abs_obj, process=False, force="mesh")
                    else:
                        v0, v1, v2 = fallback_parse_obj(abs_obj)
                        meshes[idx] = {
                            "name": name,
                            "v0": v0,
                            "v1": v1,
                            "v2": v2,
                        }
                        print(f"[Mesh] Loaded 3D geometry for Object {idx} ({name}) via fallback: {len(v0)} triangular faces.")
                        continue
                except Exception as e:
                    print(f"[Warning] Could not load mesh for Object {idx} from {abs_obj}: {e}")
            else:
                print(f"[Warning] OBJ file not found for mesh distance: {abs_obj}")

        # 2. If no OBJ mesh loaded, try constructing mesh from SDF collision primitives
        if m is None and ctx.get("sdf_path"):
            abs_sdf = op.join(DAIRLIB_DIR, ctx["sdf_path"]) if not op.isabs(ctx["sdf_path"]) else ctx["sdf_path"]
            m = sdf_to_trimesh(abs_sdf)

        if m is not None:
            faces = np.array(m.faces, dtype=np.int32)
            vertices = np.array(m.vertices, dtype=np.float64)
            v0 = vertices[faces[:, 0]]
            v1 = vertices[faces[:, 1]]
            v2 = vertices[faces[:, 2]]
            meshes[idx] = {
                "name": name,
                "v0": v0,
                "v1": v1,
                "v2": v2,
            }
            print(f"[Mesh] Loaded 3D geometry for Object {idx} ({name}): {len(v0)} triangular faces.")
    return meshes


def load_environment_meshes(env_contexts, ramp_position=None, ramp_orientation=None):
    """Loads transformed 3D world-space triangle data for fixed environment geometry.

    For 3d_printer, applies mesh scale (0.001), local roll (1.5708 rad), and ramp world pose.
    Returns:
        dict mapping env_name -> {
            'name': env_name,
            'v0': (N, 3) ndarray,
            'v1': (N, 3) ndarray,
            'v2': (N, 3) ndarray,
        }
    """
    if not env_contexts:
        return {}

    if ramp_position is None:
        ramp_position = DEFAULT_RAMP_POSITION
    if ramp_orientation is None:
        ramp_orientation = DEFAULT_RAMP_ORIENTATION

    R_world = quat_to_rot_matrix(ramp_orientation)
    roll = 1.5708
    R_local = np.array([
        [1.0, 0.0, 0.0],
        [0.0, np.cos(roll), -np.sin(roll)],
        [0.0, np.sin(roll), np.cos(roll)],
    ])
    R_comb = R_world @ R_local
    p_world = np.array(ramp_position, dtype=np.float64)

    env_meshes = {}
    for env in env_contexts:
        name = env.get("env_name", "environment")
        if "position_xyz" in env:
            R_comb = quat_to_rot_matrix(env["quaternion_wxyz"])
            p_world = np.array(env["position_xyz"], dtype=float)
            mesh_scale = env.get("mesh_scale", 1.0)
        else:
            R_comb = R_world @ R_local
            p_world = np.array(ramp_position, dtype=float)
            mesh_scale = 0.001
        objs = env.get("objs", [])
        all_v0, all_v1, all_v2 = [], [], []

        for obj in objs:
            rel_path = obj.get("path")
            abs_path = op.join(DAIRLIB_DIR, rel_path) if not op.isabs(rel_path) else rel_path
            if not op.exists(abs_path):
                continue
            v0, v1, v2 = fallback_parse_obj(abs_path)
            if len(v0) == 0:
                continue
            v0_w = (R_comb @ (v0 * mesh_scale).T).T + p_world
            v1_w = (R_comb @ (v1 * mesh_scale).T).T + p_world
            v2_w = (R_comb @ (v2 * mesh_scale).T).T + p_world
            all_v0.append(v0_w)
            all_v1.append(v1_w)
            all_v2.append(v2_w)

        if all_v0:
            env_meshes[name] = {
                "name": name,
                "v0": np.vstack(all_v0),
                "v1": np.vstack(all_v1),
                "v2": np.vstack(all_v2),
            }
            print(f"[Mesh] Loaded fixed environment '{name}' with {len(env_meshes[name]['v0'])} triangular faces.")

    return env_meshes


def point_segment_distance(P, A, B):
    """Vectorized distance from point P to line segments A-B."""
    AB = B - A
    AP = P - A
    AB_dot_AB = np.sum(AB * AB, axis=-1)
    AB_dot_AB = np.maximum(AB_dot_AB, 1e-12)
    t = np.clip(np.sum(AP * AB, axis=-1) / AB_dot_AB, 0.0, 1.0)
    closest = A + t[:, None] * AB
    diff = P - closest
    return np.sqrt(np.sum(diff * diff, axis=-1))


def point_mesh_distance(P, v0, v1, v2):
    """Computes exact minimum Euclidean distance from 3D point P to triangular mesh faces (v0, v1, v2)."""
    if len(v0) == 0:
        return float("inf")

    e0 = v1 - v0
    e1 = v2 - v0
    n = np.cross(e0, e1)
    n_len_sq = np.sum(n * n, axis=-1)
    valid = n_len_sq > 1e-18
    n_len = np.sqrt(np.maximum(n_len_sq, 1e-18))
    n_unit = np.where(valid[:, None], n / n_len[:, None], 0.0)

    w = P - v0
    dist_plane = np.sum(w * n_unit, axis=-1)
    P_proj = P - dist_plane[:, None] * n_unit

    # Compute normalized barycentric coordinates of P_proj on triangle (v0, v1, v2)
    b0 = np.sum(np.cross(v2 - v1, P_proj - v1) * n, axis=-1) / np.maximum(n_len_sq, 1e-18)
    b1 = np.sum(np.cross(v0 - v2, P_proj - v2) * n, axis=-1) / np.maximum(n_len_sq, 1e-18)
    b2 = np.sum(np.cross(v1 - v0, P_proj - v0) * n, axis=-1) / np.maximum(n_len_sq, 1e-18)
    inside = (b0 >= -1e-5) & (b1 >= -1e-5) & (b2 >= -1e-5) & valid

    d_seg0 = point_segment_distance(P, v0, v1)
    d_seg1 = point_segment_distance(P, v1, v2)
    d_seg2 = point_segment_distance(P, v2, v0)
    d_boundary = np.minimum(d_seg0, np.minimum(d_seg1, d_seg2))

    dist = np.where(inside, np.abs(dist_plane), d_boundary)
    return float(np.min(dist))


def validate_sample_clearance(sample_xyz, object_poses, object_meshes, env_meshes=None, min_clearance=0.03):
    """Validates that sample_xyz is at least min_clearance away from any object face or environment geometry.
    
    Args:
        sample_xyz: list or array [x, y, z] of proposed sample
        object_poses: list of dicts with 'object_index', 'position_xyz', 'quaternion_wxyz'
        object_meshes: dict mapping object_index -> {'name': str, 'v0': array, 'v1': array, 'v2': array}
        env_meshes: optional dict mapping env_name -> {'name': str, 'v0': array, 'v1': array, 'v2': array}
        min_clearance: float, minimum distance in meters (default 0.03 = 30mm)
        
    Returns:
        (is_valid: bool, violation_reason: str, min_observed_dist: float)
    """
    if np.asarray(sample_xyz).ndim == 2:
        distances = []
        for i, sample in enumerate(sample_xyz):
            valid, reason, distance = validate_sample_clearance(
                sample, object_poses, object_meshes, env_meshes, min_clearance)
            if not valid:
                return False, f"End-effector {i}: {reason}", distance
            distances.append(distance)
        return True, None, min(distances)

    if (not object_poses or not object_meshes) and not env_meshes:
        return True, "", float("inf")

    sample_pt = np.array(sample_xyz, dtype=np.float64)
    min_dist_overall = float("inf")
    worst_reason = ""

    if object_poses and object_meshes:
        for obj in object_poses:
            idx = obj.get("object_index")
            mesh_data = object_meshes.get(idx)
            if mesh_data is None:
                continue
            p = np.array(obj.get("position_xyz", [0, 0, 0]), dtype=np.float64)
            q = np.array(obj.get("quaternion_wxyz", [1, 0, 0, 0]), dtype=np.float64)

            R = quat_to_rot_matrix(q)
            # Transform sample point to object's local body frame: P_body = R.T @ (sample_pt - p)
            P_body = R.T @ (sample_pt - p)
            d = point_mesh_distance(P_body, mesh_data["v0"], mesh_data["v1"], mesh_data["v2"])

            if d < min_dist_overall:
                min_dist_overall = d
                name = mesh_data.get("name", f"object_{idx}")
                worst_reason = (
                    f"distance to Object {idx} ({name}) face is {d:.4f}m, "
                    f"which is less than the required minimum clearance of {min_clearance:.4f}m ({min_clearance * 1000:.1f}mm)"
                )

    if env_meshes:
        for env_name, mesh_data in env_meshes.items():
            if mesh_data is None or len(mesh_data.get("v0", [])) == 0:
                continue
            d = point_mesh_distance(sample_pt, mesh_data["v0"], mesh_data["v1"], mesh_data["v2"])
            if d < min_dist_overall:
                min_dist_overall = d
                worst_reason = (
                    f"distance to fixed environment ({env_name}) geometry is {d:.4f}m, "
                    f"which is less than the required minimum clearance of {min_clearance:.4f}m ({min_clearance * 1000:.1f}mm)"
                )

    if min_dist_overall < min_clearance - 1e-6:
        return False, worst_reason, min_dist_overall

    return True, "", min_dist_overall
