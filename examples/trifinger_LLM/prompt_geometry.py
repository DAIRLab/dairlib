"""Compact text geometry for LLM prompts; never rewrites simulation assets."""
import math
import re
import xml.etree.ElementTree as ET


def compact_obj(text):
    """Keep face topology and positions, dropping rendering-only OBJ records.

    Face indices are remapped after removing unused/duplicate vertices. Negative
    indices are resolved at the face's location, as required by OBJ. Positions
    use nine significant digits (sub-micron precision for these meter-scale
    models); normals, UVs, vertex colors, materials and groups are omitted.
    """
    vertices, faces = [], []
    for line in text.replace("\\\n", " ").splitlines():
        fields = line.partition("#")[0].split()
        if not fields:
            continue
        if fields[0] == "v":
            if len(fields) < 4:
                raise ValueError("OBJ vertex needs three coordinates")
            xyz = tuple(float(value) for value in fields[1:4])
            # OBJ supports homogeneous coordinates as well as optional colors.
            if len(fields) == 5:
                weight = float(fields[4])
                if weight == 0:
                    raise ValueError("OBJ homogeneous vertex weight is zero")
                xyz = tuple(value / weight for value in xyz)
            if not all(math.isfinite(value) for value in xyz):
                raise ValueError("OBJ vertex coordinates must be finite")
            vertices.append(xyz)
        elif fields[0] == "f":
            face = []
            for corner in fields[1:]:
                index = int(corner.split("/", 1)[0])
                if index == 0:
                    raise ValueError("OBJ face indices start at one")
                face.append(index - 1 if index > 0 else len(vertices) + index)
            if len(face) < 3:
                raise ValueError("OBJ face needs at least three vertices")
            faces.append(face)
        elif fields[0] in {"l", "p", "curv", "surf"}:
            raise ValueError("Prompt OBJ compression supports polygon meshes only")
    if not vertices:
        return ""
    used = {index for face in faces for index in face} if faces else set(range(len(vertices)))
    if any(index < 0 or index >= len(vertices) for index in used):
        raise ValueError("OBJ face references a missing vertex")
    unique, mapping, output_vertices = {}, {}, []
    for index in sorted(used):
        xyz = vertices[index]
        if xyz not in unique:
            unique[xyz] = len(output_vertices) + 1
            output_vertices.append(xyz)
        mapping[index] = unique[xyz]
    lines = ["v " + " ".join(format(value, ".9g") for value in xyz)
             for xyz in output_vertices]
    lines += ["f " + " ".join(str(mapping[index]) for index in face) for face in faces]
    return "\n".join(lines)


def compact_robot_urdf(text):
    """Keep the complete joint tree, collision shapes, and dynamics in compact XML."""
    # Drake accepts its extension tags without an xmlns declaration; XML
    # parsers need one. Retain the friction/proximity extension tags verbatim.
    if "drake:" in text and "xmlns:drake=" not in text:
        text = re.sub(r"<robot\b", '<robot xmlns:drake="http://drake.mit.edu"', text, count=1)
    ET.register_namespace("drake", "http://drake.mit.edu")
    root = ET.fromstring(text)  # Discards XML comments, including xacro banners.
    for parent in root.iter():
        for child in list(parent):
            if child.tag in {"visual", "material"}:
                parent.remove(child)
        parent.text = (parent.text or "").strip() or None
        parent.tail = None
    return ET.tostring(root, encoding="unicode", short_empty_elements=True)


def compact_object_contexts(contexts):
    """Return prompt-only copies; leave raw geometry available to local checks."""
    output = []
    for context in contexts:
        compact = dict(context)
        compact["obj_content"] = compact_obj(context.get("obj_content", ""))
        if "collision_meshes" in context:
            compact["collision_meshes"] = [dict(mesh, content=compact_obj(mesh["content"]))
                                            for mesh in context["collision_meshes"]]
        output.append(compact)
    return output
