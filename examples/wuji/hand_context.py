"""Describe the runtime URDF as SDF without changing the simulation assets."""
import xml.etree.ElementTree as ET

from model import ROOT


def hand_sdf_context(model):
    """Export joint zero frames, geometry, inertias, axes, and hardware limits.

    SDF link frames are the URDF link frames. Each child link's zero pose is
    expressed relative to its parent; joint axes are in the child/joint frame.
    The model pose supplies the same calibrated mount rotation as add_hand.
    """
    source = ROOT / "urdf/wuji/urdf" / f"{model.hand}.urdf"
    robot = ET.parse(source).getroot()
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

    element(hand, "pose", "0 0 0 " + " ".join(map(str, model.config["mount_rpy"])))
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
    return (f"[Wuji {model.hand} hand SDF, derived from runtime model {source.name}]\n"
            "Joint angles are radians relative to the joint zero frames below. "
            "Use the supplied ordered joint_names for all twenty-element arrays. "
            "Simulation uses only the URDF collision meshes and declared housing filters. The reduced "
            "C3 controller uses fitted link spheres, with local CAD-surface calibration.\n"
            + ET.tostring(sdf, encoding="unicode"))
