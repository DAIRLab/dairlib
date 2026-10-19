"""Convex decomposition for sim since Drake cannot handle collisions with 
non-convex meshes without using the convex hull in order to avoid mismatched 
geometry."""

import numpy as np
import os
import trimesh
from lxml import etree as ET

def main(
    obj_file,
    output_dir=None,
    model_name=None,
    density=1000.0,
    resolution=400000,
    max_hulls=10,
    j=0,
    volume_shrinkage=1.0,
    scale=None,
    exact_box_decomposition=False,
):
    if scale is not None:
        volume_shrinkage = scale

    # Normalize input paths
    obj_file = os.path.abspath(obj_file)
    if output_dir is None:
        output_dir = os.path.dirname(obj_file)
    else:
        output_dir = os.path.abspath(output_dir)
        os.makedirs(output_dir, exist_ok=True)

    obj_base = os.path.basename(obj_file)
    obj_name = os.path.splitext(obj_base)[0]
    if model_name is None:
        model_name = obj_name

    # Load mesh
    mesh = trimesh.load(obj_file, force="mesh", skip_materials=True)
    mesh.density = density
    mass = mesh.mass 
    inertia = mesh.moment_inertia

    # Perform convex decomposition
    vhacd_kwargs = {
        'maxConvexHulls': max_hulls,
        'resolution': resolution,
        'minimumVolumePercentErrorAllowed': 0.001
    }
    if exact_box_decomposition:
        # Preserve narrow slots in orthogonal extrusions exactly. VHACD can
        # round the slot's back wall enough to make a tightly fitted peg fail.
        from shapely.geometry import Polygon, Point, box
        from shapely.ops import unary_union
        z_values = np.unique(mesh.vertices[:, 2])
        if len(z_values) != 2:
            raise ValueError("Exact box decomposition requires a two-plane extrusion")
        top_faces = mesh.faces[np.all(np.isclose(mesh.vertices[mesh.faces, 2], z_values[-1]), axis=1)]
        silhouette = unary_union([Polygon(mesh.vertices[face, :2]) for face in top_faces])
        xs = np.unique(mesh.vertices[:, 0])
        ys = np.unique(mesh.vertices[:, 1])
        rectangles = []
        for ymin, ymax in zip(ys[:-1], ys[1:]):
            start = None
            for i in range(len(xs) - 1):
                filled = silhouette.covers(Point((xs[i] + xs[i + 1]) / 2, (ymin + ymax) / 2))
                if filled and start is None:
                    start = xs[i]
                if start is not None and (not filled or i == len(xs) - 2):
                    end = xs[i] if not filled else xs[i + 1]
                    rectangles.append((start, ymin, end, ymax))
                    start = None
        if silhouette.symmetric_difference(unary_union([box(*r) for r in rectangles])).area > 1e-12:
            raise ValueError("Mesh silhouette is not an orthogonal extrusion")
        convex_meshes = []
        for xmin, ymin, xmax, ymax in rectangles:
            part = trimesh.creation.box(extents=[xmax - xmin, ymax - ymin, z_values[-1] - z_values[0]])
            part.apply_translation([(xmin + xmax) / 2, (ymin + ymax) / 2, z_values.mean()])
            convex_meshes.append(part)
    else:
        convex_dicts = trimesh.decomposition.convex_decomposition(mesh, **vhacd_kwargs)
        convex_meshes = [trimesh.Trimesh(**d) for d in convex_dicts]

    # Export convex hulls (and original file) as separate OBJs
    mesh.vertex_normals  # include this call to ensure vn lines in obj
    mesh.export(obj_file)
    convex_paths = []
    # Remove stale pieces when regenerating with fewer hulls.
    import glob
    for stale_path in glob.glob(os.path.join(output_dir, f"{obj_name}_convex_*.obj")):
        os.remove(stale_path)
    for i, m in enumerate(convex_meshes):
        out_path = os.path.join(output_dir, f"{obj_name}_convex_{i}.obj")
        # Translate to origin, rescale vertices, then translate back if volume_shrinkage != 1.0.
        if volume_shrinkage is not None and volume_shrinkage != 1.0 and volume_shrinkage != 1:
            T = np.eye(4)
            T[:3, 3] = -1 * m.centroid
            m.apply_transform(T)
            m = m.apply_scale(volume_shrinkage)
            m.apply_transform(np.linalg.inv(T))

        m.vertex_normals  # include this call to ensure vn lines in obj
        m.export(out_path)
        convex_paths.append(out_path)

    # Register drake namespace
    drake_ns = "drake"
    drake_uri = "uri:drake"
    ET.register_namespace(drake_ns, drake_uri)

    # Write SDF
    sdf_path = os.path.join(output_dir, obj_name + ".sdf")
    sdf = ET.Element('sdf', version="1.7")
    model = ET.SubElement(sdf, 'model', name=model_name)
    link = ET.SubElement(model, 'link', name=obj_name)

    # Inertia 
    ratio = 0.05 / mass

    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "pose").text = "0 0 0 0 0 0"
    ET.SubElement(inertial, "mass").text = f"{ratio * mass:.6g}"
    inertia_elem = ET.SubElement(inertial, "inertia")
    ET.SubElement(inertia_elem, "ixx").text = f"{ratio * inertia[0,0]:.8g}"
    ET.SubElement(inertia_elem, "iyy").text = f"{ratio * inertia[1,1]:.8g}"
    ET.SubElement(inertia_elem, "izz").text = f"{ratio * inertia[2,2]:.8g}"
    ET.SubElement(inertia_elem, "ixy").text = f"{ratio * inertia[0,1]:.8g}"
    ET.SubElement(inertia_elem, "ixz").text = f"{ratio * inertia[0,2]:.8g}"
    ET.SubElement(inertia_elem, "iyz").text = f"{ratio * inertia[1,2]:.8g}"

    # For each convex hull, add visual and collision
    for i, convex_path in enumerate(convex_paths):
        convex_obj = os.path.basename(convex_path)

        color = str((50 * (j + 1)) % 256 / 255.0) + " " + str((100 * (j + 1)) % 256 / 255.0) + " " + str((150 * (j + 1)) % 256 / 255.0) + " 1" 

        # Visual
        visual = ET.SubElement(link, "visual", name=f"convex_{i}")
        ET.SubElement(visual, "pose").text = "0 0 0 0 0 0"
        geometry = ET.SubElement(visual, "geometry")
        mesh_elem = ET.SubElement(geometry, "mesh")
        ET.SubElement(mesh_elem, "uri").text = convex_obj
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "diffuse").text = color

        # Collision
        collision = ET.SubElement(link, "collision", name=f"convex_{i}_volume")
        ET.SubElement(collision, "pose").text = "0 0 0 0 0 0"
        geometry = ET.SubElement(collision, "geometry")
        mesh_elem = ET.SubElement(geometry, "mesh")
        ET.SubElement(mesh_elem, "uri").text = convex_obj

        # Drake proximity properties
        prox = ET.SubElement(
            collision,
            ET.QName(drake_uri, "proximity_properties")
        )
        ET.SubElement(prox, ET.QName(drake_uri, "compliant_hydroelastic"))
        ET.SubElement(prox, ET.QName(drake_uri, "hydroelastic_modulus")).text = " 3.0e7 "
        ET.SubElement(prox, ET.QName(drake_uri, "mesh_resolution_hint")).text = " 0.02 "
        ET.SubElement(prox, ET.QName(drake_uri, "hunt_crossley_dissipation")).text = "10"
        ET.SubElement(prox, ET.QName(drake_uri, "mu_dynamic")).text = "0.3"

    # Pretty print and save
    comment = ET.Comment(" This SDF was autogenerated by obj_to_drake_sdf.py ")
    sdf.addprevious(comment)
    tree = ET.ElementTree(sdf)
    tree.write(sdf_path, pretty_print=True, xml_declaration=True, encoding="utf-8")
    print(f"Wrote SDF to {sdf_path}")

if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        print("Usage: python obj_to_drake_sdf.py path/to/model.obj [output_dir] [volume_shrinkage]")
        exit(1)
    obj_path = sys.argv[1]
    out_dir = sys.argv[2] if len(sys.argv) > 2 else None
    vol_shrink = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    main(obj_path, out_dir, volume_shrinkage=vol_shrink)
