#!/usr/bin/env python3
"""Vision-backed, drop-in entrypoint for :mod:`query_LLM`.

The control-side interface is intentionally identical to query_LLM.py: this
process listens to the same LCM channels and publishes the same LLM_SAMPLE and
LLM_SUBGOAL messages.  The difference is the information sent to the model.
Current and final object poses are used only inside the local renderer.  The
model receives three calibrated scene images, camera parameters, the SDF/model
context, a pose-free scene description, and the selected model_prompt text.
It never receives live scene state as text.
"""

import base64
import copy
import io
import json
import math
import os
import os.path as op
import re

import numpy as np

try:
    from PIL import Image, ImageDraw
except ImportError as exc:
    raise ImportError(
        "query_LLM_vision.py requires Pillow to encode the three snapshots. "
        "Install it with `pip install Pillow`."
    ) from exc

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "systems" / "llm"))
import query_LLM as base  # noqa: E402


OBJECT_COLORS = [
    (231, 76, 60),
    (52, 152, 219),
    (46, 204, 113),
    (155, 89, 182),
]

DEFAULT_CAMERAS = [
    {
        "name": "overhead",
        "position_xyz_m": [0.42, 0.0, 1.25],
        "target_xyz_m": [0.42, 0.0, 0.0],
        "up_xyz": [0.0, 1.0, 0.0],
        "vertical_fov_deg": 50.0,
        "near_m": 0.01,
        "far_m": 5.0,
    },
    {
        "name": "oblique_negative_y",
        "position_xyz_m": [1.15, -0.95, 0.85],
        "target_xyz_m": [0.42, 0.0, 0.04],
        "up_xyz": [0.0, 0.0, 1.0],
        "vertical_fov_deg": 50.0,
        "near_m": 0.01,
        "far_m": 5.0,
    },
    {
        "name": "oblique_positive_y",
        "position_xyz_m": [1.15, 0.95, 0.85],
        "target_xyz_m": [0.42, 0.0, 0.04],
        "up_xyz": [0.0, 0.0, 1.0],
        "vertical_fov_deg": 50.0,
        "near_m": 0.01,
        "far_m": 5.0,
    },
]

_POSE_PLACEHOLDER = re.compile(
    r"\{(?:(?:object\s+\d+|jack|cone)\s+(?:orientation|position|final orientation goal|final position goal))\}",
    flags=re.IGNORECASE | re.MULTILINE,
)

_STATE_POSE_FIELD = re.compile(
    r"^\s*(?:(?:current|final)\s+)?(?:(?:model-origin\s+)?(?:orientation|position))\s*\[\s*(?:qw\s*,\s*qx\s*,\s*qy\s*,\s*qz|x\s*,\s*y\s*,\s*z)\s*\]\s*:",
    flags=re.IGNORECASE | re.MULTILINE,
)

_CURRENT_EE_STATE_FIELD = re.compile(
    r"^\s*current\s+(?:end[- ]?effector|ee)\s+(?:orientation|position|pose|velocity)\b.*:",
    flags=re.IGNORECASE | re.MULTILINE,
)

VISION_STATE_REPLACEMENT = (
    "[CURRENT AND FINAL STATE — VISION ONLY]\n"
    "The current object state and final target state are provided only in the "
    "three attached calibrated images. Each image shows CURRENT OBSERVATION on "
    "the left and FINAL TARGET on the right. Infer every object world pose from "
    "those images; no textual object world pose is supplied."
)


def strip_object_pose_text(template, object_contexts, ramp_position=None, ramp_orientation=None):
    """Replaces the template's state-pose block with a vision-only directive.

    Object names and ramp poses are still expanded.  Workspace bounds, output schemas, and SDF
    model-frame geometry remain because none of those reveal a scene pose.
    """
    prompt = template
    for i, context in enumerate(object_contexts):
        prompt = prompt.replace(f"{{object {i}}}", context["object_name"])

    # The ramp transform is fixed environment geometry, not live state.
    prompt = base.populate_ramp_pose(prompt, ramp_position, ramp_orientation)

    lines = prompt.splitlines()
    pose_field_indices = [
        index
        for index, line in enumerate(lines)
        if _POSE_PLACEHOLDER.search(line) or _STATE_POSE_FIELD.search(line)
    ]

    # All shipped prompts place current and final state fields together near the
    # top. Remove that entire contiguous section, including its prose headers,
    # rather than merely deleting the numeric placeholder lines.
    remove_start = None
    remove_end = None
    if pose_field_indices:
        remove_start = min(pose_field_indices)
        while remove_start > 0:
            preceding = lines[remove_start - 1].strip()
            preceding_lower = preceding.lower()
            is_state_header = (
                not preceding
                or bool(re.fullmatch(
                    r"(?:object\s+\d+|jack|cone)\s+pose:", preceding, re.IGNORECASE
                ))
                or (
                    preceding_lower.startswith("suppose i have")
                    and (
                        "following poses" in preceding_lower
                        or preceding_lower.endswith("with pose:")
                    )
                )
            )
            if not is_state_header:
                break
            remove_start -= 1
        remove_end = max(pose_field_indices)

    filtered = []
    replacement_inserted = False
    for index, line in enumerate(lines):
        if remove_start is not None and remove_start <= index <= remove_end:
            if not replacement_inserted:
                filtered.extend(VISION_STATE_REPLACEMENT.splitlines())
                replacement_inserted = True
            continue

        stripped = line.strip()
        lowered = stripped.lower()
        if _POSE_PLACEHOLDER.search(line):
            if not replacement_inserted:
                filtered.extend(VISION_STATE_REPLACEMENT.splitlines())
                replacement_inserted = True
            continue
        if _CURRENT_EE_STATE_FIELD.search(line):
            continue
        if lowered.startswith("the final goal configuration"):
            continue
        if re.fullmatch(r"(?:object\s+\d+|jack|cone)\s+pose:", stripped, re.IGNORECASE):
            continue
        filtered.append(line)

    prompt = "\n".join(filtered).strip()
    if _POSE_PLACEHOLDER.search(prompt):
        raise ValueError("A world-pose placeholder survived vision prompt sanitization")
    if _STATE_POSE_FIELD.search(prompt):
        raise ValueError("A textual object state-pose field survived vision prompt sanitization")
    if _CURRENT_EE_STATE_FIELD.search(prompt):
        raise ValueError("A textual current end-effector state field survived vision prompt sanitization")
    return prompt


def _normalize(vector):
    vector = np.asarray(vector, dtype=float)
    norm = np.linalg.norm(vector)
    if norm < 1e-12:
        raise ValueError("Cannot normalize a zero-length camera vector")
    return vector / norm


class CalibratedSnapshotRenderer:
    """Small deterministic pinhole renderer for LCM object-state snapshots."""

    def __init__(self, object_meshes, width=640, height=640, cameras=None):
        self.object_meshes = object_meshes
        self.width = int(width)
        self.height = int(height)
        if self.width < 128 or self.height < 128:
            raise ValueError("Snapshot width and height must each be at least 128 pixels")
        self.cameras = cameras or DEFAULT_CAMERAS

    def camera_metadata(self):
        metadata = []
        for camera in self.cameras:
            entry = dict(camera)
            focal = (self.height / 2.0) / math.tan(
                math.radians(float(camera["vertical_fov_deg"])) / 2.0
            )
            entry.update({
                "projection": "pinhole",
                "panel_resolution_px": [self.width, self.height],
                "composite_resolution_px": [2 * self.width, self.height],
                "intrinsics_px": {
                    "fx": round(focal, 4),
                    "fy": round(focal, 4),
                    "cx": self.width / 2.0,
                    "cy": self.height / 2.0,
                },
                "coordinate_frame": "world: +x red, +y green, +z blue; metres",
            })
            metadata.append(entry)
        return metadata

    def _camera_basis(self, camera):
        position = np.asarray(camera["position_xyz_m"], dtype=float)
        forward = _normalize(np.asarray(camera["target_xyz_m"], dtype=float) - position)
        right = _normalize(np.cross(forward, np.asarray(camera["up_xyz"], dtype=float)))
        up = _normalize(np.cross(right, forward))
        return position, right, up, forward

    def _project(self, points, camera):
        points = np.asarray(points, dtype=float)
        position, right, up, forward = self._camera_basis(camera)
        relative = points - position
        x_cam = relative @ right
        y_cam = relative @ up
        depth = relative @ forward
        focal = (self.height / 2.0) / math.tan(
            math.radians(float(camera["vertical_fov_deg"])) / 2.0
        )
        safe_depth = np.maximum(depth, float(camera["near_m"]))
        pixels = np.column_stack((
            self.width / 2.0 + focal * x_cam / safe_depth,
            self.height / 2.0 - focal * y_cam / safe_depth,
        ))
        return pixels, depth

    def _draw_world_line(self, draw, a, b, camera, color, width=2):
        pixels, depth = self._project(np.asarray([a, b]), camera)
        if np.all(depth > float(camera["near_m"])) and np.all(depth < float(camera["far_m"])):
            draw.line([tuple(pixels[0]), tuple(pixels[1])], fill=color, width=width)

    def _world_triangles(self, object_poses):
        rendered = []
        for pose in object_poses:
            index = int(pose["object_index"])
            mesh = self.object_meshes.get(index)
            if not mesh:
                continue
            local = np.stack((mesh["v0"], mesh["v1"], mesh["v2"]), axis=1)
            rotation = base.quat_to_rot_matrix(pose["quaternion_wxyz"])
            translation = np.asarray(pose["position_xyz"], dtype=float)
            world = local @ rotation.T + translation
            rendered.append((index, world))
        return rendered

    @staticmethod
    def _shade(color, brightness):
        return tuple(int(max(0, min(255, channel * brightness))) for channel in color)

    def _render_panel(self, object_poses, camera, label):
        image = Image.new("RGB", (self.width, self.height), (242, 245, 247))
        draw = ImageDraw.Draw(image)

        # A metric tabletop grid makes the image itself a calibrated observation.
        grid_color = (205, 211, 216)
        for x in np.arange(0.0, 0.81, 0.1):
            self._draw_world_line(draw, [x, -0.6, 0], [x, 0.6, 0], camera, grid_color)
        for y in np.arange(-0.6, 0.61, 0.1):
            self._draw_world_line(draw, [0.0, y, 0], [0.8, y, 0], camera, grid_color)

        light_direction = _normalize(np.asarray([-0.4, -0.3, 1.0]))
        triangles = []
        for index, world_triangles in self._world_triangles(object_poses):
            flat = world_triangles.reshape((-1, 3))
            pixels, depth = self._project(flat, camera)
            pixels = pixels.reshape((-1, 3, 2))
            depth = depth.reshape((-1, 3))
            normals = np.cross(
                world_triangles[:, 1] - world_triangles[:, 0],
                world_triangles[:, 2] - world_triangles[:, 0],
            )
            normal_norms = np.linalg.norm(normals, axis=1)
            normal_norms[normal_norms < 1e-12] = 1.0
            normals = normals / normal_norms[:, None]
            brightness = 0.58 + 0.42 * np.abs(normals @ light_direction)
            for face_index in range(len(world_triangles)):
                if (
                    np.all(depth[face_index] > float(camera["near_m"]))
                    and np.all(depth[face_index] < float(camera["far_m"]))
                ):
                    triangles.append((
                        float(np.mean(depth[face_index])),
                        pixels[face_index],
                        self._shade(OBJECT_COLORS[index % len(OBJECT_COLORS)], brightness[face_index]),
                    ))

        for _, polygon, color in sorted(triangles, key=lambda item: item[0], reverse=True):
            points = [tuple(point) for point in polygon]
            draw.polygon(points, fill=color)
            draw.line(points + [points[0]], fill=(55, 55, 55), width=1)

        # World-frame landmark, drawn last so it remains legible.
        origin = np.asarray([0.0, 0.0, 0.002])
        axes = [
            (origin + [0.14, 0.0, 0.0], (210, 30, 30), "+X"),
            (origin + [0.0, 0.14, 0.0], (20, 145, 65), "+Y"),
            (origin + [0.0, 0.0, 0.14], (35, 95, 210), "+Z"),
        ]
        origin_px, origin_depth = self._project(origin[None, :], camera)
        for endpoint, color, axis_label in axes:
            self._draw_world_line(draw, origin, endpoint, camera, color, width=4)
            endpoint_px, endpoint_depth = self._project(endpoint[None, :], camera)
            if endpoint_depth[0] > float(camera["near_m"]):
                draw.text(tuple(endpoint_px[0]), axis_label, fill=color)
        if origin_depth[0] > float(camera["near_m"]):
            draw.text(tuple(origin_px[0]), "O", fill=(20, 20, 20))

        draw.rounded_rectangle((8, 8, 205, 38), radius=6, fill=(255, 255, 255), outline=(70, 70, 70))
        draw.text((18, 17), label, fill=(15, 15, 15))
        return image

    def render(self, actual_objects, final_objects):
        """Returns ``[(camera_metadata, PNG bytes), ...]`` for three views."""
        snapshots = []
        metadata = self.camera_metadata()
        for camera, camera_metadata in zip(self.cameras, metadata):
            current = self._render_panel(actual_objects, camera, "CURRENT OBSERVATION")
            target = self._render_panel(final_objects, camera, "FINAL TARGET")
            composite = Image.new("RGB", (2 * self.width, self.height), (255, 255, 255))
            composite.paste(current, (0, 0))
            composite.paste(target, (self.width, 0))
            divider = ImageDraw.Draw(composite)
            divider.line((self.width, 0, self.width, self.height), fill=(25, 25, 25), width=3)
            buffer = io.BytesIO()
            composite.save(buffer, format="PNG", optimize=True)
            snapshots.append((camera_metadata, buffer.getvalue()))
        return snapshots


def _default_scene_description(object_contexts):
    identities = ", ".join(
        f"object {ctx['object_index']} ({ctx['object_name']}) is "
        f"{['red', 'blue', 'green', 'purple'][ctx['object_index'] % 4]}"
        for ctx in object_contexts
    )
    return (
        "A tabletop manipulation scene rendered from three calibrated cameras. "
        "Every image is a two-panel snapshot: CURRENT OBSERVATION is on the left "
        "and FINAL TARGET is on the right, from exactly the same camera. "
        f"Object identity is color-consistent across every panel: {identities}. "
        "The tabletop grid spacing is 0.10 m. The marked origin O and red +X, "
        "green +Y, and blue +Z axes define the world frame. Infer all object "
        "positions and orientations from the images; SDF poses are model-local only."
    )


class VisionLLMQueryController(base.LLMQueryController):
    """LLM controller that substitutes calibrated images for textual poses."""

    def __init__(self, args):
        if args.provider != "openai":
            raise ValueError("query_LLM_vision.py currently requires --provider=openai")
        if not args.model:
            args.model = "gpt-6-luna"
        super().__init__(args)

        # The text-only controller uses a compact SDF representation. Vision
        # mode deliberately sends the complete requested SDF files instead.
        for context in self.object_contexts:
            sdf_path = context["sdf_path"]
            if not op.isabs(sdf_path):
                sdf_path = op.join(base.DAIRLIB_DIR, sdf_path)
            with open(sdf_path, "r", errors="ignore") as stream:
                context["sdf_content"] = stream.read()

        scene_description = getattr(args, "scene_description", None)
        scene_description_file = getattr(args, "scene_description_file", None)
        if scene_description_file:
            with open(scene_description_file, "r") as stream:
                scene_description = stream.read().strip()
        self.scene_description = scene_description or _default_scene_description(self.object_contexts)
        self.image_detail = getattr(args, "image_detail", "high")
        self.snapshot_dir = getattr(args, "snapshot_dir", None)
        self.snapshot_renderer = CalibratedSnapshotRenderer(
            self.object_meshes,
            width=getattr(args, "snapshot_width", 640),
            height=getattr(args, "snapshot_height", 640),
        )

        missing = sorted(set(range(self.num_objects)) - set(self.object_meshes))
        if missing:
            raise RuntimeError(f"Cannot render object mesh(es) for indices: {missing}")
        # Base-controller validation may use the live state locally, but must
        # not turn a state-dependent clearance result into textual feedback.
        self.state_from_images_only = True
        print("[Config] Vision observations: 3 calibrated current/target snapshot pairs")
        print("[Config] Textual live scene state: disabled")

    def request_object_poses(self, actual_parsed):
        # The snapshots are rendered from the full-precision poses; check
        # samples against exactly the state in those images.
        return copy.deepcopy((actual_parsed or {}).get("objects", []))

    def _final_objects(self, final_parsed):
        if final_parsed and final_parsed.get("objects"):
            return final_parsed["objects"]
        if not self.fallback_goals:
            raise RuntimeError("No C3_FINAL_TARGET message or fallback goal is available")

        final_objects = []
        positions = self.fallback_goals.get("positions", [])
        orientations = self.fallback_goals.get("orientations", [])
        for i in range(self.num_objects):
            if i >= len(positions):
                raise RuntimeError(f"Fallback goal has no position for object {i}")
            final_objects.append({
                "object_index": i,
                "position_xyz": positions[i],
                "quaternion_wxyz": orientations[i] if i < len(orientations) else [1, 0, 0, 0],
            })
        return final_objects

    def _save_snapshots(self, snapshots):
        if not self.snapshot_dir:
            return
        os.makedirs(self.snapshot_dir, exist_ok=True)
        event = self.event_count + 1
        for metadata, png_bytes in snapshots:
            path = op.join(self.snapshot_dir, f"event_{event:04d}_{metadata['name']}.png")
            with open(path, "wb") as stream:
                stream.write(png_bytes)
            print(f"[Vision] Saved snapshot: {path}")

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        if isinstance(template_or_actual, str):
            template = template_or_actual
            actual_parsed = actual_or_final
        else:
            template = self.prompt_base_template
            actual_parsed = template_or_actual
            final_parsed = actual_or_final

        actual_objects = (actual_parsed or {}).get("objects", [])
        final_objects = self._final_objects(final_parsed)
        snapshots = self.snapshot_renderer.render(actual_objects, final_objects)
        if len(snapshots) != 3:
            raise RuntimeError(f"Vision mode requires exactly 3 snapshots, got {len(snapshots)}")
        self._save_snapshots(snapshots)

        model_prompt = strip_object_pose_text(
            template,
            self.object_contexts,
            ramp_position=getattr(self, "ramp_position", None),
            ramp_orientation=getattr(self, "ramp_orientation", None),
        )
        camera_parameters = [metadata for metadata, _ in snapshots]
        prompt_text = (
            "VISION INPUT CONTRACT\n"
            "No current or final object world-pose coordinates are included in this text. "
            "Use the three attached calibrated images as the sole source of scene poses. "
            "Any numeric poses in the supplied SDF describe model-local link or geometry "
            "transforms, never the objects' world poses. "
            "Each image compares the current scene (left) with the final target scene (right).\n\n"
            f"SCENE DESCRIPTION\n{self.scene_description}\n\n"
            "CAMERA PARAMETERS (one entry per attached image)\n"
            f"{json.dumps(camera_parameters, indent=2)}\n\n"
            "MODEL PROMPT (pose fields intentionally replaced by the attached images)\n"
            f"{model_prompt}"
        )

        content = [{"type": "input_text", "text": prompt_text}]
        for metadata, png_bytes in snapshots:
            content.append({
                "type": "input_text",
                "text": f"Snapshot view: {metadata['name']}",
            })
            encoded = base64.b64encode(png_bytes).decode("ascii")
            content.append({
                "type": "input_image",
                "image_url": f"data:image/png;base64,{encoded}",
                "detail": self.image_detail,
            })
        return content


def configure_parser(parser):
    parser.description = (
        "Vision-backed query_LLM replacement: infer object poses from three "
        "calibrated snapshots and publish the standard LCM outputs."
    )
    parser.add_argument(
        "--scene-description",
        default=None,
        help="Pose-free scene description included with every vision request",
    )
    parser.add_argument(
        "--scene-description-file",
        default=None,
        help="Path to a pose-free scene description (overrides --scene-description)",
    )
    parser.add_argument(
        "--snapshot-width",
        type=int,
        default=640,
        help="Width in pixels of each current/target panel (default: 640)",
    )
    parser.add_argument(
        "--snapshot-height",
        type=int,
        default=640,
        help="Height in pixels of each current/target panel (default: 640)",
    )
    parser.add_argument(
        "--snapshot-dir",
        default=None,
        help="Optional directory in which to retain rendered PNG snapshots",
    )
    parser.add_argument(
        "--image-detail",
        choices=["low", "high", "auto", "original"],
        default="high",
        help="OpenAI image detail setting (default: high)",
    )


def main():
    base.main(controller_cls=VisionLLMQueryController, configure_parser=configure_parser)


if __name__ == "__main__":
    main()
