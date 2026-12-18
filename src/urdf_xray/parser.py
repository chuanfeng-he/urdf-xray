"""Hardened stdlib URDF XML parser with DTD/entity rejection and camera sensor extraction."""

from __future__ import annotations

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib  # type: ignore[import-not-found]

from urdf_xray.models import (
     RGBA,
    CameraSensorSpec,
    CollisionSpec,
    GeometrySpec,
    InertialSpec,
    InertiaTensor,
    JointDynamics,
    JointLimit,
    JointSpec,
    LinkSpec,
    MaterialSpec,
    PoseRPY,
    RobotModel,
    Vec3,
    VisualSpec,
)

MAX_URDF_BYTES = 10 * 1024 * 1024  # 10 MiB hard ceiling against memory DoS
_UNSAFE_XML_DECL_RE = re.compile(r"<!\s*(?:DOCTYPE|ENTITY)\b", re.IGNORECASE)
_CAMERA_LINK_HINT_RE = re.compile(
    r"(?:^|[_\-.])(?:cam|camera|rgbd|depth_cam|realsense|zed|wrist_cam)(?:$|[_\-.])",
    re.IGNORECASE,
)


class URDFParseError(ValueError):
    """Raised when a URDF input violates XML safety constraints or lacks a valid <robot> root."""


def load_project_config(start_dir: Path | None = None) -> dict[str, Any]:
    """Load optional `[tool.urdf_xray]` settings from pyproject.toml if present."""
    base = start_dir or Path.cwd()
    pyproject = base / "pyproject.toml"
    if not pyproject.is_file():
        return {}
    try:
        raw = tomllib.loads(pyproject.read_text(encoding="utf-8"))
    except Exception:
        return {}
    tool_cfg = raw.get("tool", {})
    if isinstance(tool_cfg, dict):
        xray_cfg = tool_cfg.get("urdf_xray", {})
        if isinstance(xray_cfg, dict):
            return dict(xray_cfg)
    return {}


def _validate_safe_xml(xml_text: str) -> None:
    encoded_len = len(xml_text.encode("utf-8", errors="replace"))
    if encoded_len > MAX_URDF_BYTES:
        raise URDFParseError(
            f"URDF payload size ({encoded_len} bytes) exceeds maximum limit ({MAX_URDF_BYTES} bytes)."
        )
    if _UNSAFE_XML_DECL_RE.search(xml_text):
        raise URDFParseError(
            "Unsafe XML declaration rejected: <!DOCTYPE> and <!ENTITY> are forbidden to prevent XXE and Billion-Laughs expansion."
        )


def _parse_float(raw: str | None, default: float = 0.0) -> float:
    if raw is None:
        return default
    text = raw.strip()
    if not text:
        return default
    return float(text)


def _parse_optional_float(raw: str | None) -> float | None:
    if raw is None:
        return None
    text = raw.strip()
    if not text:
        return None
    return float(text)


def _parse_vec3(raw: str | None, default: Vec3 = (0.0, 0.0, 0.0)) -> Vec3:
    if raw is None:
        return default
    parts = raw.strip().split()
    if not parts:
        return default
    if len(parts) != 3:
        raise URDFParseError(f"Expected 3 space-separated floats, got {raw!r}.")
    return (float(parts[0]), float(parts[1]), float(parts[2]))


def _parse_rgba(raw: str | None, default: RGBA = (0.56, 0.64, 0.74, 1.0)) -> RGBA:
    if raw is None:
        return default
    parts = raw.strip().split()
    if not parts:
        return default
    if len(parts) == 3:
        return (float(parts[0]), float(parts[1]), float(parts[2]), 1.0)
    if len(parts) != 4:
        raise URDFParseError(f"Expected 4 RGBA floats, got {raw!r}.")
    return (float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3]))


def _parse_pose6(raw: str | None) -> PoseRPY:
    if raw is None or not raw.strip():
        return PoseRPY()
    parts = raw.strip().split()
    if len(parts) == 6:
        return PoseRPY(
            xyz=(float(parts[0]), float(parts[1]), float(parts[2])),
            rpy=(float(parts[3]), float(parts[4]), float(parts[5])),
        )
    return PoseRPY()


def _parse_origin(elem: ET.Element | None) -> PoseRPY:
    if elem is None:
        return PoseRPY()
    xyz = _parse_vec3(elem.attrib.get("xyz"), (0.0, 0.0, 0.0))
    rpy = _parse_vec3(elem.attrib.get("rpy"), (0.0, 0.0, 0.0))
    return PoseRPY(xyz=xyz, rpy=rpy)


def _parse_material(
    elem: ET.Element | None, global_materials: dict[str, MaterialSpec]
) -> MaterialSpec | None:
    if elem is None:
        return None
    name = elem.attrib.get("name", "").strip() or "unnamed"
    color_el = elem.find("color")
    tex_el = elem.find("texture")
    rgba: RGBA | None = None
    if color_el is not None and "rgba" in color_el.attrib:
        rgba = _parse_rgba(color_el.attrib.get("rgba"))
    tex_file = tex_el.attrib.get("filename") if tex_el is not None else None
    if rgba is None and name in global_materials:
        return global_materials[name]
    return MaterialSpec(
        name=name,
        rgba=rgba if rgba is not None else (0.56, 0.64, 0.74, 1.0),
        texture_filename=tex_file,
    )


def _parse_geometry(elem: ET.Element | None) -> GeometrySpec:
    if elem is None:
        return GeometrySpec(kind="unknown")
    box_el = elem.find("box")
    if box_el is not None:
        size = _parse_vec3(box_el.attrib.get("size"), (0.05, 0.05, 0.05))
        return GeometrySpec(kind="box", size=size)

    cyl_el = elem.find("cylinder")
    if cyl_el is not None:
        radius = _parse_float(cyl_el.attrib.get("radius"), 0.025)
        length = _parse_float(cyl_el.attrib.get("length"), 0.1)
        return GeometrySpec(kind="cylinder", radius=radius, length=length)

    sph_el = elem.find("sphere")
    if sph_el is not None:
        radius = _parse_float(sph_el.attrib.get("radius"), 0.03)
        return GeometrySpec(kind="sphere", radius=radius)

    mesh_el = elem.find("mesh")
    if mesh_el is not None:
        filename = mesh_el.attrib.get("filename", "").strip()
        scale = _parse_vec3(mesh_el.attrib.get("scale"), (1.0, 1.0, 1.0))
        return GeometrySpec(kind="mesh", filename=filename, scale=scale)

    return GeometrySpec(kind="unknown")


def _parse_inertial(elem: ET.Element | None) -> InertialSpec | None:
    if elem is None:
        return None
    origin = _parse_origin(elem.find("origin"))
    mass_el = elem.find("mass")
    has_mass_tag = mass_el is not None and "value" in mass_el.attrib
    mass = _parse_float(mass_el.attrib.get("value"), 0.0) if mass_el is not None else 0.0

    inertia_el = elem.find("inertia")
    has_inertia_tag = inertia_el is not None
    if inertia_el is not None:
        inertia = InertiaTensor(
            ixx=_parse_float(inertia_el.attrib.get("ixx"), 0.0),
            ixy=_parse_float(inertia_el.attrib.get("ixy"), 0.0),
            ixz=_parse_float(inertia_el.attrib.get("ixz"), 0.0),
            iyy=_parse_float(inertia_el.attrib.get("iyy"), 0.0),
            iyz=_parse_float(inertia_el.attrib.get("iyz"), 0.0),
            izz=_parse_float(inertia_el.attrib.get("izz"), 0.0),
        )
    else:
        inertia = InertiaTensor(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    return InertialSpec(
        mass=mass,
        origin=origin,
        inertia=inertia,
        has_mass_tag=has_mass_tag,
        has_inertia_tag=has_inertia_tag,
    )


def _extract_cameras(
    root: ET.Element,
    links: dict[str, LinkSpec],
    joints: tuple[JointSpec, ...],
) -> tuple[CameraSensorSpec, ...]:
    cameras: list[CameraSensorSpec] = []
    covered_links: set[str] = set()

    # 1. Explicit <gazebo reference="link_name"><sensor type="camera|depth|rgbd_camera">
    for gazebo_el in root.findall("gazebo"):
        ref_link = gazebo_el.attrib.get("reference", "").strip()
        if not ref_link or ref_link not in links:
            continue
        for sensor_el in gazebo_el.findall("sensor"):
            stype = sensor_el.attrib.get("type", "").strip().lower()
            if stype not in {"camera", "depth", "rgbd", "rgbd_camera", "wideanglecamera", "multicamera"}:
                continue
            sname = sensor_el.attrib.get("name", f"{ref_link}_sensor").strip()
            pose = _parse_pose6(sensor_el.findtext("pose"))
            cam_el = sensor_el.find("camera")
            hfov = 1.04719755
            aspect = 4.0 / 3.0
            near_clip = 0.04
            far_clip = 0.45
            if cam_el is not None:
                hfov = _parse_float(cam_el.findtext("horizontal_fov"), hfov)
                img_el = cam_el.find("image")
                if img_el is not None:
                    w = _parse_float(img_el.findtext("width"), 640.0)
                    h = _parse_float(img_el.findtext("height"), 480.0)
                    if h > 0:
                        aspect = w / h
                clip_el = cam_el.find("clip")
                if clip_el is not None:
                    near_clip = max(0.005, _parse_float(clip_el.findtext("near"), near_clip))
                    far_clip = max(
                        near_clip + 0.05,
                        min(2.5, _parse_float(clip_el.findtext("far"), far_clip)),
                    )
            cameras.append(
                CameraSensorSpec(
                    name=sname,
                    link_name=ref_link,
                    origin=pose,
                    horizontal_fov_rad=hfov,
                    aspect_ratio=aspect,
                    near_clip=near_clip,
                    far_clip=far_clip,
                    sensor_type=stype,
                    optical_forward_axis="+x",
                )
            )
            covered_links.add(ref_link)

    # 2. Explicit <sensor name="..." parent="link_name"><camera .../></sensor> URDF extension
    for sensor_el in root.findall("sensor"):
        parent_el = sensor_el.find("parent")
        ref_link = (
            parent_el.attrib.get("link", "").strip()
            if parent_el is not None
            else sensor_el.attrib.get("parent", "").strip()
        )
        cam_el = sensor_el.find("camera")
        if not ref_link or ref_link not in links or cam_el is None:
            continue
        sname = sensor_el.attrib.get("name", f"{ref_link}_camera").strip()
        origin = _parse_origin(sensor_el.find("origin"))
        hfov = _parse_float(
            cam_el.attrib.get("horizontal_fov") or cam_el.findtext("horizontal_fov"),
            1.04719755,
        )
        img_el = cam_el.find("image")
        aspect = 4.0 / 3.0
        near_clip = 0.04
        far_clip = 0.45
        if img_el is not None:
            w = _parse_float(img_el.attrib.get("width") or img_el.findtext("width"), 640.0)
            h = _parse_float(img_el.attrib.get("height") or img_el.findtext("height"), 480.0)
            if h > 0:
                aspect = w / h
            near_clip = max(
                0.005,
                _parse_float(img_el.attrib.get("near") or img_el.findtext("near"), near_clip),
            )
            far_clip = max(
                near_clip + 0.05,
                min(2.5, _parse_float(img_el.attrib.get("far") or img_el.findtext("far"), far_clip)),
            )
        cameras.append(
            CameraSensorSpec(
                name=sname,
                link_name=ref_link,
                origin=origin,
                horizontal_fov_rad=hfov,
                aspect_ratio=aspect,
                near_clip=near_clip,
                far_clip=far_clip,
                sensor_type="camera",
                optical_forward_axis="+x",
            )
        )
        covered_links.add(ref_link)

    # 3. Heuristic fallback for standard ROS/LeRobot camera links (e.g. wrist_camera_link, camera_optical_frame)
    parent_to_children: dict[str, list[str]] = {}
    for joint in joints:
        parent_to_children.setdefault(joint.parent, []).append(joint.child)

    candidate_links = [
        lname for lname in links if lname not in covered_links and _CAMERA_LINK_HINT_RE.search(lname)
    ]
    for lname in candidate_links:
        # If this camera link has a dedicated optical child frame that is also a candidate, prefer the leaf/optical frame
        children = parent_to_children.get(lname, [])
        if any(c in candidate_links or c in covered_links for c in children):
            continue
        forward_axis = "+z" if "optical" in lname.lower() else "+x"
        cameras.append(
            CameraSensorSpec(
                name=f"{lname}_fov",
                link_name=lname,
                origin=PoseRPY(),
                horizontal_fov_rad=1.08210414,  # ~62 deg RGB-D default
                aspect_ratio=16.0 / 9.0,
                near_clip=0.04,
                far_clip=0.40,
                sensor_type="inferred_camera",
                optical_forward_axis=forward_axis,
            )
        )
        covered_links.add(lname)

    return tuple(cameras)


def parse_urdf_string(xml_text: str, source_path: str | None = None) -> RobotModel:
    """Safely parse a URDF XML string into a typed RobotModel."""
    _validate_safe_xml(xml_text)
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise URDFParseError(f"Malformed URDF XML: {exc}") from exc

    if root.tag != "robot":
        raise URDFParseError(f"Expected <robot> root element, found <{root.tag}>.")

    robot_name = root.attrib.get("name", "").strip() or "unnamed_robot"

    global_materials: dict[str, MaterialSpec] = {}
    for mat_el in root.findall("material"):
        parsed_mat = _parse_material(mat_el, global_materials)
        if parsed_mat is not None:
            global_materials[parsed_mat.name] = parsed_mat

    links: dict[str, LinkSpec] = {}
    duplicate_links: list[str] = []
    for link_el in root.findall("link"):
        lname = link_el.attrib.get("name", "").strip()
        if not lname:
            raise URDFParseError("Encountered <link> element without a required 'name' attribute.")
        if lname in links:
            duplicate_links.append(lname)

        inertial = _parse_inertial(link_el.find("inertial"))
        visuals: list[VisualSpec] = []
        for vis_el in link_el.findall("visual"):
            vname = vis_el.attrib.get("name")
            vorigin = _parse_origin(vis_el.find("origin"))
            vgeom = _parse_geometry(vis_el.find("geometry"))
            vmat = _parse_material(vis_el.find("material"), global_materials)
            visuals.append(VisualSpec(origin=vorigin, geometry=vgeom, name=vname, material=vmat))

        collisions: list[CollisionSpec] = []
        for col_el in link_el.findall("collision"):
            cname = col_el.attrib.get("name")
            corigin = _parse_origin(col_el.find("origin"))
            cgeom = _parse_geometry(col_el.find("geometry"))
            collisions.append(CollisionSpec(origin=corigin, geometry=cgeom, name=cname))

        links[lname] = LinkSpec(
            name=lname,
            inertial=inertial,
            visuals=tuple(visuals),
            collisions=tuple(collisions),
        )

    joints: list[JointSpec] = []
    seen_joint_names: set[str] = set()
    duplicate_joints: list[str] = []
    for joint_el in root.findall("joint"):
        jname = joint_el.attrib.get("name", "").strip()
        if not jname:
            raise URDFParseError("Encountered <joint> element without a required 'name' attribute.")
        if jname in seen_joint_names:
            duplicate_joints.append(jname)
        seen_joint_names.add(jname)

        jtype = joint_el.attrib.get("type", "fixed").strip().lower()
        parent_el = joint_el.find("parent")
        child_el = joint_el.find("child")
        parent_name = parent_el.attrib.get("link", "").strip() if parent_el is not None else ""
        child_name = child_el.attrib.get("link", "").strip() if child_el is not None else ""

        origin = _parse_origin(joint_el.find("origin"))
        axis_el = joint_el.find("axis")
        axis = _parse_vec3(axis_el.attrib.get("xyz"), (1.0, 0.0, 0.0)) if axis_el is not None else (1.0, 0.0, 0.0)

        limit_el = joint_el.find("limit")
        limit: JointLimit | None = None
        if limit_el is not None:
            limit = JointLimit(
                lower=_parse_optional_float(limit_el.attrib.get("lower")),
                upper=_parse_optional_float(limit_el.attrib.get("upper")),
                effort=_parse_optional_float(limit_el.attrib.get("effort")),
                velocity=_parse_optional_float(limit_el.attrib.get("velocity")),
            )

        dyn_el = joint_el.find("dynamics")
        if dyn_el is not None:
            dynamics = JointDynamics(
                damping=_parse_float(dyn_el.attrib.get("damping"), 0.0),
                friction=_parse_float(dyn_el.attrib.get("friction"), 0.0),
                explicit=True,
            )
        else:
            dynamics = JointDynamics(damping=0.0, friction=0.0, explicit=False)

        joints.append(
            JointSpec(
                name=jname,
                joint_type=jtype,
                parent=parent_name,
                child=child_name,
                origin=origin,
                axis=axis,
                limit=limit,
                dynamics=dynamics,
            )
        )

    joint_tuple = tuple(joints)
    cameras = _extract_cameras(root, links, joint_tuple)

    return RobotModel(
        name=robot_name,
        links=links,
        joints=joint_tuple,
        cameras=cameras,
        materials=global_materials,
        source_path=source_path,
        duplicate_link_names=tuple(duplicate_links),
        duplicate_joint_names=tuple(duplicate_joints),
    )


def parse_urdf_file(path: str | Path) -> RobotModel:
    """Read and safely parse a URDF file from disk."""
    file_path = Path(path)
    if not file_path.is_file():
        raise FileNotFoundError(f"URDF file not found: {file_path}")
    size = file_path.stat().st_size
    if size > MAX_URDF_BYTES:
        raise URDFParseError(
            f"URDF file size ({size} bytes) exceeds maximum limit ({MAX_URDF_BYTES} bytes)."
        )
    xml_text = file_path.read_text(encoding="utf-8")
    return parse_urdf_string(xml_text, source_path=str(file_path))
