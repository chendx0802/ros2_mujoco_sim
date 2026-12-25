"""Local parameter editor for the RotorS MuJoCo project."""
import argparse
from copy import deepcopy
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import tempfile
import threading
import time
from urllib.parse import parse_qs, urlsplit
import uuid
import xml.etree.ElementTree as ET
from xml.parsers import expat
import zipfile

import yaml

from viewer_backend import GeometryCache, SolverClient


HERE = Path(__file__).resolve().parent
MOTOR_DEFAULTS = {
    "max_rot_velocity_rad_s": 838.0,
    "motor_constant": 8.54858e-6,
    "moment_constant": 0.016,
    "time_constant_up_s": 0.0125,
    "time_constant_down_s": 0.025,
    "rotor_drag_coefficient": 1e-4,
    "rolling_moment_coefficient": 1e-6,
    "rotor_velocity_slowdown_sim": 10.0,
}
POSITIVE_MOTOR = {
    "max_rot_velocity_rad_s", "time_constant_up_s",
    "time_constant_down_s", "rotor_velocity_slowdown_sim",
}
MAX_ZIP = 256 * 1024 * 1024
MAX_UNPACKED = 768 * 1024 * 1024


class Invalid(ValueError):
    pass


class Conflict(Invalid):
    pass


def check(condition, message):
    if not condition:
        raise Invalid(message)


def within(base, path):
    path = path.resolve()
    check(path.is_relative_to(base), "路径超出了允许的工程目录。")
    return path


def relative_path(value):
    check(isinstance(value, str) and value and "\\" not in value and ":" not in value
          and not any(ord(char) < 32 for char in value), "请输入有效的相对路径。")
    path = PurePosixPath(value)
    check(not path.is_absolute() and path.parts and ".." not in path.parts,
          f"路径必须位于目标目录内。收到 {value}")
    return Path(*path.parts)


def finite_number(value, label):
    try:
        valid = type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        valid = False
    check(valid, f"{label}需要是有限数字。")
    return value


def number(value, label, positive=False):
    finite_number(value, label)
    check(value > 0 if positive else value >= 0,
          f"{label}需要{'大于零' if positive else '为非负数'}。")
    return value


def mapping(value, keys, label):
    check(isinstance(value, dict), f"{label}必须是映射。")
    unknown = value.keys() - set(keys)
    check(not unknown, f"{label}存在未知字段 {', '.join(sorted(unknown))}。")
    return value


def entries(value, label):
    check(isinstance(value, list), f"{label}必须是列表。")
    return value


def read_yaml(path):
    data = path.read_bytes()
    document = yaml.safe_load(data)
    check(isinstance(document, dict), f"{path.name}必须包含 YAML 映射。")
    return document, data


def revision(*blobs):
    digest = hashlib.sha256()
    for blob in blobs:
        digest.update(len(blob).to_bytes(8, "big"))
        digest.update(blob)
    return digest.hexdigest()


def yaml_change(old, data, new):
    """Rewrite changed YAML sections while retaining other sections and comments."""
    if old == new:
        return data
    newline = "\r\n" if b"\r\n" in data else "\n"
    source = data.decode("utf-8")
    lines = source.splitlines(keepends=True)
    document = yaml.compose(source)
    if not isinstance(document, yaml.MappingNode) or document.flow_style:
        return yaml.safe_dump(new, allow_unicode=True, sort_keys=False).encode()

    def end_of(node):
        if isinstance(node, yaml.MappingNode) and not node.flow_style and node.value:
            return end_of(node.value[-1][1])
        if isinstance(node, yaml.SequenceNode) and not node.flow_style and node.value:
            return end_of(node.value[-1])
        mark = node.end_mark
        return mark.line + int(mark.column != 0)

    changes = []
    for key_node, value_node in document.value:
        key = key_node.value
        if key not in new or old.get(key) != new[key]:
            text = yaml.safe_dump({key: new[key]}, allow_unicode=True, sort_keys=False) if key in new else ""
            changes.append((key_node.start_mark.line, end_of(value_node), text))
    for start, end, text in reversed(changes):
        lines[start:end] = [text.replace("\n", newline)]
    added = {key: value for key, value in new.items() if key not in old}
    if added:
        if lines and not lines[-1].endswith("\n"):
            lines.append(newline)
        lines.append(yaml.safe_dump(added, allow_unicode=True, sort_keys=False).replace("\n", newline))
    result = "".join(lines).encode()
    if yaml.safe_load(result) != new:
        return yaml.safe_dump(new, allow_unicode=True, sort_keys=False).encode()
    return result


def xml_tree(data, name):
    check(b"<!DOCTYPE" not in data.upper(), f"{name} 包含不支持的 XML 文档类型声明。")
    try:
        return ET.fromstring(data, parser=ET.XMLParser(
            target=ET.TreeBuilder(insert_comments=True, insert_pis=True)))
    except ET.ParseError as error:
        raise Invalid(f"{name} XML 格式错误。{error}") from error


ORIENTATION_ATTRIBUTES = ("quat", "euler", "axisangle", "xyaxes", "zaxis")
IDENTITY_QUAT = (1, 0, 0, 0)


def xml_vector(text, size):
    values = tuple(float(value) for value in text.split())
    check(len(values) == size and all(math.isfinite(value) for value in values),
          "robot.xml 的位姿包含无效数字。")
    return values


def normalized(vector):
    length = math.hypot(*vector)
    check(length > 0 and math.isfinite(length), "robot.xml 的方向向量无效。")
    return tuple(value / length for value in vector)


def quat_product(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return (w*v - x*i - y*j - z*k, w*i + x*v + y*k - z*j,
            w*j - x*k + y*v + z*i, w*k + x*j - y*i + z*v)


def conjugate(quat):
    return (quat[0], -quat[1], -quat[2], -quat[3])


def rotated_vector(quat, vector):
    return quat_product(quat_product(quat, (0, *vector)), conjugate(quat))[1:]


def axis_quat(axis, radians):
    sine = math.sin(radians / 2)
    return (math.cos(radians / 2), *(value * sine for value in axis))


def xml_orientation(attributes, settings):
    angle = math.radians if settings.get("angle", "degree") == "degree" else float
    if "quat" in attributes:
        return normalized(xml_vector(attributes["quat"], 4))
    if "euler" in attributes:
        quat = IDENTITY_QUAT
        sequence = settings.get("eulerseq", "xyz")
        check(len(sequence) == 3 and all(axis in "xyzXYZ" for axis in sequence),
              "robot.xml 的欧拉角轴顺序无效。")
        for axis, value in zip(sequence, xml_vector(attributes["euler"], 3)):
            vector = tuple(int(axis.lower() == direction) for direction in "xyz")
            turn = axis_quat(vector, angle(value))
            quat = quat_product(quat, turn) if axis.islower() else quat_product(turn, quat)
        return quat
    if "axisangle" in attributes:
        *axis, value = xml_vector(attributes["axisangle"], 4)
        return axis_quat(normalized(axis), angle(value))
    if "zaxis" in attributes:
        x, y, z = normalized(xml_vector(attributes["zaxis"], 3))
        if math.hypot(x, y) == 0:
            return IDENTITY_QUAT if z > 0 else (0, 1, 0, 0)
        return axis_quat(normalized((-y, x, 0)), math.atan2(math.hypot(x, y), z))
    if "xyaxes" in attributes:
        axes = xml_vector(attributes["xyaxes"], 6)
        a, b, c = normalized(axes[:3])
        u, v, w = normalized(axes[3:])
        p, q, r = normalized((b*w - c*v, c*u - a*w, a*v - b*u))
        u, v, w = (q*c - r*b, r*a - p*c, p*b - q*a)
        # Columns of the rotation matrix are the three orthonormal axes.
        diagonal = (1+a+v+r, 1+a-v-r, 1-a+v-r, 1-a-v+r)
        terms = (
            (diagonal[0], w-q, p-c, b-u),
            (w-q, diagonal[1], u+b, p+c),
            (p-c, u+b, diagonal[2], q+w),
            (b-u, p+c, q+w, diagonal[3]),
        )
        return normalized(terms[max(range(4), key=diagonal.__getitem__)])
    return IDENTITY_QUAT


def site_defaults(root):
    classes = {"main": {}}

    def collect(node, inherited):
        attributes = inherited.copy()
        site = node.find("site")
        if site is not None and any(key in site.attrib for key in ORIENTATION_ATTRIBUTES):
            attributes = {key: site.attrib[key] for key in ORIENTATION_ATTRIBUTES if key in site.attrib}
        classes[node.get("class", "main")] = attributes
        for child in node.findall("default"):
            collect(child, attributes)

    for node in root.findall("default"):
        collect(node, {})
    return classes


def xml_initial_pose(chain, site, origins, settings, defaults):
    root_index = next((index for index, node in enumerate(chain) if node.tag == "body"), None)
    if root_index is None or any(node.tag == "replicate" for node in chain):
        return None
    body = chain[root_index]
    file, index = origins[body]
    if file.name != "robot.xml":
        return None

    parent_position, parent_rotation = (0, 0, 0), IDENTITY_QUAT
    for frame in chain[:root_index]:
        offset = rotated_vector(parent_rotation, xml_vector(frame.get("pos", "0 0 0"), 3))
        parent_position = tuple(a + b for a, b in zip(parent_position, offset))
        parent_rotation = quat_product(parent_rotation, xml_orientation(frame.attrib, settings))
    local_position = xml_vector(body.get("pos", "0 0 0"), 3)
    offset = rotated_vector(parent_rotation, local_position)
    position = tuple(a + b for a, b in zip(parent_position, offset))
    body_rotation = xml_orientation(body.attrib, settings)
    rotation = quat_product(parent_rotation, body_rotation)
    for node in chain[root_index + 1:]:
        rotation = quat_product(rotation, xml_orientation(node.attrib, settings))
    inherited = next((node.get("childclass") for node in reversed(chain) if node.get("childclass")), "main")
    site_orientation = site.attrib if any(key in site.attrib for key in ORIENTATION_ATTRIBUTES) else (
        defaults.get(site.get("class", inherited), {}))
    direction = rotated_vector(quat_product(rotation, xml_orientation(site_orientation, settings)), (1, 0, 0))
    heading = math.degrees(math.atan2(direction[1], direction[0])) if math.hypot(*direction[:2]) > 1e-8 else None
    return {
        "file": file.as_posix(), "bodyIndex": index, "position_m": position, "heading_deg": heading,
        "parentPosition": parent_position, "parentRotation": parent_rotation, "bodyRotation": body_rotation,
    }


def update_tag_attrs(data, tag_name, index, replacements, drop=()):
    # Replace only attributes of the target opening tag to preserve the exported XML.
    starts = []
    parser = expat.ParserCreate()
    parser.StartElementHandler = lambda name, _: starts.append(parser.CurrentByteIndex) if name == tag_name else None
    parser.Parse(data, True)
    check(index < len(starts), f"在 XML 中找不到目标 {tag_name} 标签。")
    start = starts[index]
    pattern = rb"<" + tag_name.encode() + rb"""\b(?:[^>"']|"[^"]*"|'[^']*')*>"""
    tag = re.match(pattern, data[start:])
    check(tag is not None, f"XML 的 {tag_name} 标签无法写入。")
    attributes = re.compile(rb"""(\s+)([\w:.-]+)(\s*=\s*)(["'])(.*?)\4""", re.DOTALL)
    values = {key.encode(): (" ".join(map(str, value)) if isinstance(value, (list, tuple)) else str(value)).encode()
              for key, value in replacements.items()}
    drop = {key.encode() for key in drop}

    def replace(match):
        key = match[2]
        if key in values:
            value = values.pop(key)
            return b"".join((match[1], key, match[3], match[4], value, match[4]))
        return b"" if key in drop else match[0]

    updated = attributes.sub(replace, tag[0])
    closing = re.search(rb"\s*/?>$", updated)
    extras = b"".join(b" " + key + b'="' + value + b'"' for key, value in values.items())
    updated = updated[:closing.start()] + extras + updated[closing.start():]
    return data[:start] + updated + data[start + tag.end():]


def update_body_tag(data, index, replacements, drop=()):
    return update_tag_attrs(data, "body", index, replacements, drop)


def format_xml_number(value):
    if abs(value) < 1e-12:
        return "0"
    return f"{value:.8g}"


def negate_xml_axis(raw_axis):
    values = xml_vector(raw_axis, 3)
    return tuple(format_xml_number(-v) for v in values)


def xml_joint_changes(scene, inventory, sources, ref_edits, flip_edits, changes):
    ref_edits = ref_edits or {}
    flip_edits = flip_edits or {}
    if not ref_edits and not flip_edits:
        return
    check(isinstance(ref_edits, dict), "关节零位配置必须是映射。")
    check(isinstance(flip_edits, dict), "关节正反转配置必须是映射。")
    angle_unit = inventory.get("compilerAngle", "degree")
    joints = inventory["joints"]
    all_names = list(dict.fromkeys([*ref_edits.keys(), *flip_edits.keys()]))
    for name in all_names:
        check(name in joints, f"模型中不存在关节 {name}。")
        meta = joints[name]
        check(meta["type"] == "hinge", f"关节 {name} 不是旋转铰链，无法修改零位或正反转。")
        origin = meta.get("origin")
        check(origin is not None, f"关节 {name} 不支持直接写回 XML。")
        replacements = {}
        drop = []
        if name in ref_edits:
            ref_rad = finite_number(ref_edits[name], f"关节 {name} 零位 (rad)")
            xml_val = math.degrees(ref_rad) if angle_unit == "degree" else ref_rad
            old_ref = meta.get("refRad", 0.0)
            if abs(ref_rad - old_ref) > 1e-11:
                if abs(ref_rad) <= 1e-11 and not meta.get("hasRef", False):
                    drop.append("ref")
                else:
                    replacements["ref"] = format_xml_number(xml_val)
        if name in flip_edits:
            flipped = flip_edits[name]
            check(type(flipped) is bool, f"关节 {name} 的正反转标志必须是布尔值。")
            if flipped:
                raw_axis = meta.get("rawAxis", "0 0 1")
                replacements["axis"] = negate_xml_axis(raw_axis)
        if replacements or drop:
            file = Path(origin["file"])
            path = within(scene.parent.resolve(), scene.parent / file)
            changes[path] = update_tag_attrs(
                changes.get(path, sources[file]), "joint", origin["index"],
                replacements, drop=tuple(drop),
            )


def xml_pose_changes(scene, inventory, sources, body_site, edits, changes):
    mapping(edits, ("position_m", "heading_deg"), "初始位置和朝向")
    if not edits:
        return
    pose = inventory["initialPoses"].get(body_site)
    check(pose, "当前机身参考 site 所属的根刚体需要位于 robot.xml。")
    parent_rotation = pose["parentRotation"]
    replacements = {}
    if "position_m" in edits:
        position = entries(edits["position_m"], "初始位置")
        check(len(position) == 3, "初始位置需要填写 X、Y、Z 三个坐标。")
        for axis, value in zip("XYZ", position):
            finite_number(value, f"初始位置 {axis}")
        if tuple(position) != pose["position_m"]:
            offset = tuple(a - b for a, b in zip(position, pose["parentPosition"]))
            replacements["pos"] = rotated_vector(conjugate(parent_rotation), offset)
    if "heading_deg" in edits:
        desired = finite_number(edits["heading_deg"], "机头朝向")
        heading = pose["heading_deg"]
        check(heading is not None, "机身参考 site 的 +X 竖直，无法计算水平朝向。")
        delta = math.remainder(math.remainder(desired, 360) - heading, 360)
        if abs(delta) > 1e-10:
            turn = axis_quat((0, 0, 1), math.radians(delta))
            local_turn = quat_product(quat_product(conjugate(parent_rotation), turn), parent_rotation)
            replacements["quat"] = normalized(quat_product(local_turn, pose["bodyRotation"]))
    if replacements:
        file = Path(pose["file"])
        path = within(scene.parent.resolve(), scene.parent / file)
        drop = ORIENTATION_ATTRIBUTES if "quat" in replacements else ()
        changes[path] = update_body_tag(changes.get(path, sources[file]), pose["bodyIndex"], replacements, drop)


def geom_defaults(root):
    classes = {"main": {}}

    def collect(node, inherited):
        attributes = inherited.copy()
        geom = node.find("geom")
        if geom is not None:
            attributes.update(geom.attrib)
        classes[node.get("class", "main")] = attributes
        for child in node.findall("default"):
            collect(child, attributes)

    for node in root.findall("default"):
        collect(node, {})
    return classes


def inspect_model(scene_path):
    """Read the scene, its includes, and referenced assets."""
    root_dir = scene_path.parent.resolve()
    sources = {}
    origins = {}
    joint_origins = {}
    initial_poses = {}
    missing = set()
    included = set()
    settings = {}
    joints = {}
    actuators = {}
    sites = {}
    materials = {}
    meshes = {}
    scene_bodies = []
    scene_sites = []
    equality_items = []

    def locate(path):
        primary = within(root_dir, root_dir / path)
        check(not primary.exists() or primary.is_file(), f"{path} 应是文件。")
        return primary

    def parse(path):
        file = locate(path)
        if not file.is_file():
            missing.add(path.as_posix())
            return None
        data = file.read_bytes()
        sources[path] = data
        model = xml_tree(data, path)
        for index, body in enumerate(model.iter("body")):
            origins[body] = (path, index)
        for index, joint in enumerate(model.iter("joint")):
            joint_origins[joint] = (path, index)
        return model

    def expand(node):
        for child in list(node):
            if child.tag != "include":
                expand(child)
                continue
            include = relative_path(child.get("file"))
            check(include not in included, f"XML 重复引用了 {include}。")
            included.add(include)
            subtree = parse(include)
            index = list(node).index(child)
            node.remove(child)
            if subtree is not None:
                expand(subtree)
                for offset, element in enumerate(subtree):
                    node.insert(index + offset, element)

    scene = Path(scene_path.name)
    included.add(scene)
    root = parse(scene)
    check(root is not None and root.tag == "mujoco", f"{scene} 必须是有效的 MJCF 场景。")
    expand(root)
    for compiler in root.findall("compiler"):
        settings.update(compiler.attrib)
    angle_unit = settings.get("angle", "degree")
    to_rad = math.radians if angle_unit == "degree" else float
    for asset in root.findall("asset"):
        for definition in asset:
            if definition.tag == "material" and definition.get("name"):
                rgba = definition.get("rgba")
                if rgba:
                    try:
                        vals = [float(x) for x in rgba.split()]
                        if len(vals) == 4:
                            materials[definition.get("name")] = vals
                    except ValueError:
                        pass
            file_names = [definition.get("file")]
            if definition.tag == "texture":
                file_names += [definition.get(key) for key in
                               ("fileright", "fileleft", "fileup", "filedown", "filefront", "fileback")]
            for filename in filter(None, file_names):
                raw_name = filename
                if settings.get("strippath", "false") == "true":
                    filename = filename.replace("\\", "/").rsplit("/", 1)[-1]
                directory = ""
                if definition.tag in ("texture", "mesh", "hfield", "skin"):
                    key = "texturedir" if definition.tag == "texture" else "meshdir"
                    directory = settings.get(key, settings.get("assetdir", ""))
                path = relative_path(filename)
                if directory not in ("", ".", "./"):
                    path = relative_path(directory) / path
                resolved = locate(path)
                if not resolved.is_file():
                    missing.add(path.as_posix())
                elif definition.tag == "mesh":
                    mesh_name = definition.get("name") or PurePosixPath(raw_name.replace("\\", "/")).stem
                    scale = [1.0, 1.0, 1.0]
                    if definition.get("scale"):
                        try:
                            sv = [float(x) for x in definition.get("scale").split()]
                            if len(sv) == 3:
                                scale = sv
                        except ValueError:
                            pass
                    meshes[mesh_name] = {"path": resolved, "file": path.as_posix(), "scale": scale}

    defaults = site_defaults(root)
    gdefaults = geom_defaults(root)

    def collect_geoms(container, child_class):
        geoms = []
        for sub in container.findall("geom"):
            cls = sub.get("class") or child_class
            attrs = gdefaults.get(cls, {}).copy()
            attrs.update(sub.attrib)
            gtype = attrs.get("type", "sphere")
            if gtype == "plane":
                continue
            group = attrs.get("group", "0")
            if cls == "collision" or group == "3":
                continue
            rgba = [0.68, 0.72, 0.74, 1.0]
            if "rgba" in attrs:
                try:
                    rv = [float(x) for x in attrs["rgba"].split()]
                    if len(rv) == 4:
                        rgba = rv
                except ValueError:
                    pass
            elif attrs.get("material") in materials:
                rgba = materials[attrs["material"]]
            gpos = list(xml_vector(attrs.get("pos", "0 0 0"), 3))
            gquat = list(xml_orientation(attrs, settings))
            entry = {
                "name": attrs.get("name", ""),
                "type": gtype,
                "pos": gpos,
                "quat": gquat,
                "rgba": rgba,
            }
            if gtype == "mesh" and attrs.get("mesh"):
                mname = attrs["mesh"]
                if mname in meshes:
                    entry["meshName"] = mname
                    entry["scale"] = meshes[mname]["scale"]
                    geoms.append(entry)
            elif gtype in ("box", "sphere", "cylinder", "capsule") and attrs.get("size"):
                try:
                    entry["size"] = [float(x) for x in attrs["size"].split()]
                    geoms.append(entry)
                except ValueError:
                    pass
        return geoms

    def bodies(node, body=(), chain=(), parent_name="world", inherited_class="main"):
        for child in node:
            if child.tag == "body":
                bname = child.get("name", f"body_{len(scene_bodies)}")
                child_class = child.get("childclass") or inherited_class
                local_pos = list(xml_vector(child.get("pos", "0 0 0"), 3))
                local_quat = list(xml_orientation(child.attrib, settings))
                geoms = collect_geoms(child, child_class)
                scene_bodies.append({
                    "name": bname,
                    "parent": parent_name,
                    "localPos": local_pos,
                    "localQuat": local_quat,
                    "geoms": geoms,
                })
                bodies(child, (*body, bname), (*chain, child), bname, child_class)
            elif child.tag in ("frame", "replicate"):
                bodies(child, body, (*chain, child), parent_name, child.get("childclass") or inherited_class)
            elif child.get("name") and child.tag in ("joint", "freejoint"):
                jname = child.get("name")
                kind = child.get("type", "free" if child.tag == "freejoint" else "hinge")
                limited = child.get("limited", "auto")
                is_limited = limited == "true" or (limited == "auto" and "range" in child.attrib)
                has_ref = "ref" in child.attrib
                ref_rad = 0.0
                if has_ref and kind in ("hinge", "slide"):
                    try:
                        ref_val = float(child.get("ref"))
                        ref_rad = to_rad(ref_val) if kind == "hinge" else ref_val
                    except ValueError:
                        ref_rad = 0.0
                range_rad = None
                if "range" in child.attrib and kind == "hinge":
                    try:
                        rvals = [float(x) for x in child.get("range").split()]
                        if len(rvals) == 2:
                            range_rad = [to_rad(rvals[0]), to_rad(rvals[1])]
                    except ValueError:
                        pass
                local_pos = list(xml_vector(child.get("pos", "0 0 0"), 3))
                raw_axis = child.get("axis", "0 0 1")
                local_axis = list(normalized(xml_vector(raw_axis, 3)))
                origin = None
                if child in joint_origins:
                    ofile, oidx = joint_origins[child]
                    origin = {"file": ofile.as_posix(), "index": oidx}
                joints[jname] = {
                    "type": kind, "body": body, "limited": is_limited,
                    "refRad": ref_rad, "hasRef": has_ref, "rangeRad": range_rad,
                    "localPos": local_pos, "localAxis": local_axis, "rawAxis": raw_axis, "origin": origin,
                }
            elif child.tag == "site" and child.get("name"):
                name = child.get("name")
                sites[name] = body
                scene_sites.append({
                    "name": name,
                    "body": parent_name,
                    "localPos": list(xml_vector(child.get("pos", "0 0 0"), 3)),
                    "localQuat": list(xml_orientation(child.attrib, settings)),
                })
                pose = xml_initial_pose(chain, child, origins, settings, defaults)
                if pose is not None:
                    initial_poses[name] = pose

    for world in root.findall("worldbody"):
        world_geoms = collect_geoms(world, "main")
        if world_geoms:
            scene_bodies.append({
                "name": "world",
                "parent": "world",
                "localPos": [0.0, 0.0, 0.0],
                "localQuat": [1.0, 0.0, 0.0, 0.0],
                "geoms": world_geoms,
            })
        bodies(world)
    for eq in root.findall("equality/*"):
        equality_items.append({
            "type": eq.tag,
            "name": eq.get("name", ""),
            "site1": eq.get("site1", ""),
            "site2": eq.get("site2", ""),
            "body1": eq.get("body1", ""),
            "body2": eq.get("body2", ""),
            "joint1": eq.get("joint1", ""),
            "joint2": eq.get("joint2", ""),
        })
    for actuator in root.findall("actuator/*"):
        if actuator.get("name"):
            actuators[actuator.get("name")] = actuator.get("joint") or actuator.get("jointinparent")

    options = [item.get("timestep") for item in root.findall("option") if item.get("timestep")]
    try:
        timestep = number(float(options[-1]) if options else 0.002, "仿真步长", True)
    except ValueError as error:
        raise Invalid(f"{scene} 中的仿真步长无效。") from error
    inventory = {
        "joints": joints, "actuators": actuators, "sites": sites,
        "missing": sorted(missing), "timestep": timestep, "initialPoses": initial_poses,
        "compilerAngle": angle_unit,
        "sceneGraph": {
            "bodies": scene_bodies,
            "sites": scene_sites,
            "meshes": meshes,
            "equality": equality_items,
        },
    }
    return inventory, sources


def public_inventory(inventory):
    """Strip non-JSON-serializable internal mesh paths before sending state to the client."""
    clean = {k: v for k, v in inventory.items() if k != "sceneGraph"}
    clean_joints = {}
    for name, meta in inventory["joints"].items():
        clean_joints[name] = {k: v for k, v in meta.items() if k != "origin"}
        clean_joints[name]["editable"] = meta["type"] == "hinge" and meta.get("origin") is not None
    clean["joints"] = clean_joints
    return clean


def xml_timestep(data, value):
    root = xml_tree(data, "scene.xml")
    options = root.findall("option")
    target = options[-1] if options else ET.SubElement(root, "option")
    target.set("timestep", str(value))
    return ET.tostring(root, encoding="utf-8") + b"\n"


def validate_motors(motors):
    for key, value in mapping(motors, MOTOR_DEFAULTS, "电机参数").items():
        number(value, key, key in POSITIVE_MOTOR)


def validate_vehicle(vehicle, inventory):
    mapping(vehicle, ("scene", "body", "frames", "velocity_gain", "motor_defaults",
                      "rotors", "P_pid", "T_ctrl"), "机型配置")
    sites, joints, actuators = (inventory[key] for key in ("sites", "joints", "actuators"))
    body = vehicle.get("body")
    check(isinstance(body, str) and body in sites and sites[body], "请选择机身刚体上的 site。")
    number(vehicle.get("velocity_gain", 1), "速度伺服增益", True)
    validate_motors(vehicle.get("motor_defaults", {}))
    check(entries(vehicle.get("rotors"), "旋翼通道"), "至少需要配置一个旋翼。")
    groups = {
        "rotors": ("joint", "actuator", "force_site", "axis_sign", "spin", "velocity_gain", "motor"),
        "P_pid": ("joint", "actuator", "kp", "ki", "kd", "max_torque_nm", "integral_limit_nm"),
        "T_ctrl": ("joint", "actuator", "max_torque_nm"),
    }
    used_joints = set()
    used_actuators = set()
    for group, fields in groups.items():
        for channel in entries(vehicle.get(group, []), group):
            mapping(channel, fields, group)
            joint = channel.get("joint")
            check(isinstance(joint, str) and joint in joints and joints[joint]["type"] == "hinge",
                  f"{group} 的关节必须是模型中的铰链。")
            actuator = channel.get("actuator", joint)
            check(isinstance(actuator, str) and actuator.strip(), f"{joint} 的执行器名称无效。")
            check(joint not in used_joints and actuator not in used_actuators,
                  f"关节 {joint} 或执行器 {actuator} 被重复配置。")
            used_joints.add(joint)
            used_actuators.add(actuator)
            check(actuator not in actuators or actuators[actuator] == joint,
                  f"执行器 {actuator} 未驱动关节 {joint}。")
            check(not any(name != actuator and bound == joint for name, bound in actuators.items()),
                  f"关节 {joint} 已绑定另一个执行器。")
            if group == "rotors":
                joint_body = joints[joint]["body"]
                check(not joints[joint]["limited"], f"旋翼 {joint} 需要使用无限位铰链。")
                check(joint_body[:-1][:len(sites[body])] == sites[body],
                      f"旋翼 {joint} 需要位于机身 site 所属刚体的子分支。")
                check(channel.get("spin") in ("CW", "CCW") and
                      type(channel.get("axis_sign", 1)) is int and abs(channel.get("axis_sign", 1)) == 1,
                      f"请确认 {joint} 的旋向和推力轴方向。")
                point = channel.get("force_site")
                check(not point or (isinstance(point, str) and sites.get(point) == joint_body),
                      f"{joint} 的施力点必须在旋翼刚体上。")
                number(channel.get("velocity_gain", 1), f"{joint} 速度伺服增益", True)
                validate_motors(channel.get("motor", {}))
            else:
                number(channel.get("max_torque_nm"), f"{joint} 力矩上限", True)
                if group == "P_pid":
                    for key in ("kp", "ki", "kd"):
                        number(channel.get(key, None if key == "kp" else 0), f"{joint} {key}")
                    number(channel.get("integral_limit_nm", 0), f"{joint} 积分限幅", channel.get("ki", 0) > 0)

    used_frames = set()
    for frame in entries(vehicle.get("frames", []), "反馈坐标点"):
        mapping(frame, ("ROS_name", "name", "site", "reference"), "反馈坐标点")
        name = frame.get("ROS_name", frame.get("name"))
        check(isinstance(name, str) and re.fullmatch(r"[A-Za-z0-9_]+", name)
              and name not in used_frames and not ("ROS_name" in frame and "name" in frame),
              "反馈话题名称仅能使用英文字母、数字和下划线，且不能重复。")
        used_frames.add(name)
        check(isinstance(frame.get("site"), str) and frame["site"] in sites
              and frame.get("reference", "world") == "world", f"{name} 需要使用模型中的 site 和世界坐标系。")


def atomic_write(path, data, exclusive=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    mode = stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o644
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".config-console-", delete=False) as file:
        temporary = Path(file.name)
        try:
            file.write(data)
            file.close()
            temporary.chmod(mode)
            if exclusive:
                os.link(temporary, path)
            else:
                temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def commit(changes, new_files=()):
    originals = {}
    try:
        for path, data in changes.items():
            previous = path.read_bytes() if path not in new_files and path.exists() else None
            if previous == data:
                continue
            atomic_write(path, data, exclusive=path in new_files)
            originals[path] = previous
    except OSError:
        for path, previous in reversed(list(originals.items())):
            if previous is None:
                path.unlink(missing_ok=True)
            else:
                atomic_write(path, previous)
        raise


def unpack_zip(stream, length, target):
    check(0 < length <= MAX_ZIP, "ZIP 文件大小必须介于 1 字节和 256 MiB 之间。")
    archive_path = target / "upload.zip"
    with archive_path.open("wb") as output:
        remaining = length
        while remaining:
            block = stream.read(min(remaining, 1024 * 1024))
            check(block, "ZIP 上传没有完成。")
            output.write(block)
            remaining -= len(block)
    contents = target / "extracted"
    contents.mkdir()
    with zipfile.ZipFile(archive_path, metadata_encoding="utf-8") as archive:
        info = archive.infolist()
        check(len(info) <= 12000 and sum(item.file_size for item in info) <= MAX_UNPACKED,
              "ZIP 解压后的文件数量或体积超过限制。")
        for item in info:
            path = relative_path(item.orig_filename)
            if any(segment == "__MACOSX" or segment.startswith(".") for segment in path.parts):
                continue
            kind = stat.S_IFMT(item.external_attr >> 16)
            check(kind in (0, stat.S_IFREG, stat.S_IFDIR), f"ZIP 中的 {path} 不是普通文件。")
            output = contents / path
            if item.is_dir():
                output.mkdir(parents=True, exist_ok=True)
            elif not output.exists():
                output.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(item) as member, output.open("xb") as file:
                    shutil.copyfileobj(member, file)
    archive_path.unlink()
    scenes = sorted(contents.rglob("scene.xml"))
    check(len(scenes) == 1, "ZIP 中需要包含一个 scene.xml。")
    model_dir = scenes[0].parent
    check(all(path.is_relative_to(model_dir) for path in contents.rglob("*") if path.is_file()),
          "请将模型文件一起放在 scene.xml 所在的目录中。")
    return model_dir


class Project:
    def __init__(self, root, temp):
        self.root = root.resolve()
        self.config_dir = within(self.root, self.root / "config")
        self.model_dir = within(self.root, self.root / "model")
        self.scene_dir = within(self.root, self.root / "scene")
        self.scene_dir.mkdir(exist_ok=True)
        self.selector_path = within(self.root, self.root / "model.yaml")
        self.temp = temp
        self.uploads = {}
        self.lock = threading.Lock()
        self.geom_cache = GeometryCache()
        self.solver = SolverClient()

    def close(self):
        self.solver.close()

    def config_path(self, name):
        check(isinstance(name, str) and name, "请选择机型配置。")
        path = within(self.config_dir, self.root / name)
        check(path.suffix.lower() in (".yaml", ".yml") and path != self.selector_path,
              "请选择机型 YAML 文件。")
        return path

    def world_scene_path(self, name):
        check(isinstance(name, str) and name, "请选择外部场景文件。")
        path = within(self.scene_dir, self.root / name)
        check(path.suffix.lower() == ".xml", "外部场景必须是 .xml 文件。")
        return path

    def world_scenes(self):
        if not self.scene_dir.is_dir():
            return []
        items = []
        for path in sorted(self.scene_dir.rglob("*.xml")):
            if not path.is_file():
                continue
            rel_in_scene = path.relative_to(self.scene_dir)
            if any(part.startswith(".") for part in rel_in_scene.parts):
                continue
            rel = path.relative_to(self.root).as_posix()
            label = rel_in_scene.with_suffix("").as_posix()
            sites = []
            parse_error = ""
            try:
                tree = xml_tree(path.read_bytes(), rel)
                for node in tree.iter("site"):
                    sname = node.get("name")
                    if sname and re.fullmatch(r"[A-Za-z0-9_]+", sname) and sname not in sites:
                        sites.append(sname)
            except (Invalid, OSError) as err:
                parse_error = str(err)
            items.append({"path": rel, "label": label, "sites": sites, "error": parse_error})
        return items

    def selector(self):
        return read_yaml(self.selector_path)

    def selector_update(self, data, extra_configs=()):
        mapping(data, ("model_config", "viewer", "publish_rate", "imu_publish_rate", "ros_topics", "world_scene"), "启动配置")
        config = self.config_path(data.get("model_config"))
        check(config.is_file() or config in extra_configs, "所选启动机型 YAML 不存在。")
        check(type(data.get("viewer", False)) is bool, "窗口设置必须是开或关。")
        for key in ("publish_rate", "imu_publish_rate"):
            if key in data:
                number(data[key], key, True)
        if data.get("ros_topics") is not None:
            mapping(data["ros_topics"], ("actuator_cmd",), "ROS 话题")
            topic = data["ros_topics"].get("actuator_cmd")
            if topic is not None and topic != "":
                check(isinstance(topic, str) and (not topic.strip() or
                      bool(re.fullmatch(r"/?[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*", topic))),
                      "请输入有效的 ROS2 指令话题。")
        if data.get("world_scene") is not None:
            ws = mapping(data["world_scene"], ("path", "pos", "rpy_deg"), "启动场景")
            ws_path = ws.get("path", "")
            check(isinstance(ws_path, str), "启动场景路径必须是字符串。")
            ws_path = ws_path.strip()
            if ws_path:
                resolved = self.world_scene_path(ws_path)
                check(resolved.is_file(), f"所选启动场景不存在：{ws_path}")
                ws["path"] = resolved.relative_to(self.root).as_posix()
            else:
                ws["path"] = ""
            for key, label in (("pos", "场景摆放位置"), ("rpy_deg", "场景摆放姿态")):
                if key in ws and ws[key] is not None:
                    vec = entries(ws[key], label)
                    check(len(vec) == 3, f"{label}需要包含 3 个数值。")
                    ws[key] = [float(finite_number(val, label)) for val in vec]
        return data

    def load(self, name):
        path = self.config_path(name)
        vehicle, data = read_yaml(path)
        check(isinstance(vehicle.get("scene"), str) and vehicle["scene"], "机型 YAML 缺少场景路径。")
        scene = within(self.model_dir, path.parent / vehicle["scene"])
        inventory, xml = inspect_model(scene)
        return path, vehicle, data, scene, inventory, xml

    def state(self, name=None):
        selector, selector_data = self.selector()
        current = self.config_path(selector.get("model_config"))
        options = {path.resolve() for path in self.config_dir.glob("**/*")
                   if path.is_file() and path.suffix.lower() in (".yaml", ".yml")}
        options = {path for path in options if path.is_relative_to(self.config_dir)}
        options.add(current)
        path, vehicle, data, scene, inventory, xml = self.load(name or str(current))
        selector["model_config"] = current.relative_to(self.root).as_posix()
        return {
            "selector": selector, "selectorRevision": revision(selector_data),
            "config": path.relative_to(self.root).as_posix(),
            "models": sorted(item.relative_to(self.root).as_posix() for item in options),
            "worldScenes": self.world_scenes(),
            "vehicle": vehicle, "scene": scene.relative_to(self.root).as_posix(),
            "inventory": public_inventory(inventory), "modelRevision": revision(data, *xml.values()),
            "motorDefaults": MOTOR_DEFAULTS,
        }

    def save(self, payload):
        old_selector, selector_data = self.selector()
        if payload.get("selectorRevision") != revision(selector_data):
            raise Conflict("启动配置已在其他地方修改，请刷新后再保存。")
        selector = self.selector_update(payload.get("selector"))
        if self.config_path(selector["model_config"]) == self.config_path(old_selector["model_config"]):
            selector = {**selector, "model_config": old_selector["model_config"]}
        path, old_vehicle, data, scene, inventory, xml = self.load(payload.get("config"))
        if payload.get("modelRevision") != revision(data, *xml.values()):
            raise Conflict("机型 YAML 或 XML 已在其他地方修改，请刷新后再保存。")
        new_vehicle = payload.get("vehicle")
        check(isinstance(new_vehicle, dict) and new_vehicle.get("scene") == old_vehicle["scene"],
              "当前机型的场景路径已变更，请重新加载。")
        if new_vehicle != old_vehicle:
            validate_vehicle(new_vehicle, inventory)
        timestep = number(payload.get("timestep"), "仿真步长", True)
        changes = {
            path: yaml_change(old_vehicle, data, new_vehicle),
            self.selector_path: yaml_change(old_selector, selector_data, selector),
        }
        if timestep != inventory["timestep"]:
            changes[scene] = xml_timestep(xml[Path(scene.name)], timestep)
        xml_pose_changes(scene, inventory, xml, new_vehicle.get("body"), payload.get("initialPose", {}), changes)
        xml_joint_changes(scene, inventory, xml, payload.get("jointRefs", {}), payload.get("jointAxisFlips", {}), changes)
        commit(changes)
        return self.state(str(path))

    def _fk_fallback(self, scene_graph, joints_meta, ref_overrides, test_angles, axis_flips=None):
        """Pure-Python open-chain FK fallback when libmujoco solver is unavailable."""
        axis_flips = axis_flips or {}
        world = {"world": ((0.0, 0.0, 0.0), IDENTITY_QUAT)}
        joints_by_body = {}
        for jname, jmeta in joints_meta.items():
            if jmeta["body"]:
                joints_by_body.setdefault(jmeta["body"][-1], []).append((jname, jmeta))
        joint_poses = {}
        for body in scene_graph["bodies"]:
            bname = body["name"]
            ppos, pquat = world.get(body["parent"], ((0.0, 0.0, 0.0), IDENTITY_QUAT))
            off = rotated_vector(pquat, tuple(body["localPos"]))
            bpos = tuple(a + b for a, b in zip(ppos, off))
            bquat = normalized(quat_product(pquat, tuple(body["localQuat"])))
            for jname, jmeta in joints_by_body.get(bname, []):
                jpos_local = tuple(jmeta["localPos"])
                sign = -1.0 if axis_flips.get(jname) else 1.0
                jaxis_local = tuple(sign * v for v in jmeta["localAxis"])
                janchor = tuple(a + b for a, b in zip(bpos, rotated_vector(bquat, jpos_local)))
                jaxis = rotated_vector(bquat, jaxis_local)
                delta = 0.0
                if jmeta["type"] == "hinge":
                    r0 = float(jmeta.get("refRad", 0.0))
                    r_new = float(ref_overrides.get(jname, r0))
                    q_test = float(test_angles.get(jname, 0.0))
                    delta = q_test - r_new
                    turn = axis_quat(jaxis_local, delta)
                    pivot_off = rotated_vector(bquat, tuple(-v for v in jpos_local))
                    bquat = normalized(quat_product(bquat, turn))
                    pivot_new = rotated_vector(bquat, tuple(-v for v in jpos_local))
                    bpos = tuple(a + (c - b) for a, b, c in zip(bpos, pivot_off, pivot_new))
                    jaxis = rotated_vector(bquat, jaxis_local)
                joint_poses[jname] = {
                    "type": jmeta["type"],
                    "body": bname,
                    "anchor": list(janchor),
                    "axis": list(jaxis),
                    "qpos": float(test_angles.get(jname, 0.0)) if jmeta["type"] == "hinge" else 0.0,
                    "qpos0": float(ref_overrides.get(jname, jmeta.get("refRad", 0.0))) if jmeta["type"] == "hinge" else 0.0,
                    "deltaFromCad": delta,
                }
            world[bname] = (bpos, bquat)
        site_poses = {}
        for site in scene_graph["sites"]:
            bpos, bquat = world.get(site["body"], ((0.0, 0.0, 0.0), IDENTITY_QUAT))
            off = rotated_vector(bquat, tuple(site["localPos"]))
            squat = normalized(quat_product(bquat, tuple(site["localQuat"])))
            site_poses[site["name"]] = {"pos": [a + b for a, b in zip(bpos, off)], "quat": list(squat)}
        return {
            "ok": True,
            "converged": len(scene_graph["equality"]) == 0,
            "maxError": 0.0,
            "iterations": 0,
            "neq": len(scene_graph["equality"]),
            "eqErrors": [],
            "note": "fk_fallback",
            "bodies": {k: {"pos": list(v[0]), "quat": list(v[1])} for k, v in world.items()},
            "joints": joint_poses,
            "sites": site_poses,
        }

    def viewer_scene(self, config_name):
        path, vehicle, data, scene, inventory, xml = self.load(config_name)
        rev = revision(data, *xml.values())
        graph = inventory["sceneGraph"]
        rotor_joints = {row.get("joint") for row in vehicle.get("rotors", []) if row.get("joint")}
        pid_joints = {row.get("joint") for row in vehicle.get("P_pid", []) if row.get("joint")}
        tctrl_joints = {row.get("joint") for row in vehicle.get("T_ctrl", []) if row.get("joint")}

        # Compute initial pose at qpos = 0 (current saved ref values) via MuJoCo solver.
        solver_resp, solver_err = self.solver.solve(
            scene, rev, inventory["joints"], {}, test_angles_rad={}, solve_eq=True, warm_start=False,
        )
        solver_ok = solver_resp is not None
        if not solver_ok:
            solver_resp = self._fk_fallback(graph, inventory["joints"], {}, {})

        # Map any ROS frame aliases from vehicle YAML onto their site entries.
        frame_aliases = {}
        for row in vehicle.get("frames", []) or []:
            sname = row.get("site")
            alias = row.get("ROS_name") or row.get("name")
            if sname and alias:
                frame_aliases[sname] = alias
        sites_out = []
        for s in graph["sites"]:
            entry = dict(s)
            if s["name"] in frame_aliases:
                entry["alias"] = frame_aliases[s["name"]]
            sites_out.append(entry)

        # Build mesh catalog (URLs point back to local endpoint with revision cache key).
        mesh_catalog = {}
        config_rel = path.relative_to(self.root).as_posix()
        for mname, info in graph["meshes"].items():
            mesh_catalog[mname] = {
                "file": info["file"],
                "sizeBytes": info["path"].stat().st_size,
            }

        body_map = {b["name"]: b for b in graph["bodies"]}
        children_by_parent = {}
        for b in graph["bodies"]:
            children_by_parent.setdefault(b["parent"], []).append(b)

        def default_arm_dir(body_name, local_pos, local_axis):
            ax = normalized(tuple(local_axis))

            def perp_unit(vec):
                dot = sum(a * b for a, b in zip(vec, ax))
                p = tuple(a - dot * b for a, b in zip(vec, ax))
                l = math.hypot(*p)
                return (tuple(x / l for x in p), l) if l > 1e-4 else (None, 0.0)

            # 1) Prefer midpoint of direct child bodies (captures symmetric parallelogram arms like Delta).
            kids = children_by_parent.get(body_name, [])
            if kids:
                offsets = []
                for kid in kids:
                    off = tuple(a - b for a, b in zip(kid["localPos"], local_pos))
                    pu, plen = perp_unit(off)
                    if pu is not None:
                        offsets.append((off, plen))
                if offsets:
                    avg = tuple(sum(o[0][i] for o in offsets) / len(offsets) for i in range(3))
                    pu, _ = perp_unit(avg)
                    if pu is not None:
                        names = ", ".join(k["name"] for k in kids[:2])
                        return list(pu), f"连杆方向 → {names}"

            # 2) Fallback: furthest visual geom offset perpendicular to joint axis.
            owner = body_map.get(body_name)
            if owner:
                best_vec, best_len, best_name = None, 0.0, ""
                for geom in owner["geoms"]:
                    off = tuple(a - b for a, b in zip(geom["pos"], local_pos))
                    pu, plen = perp_unit(off)
                    if pu is not None and plen > best_len:
                        best_vec, best_len, best_name = pu, plen, geom.get("name") or geom.get("meshName", "")
                if best_vec is not None:
                    return list(best_vec), f"零件方向 → {best_name}"

            # 3) Canonical orthogonal axis.
            for cand in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
                pu, _ = perp_unit(cand)
                if pu is not None:
                    return list(pu), "默认正交方向"
            return [1.0, 0.0, 0.0], "默认正交方向"

        joint_list = []
        for jname, jmeta in inventory["joints"].items():
            if jmeta["type"] != "hinge":
                continue
            role = "rotor" if jname in rotor_joints else (
                "pid" if jname in pid_joints else ("torque" if jname in tctrl_joints else "other")
            )
            bname = jmeta["body"][-1] if jmeta["body"] else ""
            arm_dir, arm_label = default_arm_dir(bname, jmeta["localPos"], jmeta["localAxis"])
            joint_list.append({
                "name": jname,
                "body": bname,
                "refRad": jmeta["refRad"],
                "hasRef": jmeta["hasRef"],
                "limited": jmeta["limited"],
                "rangeRad": jmeta["rangeRad"],
                "localPos": jmeta["localPos"],
                "localAxis": jmeta["localAxis"],
                "armLocalDir": arm_dir,
                "armSourceLabel": arm_label,
                "editable": jmeta.get("origin") is not None,
                "role": role,
            })

        return {
            "config": config_rel,
            "scene": scene.relative_to(self.root).as_posix(),
            "modelRevision": rev,
            "compilerAngle": inventory["compilerAngle"],
            "bodySite": vehicle.get("body", ""),
            "bodies": graph["bodies"],
            "sites": sites_out,
            "joints": joint_list,
            "meshes": mesh_catalog,
            "equality": graph["equality"],
            "pose": solver_resp,
            "solverAvailable": solver_ok,
            "solverError": solver_err,
        }

    def viewer_mesh(self, config_name, mesh_name, quality="preview"):
        check(isinstance(mesh_name, str) and mesh_name, "缺少网格名称。")
        quality = "full" if quality == "full" else "preview"
        _, _, _, _, inventory, _ = self.load(config_name)
        meshes = inventory["sceneGraph"]["meshes"]
        check(mesh_name in meshes, f"模型中不存在网格 {mesh_name}。")
        buf, _, _ = self.geom_cache.get_mesh_binary(meshes[mesh_name]["path"], quality=quality)
        return buf

    def world_scene_viewer(self, scene_rel):
        scene_path = self.world_scene_path(scene_rel)
        check(scene_path.is_file(), f"场景文件不存在：{scene_rel}")
        inventory, _ = inspect_model(scene_path)
        graph = inventory["sceneGraph"]
        world_poses = {"world": ((0.0, 0.0, 0.0), IDENTITY_QUAT)}
        bodies_out = []
        for body in graph["bodies"]:
            bname = body["name"]
            if bname == "world":
                bpos, bquat = (0.0, 0.0, 0.0), IDENTITY_QUAT
            else:
                ppos, pquat = world_poses.get(body["parent"], ((0.0, 0.0, 0.0), IDENTITY_QUAT))
                off = rotated_vector(pquat, tuple(body["localPos"]))
                bpos = tuple(a + b for a, b in zip(ppos, off))
                bquat = normalized(quat_product(pquat, tuple(body["localQuat"])))
                world_poses[bname] = (bpos, bquat)
            bodies_out.append({
                "name": bname,
                "parent": body["parent"],
                "scenePos": list(bpos),
                "sceneQuat": list(bquat),
                "geoms": body["geoms"],
            })
        sites_out = []
        for site in graph["sites"]:
            bpos, bquat = world_poses.get(site["body"], ((0.0, 0.0, 0.0), IDENTITY_QUAT))
            spos = tuple(a + b for a, b in zip(bpos, rotated_vector(bquat, tuple(site["localPos"]))))
            squat = normalized(quat_product(bquat, tuple(site["localQuat"])))
            sites_out.append({
                "name": site["name"],
                "body": site["body"],
                "scenePos": list(spos),
                "sceneQuat": list(squat),
            })
        mesh_catalog = {
            name: {"file": meta["file"], "scale": meta["scale"]}
            for name, meta in graph["meshes"].items()
        }
        return {
            "path": scene_path.relative_to(self.root).as_posix(),
            "bodies": bodies_out,
            "sites": sites_out,
            "meshes": mesh_catalog,
            "missing": inventory["missing"],
        }

    def world_scene_mesh(self, scene_rel, mesh_name, quality="preview"):
        check(isinstance(mesh_name, str) and mesh_name, "缺少网格名称。")
        quality = "full" if quality == "full" else "preview"
        scene_path = self.world_scene_path(scene_rel)
        check(scene_path.is_file(), f"场景文件不存在：{scene_rel}")
        inventory, _ = inspect_model(scene_path)
        meshes = inventory["sceneGraph"]["meshes"]
        check(mesh_name in meshes, f"场景中不存在网格 {mesh_name}。")
        buf, _, _ = self.geom_cache.get_mesh_binary(meshes[mesh_name]["path"], quality=quality)
        return buf

    def _validate_angle_map(self, raw, joints, label):
        if not raw:
            return {}
        check(isinstance(raw, dict), f"{label}必须是映射。")
        result = {}
        for name, val in raw.items():
            check(name in joints and joints[name]["type"] == "hinge", f"{label}包含无效铰链 {name}。")
            result[name] = float(finite_number(val, f"{name} 角度"))
        return result

    def _validate_flip_map(self, raw, joints):
        if not raw:
            return {}
        check(isinstance(raw, dict), "关节正反转配置必须是映射。")
        result = {}
        for name, val in raw.items():
            check(name in joints and joints[name]["type"] == "hinge", f"关节正反转包含无效铰链 {name}。")
            check(type(val) is bool, f"关节 {name} 的正反转标志必须是布尔值。")
            if val:
                result[name] = True
        return result

    def viewer_solve(self, payload):
        _, _, data, scene, inventory, xml = self.load(payload.get("config"))
        rev = revision(data, *xml.values())
        refs = self._validate_angle_map(payload.get("refOverrides"), inventory["joints"], "零位偏移")
        tests = self._validate_angle_map(payload.get("testAngles"), inventory["joints"], "测试角度")
        flips = self._validate_flip_map(payload.get("axisFlips"), inventory["joints"])
        solve_eq = bool(payload.get("solveEq", True))
        warm_start = bool(payload.get("warmStart", True))
        resp, err = self.solver.solve(
            scene, rev, inventory["joints"], refs, test_angles_rad=tests, axis_flips=flips,
            solve_eq=solve_eq, warm_start=warm_start,
        )
        if resp is None:
            resp = self._fk_fallback(inventory["sceneGraph"], inventory["joints"], refs, tests, axis_flips=flips)
            resp["solverError"] = err
        return resp

    def upload(self, stream, length):
        now = time.monotonic()
        for token, (_, made) in list(self.uploads.items()):
            if now - made > 3600:
                shutil.rmtree(self.temp / token)
                del self.uploads[token]
        check(len(self.uploads) < 8, "暂存区已满，请先完成或取消已有导入。")
        token = uuid.uuid4().hex
        folder = self.temp / token
        folder.mkdir()
        try:
            source = unpack_zip(stream, length, folder)
            inventory, _ = inspect_model(source / "scene.xml")
        except Exception:
            shutil.rmtree(folder)
            raise
        self.uploads[token] = (source, now)
        return {"token": token, "inventory": public_inventory(inventory)}

    def import_paths(self, payload):
        token = payload.get("token")
        check(isinstance(token, str) and token in self.uploads, "导入暂存已失效，请重新上传 ZIP。")
        source, _ = self.uploads[token]
        name = payload.get("name")
        check(isinstance(name, str) and 0 < len(name) <= 80 and name[0].isalnum()
              and all(char.isalnum() or char in "-_" for char in name), "机型名称可使用汉字、字母、数字、连字符和下划线。")
        folder = self.model_dir / name
        config = self.config_dir / f"{name}.yaml"
        check(not folder.exists() and not folder.is_symlink(), f"model/{name}/ 已存在，请使用新的机型名称。")
        check(not config.exists() and not config.is_symlink(), f"{config.name} 已存在，请使用新的机型名称。")
        scene = folder / "scene.xml"
        inventory, xml = inspect_model(source / "scene.xml")
        return source, config, folder, scene, inventory, xml

    def plan(self, payload):
        _, config, _, scene, inventory, _ = self.import_paths(payload)
        vehicle = {"scene": os.path.relpath(scene, config.parent), "body": "", "rotors": []}
        matches = []
        template = payload.get("template")
        if template:
            _, original, *_ = self.load(template)
            vehicle.update({key: deepcopy(original[key]) for key in ("velocity_gain", "motor_defaults") if key in original})
            if original.get("body") in inventory["sites"]:
                vehicle["body"] = original["body"]
            for group in ("rotors", "P_pid", "T_ctrl", "frames"):
                field = "site" if group == "frames" else "joint"
                discrete = inventory["sites" if group == "frames" else "joints"]
                vehicle[group] = [deepcopy(row) for row in original.get(group, []) if row.get(field) in discrete]
            matches = [row["joint"] for row in vehicle["rotors"]]
        if not vehicle["body"] and len(inventory["sites"]) == 1:
            vehicle["body"] = next(iter(inventory["sites"]))
        return {
            "config": config.relative_to(self.root).as_posix(), "vehicle": vehicle,
            "scene": scene.relative_to(self.root).as_posix(), "inventory": public_inventory(inventory),
            "matchedRotors": matches,
        }

    def finish_import(self, payload):
        source, config, folder, scene, inventory, xml = self.import_paths(payload)
        check(not inventory["missing"], "目标模型缺少文件。请补齐后重新导入。\n" + "\n".join(inventory["missing"]))
        check(payload.get("confirmed") is True, "请确认已核对桨序、旋向和推力轴。")
        vehicle = payload.get("vehicle")
        check(isinstance(vehicle, dict), "请填写机型参数。")
        vehicle["scene"] = os.path.relpath(scene, config.parent)
        validate_vehicle(vehicle, inventory)
        timestep = number(payload.get("timestep"), "仿真步长", True)
        changes = {config: yaml.safe_dump(vehicle, allow_unicode=True, sort_keys=False).encode()}
        if timestep != inventory["timestep"]:
            changes[scene] = xml_timestep(xml[Path(scene.name)], timestep)
        xml_pose_changes(scene, inventory, xml, vehicle.get("body"), payload.get("initialPose", {}), changes)
        xml_joint_changes(scene, inventory, xml, payload.get("jointRefs", {}), payload.get("jointAxisFlips", {}), changes)
        if payload.get("makeCurrent") is True:
            old, data = self.selector()
            if payload.get("selectorRevision") != revision(data):
                raise Conflict("启动配置已变更，请刷新后重新导入。")
            new = {**old, "model_config": config.relative_to(self.root).as_posix()}
            self.selector_update(new, (config,))
            changes[self.selector_path] = yaml_change(old, data, new)

        folder.mkdir()
        created_files = []
        created_dirs = [folder]
        try:
            for item in sorted(source.rglob("*")):
                output = folder / item.relative_to(source)
                if item.is_dir():
                    output.mkdir()
                    created_dirs.append(output)
                else:
                    with output.open("xb") as destination, item.open("rb") as original:
                        created_files.append(output)
                        shutil.copyfileobj(original, destination)
            commit(changes, new_files=(config,))
        except OSError:
            for output in reversed(created_files):
                output.unlink(missing_ok=True)
            for directory in reversed(created_dirs):
                try:
                    directory.rmdir()
                except OSError:
                    pass  # Leave files created externally while the import was running.
            raise
        self.cancel_import(payload)
        return self.state(str(config))

    def cancel_import(self, payload):
        token = payload.get("token")
        if isinstance(token, str) and token in self.uploads:
            shutil.rmtree(self.temp / token)
            del self.uploads[token]
        return {"ok": True}


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, data, content_type, cache_control="no-store"):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", cache_control)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def json(self, value, status=200):
        self.reply(status, json.dumps(value, ensure_ascii=False, allow_nan=False).encode(),
                   "application/json; charset=utf-8")

    def dispatch(self, post=False):
        try:
            port = self.server.server_port
            host = self.headers.get("Host")
            check(host in (f"127.0.0.1:{port}", f"localhost:{port}"), "此配置台仅接受本机请求。")
            url = urlsplit(self.path)
            project = self.server.project
            if not post:
                static = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
                          "/viewer.js": ("viewer.js", "text/javascript"),
                          "/style.css": ("style.css", "text/css")}
                if url.path in static:
                    name, mime = static[url.path]
                    return self.reply(200, (HERE / "static" / name).read_bytes(), f"{mime}; charset=utf-8")
                if url.path == "/api/state":
                    with project.lock:
                        return self.json(project.state(parse_qs(url.query).get("config", [None])[0]))
                if url.path == "/api/viewer/scene":
                    query = parse_qs(url.query)
                    with project.lock:
                        return self.json(project.viewer_scene(query.get("config", [None])[0]))
                if url.path == "/api/viewer/mesh":
                    query = parse_qs(url.query)
                    cfg = query.get("config", [None])[0]
                    mesh = query.get("mesh", [None])[0]
                    quality = query.get("quality", ["preview"])[0]
                    with project.lock:
                        buf = project.viewer_mesh(cfg, mesh, quality)
                    return self.reply(200, buf, "application/octet-stream", cache_control="private, max-age=3600")
                if url.path == "/api/viewer/world_scene":
                    query = parse_qs(url.query)
                    with project.lock:
                        return self.json(project.world_scene_viewer(query.get("path", [None])[0]))
                if url.path == "/api/viewer/world_scene_mesh":
                    query = parse_qs(url.query)
                    spath = query.get("path", [None])[0]
                    mesh = query.get("mesh", [None])[0]
                    quality = query.get("quality", ["preview"])[0]
                    with project.lock:
                        buf = project.world_scene_mesh(spath, mesh, quality)
                    return self.reply(200, buf, "application/octet-stream", cache_control="private, max-age=3600")
            else:
                check(self.headers.get("Origin") in (None, f"http://{host}")
                      and self.headers.get("X-Config-Request") == "local", "此请求只能从本地配置台提交。")
                length = int(self.headers.get("Content-Length", "0"))
                if url.path == "/api/upload":
                    with project.lock:
                        return self.json(project.upload(self.rfile, length))
                operations = {"/api/save": project.save, "/api/import/plan": project.plan,
                              "/api/import/finish": project.finish_import, "/api/import/cancel": project.cancel_import,
                              "/api/viewer/solve": project.viewer_solve}
                if url.path in operations:
                    check(0 < length <= 1024 * 1024, "配置请求体积无效。")
                    payload = json.loads(self.rfile.read(length))
                    check(isinstance(payload, dict), "请求必须包含配置对象。")
                    with project.lock:
                        return self.json(operations[url.path](payload))
            self.json({"error": "页面不存在。"}, 404)
        except Conflict as error:
            self.json({"error": str(error)}, 409)
        except (ValueError, OSError, yaml.YAMLError, zipfile.BadZipFile, RuntimeError) as error:
            self.json({"error": str(error)}, 400)

    def do_GET(self):
        self.dispatch()

    def do_POST(self):
        self.dispatch(post=True)


def main():
    parser = argparse.ArgumentParser(description="RotorS MuJoCo 本地配置台")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="rotors-config-") as temp:
        project = Project(HERE.parent / "rotors_mujoco", Path(temp))
        with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
            server.project = project
            print(f"RotorS MuJoCo 配置台  http://127.0.0.1:{server.server_port}", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                project.close()


if __name__ == "__main__":
    main()
