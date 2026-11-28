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


def update_body_tag(data, index, replacements, drop=()):
    # Replace only attributes of the target opening tag to preserve the exported XML.
    starts = []
    parser = expat.ParserCreate()
    parser.StartElementHandler = lambda name, _: starts.append(parser.CurrentByteIndex) if name == "body" else None
    parser.Parse(data, True)
    check(index < len(starts), "在 robot.xml 中找不到机身刚体。")
    start = starts[index]
    tag = re.match(rb"""<body\b(?:[^>"']|"[^"]*"|'[^']*')*>""", data[start:])
    check(tag is not None, "robot.xml 的刚体标签无法写入。")
    attributes = re.compile(rb"""(\s+)([\w:.-]+)(\s*=\s*)(["'])(.*?)\4""", re.DOTALL)
    values = {key.encode(): " ".join(map(str, value)).encode()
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


def inspect_model(scene_path):
    """Read the scene, its includes, and referenced assets."""
    root_dir = scene_path.parent.resolve()
    sources = {}
    origins = {}
    initial_poses = {}
    missing = set()
    included = set()
    settings = {}
    joints = {}
    actuators = {}
    sites = {}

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
    for asset in root.findall("asset"):
        for definition in asset:
            file_names = [definition.get("file")]
            if definition.tag == "texture":
                file_names += [definition.get(key) for key in
                               ("fileright", "fileleft", "fileup", "filedown", "filefront", "fileback")]
            for filename in filter(None, file_names):
                if settings.get("strippath", "false") == "true":
                    filename = filename.replace("\\", "/").rsplit("/", 1)[-1]
                directory = ""
                if definition.tag in ("texture", "mesh", "hfield", "skin"):
                    key = "texturedir" if definition.tag == "texture" else "meshdir"
                    directory = settings.get(key, settings.get("assetdir", ""))
                path = relative_path(filename)
                if directory not in ("", ".", "./"):
                    path = relative_path(directory) / path
                if not locate(path).is_file():
                    missing.add(path.as_posix())

    defaults = site_defaults(root)

    def bodies(node, body=(), chain=()):
        for child in node:
            if child.tag == "body":
                bodies(child, (*body, child.get("name", "")), (*chain, child))
            elif child.tag in ("frame", "replicate"):
                bodies(child, body, (*chain, child))
            elif child.get("name") and child.tag in ("joint", "freejoint"):
                kind = child.get("type", "free" if child.tag == "freejoint" else "hinge")
                limited = child.get("limited", "auto")
                is_limited = limited == "true" or (limited == "auto" and "range" in child.attrib)
                joints[child.get("name")] = {"type": kind, "body": body, "limited": is_limited}
            elif child.tag == "site" and child.get("name"):
                name = child.get("name")
                sites[name] = body
                pose = xml_initial_pose(chain, child, origins, settings, defaults)
                if pose is not None:
                    initial_poses[name] = pose

    for world in root.findall("worldbody"):
        bodies(world)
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
    }
    return inventory, sources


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
        self.selector_path = within(self.root, self.root / "model.yaml")
        self.temp = temp
        self.uploads = {}
        self.lock = threading.Lock()

    def config_path(self, name):
        check(isinstance(name, str) and name, "请选择机型配置。")
        path = within(self.config_dir, self.root / name)
        check(path.suffix.lower() in (".yaml", ".yml") and path != self.selector_path,
              "请选择机型 YAML 文件。")
        return path

    def selector(self):
        return read_yaml(self.selector_path)

    def selector_update(self, data, extra_configs=()):
        mapping(data, ("model_config", "viewer", "publish_rate", "imu_publish_rate", "ros_topics"), "启动配置")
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
            "vehicle": vehicle, "scene": scene.relative_to(self.root).as_posix(),
            "inventory": inventory, "modelRevision": revision(data, *xml.values()),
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
        commit(changes)
        return self.state(str(path))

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
        return {"token": token, "inventory": inventory}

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
            "scene": scene.relative_to(self.root).as_posix(), "inventory": inventory,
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
    def reply(self, status, data, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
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
                          "/style.css": ("style.css", "text/css")}
                if url.path in static:
                    name, mime = static[url.path]
                    return self.reply(200, (HERE / "static" / name).read_bytes(), f"{mime}; charset=utf-8")
                if url.path == "/api/state":
                    with project.lock:
                        return self.json(project.state(parse_qs(url.query).get("config", [None])[0]))
            else:
                check(self.headers.get("Origin") in (None, f"http://{host}")
                      and self.headers.get("X-Config-Request") == "local", "此请求只能从本地配置台提交。")
                length = int(self.headers.get("Content-Length", "0"))
                if url.path == "/api/upload":
                    with project.lock:
                        return self.json(project.upload(self.rfile, length))
                operations = {"/api/save": project.save, "/api/import/plan": project.plan,
                              "/api/import/finish": project.finish_import, "/api/import/cancel": project.cancel_import}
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


if __name__ == "__main__":
    main()
