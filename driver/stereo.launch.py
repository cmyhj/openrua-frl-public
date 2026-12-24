"""Load the installed NERO description with camera TF and gripper overrides."""
import ast
import json
import math
import os
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[1] / "config" / "stereo.json"
FRAMES = {"base_cam_tf": ("world", "base_color_optical_frame"),
          "wrist_cam_tf": ("gripper_base", "wrist_camera_optical_frame")}


def calibrated_tree(source, path, config):
    tree = ast.parse(source, filename=str(path))
    for name, (parent, child) in FRAMES.items():
        matches = [node.value for node in ast.walk(tree)
                   if isinstance(node, ast.Assign) and len(node.targets) == 1
                   and getattr(node.targets[0], "id", None) == name]
        if len(matches) != 1 or not isinstance(matches[0], ast.Call):
            raise ValueError(f"Expected a single {name} node in {path}")
        fields = {k.arg: k for k in matches[0].keywords}
        if ast.literal_eval(fields["executable"].value) != "static_transform_publisher":
            raise ValueError(name)
        cfg = config[name]
        xyz, quat = cfg["xyz_m"], cfg["xyzw"]
        if (len(xyz) != 3 or len(quat) != 4 or not all(map(math.isfinite, xyz + quat))
                or abs(math.hypot(*quat) - 1) > 1e-6):
            raise ValueError(f"Invalid transform for {name}")
        args = ["--frame-id", parent, "--child-frame-id", child]
        for option, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), xyz + quat):
            args.extend(["--" + option, str(value)])
        fields["arguments"].value = ast.List(elts=[ast.Constant(v) for v in args], ctx=ast.Load())
    return ast.fix_missing_locations(tree)


def configure_gripper(tree, timeout):
    """Override only the NERO bridge at launch. Zero preserves vendor defaults."""
    if timeout == 0:
        return tree
    if not 2.0 <= timeout <= 8.0:
        raise ValueError("NERO_GRIPPER_TIMEOUT_S must be 0 or between 2 and 8 seconds")
    matches = []
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call) or getattr(call.func, "id", None) != "Node":
            continue
        fields = {kw.arg: kw for kw in call.keywords}
        if any(isinstance(fields[k].value, ast.Constant)
               and fields[k].value.value == "nero_ethercat_node"
               for k in ("name", "executable") if k in fields):
            matches.append((call, fields))
    if len(matches) != 1:
        print("NERO bridge not uniquely identified. Keeping original gripper settings.")
        return tree
    call, fields = matches[0]
    params = fields.get("parameters")
    if params is None:
        params = ast.keyword(arg="parameters", value=ast.List(elts=[], ctx=ast.Load()))
        call.keywords.append(params)
    params.value = ast.List(elts=[
        ast.Starred(value=params.value, ctx=ast.Load()),
        ast.Dict(keys=[ast.Constant("gripper_timeout_s")], values=[ast.Constant(timeout)])
    ], ctx=ast.Load())
    return ast.fix_missing_locations(tree)


def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory("nero_ethercat_ros")) / "launch" / "nero.launch.py"
    config = json.loads(CONFIG.read_text())
    tree = calibrated_tree(path.read_text(), path, config)
    tree = configure_gripper(tree, float(os.getenv("NERO_GRIPPER_TIMEOUT_S", "2.0")))
    namespace = {"__file__": str(path), "__name__": "nero_launch"}
    exec(compile(tree, str(path), "exec"), namespace)
    description = namespace["generate_launch_description"]()
    relay = Path(__file__).resolve().parents[1] / "scripts" / "nero_wrist_relay.py"
    if relay.is_file():
        from launch.actions import ExecuteProcess
        description.entities.append(
            ExecuteProcess(
                cmd=["python3", str(relay)],
                name="nero_wrist_compressed",
                output="log",
            )
        )
    return description
