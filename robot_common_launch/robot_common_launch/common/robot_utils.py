"""Robot path and ros2_control config helpers."""

import hashlib
import json
import os
import re
import tempfile
from dataclasses import dataclass

import yaml

from .parameter_yaml import dump_parameter_yaml
import xacro
from ament_index_python.packages import get_package_share_directory

from .control_compose import (
    compose_control_config,
    is_compose_asymmetric,
    resolve_compose_type_key,
)
from .launch_arg_utils import (
    build_xacro_mappings,
    resolve_profile_path,
    resolve_robot_type,
)

_config_cache = {}

_robot_description_cache = {}


@dataclass(frozen=True)
class RobotConfigMeta:
    """Metadata returned alongside load_robot_config."""

    compose_applied: bool
    type_yaml_found: bool
    patch_applied: bool
    variant_overlay_applied: bool
    needs_merged_file: bool
    merged_yaml_path: str
    base_config_path: str = ""
    hardware_overlay_applied: bool = False
    resolved_type: str = ""


EMPTY_ROBOT_CONFIG_META = RobotConfigMeta(
    compose_applied=False,
    type_yaml_found=False,
    patch_applied=False,
    variant_overlay_applied=False,
    needs_merged_file=False,
    merged_yaml_path="",
    base_config_path="",
    hardware_overlay_applied=False,
    resolved_type="",
)


def _build_robot_config_meta(
    *,
    compose_applied: bool,
    type_yaml_found: bool,
    patch_applied: bool,
    variant_overlay_applied: bool,
    hardware_overlay_applied: bool,
    config: dict,
    config_path: str,
    yaml_only: bool,
    resolved_type: str = "",
) -> RobotConfigMeta:
    if yaml_only:
        return EMPTY_ROBOT_CONFIG_META
    needs_merged = (
        compose_applied
        or patch_applied
        or variant_overlay_applied
        or hardware_overlay_applied
    )
    merged_path = ""
    if needs_merged and config:
        merged_path = write_temp_ros2_control_yaml(config, quiet=True)
    return RobotConfigMeta(
        compose_applied=compose_applied,
        type_yaml_found=type_yaml_found,
        patch_applied=patch_applied,
        variant_overlay_applied=variant_overlay_applied,
        needs_merged_file=needs_merged,
        merged_yaml_path=merged_path,
        base_config_path=config_path or "",
        hardware_overlay_applied=hardware_overlay_applied,
        resolved_type=str(resolved_type or "").strip(),
    )


def clear_config_cache():
    """Clear the ros2_control config cache."""
    global _config_cache
    _config_cache.clear()
    print("[INFO] Config cache cleared")


def clear_robot_description_cache():
    """Clear the robot_description cache."""
    global _robot_description_cache
    _robot_description_cache.clear()
    print("[INFO] Robot description cache cleared")


def get_robot_package_path(robot_name):
    """
    Get common robot-related paths.
    
    Args:
        robot_name (str): Name of the robot (e.g., 'cr5', 'arx5', etc.)
        
    Returns:
        str: Path to the robot description package, or None if not found
        
    Example:
        >>> robot_path = get_robot_package_path('cr5')
        >>> print(robot_path)
        '/opt/ros/humble/share/cr5_description'
    """
    robot_pkg = robot_name + "_description"
    try:
        robot_pkg_path = get_package_share_directory(robot_pkg)
        return robot_pkg_path
    except Exception as e:
        print(f"[ERROR] Failed to get package path for '{robot_pkg}': {e}")
        return None


def _deep_merge_dicts(base, override):
    """
    Recursively merge dictionaries without mutating inputs.

    Values from override win when both sides define the same key.
    """
    if not isinstance(base, dict):
        base = {}
    if not isinstance(override, dict):
        return override

    merged = dict(base)
    for key, value in override.items():
        if key in merged and isinstance(merged[key], dict) and isinstance(value, dict):
            merged[key] = _deep_merge_dicts(merged[key], value)
        else:
            merged[key] = value
    return merged


def write_temp_ros2_control_yaml(config_dict, *, quiet: bool = False):
    """Write merged ros2_control config to a temp YAML file for ros2_control_node."""
    fd, path = tempfile.mkstemp(suffix=".yaml", prefix="ros2_control_merged_")
    with os.fdopen(fd, "w", encoding="utf-8") as handle:
        dump_parameter_yaml(config_dict, handle, default_flow_style=False, sort_keys=False)
    if not quiet:
        print(f"[INFO] Wrote merged ros2_control config: {path}")
    return path


def _strip_eef_controllers_from_config(config):
    """Remove per-side gripper/hand sections before EEF compose merge."""
    for controller_name in list(config.keys()):
        if controller_name.endswith("_gripper_controller") or controller_name.endswith(
            "_hand_controller"
        ):
            config.pop(controller_name, None)
        if controller_name == "controller_manager":
            cm_params = config.get("controller_manager", {}).get("ros__parameters", {})
            if isinstance(cm_params, dict):
                for cm_name in list(cm_params.keys()):
                    if cm_name.endswith("_gripper_controller") or cm_name.endswith(
                        "_hand_controller"
                    ):
                        cm_params.pop(cm_name, None)


def load_robot_config(
    robot_name,
    config_type="ros2_control",
    robot_type="",
    control_left="",
    control_right="",
    control_patch=None,
    robot_variant="",
    hardware="",
    yaml_only=False,
):
    """Load ros2_control YAML with compose / overlays / patch."""
    effective_type, left, right = resolve_compose_type_key(robot_type, control_left, control_right)
    if (
        not yaml_only
        and not effective_type
        and not left
        and not right
    ):
        default_type = resolve_robot_type({}, None, robot_name)
        if default_type:
            effective_type, left, right = resolve_compose_type_key(default_type, "", "")
            print(
                f"[INFO] Using robot xacro default type '{default_type}' "
                f"for control compose"
            )
    asymmetric = is_compose_asymmetric(left, right)
    patch = control_patch if isinstance(control_patch, dict) else {}
    variant_key = str(robot_variant or "").strip()
    hardware_key = str(hardware or "").strip()
    patch_stamp = (
        hashlib.md5(json.dumps(patch, sort_keys=True).encode()).hexdigest() if patch else ""
    )

    cache_key = (
        f"{robot_name}_{config_type}_{effective_type}_{left}_{right}"
        f"_{variant_key}_{hardware_key}_{patch_stamp}"
    )
    if not yaml_only and cache_key in _config_cache:
        return _config_cache[cache_key]

    robot_pkg_path = get_robot_package_path(robot_name)
    if robot_pkg_path is None:
        return None, None, EMPTY_ROBOT_CONFIG_META

    compose_applied = False
    try:
        if config_type == "ros2_control":
            config_dir = os.path.join(robot_pkg_path, "config", "ros2_control")
            default_config_file = "ros2_controllers.yaml"
        else:
            config_dir = os.path.join(robot_pkg_path, "config", config_type)
            default_config_file = f"{config_type}.yaml"

        config_path = None
        config_file = None
        type_yaml_found = False

        if effective_type and effective_type.strip() and not asymmetric:
            type_file = f"{effective_type.strip()}.yaml"
            type_path = os.path.join(config_dir, type_file)
            if os.path.isfile(type_path):
                config_path = type_path
                config_file = type_file
                type_yaml_found = True
            else:
                config_file = default_config_file
                config_path = os.path.join(config_dir, config_file)
        else:
            config_file = default_config_file
            config_path = os.path.join(config_dir, config_file)

        common_config_path = os.path.join(config_dir, "common.yaml")
        common_config = {}
        if config_type == "ros2_control" and os.path.exists(common_config_path):
            with open(common_config_path, "r") as file:
                common_config = yaml.safe_load(file) or {}

        with open(config_path, "r") as file:
            config = yaml.safe_load(file) or {}

        config = _deep_merge_dicts(common_config, config)

        variant_overlay_applied = False
        if variant_key:
            variant_config_path = os.path.join(config_dir, f"{variant_key}.yaml")
            if os.path.isfile(variant_config_path):
                with open(variant_config_path, "r") as file:
                    variant_config = yaml.safe_load(file) or {}
                config = _deep_merge_dicts(config, variant_config)
                variant_overlay_applied = True

        use_compose = asymmetric or (
            not yaml_only
            and not type_yaml_found
            and bool(effective_type and effective_type.strip())
        )
        if use_compose:
            _strip_eef_controllers_from_config(config)

        if use_compose:
            composed = compose_control_config(left, right, robot_name, base_config=config)
            if composed:
                config = _deep_merge_dicts(config, composed)
                compose_applied = True
                if asymmetric:
                    print(f"[INFO] Merged composed control config for {left} + {right}")
                else:
                    print(
                        f"[INFO] Merged symmetric EEF compose (template fallback) "
                        f"for {effective_type}"
                    )

        hardware_overlay_applied = False
        if hardware_key:
            hardware_config_path = os.path.join(config_dir, f"{hardware_key}.yaml")
            if os.path.isfile(hardware_config_path):
                with open(hardware_config_path, "r") as file:
                    hardware_config = yaml.safe_load(file) or {}
                config = _deep_merge_dicts(config, hardware_config)
                hardware_overlay_applied = True

        patch_applied = bool(patch)
        if patch_applied:
            config = _deep_merge_dicts(config, patch)

        meta = _build_robot_config_meta(
            compose_applied=compose_applied,
            type_yaml_found=type_yaml_found,
            patch_applied=patch_applied,
            variant_overlay_applied=variant_overlay_applied,
            hardware_overlay_applied=hardware_overlay_applied,
            config=config,
            config_path=config_path or "",
            yaml_only=yaml_only,
            resolved_type=effective_type,
        )

        result = (config, config_path, meta)
        if not yaml_only:
            _config_cache[cache_key] = result
        return result

    except FileNotFoundError:
        print(f"[WARN] {config_type} config file not found for robot '{robot_name}'")
        return None, None, EMPTY_ROBOT_CONFIG_META
    except yaml.YAMLError as e:
        print(f"[ERROR] Failed to parse YAML config for robot '{robot_name}': {e}")
        return None, None, EMPTY_ROBOT_CONFIG_META
    except Exception as e:
        print(f"[ERROR] Unexpected error reading config for robot '{robot_name}': {e}")
        return None, None, EMPTY_ROBOT_CONFIG_META


def extract_info_file_name_from_config(config, launch_mode=None, default="task"):
    """
    Read OCS2 task .info stem from merged ros2_control config.

    launch_mode: full_body → wbc; split_body / demo → arm; None → wbc then arm.
    """
    if not isinstance(config, dict):
        return default

    mode = (launch_mode or "").strip()
    if mode == "full_body":
        order = ("ocs2_wbc_controller", "ocs2_arm_controller")
    elif mode in ("split_body", "demo"):
        # Do not fall back to ocs2_wbc (e.g. fixed_base on humanoid); planning uses arm .info only.
        order = ("ocs2_arm_controller",)
    else:
        order = ("ocs2_wbc_controller", "ocs2_arm_controller")

    for controller_key in order:
        params = config.get(controller_key, {}).get("ros__parameters", {})
        if not isinstance(params, dict):
            continue
        name = str(params.get("info_file_name", "") or "").strip()
        if name:
            return name.removesuffix(".info")
    return default


def get_info_file_name(
    robot_name,
    robot_type="",
    config_type="ros2_control",
    control_left="",
    control_right="",
    control_patch=None,
):
    """Return info_file_name from merged ros2_control config, or 'task'."""
    config, _, _meta = load_robot_config(
        robot_name,
        config_type,
        robot_type,
        control_left=control_left,
        control_right=control_right,
        control_patch=control_patch,
    )
    return extract_info_file_name_from_config(config, launch_mode=None)


def get_gz_bridge_config_path(robot_name):
    """Resolve Gazebo bridge YAML path for a robot."""
    robot_pkg_path = get_robot_package_path(robot_name)
    
    if robot_pkg_path is not None:
        gz_bridge_config_path = os.path.join(robot_pkg_path, "config", "gazebo", "gz_bridge.yaml")
        
        if os.path.exists(gz_bridge_config_path):
            print(f"[INFO] Using robot-specific Gazebo bridge config: {gz_bridge_config_path}")
            return gz_bridge_config_path
    
    try:
        robot_common_launch_path = get_package_share_directory('robot_common_launch')
        default_gz_bridge_config_path = os.path.join(robot_common_launch_path, "config", "gazebo", "gz_bridge.yaml")
        
        if os.path.exists(default_gz_bridge_config_path):
            print(f"[INFO] Using default Gazebo bridge config for robot '{robot_name}': {default_gz_bridge_config_path}")
            return default_gz_bridge_config_path
        else:
            print(f"[WARN] Default Gazebo bridge config not found: {default_gz_bridge_config_path}")
            return None
    except Exception as e:
        print(f"[ERROR] Failed to get default Gazebo bridge config: {e}")
        return None


def _mappings_cache_key(robot_name, hardware, mappings):
    items = sorted((str(k), str(v)) for k, v in mappings.items())
    return f"{robot_name}_{hardware}_{items}"


def get_ros2_control_robot_description(
    robot_name,
    robot_type="",
    hardware="mock_components",
    mappings=None,
    launch_configurations=None,
    robot_profile=None,
):
    """
    Generate ros2_control robot_description from xacro with optional mappings dict
    or launch profile / prefixed arguments.
    """
    global _robot_description_cache

    if mappings is None:
        if launch_configurations is not None:
            profile_path = robot_profile or resolve_profile_path(launch_configurations)
            mappings = build_xacro_mappings(hardware, launch_configurations, profile_path or None)
        else:
            mappings = {"ros2_control_hardware_type": hardware}
            if robot_type and robot_type.strip():
                mappings["type"] = robot_type
            if hardware == "gz":
                mappings["gazebo"] = "true"
    # ros2_control: EEF stays actuated for adaptive_gripper_controller; OCS2 uses planning URDF only.
    mappings["eef_fixed_joints"] = "false"

    cache_key = _mappings_cache_key(robot_name, hardware, mappings)
    if cache_key in _robot_description_cache:
        return _robot_description_cache[cache_key]

    robot_pkg_path = get_robot_package_path(robot_name)
    if robot_pkg_path is None:
        return None

    try:
        robot_description_file_path = os.path.join(
            robot_pkg_path, "xacro", "ros2_control", "robot.xacro"
        )
        if not os.path.exists(robot_description_file_path):
            print(f"[WARN] ros2_control xacro file not found: {robot_description_file_path}")
            return None

        robot_description_config = xacro.process_file(
            robot_description_file_path,
            mappings=mappings,
        )
        robot_description = robot_description_config.toxml()
        _robot_description_cache[cache_key] = robot_description
        return robot_description

    except Exception as e:
        print(f"[ERROR] Failed to generate ros2_control robot_description for '{robot_name}': {e}")
        return None


def get_planning_urdf_cache_dir(robot_name):
    """Writable cache directory for xacro-generated planning URDF files.

    Defaults to /tmp so reboot clears stale xacro caches. Override with
    OCS2_PLANNING_URDF_DIR when a persistent cache is desired.
    """
    if override := os.environ.get("OCS2_PLANNING_URDF_DIR", "").strip():
        base = override
    else:
        base = "/tmp"
    cache_dir = os.path.join(base, "ocs2_ros2", robot_name, "planning_urdf")
    os.makedirs(cache_dir, exist_ok=True)
    return cache_dir


def write_planning_urdf_cache(robot_name, urdf_content, cache_key=""):
    """Write planning URDF XML to cache; returns absolute file path."""
    if not urdf_content:
        return ""
    suffix = cache_key if cache_key else "default"
    cache_path = os.path.join(get_planning_urdf_cache_dir(robot_name), f"{suffix}.urdf")
    with open(cache_path, "w", encoding="utf-8") as handle:
        handle.write(urdf_content)
    print(f"[INFO] Wrote planning URDF cache: {cache_path}")
    return os.path.abspath(cache_path)


PLANNING_SCOPE_ARMS = "arms"
PLANNING_SCOPE_FULL = "full"

_XACRO_SIDE_EEF_SUPPORT_CACHE: dict[str, bool] = {}
_XACRO_SIDE_EEF_ARG_PATTERN = re.compile(
    r'<xacro:arg\s+name=["\'](?P<name>left_type|right_type)["\']'
)


def _planning_xacro_supports_side_eef(robot_name: str) -> bool:
    """True when planning xacro declares per-side EEF args (left_type/right_type)."""
    if robot_name in _XACRO_SIDE_EEF_SUPPORT_CACHE:
        return _XACRO_SIDE_EEF_SUPPORT_CACHE[robot_name]

    robot_pkg_path = get_robot_package_path(robot_name)
    if robot_pkg_path is None:
        _XACRO_SIDE_EEF_SUPPORT_CACHE[robot_name] = False
        return False

    planning_xacro = os.path.join(robot_pkg_path, "xacro", "robot.xacro")
    if not os.path.isfile(planning_xacro):
        _XACRO_SIDE_EEF_SUPPORT_CACHE[robot_name] = False
        return False

    try:
        with open(planning_xacro, "r", encoding="utf-8") as xacro_file:
            declared = {
                match.group("name")
                for match in _XACRO_SIDE_EEF_ARG_PATTERN.finditer(xacro_file.read())
            }
    except OSError:
        _XACRO_SIDE_EEF_SUPPORT_CACHE[robot_name] = False
        return False

    supported = declared.issuperset({"left_type", "right_type"})
    _XACRO_SIDE_EEF_SUPPORT_CACHE[robot_name] = supported
    return supported


planning_xacro_supports_side_eef = _planning_xacro_supports_side_eef


def _resolve_planning_scope(planning_robot_name, launch_configurations, planning_scope=""):
    """Resolve ``arms`` / ``full`` planning scope; default ``full``."""
    configs = launch_configurations or {}
    scope = (planning_scope or configs.get("planning_scope", "")).strip().lower()
    if scope in (PLANNING_SCOPE_ARMS, PLANNING_SCOPE_FULL):
        return scope
    return PLANNING_SCOPE_FULL


def _resolve_planning_robot_name(planning_robot_name, planning_scope):
    return planning_robot_name


def _planning_xacro_mappings(
    hardware,
    launch_configurations,
    robot_profile=None,
    planning_scope=PLANNING_SCOPE_FULL,
    planning_robot_name="",
):
    """Xacro mappings for OCS2 planning URDF (kinematic tree without EEF/chassis actuation DOF)."""
    configs = launch_configurations or {}

    mappings = build_xacro_mappings(hardware, configs, robot_profile)
    mappings.pop("ros2_control_hardware_type", None)
    mappings.pop("gazebo", None)
    # Planning URDF: freeze chassis wheels/steer and EEF actuation in xacro (not via .info removeJoints).
    mappings["eef_fixed_joints"] = "true"
    mappings["chassis_joints_movable"] = "false"

    if planning_scope == PLANNING_SCOPE_ARMS:
        mappings.pop("chassis", None)
        # Default dual topology for arms-only scope; keep explicit launch/profile value.
        mappings.setdefault("topology", "dual")
        if _planning_xacro_supports_side_eef(planning_robot_name):
            left_type = mappings.get("left_type", "").strip()
            right_type = mappings.get("right_type", "").strip()
            if left_type and right_type:
                mappings.pop("type", None)
            elif not mappings.get("type", "").strip():
                mappings.pop("type", None)
        else:
            # xacro has no left_type/right_type: keep symmetric launch ``type``.
            mappings.pop("left_type", None)
            mappings.pop("right_type", None)
            if not mappings.get("type", "").strip():
                # Do not inject a synthetic type when xacro already declares a default.
                mappings.pop("type", None)

    return mappings


def _planning_urdf_cache_key(mappings, planning_scope=PLANNING_SCOPE_FULL):
    items = "|".join(f"{k}={v}" for k, v in sorted(mappings.items()))
    items += f"|schema=v13|scope={planning_scope}"
    return hashlib.sha256(items.encode("utf-8")).hexdigest()[:16]


def build_planning_urdf_launch_params(
    planning_robot_name,
    launch_configurations,
    hardware="mock_components",
    robot_profile=None,
    planning_scope="",
):
    """
    Generate planning URDF from xacro/robot.xacro and return controller params.

    planning_scope:
      - arms  : split-body OCS2 — dual-arm tree (injects topology:=dual; root arm_base)
      - full  : full-body WBC — whole robot (e.g. fiveages_w2 / cobot_magic_v1 xacro)

    Returns dict with planning_urdf_variant / planning_urdf_path, or empty dict
    when xacro planning URDF cannot be generated.
    """
    configs = launch_configurations or {}

    profile_path = robot_profile
    if not profile_path:
        profile_path = resolve_profile_path(configs) or None

    scope = _resolve_planning_scope(planning_robot_name, configs, planning_scope)
    effective_robot_name = _resolve_planning_robot_name(planning_robot_name, scope)
    if effective_robot_name != planning_robot_name:
        print(
            f"[INFO] planning_scope={scope}: using '{effective_robot_name}' "
            f"planning URDF (launch/config robot: {planning_robot_name})"
        )

    mappings = _planning_xacro_mappings(
        hardware, configs, profile_path, scope, effective_robot_name
    )

    robot_pkg_path = get_robot_package_path(effective_robot_name)
    if robot_pkg_path is None:
        return {}

    planning_xacro = os.path.join(robot_pkg_path, "xacro", "robot.xacro")
    if not os.path.isfile(planning_xacro):
        print(f"[ERROR] No planning xacro at {planning_xacro}; cannot generate planning URDF")
        return {}

    cache_key = _planning_urdf_cache_key(mappings, scope)
    cache_path = os.path.join(get_planning_urdf_cache_dir(effective_robot_name), f"{cache_key}.urdf")
    if os.path.isfile(cache_path):
        print(f"[INFO] Reusing cached planning URDF: {cache_path}")
        return {
            "planning_urdf_variant": "xacro",
            "planning_urdf_path": cache_path,
        }

    urdf_xml = get_planning_robot_description(
        effective_robot_name,
        launch_configurations=configs,
        robot_profile=profile_path,
        hardware=hardware,
        planning_scope=scope,
    )
    if not urdf_xml:
        print(f"[WARN] Failed to generate planning URDF from xacro for '{effective_robot_name}'")
        return {}

    written_path = write_planning_urdf_cache(effective_robot_name, urdf_xml, cache_key)
    if not written_path:
        return {}

    return {
        "planning_urdf_variant": "xacro",
        "planning_urdf_path": written_path,
    }


def resolve_planning_urdf_file_or_fail(
    robot_name,
    launch_configurations,
    hardware="mock_components",
    robot_profile=None,
    planning_scope="",
):
    """Return cached xacro planning URDF path, or None after logging an error."""
    profile_path = robot_profile
    if not profile_path:
        profile_path = resolve_profile_path(launch_configurations or {}) or None

    params = build_planning_urdf_launch_params(
        robot_name,
        launch_configurations,
        hardware,
        profile_path,
        planning_scope=planning_scope,
    )
    path = (params.get("planning_urdf_path") or "").strip()
    if params.get("planning_urdf_variant") == "xacro" and path and os.path.isfile(path):
        return path

    scope_label = planning_scope or "default"
    print(
        f"[ERROR] Failed to resolve xacro planning URDF for '{robot_name}' "
        f"(scope={scope_label}): variant={params.get('planning_urdf_variant')!r} path={path!r}"
    )
    return None


def get_planning_robot_description(
    robot_name,
    launch_configurations=None,
    robot_profile=None,
    hardware="mock_components",
    planning_scope="",
):
    """Generate kinematic planning URDF from xacro/robot.xacro (no ros2_control)."""
    profile_path = robot_profile
    if not profile_path and launch_configurations is not None:
        profile_path = resolve_profile_path(launch_configurations) or None

    scope = _resolve_planning_scope(robot_name, launch_configurations or {}, planning_scope)
    effective_robot_name = _resolve_planning_robot_name(robot_name, scope)
    mappings = _planning_xacro_mappings(
        hardware,
        launch_configurations or {},
        profile_path,
        scope,
        effective_robot_name,
    )

    robot_pkg_path = get_robot_package_path(effective_robot_name)
    if robot_pkg_path is None:
        return None

    planning_xacro = os.path.join(robot_pkg_path, "xacro", "robot.xacro")
    if not os.path.exists(planning_xacro):
        print(f"[WARN] Planning xacro not found: {planning_xacro}")
        return None

    try:
        return xacro.process_file(planning_xacro, mappings=mappings).toxml()
    except Exception as e:
        print(f"[ERROR] Failed to generate planning robot_description for '{robot_name}': {e}")
        return None


def get_gz_image_bridge_topics(robot_name):
    """Return optional Gazebo image-bridge topic list for a robot."""
    robot_pkg_path = get_robot_package_path(robot_name)
    
    if robot_pkg_path is None:
        return None
    
    gz_image_bridge_config_path = os.path.join(robot_pkg_path, "config", "gazebo", "gz_image_bridge.yaml")
    
    if os.path.exists(gz_image_bridge_config_path):
        try:
            with open(gz_image_bridge_config_path, 'r') as file:
                config = yaml.safe_load(file)
                
            if config and 'topics' in config:
                topics = config['topics']
                print(f"[INFO] Found Gazebo image bridge config for robot '{robot_name}' with {len(topics)} topics")
                return topics
            else:
                print(f"[WARN] Image bridge config exists but 'topics' key not found for robot '{robot_name}'")
                return None
        except Exception as e:
            print(f"[ERROR] Failed to read image bridge config for robot '{robot_name}': {e}")
            return None
    else:
        print(f"[INFO] No image bridge config found for robot '{robot_name}', skipping image bridge")
        return None


def parse_task_info(task_file_path):
    """Parse dual_arm_mode / frames from an OCS2 task.info."""
    dual_arm_mode = False
    control_base_frame = "world"
    marker_fixed_frame = None

    if not os.path.exists(task_file_path):
        print(f"[WARN] Task file not found: {task_file_path}")
        return dual_arm_mode, control_base_frame, marker_fixed_frame

    try:
        with open(task_file_path, 'r') as file:
            content = file.read()

        dual_arm_match = re.search(r'dualArmMode\s+true', content)
        if dual_arm_match:
            dual_arm_mode = True

        ee_frame1_match = re.search(r'eeFrame1\s+"([^"]+)"', content)
        if ee_frame1_match:
            dual_arm_mode = True

        base_frame_match = re.search(r'baseFrame\s+"([^"]+)"', content)
        if base_frame_match:
            control_base_frame = base_frame_match.group(1)

        # Types: 1=WheelBased, 4=OmniWheelBased — EE/targets in world.
        model_type_match = re.search(r'manipulatorModelType\s+(\d+)', content)
        if model_type_match and int(model_type_match.group(1)) in (1, 4):
            control_base_frame = "world"
            marker_fixed_frame = "world"

    except Exception as e:
        print(f"[ERROR] Failed to parse task file {task_file_path}: {e}")

    return dual_arm_mode, control_base_frame, marker_fixed_frame


def prepare_arms_target_manager_parameters(
    task_file_path,
    config_file_path=None,
    marker_fixed_frame=None,
    hand_controllers=None,
):
    """Build ArmsTargetManager node parameters."""
    if not task_file_path:
        print(f"[ERROR] No task_file provided")
        return []
    
    dual_arm_mode, control_base_frame, auto_marker_fixed_frame = parse_task_info(task_file_path)

    config_path = None
    default_config = None
    try:
        package_dir = get_package_share_directory('arms_target_manager')
        default_config = os.path.join(package_dir, 'config', 'default.yaml')
    except Exception as e:
        print(f"[WARN] Failed to get default config file: {e}")
    
    if config_file_path:
        if os.path.exists(config_file_path):
            config_path = config_file_path
        else:
            print(f"[WARN] Specified config file not found: {config_file_path}, falling back to default search")

    if not config_path:
        task_file_dir = os.path.dirname(task_file_path)
        task_dir_config = os.path.join(task_file_dir, 'target_manager.yaml')
        if os.path.exists(task_dir_config):
            config_path = task_dir_config

    if not config_path:
        if default_config and os.path.exists(default_config):
            config_path = default_config
        else:
            print(f"[WARN] Default config file not found: {default_config}, using default parameters")

    parameters = []
    if default_config and os.path.exists(default_config) and config_path != default_config:
        parameters.append(default_config)
    if config_path:
        parameters.append(config_path)
    
    override_params = {
        'dual_arm_mode': dual_arm_mode,
        'control_base_frame': control_base_frame
    }
    
    effective_marker_fixed_frame = marker_fixed_frame if marker_fixed_frame is not None else auto_marker_fixed_frame
    if effective_marker_fixed_frame is not None:
        override_params['marker_fixed_frame'] = effective_marker_fixed_frame
    
    if hand_controllers:
        override_params['hand_controllers'] = hand_controllers

    parameters.append(override_params)
    
    return parameters
