#!/usr/bin/env python3
"""Verify Phase 5 ROS 2 config, launch, debug, and RViz resources.

Public interface: CTest supplies the repository, package source, and isolated
install prefix. The verifier loads the installed Python launch descriptions,
parses YAML/RViz values, verifies referenced RViz plugins, and confirms the
four canonical ROS 1 resources retain their frozen hashes.

Boundary: this test validates static resource composition and installation.
The separate installed-launch test owns process startup/shutdown behavior; no
Driver2 process, composable container, or application topic is created here.
"""

import argparse
import hashlib
import importlib.util
import json
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node


ROS1_HASHES = {
    "config/mid360.yaml":
        "edb0393a3c6ca64ce64eb615eb60bbcf58615129952eb7899197e475102814cd",
    "launch/mapping_mid360.launch":
        "4c5b3220683e6725b35daa29b35115233f1fc3447c36a6e9864a4bfc2e3a9de6",
    "launch/gdb_debug_example.launch":
        "c5efc6673be0af9c19774d60e82666cf76cef18cf7f120f1b85d7e65926a0ffb",
    "rviz_cfg/loam_livox.rviz":
        "cea6f0134e2b63feb5d619510823a827fd598f8b5542f42db58a4df952d89947",
}
RESOURCE_PATHS = (
    "config/mid360.yaml",
    "launch/mapping_mid360.launch.py",
    "launch/gdb_debug_example.launch.py",
    "rviz/loam_livox.rviz",
)


def require(condition, message):
    """Raise one concise resource-contract failure."""
    if not condition:
        raise AssertionError(message)


def sha256(path):
    """Return one lowercase file SHA-256."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_json(path):
    """Load one expected-contract JSON object."""
    with path.open(encoding="utf-8") as stream:
        return json.load(stream)


def verify_ros1_unchanged(repository):
    """Prove the four canonical ROS 1 resources remain byte-identical."""
    for relative, expected in ROS1_HASHES.items():
        require(sha256(repository / relative) == expected,
                "ROS 1 resource changed: {}".format(relative))


def verify_install(source, install_share):
    """Require every source resource and byte-identical installed copy."""
    for relative in RESOURCE_PATHS:
        source_path = source / relative
        install_path = install_share / relative
        require(source_path.is_file(), "missing source resource: {}".format(relative))
        require(install_path.is_file(),
                "missing installed resource: {}".format(relative))
        require(source_path.read_bytes() == install_path.read_bytes(),
                "installed resource differs: {}".format(relative))


def verify_config(config_path, expected_path):
    """Verify the exact 32 identity names and finite PCD interval."""
    expected = load_json(expected_path)["parameter_contract"]
    document = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    require(set(document) == {"laserMapping"}, "config node selector changed")
    parameters = document["laserMapping"]["ros__parameters"]
    names = [entry["name"] for entry in expected["parameters"]]
    require(list(parameters) == names, "config parameter order/names differ")
    require(len(parameters) == expected["count"] == 32,
            "config must contain 32 parameters")
    require(parameters["pcd_save/interval"] == 50,
            "ROS 2 PCD interval must be finite 50")


def import_launch(path, module_name):
    """Import one installed launch file and build its description."""
    specification = importlib.util.spec_from_file_location(module_name, path)
    require(specification and specification.loader,
            "launch import specification failed: {}".format(path))
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module.generate_launch_description()


def verify_launch(install_share):
    """Verify the minimal mapping/debug composition and forbidden absences."""
    mapping_path = install_share / "launch/mapping_mid360.launch.py"
    mapping = import_launch(mapping_path, "fast_lio_mapping_launch")
    declarations = [item for item in mapping.entities
                    if isinstance(item, DeclareLaunchArgument)]
    nodes = [item for item in mapping.entities if isinstance(item, Node)]
    require(len(declarations) == 2 and len(nodes) == 2,
            "mapping launch must contain two arguments and two nodes")
    source = mapping_path.read_text(encoding="utf-8")
    for token in ("fast_lio_ros2", "fastlio_mapping", "laserMapping",
                  "rviz2", "loam_livox.rviz", "mid360.yaml"):
        require(token in source, "mapping launch missing {}".format(token))
    for forbidden in ("ComposableNode", "component_container", "livox_ros_driver2"):
        require(forbidden not in source,
                "mapping launch contains forbidden {}".format(forbidden))

    debug_path = install_share / "launch/gdb_debug_example.launch.py"
    debug = import_launch(debug_path, "fast_lio_debug_launch")
    debug_declarations = [item for item in debug.entities
                          if isinstance(item, DeclareLaunchArgument)]
    includes = [item for item in debug.entities
                if isinstance(item, IncludeLaunchDescription)]
    require(len(debug_declarations) == 1 and len(includes) == 1,
            "debug launch must declare rviz and include mapping once")
    debug_source = debug_path.read_text(encoding="utf-8")
    require("gdb -ex run --args" in debug_source,
            "debug launch prefix differs")


def collect_displays(items):
    """Flatten nested RViz display groups without modifying the document."""
    flattened = []
    for item in items:
        flattened.append(item)
        nested = item.get("Displays") if isinstance(item, dict) else None
        if isinstance(nested, list):
            flattened.extend(collect_displays(nested))
    return flattened


def topic_value(display):
    """Return a ROS 2 RViz topic from scalar or QoS-map syntax."""
    topic = display.get("Topic")
    if isinstance(topic, dict):
        return topic.get("Value")
    return topic


def verify_rviz(rviz_path, expected_path):
    """Verify fixed frame, expected topic states, and installed plugin classes."""
    expected = load_json(expected_path)["resources"]
    document = yaml.safe_load(rviz_path.read_text(encoding="utf-8"))
    manager = document["Visualization Manager"]
    require(manager["Global Options"]["Fixed Frame"] ==
            expected["rviz_fixed_frame"], "RViz fixed frame differs")
    displays = collect_displays(manager["Displays"])
    actual = {(entry.get("Class"), topic_value(entry)): entry.get("Enabled")
              for entry in displays if topic_value(entry)}
    for entry in expected["rviz_topic_states"]:
        key = (entry["plugin"], entry["topic"])
        require(actual.get(key) is entry["enabled"],
                "RViz topic state differs: {}".format(key))

    plugin_share = Path(get_package_share_directory("rviz_default_plugins"))
    plugin_text = "\n".join(
        path.read_text(encoding="utf-8", errors="replace")
        for path in plugin_share.rglob("*.xml"))
    for plugin, _topic in actual:
        if plugin and plugin.startswith("rviz_default_plugins/"):
            require(plugin.split("/", 1)[1] in plugin_text,
                    "RViz plugin is not installed: {}".format(plugin))


def parse_arguments():
    """Parse repository, source-package, and isolated-install paths."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--repository", required=True, type=Path)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--install-prefix", required=True, type=Path)
    return parser.parse_args()


def main():
    """Run resource, install, launch, and RViz static checks."""
    arguments = parse_arguments()
    expected = arguments.repository / "test/data/ros2_adapter/ros2_interface_expected.json"
    install_share = arguments.install_prefix / "share/fast_lio_ros2"
    try:
        verify_ros1_unchanged(arguments.repository)
        verify_install(arguments.source, install_share)
        verify_config(arguments.source / "config/mid360.yaml", expected)
        verify_launch(install_share)
        verify_rviz(arguments.source / "rviz/loam_livox.rviz", expected)
    except (AssertionError, ImportError, KeyError, OSError, TypeError, ValueError) as error:
        print("ROS 2 resource verification failed: {}".format(error), file=sys.stderr)
        return 1
    print("ROS 2 resource verification passed: config, launch, GDB, RViz, install")
    return 0


if __name__ == "__main__":
    sys.exit(main())
