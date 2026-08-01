#!/usr/bin/env python3
"""Verify the frozen logging manifest and producer-callback boundary.

Public interface: CTest supplies the immutable manifest, logger descriptor
source, output-channel source, and current node source. The verifier compares
all stable reason/level pairs and scans the callback-only regions for logging,
formatting, I/O, or waiting. It reads source files only and creates no output.

Boundary: this guard does not prove ROS scheduling or sink success; worker and
logger tests own those runtime contracts. Current Phase 5 input subscriptions
and DDS event callbacks are intentionally absent until task 5.
"""

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path


FROZEN_MANIFEST_SHA256 = (
    "6f15d126ac302af670af581ffde1df7d71b20aa9fdbef7b6e40a6baa0a178827"
)
LEVELS = {
    "DEBUG": "Debug",
    "INFO": "Info",
    "WARN": "Warn",
    "ERROR": "Error",
    "FATAL": "Fatal",
}
FORBIDDEN_CALLBACK_TOKENS = (
    "RuntimeLogger",
    "RuntimeLogSink",
    "RCLCPP_",
    "std::format",
    "stringstream",
    ".write(",
    ".flush(",
    "sleep_for",
    "wait_for",
)


def require(condition, message):
    """Raise one concise contract failure."""
    if not condition:
        raise AssertionError(message)


def verify_manifest(manifest_path, logger_source_path):
    """Compare the immutable manifest hash and all descriptor pairs."""
    payload = manifest_path.read_bytes()
    require(
        hashlib.sha256(payload).hexdigest() == FROZEN_MANIFEST_SHA256,
        "logging manifest SHA changed",
    )
    manifest = json.loads(payload.decode("utf-8"))
    events = manifest.get("events", [])
    require(len(events) == 29, "logging manifest must contain exactly 29 events")

    source = logger_source_path.read_text(encoding="utf-8")
    matches = re.findall(
        r'\{RuntimeLogReason::k\w+,\s*"([^"]+)",\s*'
        r"RuntimeLogLevel::k(\w+)\}",
        source,
    )
    expected = [(event["reason"], LEVELS[event["level"]]) for event in events]
    require(matches == expected, "runtime descriptors differ from frozen manifest")


def reject_callback_side_effects(region, name):
    """Reject logging, formatting, I/O, and waiting in one callback region."""
    for token in FORBIDDEN_CALLBACK_TOKENS:
        require(token not in region, "{} contains forbidden {}".format(name, token))


def function_region(source, signature, next_signature):
    """Return one reviewed function region between stable definition markers."""
    start = source.index(signature)
    end = source.index(next_signature, start)
    return source[start:end]


def verify_callbacks(output_channel_path, node_path):
    """Verify core/message callbacks and absence of current DDS callbacks."""
    channel = output_channel_path.read_text(encoding="utf-8")
    marker = "// Registers core callbacks that capture only shared channel ownership."
    require(marker in channel, "missing reviewed core callback boundary")
    reject_callback_side_effects(channel[channel.index(marker):], "core callbacks")

    node = node_path.read_text(encoding="utf-8")
    require("registerOutputChannelCallbacks(*core_, output_channel_)" in node,
            "node must install the reviewed core callback boundary")
    subscriptions = function_region(
        node, "lidar_subscription_ =", "parameter_callback_ =")
    require(subscriptions.count("create_subscription") == 2,
            "production node must create exactly two message subscriptions")
    reject_callback_side_effects(subscriptions, "subscription callbacks")
    lidar = function_region(
        node,
        "void FastLioNode::handleLidarMessage",
        "void FastLioNode::handleImuMessage")
    imu = function_region(
        node,
        "void FastLioNode::handleImuMessage",
        "void FastLioNode::stop")
    reject_callback_side_effects(lidar, "LiDAR message callback")
    reject_callback_side_effects(imu, "IMU message callback")
    require("message_lost_callback" not in node, "DDS event callback must remain unwired")
    require("SubscriptionEventCallbacks" not in node,
            "DDS subscription event callback must remain absent")


def parse_arguments():
    """Parse read-only source paths supplied by CTest."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--logger-source", required=True, type=Path)
    parser.add_argument("--output-channel", required=True, type=Path)
    parser.add_argument("--node", required=True, type=Path)
    return parser.parse_args()


def main():
    """Run manifest equality and callback-boundary checks."""
    arguments = parse_arguments()
    try:
        verify_manifest(arguments.manifest, arguments.logger_source)
        verify_callbacks(arguments.output_channel, arguments.node)
    except (AssertionError, KeyError, OSError, TypeError, ValueError) as error:
        print("logging contract verification failed: {}".format(error), file=sys.stderr)
        return 1
    print("logging contract verification passed: 29 frozen events and callback guards")
    return 0


if __name__ == "__main__":
    sys.exit(main())
