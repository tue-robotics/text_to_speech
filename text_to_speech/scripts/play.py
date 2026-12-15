#!/usr/bin/env python3
"""Play a wav file with the audio player: play.py FILENAME SERVICE_NAME."""

from __future__ import annotations

import sys
from pathlib import Path

import rclpy
from rclpy.utilities import remove_ros_args
from text_to_speech_interfaces.srv import Play


def main() -> int:
    """Send the file to the play service."""
    args = remove_ros_args(sys.argv)
    if len(args) != 3:  # noqa: PLR2004
        print("Usage: play.py FILENAME SERVICE_NAME")  # noqa: T201
        return 1

    filename = Path(args[1])
    service_name = args[2]

    rclpy.init()
    node = rclpy.create_node("play_audio")
    try:
        client = node.create_client(Play, service_name)
        client.wait_for_service()

        req = Play.Request()
        req.audio_type = "wav"
        req.audio_data = filename.read_bytes()
        req.blocking_call = False

        req.pitch = 0

        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(future.result())  # noqa: T201
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
