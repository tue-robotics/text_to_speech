#!/usr/bin/env python3
"""Play audio from service requests, one at a time and in order of arrival."""

from __future__ import annotations

import subprocess
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Empty
from text_to_speech_interfaces.srv import Play

SUPPORTED_AUDIO_TYPES = ("wav", "mp3", "oga")


class Player(Node):
    """Buffer audio requests and play them with sox."""

    def __init__(self) -> None:
        """Construct the node with its services and the timer that plays the buffer."""
        super().__init__("audio_player")

        # A blocking play request waits in its callback until the buffer is played, so the timer and the other
        # services must keep running in other threads.
        callback_group = ReentrantCallbackGroup()
        self.srv_play = self.create_service(Play, "~/play", self.play_srv, callback_group=callback_group)
        self.srv_clear_buffer = self.create_service(
            Empty, "~/clear_buffer", self.clear_buffer_srv, callback_group=callback_group
        )
        self.timer = self.create_timer(0.1, self.step, callback_group=callback_group)

        # buffer audio requests
        self.buffer: list[Play.Request] = []
        self._playing = threading.Lock()

    def play_srv(self, req: Play.Request, resp: Play.Response) -> Play.Response:
        """Add the request to the buffer and, if requested, wait until the buffer is played."""
        if req.audio_type not in SUPPORTED_AUDIO_TYPES:
            resp.error_msg = f"Audio format '{req.audio_type}' not supported"
            self.get_logger().error(resp.error_msg)
            return resp

        self.buffer.append(req)

        if req.blocking_call:
            while rclpy.ok() and self.buffer:
                self.step()
                time.sleep(0.01)

        return resp

    def play(self, req: Play.Request) -> None:
        """Play the audio of the request, blocking until it is played."""
        with tempfile.NamedTemporaryFile(suffix=f".{req.audio_type}") as f:
            f.write(bytes(req.audio_data))
            f.flush()
            filename = Path(f.name)
            err_code = subprocess.call(  # noqa: S603
                ["play", filename.as_posix(), "pitch", str(req.pitch)],  # noqa: S607
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )

        if err_code:
            self.get_logger().error(f"Could not play {filename}: return code: {err_code}")

    def step(self) -> None:
        """Play the first request of the buffer, unless the buffer is empty or audio is being played."""
        if not self.buffer or not self._playing.acquire(blocking=False):
            return

        try:
            # Play first request from the buffer
            self.play(self.buffer[0])

            # If the buffer was not emptied in the meantime, pop the first request
            if self.buffer:
                self.buffer.pop(0)
        finally:
            self._playing.release()

    def clear_buffer_srv(self, _req: Empty.Request, resp: Empty.Response) -> Empty.Response:
        """Drop the audio that is not played yet."""
        self.buffer = []
        return resp


def main() -> None:
    """Run the audio player."""
    rclpy.init()
    player = Player()
    try:
        rclpy.spin(player, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        player.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
