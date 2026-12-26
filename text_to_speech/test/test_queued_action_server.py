from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Any

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from text_to_speech_interfaces.action import Play

from text_to_speech.queued_action_server import QueuedActionServer

if TYPE_CHECKING:
    from collections.abc import Iterator

    from rclpy.action.server import ServerGoalHandle
    from rclpy.node import Node

TIMEOUT = 5.0


class RecordingServer(QueuedActionServer):
    """Executes a goal until it is released or canceled, and records what happens."""

    def __init__(self, node: Node) -> None:
        """Create the server for the Play action, with feedback every 50 ms."""
        super().__init__(node, Play, "play", feedback_period=0.05)
        self.lock = threading.Lock()
        self.executing = 0
        self.max_executing = 0
        self.started: list[str] = []
        self.canceled: list[str] = []
        self.release = threading.Event()
        self.interrupt = threading.Event()

    def execute_cb(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401
        name = goal_handle.request.audio_type
        with self.lock:
            self.started.append(name)
            self.executing += 1
            self.max_executing = max(self.max_executing, self.executing)
        try:
            if name == "raise":
                msg = "execute_cb failed"
                raise RuntimeError(msg)
            while not (self.release.is_set() or self.interrupt.is_set()):
                time.sleep(0.01)
            self.interrupt.clear()
            return Play.Result()
        finally:
            with self.lock:
                self.executing -= 1

    def cancel_cb(self, goal_handle: ServerGoalHandle) -> None:
        self.canceled.append(goal_handle.request.audio_type)
        self.interrupt.set()

    def generate_feedback(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401, ARG002
        return Play.Feedback()


@pytest.fixture
def setup() -> Iterator[tuple[RecordingServer, ActionClient]]:
    """Spin a recording server and a client in a MultiThreadedExecutor."""
    rclpy.init()
    server_node = rclpy.create_node("queued_action_server")
    client_node = rclpy.create_node("queued_action_client")
    server = RecordingServer(server_node)
    client = ActionClient(client_node, Play, "play")
    executor = MultiThreadedExecutor()
    executor.add_node(server_node)
    executor.add_node(client_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert client.wait_for_server(timeout_sec=TIMEOUT)
    try:
        yield server, client
    finally:
        server.release.set()
        executor.shutdown()
        server.destroy()
        client.destroy()
        server_node.destroy_node()
        client_node.destroy_node()
        rclpy.try_shutdown()
        thread.join(timeout=TIMEOUT)


def wait_for(condition: Any) -> None:  # noqa: ANN401
    """Wait until the condition is true, or fail after the timeout."""
    end = time.monotonic() + TIMEOUT
    while not condition():
        assert time.monotonic() < end, "Timed out"
        time.sleep(0.01)


def send(client: ActionClient, name: str, feedback: list[Any] | None = None) -> Any:  # noqa: ANN401
    """Send a goal named by its audio_type and return its accepted goal handle."""
    future = client.send_goal_async(
        Play.Goal(audio_type=name), feedback_callback=feedback.append if feedback is not None else None
    )
    wait_for(future.done)
    goal_handle = future.result()
    assert goal_handle is not None
    assert goal_handle.accepted
    return goal_handle


def result_status(goal_handle: Any) -> int:  # noqa: ANN401
    """Wait for the result of the goal and return its status."""
    future = goal_handle.get_result_async()
    wait_for(future.done)
    return int(future.result().status)


def test_goals_one_at_a_time_in_order(setup: tuple[RecordingServer, ActionClient]) -> None:
    """Goals wait in the queue and are executed one at a time, in order of arrival."""
    server, client = setup
    goals = [send(client, name) for name in ("a", "b", "c")]
    wait_for(lambda: server.started == ["a"])
    wait_for(lambda: [g.request.audio_type for g in server.queued_goals] == ["b", "c"])

    server.release.set()
    assert [result_status(g) for g in goals] == [GoalStatus.STATUS_SUCCEEDED] * 3
    assert server.started == ["a", "b", "c"]
    assert server.max_executing == 1
    assert server.active_goal is None


def test_cancel_queued_goal(setup: tuple[RecordingServer, ActionClient]) -> None:
    """A goal canceled in the queue is never executed, and cancel_cb is not called for it."""
    server, client = setup
    a, b, c = (send(client, name) for name in ("a", "b", "c"))
    wait_for(lambda: server.started == ["a"])
    wait_for(lambda: len(server.queued_goals) == 2)

    cancel = b.cancel_goal_async()
    wait_for(cancel.done)
    # Canceled right away, while "a" is still executing
    assert result_status(b) == GoalStatus.STATUS_CANCELED
    assert [g.request.audio_type for g in server.queued_goals] == ["c"]
    server.release.set()

    assert result_status(a) == GoalStatus.STATUS_SUCCEEDED
    assert result_status(c) == GoalStatus.STATUS_SUCCEEDED
    assert server.started == ["a", "c"]
    assert server.canceled == []


def test_cancel_executing_goal(setup: tuple[RecordingServer, ActionClient]) -> None:
    """Canceling the executing goal calls cancel_cb, cancels the goal and starts the next one."""
    server, client = setup
    a, b = (send(client, name) for name in ("a", "b"))
    wait_for(lambda: server.started == ["a"])

    cancel = a.cancel_goal_async()
    wait_for(cancel.done)

    assert result_status(a) == GoalStatus.STATUS_CANCELED
    assert server.canceled == ["a"]
    wait_for(lambda: server.started == ["a", "b"])
    server.release.set()
    assert result_status(b) == GoalStatus.STATUS_SUCCEEDED


def test_exception_aborts_and_next_goal_runs(setup: tuple[RecordingServer, ActionClient]) -> None:
    """An exception in execute_cb aborts the goal, and the next goal still runs."""
    server, client = setup
    server.release.set()
    failing, b = (send(client, name) for name in ("raise", "b"))

    assert result_status(failing) == GoalStatus.STATUS_ABORTED
    assert result_status(b) == GoalStatus.STATUS_SUCCEEDED
    assert server.started == ["raise", "b"]


def test_feedback_of_executing_goal(setup: tuple[RecordingServer, ActionClient]) -> None:
    """generate_feedback is published for the executing goal."""
    server, client = setup
    feedback: list[Any] = []
    goal = send(client, "a", feedback)
    wait_for(lambda: len(feedback) > 3)
    server.release.set()
    assert result_status(goal) == GoalStatus.STATUS_SUCCEEDED
