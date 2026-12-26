"""Action server that executes its goals one at a time, in order of arrival."""

from __future__ import annotations

import threading
import time
from abc import ABC, abstractmethod
from collections import deque
from typing import TYPE_CHECKING, Any

from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup

if TYPE_CHECKING:
    from rclpy.action.server import ServerGoalHandle
    from rclpy.node import Node


class QueuedActionServer(ABC):
    """Action server that queues its goals and executes them one at a time, in order of arrival.

    A subclass implements execute_cb, and optionally cancel_cb and generate_feedback. A goal that is canceled while it
    waits in the queue is never executed, and is canceled right away. Run the node in a MultiThreadedExecutor, so a
    cancel request is handled while a goal is executed.
    """

    def __init__(self, node: Node, action_type: Any, action_name: str, *, feedback_period: float = 0.2) -> None:  # noqa: ANN401
        """Create the action server.

        Args:
            node: The node of the action server
            action_type: The action type, e.g. text_to_speech_interfaces.action.Speak
            action_name: The name of the action
            feedback_period: Period [s] of generate_feedback for the executing goal, zero to disable it
        """
        self._node = node
        self._action_type = action_type
        self._lock = threading.Lock()
        self._queue: deque[ServerGoalHandle] = deque()
        self._active: ServerGoalHandle | None = None
        # The goal of which execute_cb runs, which cancel_cb may interrupt
        self._executing: ServerGoalHandle | None = None

        callback_group = ReentrantCallbackGroup()
        self._server = ActionServer(
            node,
            action_type,
            action_name,
            self._execute,
            handle_accepted_callback=self._handle_accepted,
            cancel_callback=self._cancel,
            callback_group=callback_group,
        )
        self._feedback_timer = (
            node.create_timer(feedback_period, self._publish_feedback, callback_group=callback_group)
            if feedback_period > 0
            else None
        )

    def destroy(self) -> None:
        """Destroy the action server and its feedback timer."""
        if self._feedback_timer is not None:
            self._node.destroy_timer(self._feedback_timer)
        self._server.destroy()

    @property
    def active_goal(self) -> ServerGoalHandle | None:
        """The goal that is executed, if any."""
        with self._lock:
            return self._active

    @property
    def queued_goals(self) -> list[ServerGoalHandle]:
        """The goals waiting to be executed, in order of execution."""
        with self._lock:
            return list(self._queue)

    def _handle_accepted(self, goal_handle: ServerGoalHandle) -> None:
        with self._lock:
            if self._active is not None:
                self._queue.append(goal_handle)
                return
            self._active = goal_handle
        goal_handle.execute()

    def _start_next(self) -> None:
        with self._lock:
            self._active = self._queue.popleft() if self._queue else None
            goal_handle = self._active
        if goal_handle is not None:
            goal_handle.execute()

    def _cancel(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        with self._lock:
            executing = goal_handle is self._executing
            queued = any(g is goal_handle for g in self._queue)
            if queued:
                self._queue.remove(goal_handle)
        if queued:
            # Finish it now, instead of when it would have been executed
            goal_handle.execute(self._finish_canceled)
        elif executing:
            self.cancel_cb(goal_handle)
        return CancelResponse.ACCEPT

    def _finish_canceled(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401
        # The action server marks the goal as canceling right after _cancel returns
        end = time.monotonic() + 1.0
        while not goal_handle.is_cancel_requested and time.monotonic() < end:
            time.sleep(0.001)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        return self._action_type.Result()

    def _execute(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401
        try:
            return self._run(goal_handle)
        finally:
            self._start_next()

    def _run(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401
        """Run execute_cb for the goal, unless it is canceled already, and set its terminal state."""
        with self._lock:
            canceled = goal_handle.is_cancel_requested
            if not canceled:
                self._executing = goal_handle
        if canceled:
            # Canceled after it was taken from the queue, before it was executed
            goal_handle.canceled()
            return self._action_type.Result()

        try:
            result = self.execute_cb(goal_handle)
        finally:
            with self._lock:
                self._executing = None
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif goal_handle.is_active:
            goal_handle.succeed()
        return result

    def _publish_feedback(self) -> None:
        goal_handle = self.active_goal
        if goal_handle is None or not goal_handle.is_active:
            return
        feedback = self.generate_feedback(goal_handle)
        if feedback is not None:
            goal_handle.publish_feedback(feedback)

    @abstractmethod
    def execute_cb(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401
        """Execute the goal and return its result, blocking until it is done.

        Return early when goal_handle.is_cancel_requested becomes true; the goal is then set to canceled. The goal
        succeeds otherwise, unless this sets another terminal state. An exception aborts the goal.
        """

    def cancel_cb(self, goal_handle: ServerGoalHandle) -> None:  # noqa: B027, an optional hook
        """Interrupt the executing goal, e.g. stop playing.

        Called when the goal gets a cancel request while its execute_cb runs.
        """

    def generate_feedback(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401, ARG002
        """Return the feedback of the executing goal, or None to publish none. Called every feedback_period."""
        return None
