import time

import rclpy.action
import rclpy.callback_groups
import robomaster.robot
import robomaster_msgs.action

from .. import s1_audio_clip

from typing import Any
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from ..client import RoboMasterROS

from .. import Module


class S1Speaker(Module):
    """Speaker for the constrained S1 backends (LAB / SOLO).

    The stock Speaker module uploads WAV files over FTP, which only the
    official EP SDK provides. A non-rooted S1 instead accepts host audio as
    an app-compatible Opus clip on the base connection — see s1_audio_clip.
    Exposes the same ``play`` action as the stock module, but only the
    ``file`` goal field is supported: preset sound ids and repeat counts
    have no clip equivalent on this transport.

    Clip transfers only succeed on a SOLO-ritual connection; the LAB session
    cannot upload new clips at all (hardware-verified 2026-08-13; a failed
    transfer silently replays the previously cached clip, which masqueraded
    as success). On the lab backend this module therefore never transfers:
    ``play`` replays the clip preloaded into the robot beforehand (e.g. via
    a separate SOLO session) and says so in the log. The ``file`` field is
    ignored there.
    """

    def __init__(self, robot: robomaster.robot.Robot, node: 'RoboMasterROS') -> None:
        # The LAB facade exposes the base connection as robot.base; the SOLO
        # robot *is* the base connection.
        self.base = getattr(robot, 'base', robot)
        self.node = node
        self.logger = node.get_logger()
        self._transfer_supported = getattr(node, 'sdk_backend', '') != 'lab'
        self._cached_clip_seconds: float = node.declare_parameter(
            'speaker.preloaded_seconds', 5.0).value
        if not self._transfer_supported:
            self.logger.info(
                'Speaker in replay-only mode: the lab backend cannot upload '
                'clips; play will replay the preloaded clip')
        volume: int = node.declare_parameter('speaker.volume', 30).value
        try:
            self.base.settings.set_volume(volume)
        except Exception as e:  # noqa: B902
            self.logger.warning(f'Could not set speaker volume: {e}')
        self._playing = False
        cbg = rclpy.callback_groups.MutuallyExclusiveCallbackGroup()
        self._sound_action_server = rclpy.action.ActionServer(
            node, robomaster_msgs.action.PlaySound, 'play', self.execute_play_sound,
            goal_callback=self.new_speaker_goal_callback,
            cancel_callback=self.cancel_callback, callback_group=cbg)

    def stop(self) -> None:
        self._sound_action_server.destroy()

    def abort(self) -> None:
        # Playback runs on the robot and the clip protocol has no stop
        # command; the clip simply finishes on its own.
        pass

    def execute_play_sound(self, goal_handle: Any
                           ) -> robomaster_msgs.action.PlaySound.Result:
        request = goal_handle.request
        if self._transfer_supported and not request.file:
            self.logger.warning(
                'Cannot play sound: only file playback is supported on S1')
            goal_handle.abort()
            return robomaster_msgs.action.PlaySound.Result()
        self._playing = True
        try:
            if self._transfer_supported:
                seconds = s1_audio_clip.send_clip(self.base, request.file)
                self.logger.info(
                    f'Playing {request.file} ({seconds:.1f} s) as a single clip')
            else:
                seconds = self._cached_clip_seconds
                s1_audio_clip.play_cached_clip(self.base)
                self.logger.info(
                    'Replaying the preloaded clip (lab backend cannot '
                    f'upload; requested file ignored: {request.file!r})')
            feedback_msg = robomaster_msgs.action.PlaySound.Feedback()
            start = time.monotonic()
            while True:
                elapsed = time.monotonic() - start
                if elapsed >= seconds:
                    break
                feedback_msg.progress = elapsed / seconds
                goal_handle.publish_feedback(feedback_msg)
                time.sleep(min(0.2, seconds - elapsed))
            goal_handle.succeed()
        except (OSError, ValueError, RuntimeError) as e:
            self.logger.warning(f'Cannot play sound: {e}')
            goal_handle.abort()
        finally:
            self._playing = False
        return robomaster_msgs.action.PlaySound.Result()

    def new_speaker_goal_callback(self, goal_request: robomaster_msgs.action.PlaySound.Goal
                                  ) -> rclpy.action.server.GoalResponse:
        if self._playing:
            return rclpy.action.server.GoalResponse.REJECT
        return rclpy.action.server.GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle: Any) -> rclpy.action.CancelResponse:
        # There is no way to stop a clip once PLAY is issued.
        return rclpy.action.CancelResponse.REJECT
