#!/usr/bin/env python3
"""Text to speech for service calls and a topic, with festival or the Philips TTS.

The speech is played by the audio player, see player.py.
"""

from __future__ import annotations

import re
import sys
import tempfile
from pathlib import Path

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from text_to_speech_interfaces.srv import Play, Speak

from text_to_speech.funcs import TTSError, festival_to_file, philips_tts_to_file

OKBLUE = "\033[94m"
ENDC = "\033[0m"

AUDIO_SAMPLE_TYPES = ("wav", "mp3", "oga")


class TTS(Node):
    """Turn sentences into speech and send it to the audio player."""

    def __init__(self) -> None:
        """Construct the node from its parameters."""
        super().__init__("text_to_speech")

        # the active module (philips or festival)
        self.tts_module: str = (
            self.declare_parameter("tts_module", Parameter.Type.STRING).get_parameter_value().string_value
        )
        self.character: str = self.declare_parameter("character", "Default").value
        self.language: str = self.declare_parameter("language", "us").value
        self.voice: str = self.declare_parameter("voice", "kyle").value
        self.emotion: str = self.declare_parameter("emotion", "Neutral").value
        self.samples_path: str = self.declare_parameter("samples_path", "~/MEGA/media/audio/soundboard").value

        # philips specific parameters
        self.executable: str = self.declare_parameter("philips_executable", "").value
        key: str = self.declare_parameter("key", "").value
        key_file: str = self.declare_parameter("key_file", "").value
        if not key and key_file:
            key = Path(key_file).read_text()
        # remove new lines from the key
        self.key = key.strip()

        # Speaking waits for the audio player, so its response must be handled in another thread
        callback_group = ReentrantCallbackGroup()

        # topics
        self.sub_speak = self.create_subscription(
            String, "~/input", self.speak_topic, 10, callback_group=callback_group
        )
        self.pub_speak = self.create_publisher(String, "~/output", 10)

        # services
        self.srv_speak = self.create_service(Speak, "~/speak", self.speak_srv, callback_group=callback_group)

        # clients
        self.client_play = self.create_client(Play, "play", callback_group=MutuallyExclusiveCallbackGroup())

    def valid(self) -> bool:
        """Check that the parameters of the active module are set."""
        if not self.tts_module:
            self.get_logger().error("text_to_speech: missing parameter 'tts_module', 'festival' or 'philips'.")
            return False
        if self.tts_module != "philips":
            return True

        valid = True
        if not self.executable:
            self.get_logger().error(
                "text_to_speech_philips: missing parameter 'philips_executable'. "
                "Please provide the location of the executable as ROS parameter."
            )
            valid = False
        if not self.key:
            self.get_logger().error(
                "text_to_speech_philips: missing parameter 'key' or 'key_file'. "
                "Please provide the Philips key as ROS parameter."
            )
            valid = False
        return valid

    def do_tts(self, req: Speak.Request) -> str:
        """Speak the sentence of the request and return the error message, empty on success."""
        if not req.sentence.strip():
            self.get_logger().warning(f"Skipping empty sentence: {req.sentence!r}")
            return ""
        self.pub_speak.publish(String(data=req.sentence))

        self.get_logger().info(f'TTS: "{OKBLUE}{req.sentence}{ENDC}"')
        self.get_logger().info(
            f"TTS: '{req.sentence}' (module: '{self.tts_module}', character: '{req.character}', "
            f"language: '{req.language}', voice: '{req.voice}', emotion: '{req.emotion}')"
        )

        # Check if an audio file for this sentence already exists
        for extension in AUDIO_SAMPLE_TYPES:
            potential_filename = Path(self.samples_path).expanduser() / f"{req.sentence.lower()}.{extension}"
            self.get_logger().debug(f"Checking for file on path: {potential_filename}")
            if potential_filename.is_file():
                self.get_logger().debug("Found file!")
                return self.play(potential_filename, extension, blocking_call=req.blocking_call)

        # No audio sample existed, continuing with TTS
        if self.tts_module == "philips":
            return self.do_tts_philips(req)
        return self.do_tts_festival(req)

    def do_tts_philips(self, req: Speak.Request) -> str:
        """Speak the sentence of the request with the Philips TTS."""
        save_name = re.sub(r"(\W+| )", "", req.sentence) or "empty"
        with tempfile.TemporaryDirectory(prefix="text_to_speech_") as tmp_dir:
            filename = Path(tmp_dir, f"{save_name}.wav")
            try:
                philips_tts_to_file(
                    req.sentence,
                    filename,
                    executable=self.executable,
                    key=self.key,
                    character=req.character,
                    language=req.language,
                    voice=req.voice,
                    emotion=req.emotion,
                    logger=self.get_logger(),
                )
            except TTSError as e:
                self.get_logger().error(str(e))
                return str(e)

            return self.play(filename, "wav", blocking_call=req.blocking_call)

    def do_tts_festival(self, req: Speak.Request) -> str:
        """Speak the sentence of the request with festival."""
        with tempfile.TemporaryDirectory(prefix="text_to_speech_") as tmp_dir:
            filename = Path(tmp_dir, "festival.wav")
            try:
                festival_to_file(req.sentence, filename, logger=self.get_logger())
            except TTSError as e:
                self.get_logger().error(str(e))
                return str(e)

            return self.play(filename, "wav", blocking_call=req.blocking_call)

    def play(self, filename: Path, audio_type: str, *, blocking_call: bool) -> str:
        """Send the audio file to the audio player and return the error message, empty on success."""
        play_req = Play.Request()
        play_req.audio_data = filename.read_bytes()
        play_req.audio_type = audio_type
        play_req.blocking_call = blocking_call
        play_req.pitch = 0

        if not self.client_play.wait_for_service(timeout_sec=5.0):
            msg = f"Could not play sound: service '{self.client_play.service_name}' is not available"
            self.get_logger().error(msg)
            return msg

        resp = self.client_play.call(play_req)
        if resp is None:
            msg = "Could not play sound: no response from the audio player"
            self.get_logger().error(msg)
            return msg
        if resp.error_msg:
            msg = f"Could not play sound: {resp.error_msg}"
            self.get_logger().error(msg)
            return msg

        return ""

    def speak_topic(self, sentence_msg: String) -> None:
        """Speak the sentence with the voice of the parameters."""
        req = Speak.Request()
        req.sentence = sentence_msg.data
        req.character = self.character
        req.language = self.language
        req.voice = self.voice
        req.emotion = self.emotion
        req.blocking_call = False
        self.get_logger().debug(f"Topic:\n{req}")

        self.do_tts(req)

    def speak_srv(self, req: Speak.Request, resp: Speak.Response) -> Speak.Response:
        """Speak the sentence of the request."""
        self.get_logger().debug(f"Service:\n{req}")
        resp.error_msg = self.do_tts(req)
        return resp


def main() -> int:
    """Run the text to speech node."""
    rclpy.init()
    tts = TTS()
    try:
        if not tts.valid():
            return 1
        rclpy.spin(tts, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        tts.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
