#!/usr/bin/env python3
"""Text to speech with Google TTS, for service calls and a topic.

A drop-in replacement for text_to_speech_node.py, with the same node name, topic and service. It falls back to Festival
when Google TTS fails, e.g. without internet, and plays the speech itself. Voice, character and emotion are ignored.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from text_to_speech_interfaces.srv import Speak

from text_to_speech.funcs import TTSError, festival_to_file, google_tts_to_file, play_file


def to_google_language(language: str) -> str:
    """Google TTS uses 'en' for the language 'us' of the other modules."""
    return "en" if language in ("", "us") else language


class GoogleTTS(Node):
    """Speak sentences with Google TTS."""

    def __init__(self) -> None:
        """Construct the node with its topic and service."""
        super().__init__("text_to_speech")
        self.language: str = self.declare_parameter("language", "us").value

        self.sub_speak = self.create_subscription(String, "~/input", self.speak_topic, 10)
        self.srv_speak = self.create_service(Speak, "~/speak", self.speak_srv)

        self.get_logger().warning("Google TTS does not take voice, character and emotion into account")

    def tts(self, text: str, language: str, *, slow: bool) -> None:
        """Speak the text, blocking until it is played. Raises TTSError when that fails."""
        if not text.strip():
            self.get_logger().warning(f"Skipping empty sentence: {text!r}")
            return

        self.get_logger().info(f"Performing TTS in language {language} for sentence: '{text}'")
        with tempfile.TemporaryDirectory(prefix="text_to_speech_") as tmp_dir:
            filename = Path(tmp_dir, "google.mp3")
            try:
                google_tts_to_file(text, filename, language=to_google_language(language), slow=slow)
            except TTSError as e:
                self.get_logger().error(f"{e}, falling back to Festival")
                filename = Path(tmp_dir, "festival.wav")
                festival_to_file(text, filename, logger=self.get_logger())

            play_file(filename)

    def speak_topic(self, sentence_msg: String) -> None:
        """Speak the sentence in the language of the parameter."""
        try:
            self.tts(sentence_msg.data, self.language, slow=False)
        except TTSError as e:
            self.get_logger().error(str(e))

    def speak_srv(self, req: Speak.Request, resp: Speak.Response) -> Speak.Response:
        """Speak the sentence of the request. The call always blocks until the speech is played."""
        try:
            self.tts(req.sentence, req.language, slow=req.slow)
        except TTSError as e:
            self.get_logger().error(str(e))
            resp.error_msg = str(e)
        return resp


def main() -> None:
    """Run the Google TTS node."""
    rclpy.init()
    tts = GoogleTTS()
    try:
        rclpy.spin(tts)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        tts.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
