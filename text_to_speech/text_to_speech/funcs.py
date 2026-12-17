"""Generate speech with Festival, the Philips TTS or Google TTS, and play audio files."""

from __future__ import annotations

import shlex
import subprocess
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pathlib import Path

    from rclpy.impl.rcutils_logger import RcutilsLogger


class TTSError(RuntimeError):
    """Speech could not be generated or played."""


def play_file(filename: Path) -> None:
    """Play an audio file with sox, blocking until it is played."""
    try:
        err_code = subprocess.call(  # noqa: S603
            ["play", filename.as_posix()],  # noqa: S607
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except OSError as e:
        msg = f"Could not play {filename}: {e}"
        raise TTSError(msg) from e
    if err_code:
        msg = f"Could not play {filename}: return code: {err_code}"
        raise TTSError(msg)


def festival_to_file(text: str, filename: Path, *, logger: RcutilsLogger) -> None:
    """Write the speech of the text to a wav file with Festival."""
    command = ["text2wave", "-o", filename.as_posix()]
    logger.info(f"{shlex.join(command)} < {text!r}")

    try:
        result = subprocess.run(command, input=f"{text}\n", capture_output=True, text=True, check=False)  # noqa: S603
    except OSError as e:
        msg = f"Could not run TTS Festival: {e}"
        raise TTSError(msg) from e

    if result.stdout:
        logger.warning(result.stdout)
    if result.returncode != 0:
        msg = f"Return code TTS Festival != 0: {result.stderr}"
        raise TTSError(msg)
    if result.stderr:
        logger.error(f"TTS Festival: {result.stderr}")


def philips_tts_to_file(  # noqa: PLR0913
    text: str,
    filename: Path,
    *,
    executable: str,
    key: str,
    character: str,
    language: str,
    voice: str,
    emotion: str,
    logger: RcutilsLogger,
) -> None:
    """Write the speech of the text to a wav file with the Philips TTS.

    Args:
        text: The sentence to speak
        filename: The wav file to write, its directory also gets the input file of the TTS, speech_text.txt
        executable: The TTS executable, which may include a launcher, e.g. 'wine ptts.exe'
        key: The license key of the TTS
        character: Character of the voice
        language: Language of the voice
        voice: Name of the voice
        emotion: Emotion of the voice
        logger: Logger of the calling node
    """
    tts_input = f"¬<{character}>\n"  # Add character
    tts_input += f"¬<speaker={language}_{voice}>\n"  # Add language + voice
    tts_input += f"¬<{emotion}>{text}"

    text_file = filename.parent / "speech_text.txt"
    command = [*shlex.split(executable), "-i", text_file.as_posix(), "-k", key, "-o", filename.as_posix()]
    try:
        text_file.write_text(tts_input, encoding="utf-8")
        logger.info(f"File created: {text_file}")
        logger.info(f"Executing cmd: {shlex.join([*command[:-3], '<key>', *command[-2:]])}")  # without the key
        result = subprocess.run(command, capture_output=True, text=True, check=False)  # noqa: S603
    except OSError as e:
        msg = f"Could not run TTS Philips: {e}"
        raise TTSError(msg) from e

    if result.returncode != 0:
        msg = f"Return code TTS Philips != 0: {result.stderr}"
        raise TTSError(msg)
    if not filename.is_file():
        msg = f"Cannot create wav file for: {text!r}"
        raise TTSError(msg)
    logger.info(f".wav file created: {filename}")


def google_tts_to_file(text: str, filename: Path, *, language: str, slow: bool) -> None:
    """Write the speech of the text to an mp3 file with Google TTS, which needs an internet connection."""
    try:
        from gtts import gTTS, gTTSError  # noqa: PLC0415, only needed for Google TTS
    except ImportError as e:
        msg = f"Google TTS is not installed: {e}"
        raise TTSError(msg) from e

    try:
        gTTS(text, lang=language, slow=slow).save(filename.as_posix())
    except AssertionError as e:
        msg = f"Google TTS preprocessing of {text!r} resulted in an empty string"
        raise TTSError(msg) from e
    except (ValueError, RuntimeError, OSError, gTTSError) as e:
        msg = f"Google TTS couldn't generate audio file '{filename}', because: {e}"
        raise TTSError(msg) from e
