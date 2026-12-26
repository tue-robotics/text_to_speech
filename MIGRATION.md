# Migrating

## From the first ROS 2 version

The first ROS 2 version is https://github.com/tue-robotics/text_to_speech/pull/27. What its users have to change:

| Who | Change |
|---|---|
| Code that sets `Play.pitch` | Remove it. The field is gone: setting it raises `AttributeError` in Python and doesn't compile in C++. |
| Code that calls `Speak` | Nothing. The new field `slow` defaults to `false`, which is the old behaviour. |
| Other servers of `Speak`, e.g. hero_bridge's `speech.py` | Nothing. Ignore `slow` unless the server uses Google TTS. |
| Everything that uses `Speak` or `Play` | Rebuild against the new `text_to_speech_interfaces`. Both services changed, so nodes built against the old and the new definitions can't be mixed. |
| Launch files | Nothing. The executables, node names, parameters, topics and services are the same. |

### Changes in behaviour

No action is needed for these.

- A missing `text2wave` or Philips executable: `Speak` answers with `error_msg`, e.g. `Could not run TTS Festival:
  [Errno 2] No such file or directory: 'text2wave'`. Before, the exception got lost in the executor and the call never
  got a response, so a caller without a timeout waited forever.
- A missing or failing `play` in `player.py`: the error is logged and the next request is played. Before, the request
  stayed first in the buffer and was retried every 0.1 s, so nothing was played anymore, and a blocking `Play` call
  never got a response.
- Philips TTS: the key is no longer written to the log. When no wav file is created, `error_msg` is `Cannot create wav
  file for: '<sentence>'` instead of the whole request.
- `player.py` calls sox without `pitch 0`, which didn't change the sound.
- `text_to_speech` depends on `python3-gtts` and `libsox-fmt-mp3` (mp3 playback), for Google TTS.

### New

- `google_tts.py`: a TTS node with Google TTS, which needs an internet connection, and a fallback to Festival. It has
  the same node name, `~/input` topic and `~/speak` service as `text_to_speech_node.py`, and a `language` parameter. It
  plays the speech itself, so it doesn't need `player.py`. Unlike `text_to_speech_node.py`, it ignores voice, character
  and emotion, plays no soundboard samples (`samples_path`), and doesn't publish `~/output`, which vizbox shows. Use it
  instead of `text_to_speech_node.py` only when those aren't needed.
- `Speak.slow`: speak slowly, only for Google TTS.
- `text_to_speech.funcs`: the helpers of the nodes, to generate speech with Festival, the Philips TTS or Google TTS, and
  to play audio files. They raise `TTSError` when speech can't be generated or played.
- Actions `text_to_speech_interfaces/action/Speak` and `Play`: the action versions of the services, with the remaining
  time as feedback. No node serves them yet. `text_to_speech.queued_action_server.QueuedActionServer` is a base class
  for a server that executes its goals one at a time, in order of arrival. A canceled goal that is still queued is
  canceled right away; for the executing goal, `cancel_cb` is called and `execute_cb` has to return.

## From ROS 1

### Interfaces

The services moved from the `text_to_speech` package to `text_to_speech_interfaces`:

| ROS 1 | ROS 2 |
|---|---|
| `text_to_speech/Speak` | `text_to_speech_interfaces/srv/Speak` |
| `text_to_speech/Play` | `text_to_speech_interfaces/srv/Play` |
| `text_to_speech/GetStatus` | `text_to_speech_interfaces/srv/GetStatus` |

`Play` no longer has the `pitch` field. Its only users in tue-robotics, this package's own scripts, always sent `0`.
Remove the field from your requests. `Speak` has the new field `slow`, see above.

### Nodes

The scripts keep their names: `ros2 run text_to_speech text_to_speech_node.py`, `player.py` and `play.py`. The
`text_to_speech_node.py` parameters are the same, plus `key_file`: a file with the Philips key, used when `key` is
empty.

`google_tts.py` replaces the ROS 1 `src/google_tts.py`, see above.
