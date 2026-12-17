# Migrating from the ROS 1 version

## Interfaces

The services moved from the `text_to_speech` package to `text_to_speech_interfaces`:

| ROS 1 | ROS 2 |
|---|---|
| `text_to_speech/Speak` | `text_to_speech_interfaces/srv/Speak` |
| `text_to_speech/Play` | `text_to_speech_interfaces/srv/Play` |
| `text_to_speech/GetStatus` | `text_to_speech_interfaces/srv/GetStatus` |

`Play` no longer has the `pitch` field. Its only users in tue-robotics, this package's own scripts, always sent `0`.
Remove the field from your requests.

## Nodes

The scripts keep their names: `ros2 run text_to_speech text_to_speech_node.py`, `player.py` and `play.py`. The
`text_to_speech_node.py` parameters are the same, plus `key_file`: a file with the Philips key, used when `key` is
empty.

The Python helpers are in the `text_to_speech.funcs` module. They raise `TTSError` when speech can't be generated or
played.

`google_tts.py` replaces the ROS 1 `src/google_tts.py`: the same node name, `input` topic and `speak` service as
`text_to_speech_node.py`, with Google TTS and a fallback to Festival. It plays the speech itself and ignores voice,
character and emotion. `Speak` has a new field `slow`, used only by Google TTS.

## New: actions

`text_to_speech_interfaces/action/Speak` and `Play` are the action versions of the services, with the remaining time as
feedback. No node serves them yet. `text_to_speech.queued_action_server.QueuedActionServer` is a base class for a
server that executes its goals one at a time, in order of arrival.
