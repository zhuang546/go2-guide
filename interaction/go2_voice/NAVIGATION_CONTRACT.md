# Interaction ↔ Navigation — preliminary interface proposal

Source: the classroom reference scenario in `PROJECT_OVERVIEW_en.md`.
This is **not** an implemented ROS2 API. Navigation team must agree on topics,
acknowledgements, latency, permissions and physical stop policy before use.

## Voice → Navigation

| Intent | Example | Meaning |
|---|---|---|
| `START_ROUTE` | `{"type":"START_ROUTE","destination":"A"}` | Request route A/B, **only after user confirmation** |
| `STOP_REQUEST` | `{"type":"STOP_REQUEST"}` | Request stop; must not be confused with confirmed robot standstill |

`DialogueController` emits Python dicts in the offline simulator. A separate
adapter must convert them into team-owned messages; **never wire them directly
to motor commands**.

## Navigation → Voice

`ROUTE_STARTED`, `START_FAILED`, `STOPPED`, `GO_STRAIGHT`, `TURN_LEFT`,
`TURN_RIGHT`, `STOP`, `STATIC_OBSTACLE`, `MOVING_OBSTACLE`, `PATH_CLEAR`,
`ARRIVED`.

- Wait for `ROUTE_STARTED` before announcing route movement.
- Wait for `STOPPED` before claiming the robot is stopped.
- Navigation must enforce clearance and stop before reporting a blocked path.
- `PATH_CLEAR` comes from navigation once obstacle safety is determined.
- Emergency stop must remain independent of WebRTC, cloud STT/TTS, and the
  voice dialogue process. Network speech is not time-deterministic.

Use the central PC for physical integration tests and keep only one owner of
the robot's WebRTC session at any time.
