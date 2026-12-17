# Gate State Machine

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Gate.java`

![Gate state diagram](GateStateDiagram.png)

`t` = time in the current state (`stateTimer`, reset on every transition).

```mermaid
stateDiagram-v2
    direction LR

    [*] --> CLOSED

    CLOSED --> PRE_SINGLE: single() rising edge<br/>AND launcher ready<br/>(checked before auto)
    CLOSED --> AUTO: wantedState == AUTO<br/>AND launcher ready

    AUTO --> AUTO: t < GateMinAutoTime (1.0s)<br/>OR wantedState == AUTO
    AUTO --> CLOSED: t ≥ GateMinAutoTime<br/>AND wantedState != AUTO

    state "Single-shot sequence (always completes)" as SEQ {
        PRE_SINGLE --> SINGLE: t > GatePreSingleTime (0.05s)
        SINGLE --> POST_SINGLE: t > GateSingleTime (0.3s)
    }
    POST_SINGLE --> CLOSED: t > GatePostSingleTime (0.05s)

    note right of CLOSED
        lower: CLOSED · upper: OPEN
        Balls rest on lower gate
    end note
    note right of AUTO
        lower: OPEN · upper: OPEN
        Whole magazine fires
    end note
```

## Gate positions per state

| State        | Lower gate | Upper gate | Purpose                                  |
|--------------|------------|------------|------------------------------------------|
| `CLOSED`     | closed     | open       | Idle; balls stacked on lower gate        |
| `AUTO`       | open       | open       | Full auto: release all balls             |
| `PRE_SINGLE` | closed     | **closed** | Upper gate holds back balls 2–4          |
| `SINGLE`     | open       | closed     | Release ball 1 only                      |
| `POST_SINGLE`| closed     | closed     | Lower gate closes before upper reopens   |

## Notes

- **`forceOpen()`** (used in autons) jumps straight to `AUTO` from any state, bypassing the
  launcher-ready check. It does not reset the timer, so the minimum auto time is effectively skipped.
- **`single()` rising edge** is detected in `run()`; a press that arrives while not in `CLOSED`, or while
  the launcher is not ready, is consumed and ignored (not queued).
- **`open()` / `close()`** only set `wantedState`; they never interrupt the single-shot sequence or the
  minimum auto time.
- **`UseGateOverride`** tunable overrides only the lower gate's commanded position.
