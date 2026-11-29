# Create a choreography

A choreography is a JSON table of named poses. The FSM enters the initial state,
sends its pose to the servo, watches actual joint positions, then follows the
arrival transition. Optional `hold_seconds` makes it linger after arrival.

## Two-pose example

Use this with `examples/demo_arm.urdf`. Save it as `examples/my_dance.json`, load
with **Choose JSON**, and click **Run editor**:

```json
{
  "initial_state": "low",
  "states": [
    {
      "name": "low",
      "target": {"joint_names": ["shoulder", "elbow"], "positions": [0.35, 0.0]},
      "epsilon": 0.02,
      "hold_seconds": 1.0,
      "on_arrival": "go_high",
      "transitions": [{"name": "go_high", "next_state": "high"}]
    },
    {
      "name": "high",
      "target": {"joint_names": ["shoulder", "elbow"], "positions": [1.1, -0.5]},
      "epsilon": 0.02,
      "hold_seconds": 0.5,
      "on_arrival": "go_low",
      "transitions": [{"name": "go_low", "next_state": "low"}]
    }
  ]
}
```

The states loop. Add poses, change positions, or vary pauses to make your own.
`examples/wave.json` is a five-state wave with base, shoulder, elbow, wrist, and
 gripper movement. `examples/fetch_wave.json` matches the kit's Fetch URDF.

| Field | Meaning |
| --- | --- |
| `initial_state` | Name of the first state. |
| `states` | Nonempty list of states with unique names. |
| `name` | Unique name of this state. |
| `target.joint_names` | Exact URDF joint names, without duplicates. |
| `target.positions` | One finite number per name, in the same order. |
| `epsilon` | Allowed error per named joint, nonnegative. Default `0.02`. |
| `hold_seconds` | Optional nonnegative time after arrival. Default `0`. |
| `transitions` | Choices with `name` and `next_state`; names unique within this state. |
| `on_arrival` | Optional name of one of this state's own transitions. |

Angles are **radians**; prismatic positions are **metres**. `1.5708` radians is
about 90 degrees. Continuous positions are not wrapped. Bounded targets should
stay inside URDF limits. The servo smoothly approaches targets and caps speed
using URDF velocity, with defaults when missing. To slow your custom robot,
change its URDF velocity attributes; hold times control pauses, not travel speed.

## Connect poses captured in the viewer

Pause, use sliders, wait for arrival, and click **Add pose to editor** to capture
`start`, `left`, and `right`. Captured states have empty transitions and hold
their poses. Add this to the `start` state:

```json
"on_arrival": "to_left",
"transitions": [{"name": "to_left", "next_state": "left"}]
```

In `left`, use `to_right` pointing to `right`. In `right`, use `to_start` pointing
to `start`. Set `initial_state` to `start`. Use commas between fields, and no
comma after the last field. Click **Run editor** to validate and deploy.

To end after one performance, omit `on_arrival` from the final state; it holds
that pose. A manual transition remains available while running. To loop, point
the final arrival transition to the first state.

A state can name only joints it changes. The servo retains other targets. For
predictable independent poses, capture all joints or list all movable joints.
A nonexistent joint never arrives; inspect names in the viewer or run
`python3 src/control.py joints`. A target outside a bounded joint's limits also
cannot arrive because the servo clamps its target.

The FSM waits for feedback received after entering each state, preventing stale
feedback from triggering a transition. A hold restarts if the robot leaves its
tolerance. Pause stops transitions while joints finish moving; resume sends the
current target again and restarts the arrival/hold check.

## Save and deploy

**Download JSON** saves a portable copy in your browser's downloads. **Save draft**
stores `fsm/<identifier>.json`. The identifier uses 1–64 letters, digits,
underscores, or hyphens. Saving does not validate or deploy incomplete drafts.
**Load draft** fills the editor; **Run editor** validates and deploys. Invalid
deployment leaves the previous table active.

```sh
python3 src/control.py choreography examples/my_dance.json
python3 src/control.py save my_dance examples/my_dance.json
python3 src/control.py list
python3 src/control.py load my_dance
python3 src/control.py pause
python3 src/control.py resume
python3 src/control.py fire to_left
```

The CLI `load` deploys the saved table, unlike the viewer's Load draft. Manual
transitions must belong to the current state and are rejected while paused.

## Services for your own tools

Send TCP/JSON `call_service` with `service`, an opaque `id`, and `args`. Replies
use `values`, `result`, and `status` as in the project spec. Demo mode offers:

| Service | Args/effect |
| --- | --- |
| `/fsm/update_logic` | Full document; validate, replace, enter initial state, run. |
| `/fsm/get_logic` | `{}`; return the active document. |
| `/fsm/set_running` | `{"data": true}` or `{"data": false}`; `{}` queries. |
| `/fsm/fire_transition` | `{"transition":"to_left"}`; take a current transition. |
| `/fsm/save_to_file` | Document plus `identifier`; save an unvalidated draft. |
| `/fsm/load_from_file` | `{"identifier":"dance"}`; return draft without deployment. |
| `/fsm/list_saved` | `{}`; sorted identifiers. |
| `/joint_state_publisher/reset` | `{}`; bounded joints to midpoint, continuous to zero. |

`/fsm/status` publishes current state, running flag, time in state, and last
transition at 10 Hz. `/joint_trajectory` uses `joint_names` and `points`; the last
point's positions are setpoints. Unknown targets are retained for a future robot
reload; shared joints keep their positions, clamped to the new limits.
