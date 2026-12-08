# kinova_gen3_recovery

The arm recovery engine: the node behind the "Recover arm" button. It
registers with the RAMMP orchestrator as the system engine for the `arm`
domain (`engine_id` `arm_recovery`). When the orchestrator calls it about an arm
error, it reads the arm's health from `/diagnostics` (the `Arm link`, `Contact detection` and `Joint limits` tasks), shows a panel on the UI through the UI
bridge, and runs one step each time the user taps it:

| Case                                      | Panel                                                           | The tap calls                                                                                               |
| ----------------------------------------- | --------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| Arm unreachable                           | "Waiting for the arm", no button                                | (nothing; it keeps polling)                                                                                 |
| Contact stop                              | "Recover arm"                                                   | `/clear_faults`, unless a live residual still reaches its threshold ("Something is still touching the arm") |
| Contact stop with a link fault            | Asks to check for contact and the red button, "Recover arm"     | `/clear_faults` (one call clears both)                                                                      |
| Arm fault, taken over, connection dropped | "Recover arm"                                                   | `/clear_faults`                                                                                             |
| Fault persists after a clear              | "Check that the red button on the arm is released", "Try again" | `/clear_faults`                                                                                             |
| Joint past its limit                      | "Recover arm"                                                   | `/recover_joint_limits`                                                                                     |
| Recovering                                | "Moving the arm back inside its limits", no button              | (nothing; it waits)                                                                                         |

`Joint limits` reads STALE while the driver has not checked the limits on the
current run's feedback: for as long as the link is down, and for a moment after
each clear or reconnect. The cases above that come from `Arm link` and
`Contact detection` are read first, so a fault or a contact stop keeps its
button. With the link running and nothing else wrong, STALE limits show
"Waiting for a reading from the arm" with no button (feedback phase
`no_feedback`), and never count as healthy.

When the kinova node starts, `diagnostic_updater` publishes each task as OK
`Node starting up` with no values until the task's first real update. Such a
status is not a reading of the arm: the engine treats the task as not seen,
however long it lasts, so the arm is never healthy and Done is never offered
on it. A task counts as seen once its status carries the task's own value
(`link_state`, `phase`, `state`). Tasks that have reported are still read: a
link fault or a contact stop keeps its button while the other tasks are
starting up. `Arm link` is the exception, because everything else is read
against it: until it has reported (and while it is `connecting`), the case is
"Arm unreachable" with no button, a latched contact stop included. Whether
that stop's residual is live depends on whether the link is running, so no
clear is offered until the link says: running, and the live residual decides;
faulted, and it is the contact stop with a link fault above.

After each step it reads the health again, so a clear that leaves a joint out
of limits is followed by a joint-limit recovery on the next tap. When a joint is out of limits, Open gripper and Close gripper are also available.

The contact observer only runs while the link is `running`. With a contact
stop and a link fault together (`Contact detection` ERROR, `Arm link` ERROR),
`residual_nm` is frozen at the end of the last run, so the engine does not read
it as "still touching": that would refuse the clear forever. It asks the
operator to check instead and clears on the tap. A fault that persists keeps
the same panel as "Try again". Once the link runs again, a contact that is
still there trips the stop again, and from then on the live residual decides
as in the plain contact stop row. While the link is `connecting` the case is
"Arm unreachable", latched contact or not.

After two healthy seconds the panel offers **Open gripper**, **Close gripper**,
**GO HOME**, **GO HOME LEVEL** and **Done**. The gripper buttons publish one tokened setpoint on
`/setpoint/gripper`. Both home buttons request the configured `home` preset through
`/go_to_preset` with the execute goal's token. GO HOME uses `HOLD_NONE` to
reach the stored joint positions. GO HOME LEVEL uses `HOLD_LEVEL` to preserve
the tool’s starting tilt. The panel displays the result of the selected move.
Done writes `system_status.arm` back to `normal` and returns SUCCESS only once
the orchestrator has confirmed the write. If the write fails, the panel stays
up with "The arm's status could not be saved" and Done can be tapped again.
A hibernation or cancel that arrives while the orchestrator is slow to answer
ends the wait at once and the session returns CANCELLED: no write is started
after that, but one already sent cannot be taken back and may still be applied.
A write confirmed before the engine noticed the cancel still returns SUCCESS.

### Home moves that do not end cleanly

A new fault, hibernation or a cancelled execute goal requests cancellation of
an active home move. On hibernation or cancel the request goes out before the
panel is taken down, which can block on the UI bridge for seconds.

Every stage of a home move is bounded, so a `/go_to_preset` server that goes
away cannot leave the engine waiting:

| Stage                                      | Bound | Then             |
| ------------------------------------------ | ----- | ---------------- |
| The server accepts the goal                | 10 s  | cancel requested |
| The move finishes                          | 60 s  | cancel requested |
| A cancelled move reports that it has ended | 10 s  | the panel below  |

A cancel requested before the goal was accepted still reaches it if the server
accepts it late. When a cancelled move never reports its end, the engine does
not know whether the arm is moving. It then shows "the arm may still be
moving" with one button, **Arm has stopped**, and offers no gripper, home or
Done command, so nothing can overlap a move that is still running. The panel
goes away when the move reports its result after all, or when the operator
taps the button. The feedback phase is `motion_unknown` meanwhile.

The node, not the session, keeps the last home move. A session that is
hibernated or cancelled asks its move to stop and ends without waiting for the
answer. If the next session starts before that move has reported its end, it
opens with the same panel ("A home move from an earlier recovery was stopped
...") and offers nothing else until the move reports or the operator taps
**Arm has stopped**. That answer is remembered: later sessions do not ask
again. The next execute goal is still accepted as usual. Only its commands
wait.

The engine runs one recovery at a time: a second execute goal is rejected until
the first has ended. If the UI bridge restarts during a recovery, the engine sees
the `generation` on `/ui_bridge_node/ui_control/status` go backwards, asks the
orchestrator for `ui_control` again (`/rammp_orchestrator/acquire_ui_control`)
and puts the current panel back up.

## Run

```sh
ros2 run kinova_gen3_recovery arm_recovery_engine
```

It needs the kinova node (`/diagnostics`, `/clear_faults`,
`/recover_joint_limits`), the orchestrator and the UI bridge.

## Try it without an arm error

Until rammp-orchestrator#9 lands, nothing calls the engine automatically: the
orchestrator does not yet turn the arm's diagnostics into
`system_status.arm`. To make the orchestrator call it, inject an arm error
into the world state:

```sh
ros2 service call /rammp_orchestrator/write_world_state rammp_orchestrator_interfaces/srv/WriteWorldState '{updates_json: "{\"system_status\": {\"arm\": {\"state\": \"error\", \"error_code\": \"arm_fault\", \"message\": \"test\"}}}"}'
```

With a healthy arm the engine offers the command panel after 2 s.
With a real fault on the arm it shows the panel for that case.

## Tests

The logic lives in two pure modules, `health.py` (diagnostics → case → panel)
and `engine.py` (the loop, behind a ports interface with a fake clock in the
tests). They need neither ROS nor rclpy:

```sh
uv run --with pytest pytest kinova_gen3_recovery/test -q   # from the repo root
colcon test --packages-select kinova_gen3_recovery          # in a workspace
```

The ROS tests cover home goals, world-state writes, UI panel recovery, and
execute-goal admission in `test_home_goal.py`, `test_node.py`, `test_panel.py`,
and `test_admission.py`. Run these with rclpy and the RAMMP interfaces installed.
