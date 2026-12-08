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
| Arm fault, taken over, connection dropped | "Recover arm"                                                   | `/clear_faults`                                                                                             |
| Fault persists after a clear              | "Check that the red button on the arm is released", "Try again" | `/clear_faults`                                                                                             |
| Joint past its limit                      | "Recover arm"                                                   | `/recover_joint_limits`                                                                                     |
| Recovering                                | "Moving the arm back inside its limits", no button              | (nothing; it waits)                                                                                         |

After each step it reads the health again, so a clear that leaves a joint out
of limits is followed by a joint-limit recovery on the next tap. When a joint is out of limits, Open gripper and Close gripper are also available.

After two healthy seconds the panel offers **Open gripper**, **Close gripper**,
**GO HOME**, **GO HOME LEVEL** and **Done**. The gripper buttons publish one tokened setpoint on
`/setpoint/gripper`. Both home buttons request the configured `home` preset through
`/go_to_preset` with the execute goal's token. GO HOME uses `HOLD_NONE` to
reach the stored joint positions. GO HOME LEVEL uses `HOLD_LEVEL` to preserve
the tool’s starting tilt. The panel displays the result of the selected move. A new
fault or hibernation requests cancellation of an active home move. Done writes
`system_status.arm` back to `normal` and returns SUCCESS.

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

`node.py` is the rclpy wiring and is not covered by these tests.
