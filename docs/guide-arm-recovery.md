# Recovering the arm

When the arm stops on a fault, one button brings it back: **Recover arm**. The
`arm_recovery` engine (package `kinova_gen3_recovery`) shows it on the UI when the
orchestrator reports an arm error. It works out which failure it is from the
node's `/diagnostics`. Each tap runs one step and then reads the arm again, until
everything is healthy.

| What happened                                      | What the panel says                               | What a tap does                                                                                                                     |
| -------------------------------------------------- | ------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| The arm can't be reached (off, booting, cable out) | Waiting for the arm. No button.                   | Nothing; it keeps checking. The button appears once the arm answers.                                                                |
| Contact stop                                       | The arm stopped because it touched something.     | `/clear_faults`. If something is still pressing on the arm, it says so and doesn't clear.                                           |
| Contact stop and a fault together                  | The arm touched something and reports a fault.    | `/clear_faults`, which clears both. Move anything touching the arm away and check that the red button is released before you tap.   |
| Arm fault (e-stop button, protective stop)         | The arm reported a fault and stopped.             | `/clear_faults`. If the fault is still there, it asks you to check that the red button on the arm is released and offers Try again. |
| The Kinova web app took the arm                    | Another program took control of the arm.          | `/clear_faults`                                                                                                                     |
| The connection dropped                             | The connection to the arm dropped.                | `/clear_faults`                                                                                                                     |
| A joint is past its limit                          | A joint is past its limit.                        | `/recover_joint_limits`: a slow move of that joint only, back inside.                                                               |
| A joint is moving back inside its limits           | Moving the arm back inside its limits. No button. | Nothing; it waits.                                                                                                                  |

After a fault is cleared the panel can say **Waiting for a reading from the
arm** for a moment, with no button: the arm is running again and its joint
positions are being read before anything else is offered.

A failed step keeps the button up as **Try again**. While a joint is outside
its limits, **Open gripper** and **Close gripper** are also available.

After two seconds of healthy readings, the panel stays open. You can operate
the gripper or choose either home move. **GO HOME** moves to the configured home
joint positions. **GO HOME LEVEL** moves toward home while preserving the tool’s
starting tilt. Tap **Done** to finish recovery. The panel reports when it
sends a gripper command and shows the outcome of a home move. If Done cannot
save the arm's status, the panel says so and stays up: tap **Done** again.

If a home move is stopped (a new fault, or it took too long) and never reports
that it ended, the panel says the arm may still be moving and shows only **Arm
has stopped**. Keep clear of the arm, and use the emergency stop if it must
stop now. Tap the button once the arm is still. The other commands come back
after that. The same panel opens a recovery that starts while a home move from
the one before it has not yet reported that it stopped.

Booting from park needs no tap. The arm parks with joint 4 about 0.1 rad past its
limit, and at the first connect the driver moves it back inside without being
asked. After a fault, a clear or a reconnect it waits for the button instead.

The services and the `Joint limits` task are described in the
[interface reference](interface.md#joint-limits). How to run and test the engine is
in `kinova_gen3_recovery/README.md`.
