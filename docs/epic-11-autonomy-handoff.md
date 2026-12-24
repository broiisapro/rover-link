# Epic 11 — Handing over to autonomy when the link drops

## Goal

When the link stays down, the simulated rover drives itself back to the last place where the link was proven to work, and it obeys no operator command afterwards until the operator takes over again. Nav2 (ROS 2 Jazzy) does the driving, inside the rover container and without Gazebo.

## Who drives

`rover_autonomy/mode_manager_node` runs on the rover, decides who drives and announces it on `/rl/autonomy/mode`, on every change and once a second.

```mermaid
stateDiagram-v2
    [*] --> TELEOP: first start
    [*] --> AUTONOMY_HOLD: started again
    TELEOP --> LINK_DEGRADED: failsafe trips, or no answer from the base for 2.5 s
    LINK_DEGRADED --> TELEOP: link healthy again
    LINK_DEGRADED --> AUTONOMY_RETURN: no heartbeats and no answers after 2 s
    LINK_DEGRADED --> AUTONOMY_HOLD: no answers after 2 s, but heartbeats, no breadcrumb or an operator stop
    AUTONOMY_RETURN --> AUTONOMY_HOLD: arrived, return failed, or operator stop
    AUTONOMY_RETURN --> TELEOP: operator resumes
    AUTONOMY_HOLD --> TELEOP: operator resumes
```

- **Healthy** means that both directions work: the failsafe is not tripped, so heartbeats arrive, and the base has answered a probe within the last second. A link that has failed only on the way back counts as lost, because the operator then sees nothing.
- **Two seconds without heartbeats are not enough to leave the operator.** The base must also have stopped answering probes. If only heartbeats are missing, the failsafe holds the rover in `LINK_DEGRADED` and it doesn't drive back.
- **A link that never worked is not a blackout.** Until it was healthy once since the mode manager started, the rover stays in `TELEOP`. The failsafe holds it only if no heartbeats arrive. If just the way back to the base is broken, the operator can drive without seeing anything.
- **If only the way back fails, the rover holds where it is.** Heartbeats still arrive, so the operator can stop it. A dead `link_monitor` looks the same, and driving away on a good link would be wrong. Should the heartbeats fail later too, the rover stays where it is and doesn't return any more.
- **A mode manager that is started again holds** until the operator resumes, whatever the link does. It doesn't know what happened before. It notices by a file in the container's temporary folder.
- **Resuming** counts only if it was sent after the link came back and arrives when the link has been healthy for 2 s. A refused resume is forgotten, and one that took more than 4 s to arrive, or is stamped in the future, is refused. Otherwise control would change hands at a moment the operator didn't choose.
- `blackout_ms` and `healthy_ms` in `rover_autonomy/config/params.yaml` set the two waits of 2 s.

## Which command moves the rover

`rover_sim/drive_source.py` lets exactly one source through:

| Mode | Who drives |
|---|---|
| none announced yet | the operator, as without this epic |
| `TELEOP` | the operator, unless the link-loss failsafe holds the rover |
| `AUTONOMY_RETURN` | Nav2 through `/cmd_vel_nav`, with or without a link |
| `LINK_DEGRADED`, `AUTONOMY_HOLD`, anything unknown | nobody |

- The operator's e-stop beats every mode, and only the operator lifts it. It also ends a return: lifting it doesn't send the rover off again. **But it has to reach the rover, and it travels only over the radio.** In a total blackout, which is when Nav2 drives, the operator cannot stop the return.
- **If the mode manager dies**, the last mode counts. After `TELEOP` the operator goes on driving, without the protection of this epic. After any other mode nobody can drive, even with the link back, until it is started again. Nothing restarts it by itself, and `resume_node` then only says that the rover announces no mode.
- Everything runs out: an operator command after 500 ms, Nav2's after 300 ms, an announced mode other than `TELEOP` after 3 s. An age that is negative, because the clock was set back, counts as too old.
- **Old commands.** When control goes back to the operator, the simulator forgets every earlier command and accepts only commands sent after that moment. So a queue that built up during the blackout can't move the rover.

## Breadcrumbs

`rover_autonomy/breadcrumbs.py` keeps a position every 2 m while the signal is above -85 dBm and probe loss is below 10 %. The rover drives to the newest one.

These two numbers notice a dead link too late: a lost probe is counted about 2 s after it was sent, and breadcrumbs would keep dropping in a place without a link. So when the link is lost, every breadcrumb is taken back that is newer than the last probe the base answered.

## Nav2

`rover_autonomy/launch/autonomy.launch.py` starts Nav2's controller, planner, behaviour and navigator servers and the mode manager. The settings are in `configs/nav2/nav2.yaml`.

- **No map file.** The world is empty, so the map is Nav2's global costmap: 800 m square around the start. Nav2 can't plan outside it. The longest scripted drive goes 300 m out.
- **A raised limit.** Nav2 gives its own planner 20 ms to acknowledge a request and drops the goal otherwise. A busy computer missed that, and the rover would have stayed where it was. The limit is 1 s here.
- **If Nav2 is missing, refuses for 5 s or fails**, the rover holds where it is and the reason is in the log. Before Nav2 gives up, its default behaviour tree may turn the rover on the spot and back it up a little.

## Try it

Build the image with Nav2 and start the stack on it:

```bash
make image-nav
uv run rover-link up --profile tuned --compose docker/compose.nav.yaml
```

Let it drive for half a minute, then cut the link. The rover stops, and after 2 s it drives itself back. The default drive stays close to the start, so that is a metre or two at most and may be over at once:

```bash
uv run rover-link apply --loss 100
docker compose --project-directory . -f docker/compose.yaml exec rover ros2 topic echo --once /rl/autonomy/mode
```

Bring the link back, wait a few seconds and take over. After a long outage `resume_node` may have to be run more than once:

```bash
uv run rover-link clear
docker compose --project-directory . -f docker/compose.yaml exec base ros2 run rover_teleop resume_node --ros-args -p operator_name:=me
uv run rover-link down
```

`resume_node` prints `RESUMED: the operator has control` and exits 0, or says why not and exits 1. On the rover, `mode_events.jsonl` and `breadcrumbs.jsonl` in the run directory hold every change of mode and every breadcrumb.

## The handoff scenario

`configs/scenarios/autonomy_handoff.yaml` describes one whole handoff: the rover drives straight out (`out_of_range`), the link dies completely at 80 m, and the rover has 60 s from then to stand within 1 m of its last breadcrumb. Then the link returns and the operator resumes. The simulated signal allows breadcrumbs up to about 50 m, so there is a real way back.

`tests/integration/test_autonomy_handoff.py` plays it on the real stack. It needs the image with Nav2, which the checks of a pull request don't build; a weekly job does. It passed in all of its last five runs on a development machine that other work was using. In the four that were timed, the rover had 27 to 29 m of way back, stopped 0.43 to 0.46 m from the breadcrumb and was there 32 to 34 s after the blackout. The operator had control 41 to 56 s after it; in three of the four, two resumes were refused first because they had hung for 8 to 16 s. These are pass or fail checks, not published results.

## How it is tested

| What | Where |
|---|---|
| Every change of mode, on a made-up clock | `rover_autonomy/test/test_mode_manager.py` |
| Nav2 missing, refusing, failing or answering late | `rover_autonomy/test/test_navigator.py` |
| The scenario leaves a way back and enough time, for 200 signal seeds | `rover_autonomy/test/test_handoff_scenario.py` |
| Old commands don't move the rover after a blackout | `test_no_teleop_after_autonomy_without_ack` in `rover_sim/test/test_handover.py` and, on the real stack, in `tests/integration/test_autonomy_resume.py` |
| Operator, Nav2 and e-stop competing, on the real stack | `tests/integration/test_autonomy_drive_source.py` |
| Nav2 drives back, and to a goal sent by hand | `tests/integration/test_autonomy_nav2.py`, with `make test-nav` |

The stale-command test keeps the driver sending through the whole blackout. After the link is back, fresh commands arrive for 6 s and none of them may move the rover. On a rover changed to ignore the mode, it fails.

## Which simulator Nav2 drives

`nav2_loopback_sim` exists for Jazzy on ARM (1.3.14, the same version as Nav2). Its interface, read from the installed source:

| | |
|---|---|
| Listens to | `cmd_vel` (`Twist`, or `TwistStamped` with `enable_stamped_cmd_vel`), `initialpose` |
| Publishes | `odom`, the transforms `map → odom` and `odom → base_footprint` (names can be set), an empty or map-based `scan`, `/clock` |
| Starts moving | only after an `initialpose` message |
| Without new commands | repeats the last one for up to 1 s |

This project doesn't use it. The rover's own simulator, `rover_sim/sim_node`, publishes `/odom` and `odom → base_link` and accepts Nav2's velocity. The reasons:

- **One position.** `sim_node` already owns the rover's position, which the telemetry, the simulated signal strength and the dashboard use. A second simulator would have a second one, and the two would have to be kept equal at every handover.
- **One place that stops the rover.** The link-loss failsafe and the operator's e-stop act in `sim_node`. The loopback simulator knows neither, and one second of driving on after the last command is longer than the failsafe allows.
- **Real time.** `sim_node` integrates over the time that really passed. The loopback simulator adds a fixed 10 ms per timer tick, so it falls behind when the machine is busy.

## Does it fit in the rover container?

Yes. Measured before the parts above existed, with a throwaway bridge node that let Nav2 drive the exact kinematics of `rover_sim`, while all the rover's own nodes kept running:

| Rover container | CPU cores used |
|---|---|
| Rover's own nodes | 0.34 |
| Plus Nav2 and the bridge, waiting for a goal | 0.53 |
| Plus Nav2 driving to a goal | 0.63 |
| The same, with the container limited to 3 cores | 0.63, never throttled |

Both goals were reached: about 32 m away, in 32 and 33 s, ending 0.41 and 0.47 m from the goal with a goal tolerance of 0.5 m. Nav2 was active about 3 s after launch.

Each CPU figure is one window of 15 or 20 s, the driving ones taken while the rover was under way. All of it ran once, on a development machine that other work was using (load average 6 to 8 on 10 cores). They show that Nav2 fits with a lot of room, not what it costs exactly. The 0.09 cores of the script that sent the goal are included. The bridge, the settings and the raw output were throwaway and are not in the repository.

What ran: `controller_server` (Regulated Pure Pursuit, 10 Hz, 1 m/s), `planner_server` (NavFn), `behavior_server`, `bt_navigator` and one lifecycle manager. The world is empty, so there was no map server and no laser scan. The global costmap was a fixed 400 m square with 0.5 m cells in the `odom` frame, the local one a rolling 6 m square; both had only the inflation layer. The real settings use 800 m and 1 m cells, the same number of cells; their CPU use has not been measured. A heavier controller, a map or a sensor would cost more and has not been measured.

The image with Nav2 is about twice the size of the main one (6.4 GB against 3.2 GB as Docker lists them), which is why it is separate (`make image-nav`).

## Limits

- **A restarted node forgets.** A mode manager that is started again has no breadcrumbs, so the next blackout ends in a hold until it has dropped a new one. A restarted `sim_node` begins at (0, 0), so breadcrumbs from before point to the wrong places.
- **The base doesn't see it happen.** Modes and breadcrumbs sent while the link is down are lost. The base learns the current mode when the link is back; the rest is only in the rover's logs.
- **An empty, exact world.** The rover knows its position perfectly and there is nothing to run into. A real rover would need localisation and a sensor.
- **More traffic at startup.** The base also sees Nav2's nodes, so their announcements cross the link: about 100 to 135 kB more in the first 30 s, in two pairs of runs on a busy development machine. They are sent again after an outage of more than 60 s, when the routers have given up their session, and not after a shorter one.
- **An outage of about a minute or more can leave the link dead.** The counts here come from test runs on shared machines; they show that it happens, not how often. The routers give up their session after 60 s without contact. When the link returned just then, nothing got through afterwards in 4 of 41 outages: two were still dead after more than three minutes, one recovered after about a minute. A longer outage is not safe either: after 95 s, 1 of 4 links came back with only part of its traffic. The cause is not known, and there is no fix. The rover then keeps standing at its breadcrumb and no resume reaches it. The scenario normally restores the link earlier, after 34 to 42 s so far, but its deadline of 60 s allows a return that ends close to this point.
- **After a long outage the operator has to wait.** A resume is a reliable message and travels over TCP. TCP pauses longer after every failed try, so after an outage of about 35 s it usually moved again only 53 to 55 s after the link died, measured on a busy development machine. Heartbeats and telemetry over UDP are usually back within a second, but in three early runs they fell silent again for 11 to 17 s. Until then `resume_node` says `NOT RESUMED` and has to be run again. Lifting an operator's e-stop waits the same way; the stop itself also travels in every heartbeat.
- **Not tried:** a link that fades instead of dying at once, a return of hundreds of metres, and other signal seeds on the real stack.
