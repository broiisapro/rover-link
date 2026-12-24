# Epic 11 — Handing over to autonomy when the link drops

In progress. This part records what Nav2 can do in this setup, before anything is built on it.

## Goal

When the link stays down, the simulated rover drives itself back to the last place where the link was good, and it obeys no old operator command afterwards. Nav2 (ROS 2 Jazzy) does the driving, inside the rover container and without Gazebo.

## Which simulator Nav2 drives

`nav2_loopback_sim` exists for Jazzy on ARM (1.3.14, the same version as Nav2). Its interface, read from the installed source:

| | |
|---|---|
| Listens to | `cmd_vel` (`Twist`, or `TwistStamped` with `enable_stamped_cmd_vel`), `initialpose` |
| Publishes | `odom`, the transforms `map → odom` and `odom → base_footprint` (names can be set), an empty or map-based `scan`, `/clock` |
| Starts moving | only after an `initialpose` message |
| Without new commands | repeats the last one for up to 1 s |

This project doesn't use it. The rover's own simulator, `rover_sim/sim_node`, will publish `/odom` and `odom → base_link` and accept Nav2's velocity. The reasons:

- **One position.** `sim_node` already owns the rover's position, which the telemetry, the simulated signal strength and the dashboard use. A second simulator would have a second one, and the two would have to be kept equal at every handover.
- **One place that stops the rover.** The link-loss failsafe and the operator's e-stop act in `sim_node`. The loopback simulator knows neither, and one second of driving on after the last command is longer than the failsafe allows.
- **Real time.** `sim_node` integrates over the time that really passed. The loopback simulator adds a fixed 10 ms per timer tick, so it falls behind when the machine is busy.

## Does it fit in the rover container?

Yes. Measured with a throwaway bridge node that let Nav2 drive the exact kinematics of `rover_sim`, while all the rover's own nodes kept running:

| Rover container | CPU cores used |
|---|---|
| Rover's own nodes | 0.34 |
| Plus Nav2 and the bridge, waiting for a goal | 0.53 |
| Plus Nav2 driving to a goal | 0.63 |
| The same, with the container limited to 3 cores | 0.63, never throttled |

Both goals were reached: about 32 m away, in 32 and 33 s, ending 0.41 and 0.47 m from the goal with a goal tolerance of 0.5 m. Nav2 was active about 3 s after launch.

Each CPU figure is one window of 15 or 20 s, the driving ones taken while the rover was under way. All of it ran once, on a development machine that other work was using (load average 6 to 8 on 10 cores). They show that Nav2 fits with a lot of room, not what it costs exactly. The 0.09 cores of the script that sent the goal are included. The bridge, the settings and the raw output were throwaway and are not in the repository.

What ran: `controller_server` (Regulated Pure Pursuit, 10 Hz, 1 m/s), `planner_server` (NavFn), `behavior_server`, `bt_navigator` and one lifecycle manager. The world is empty, so there was no map server and no laser scan. The global costmap was a fixed 400 m square with 0.5 m cells in the `odom` frame, the local one a rolling 6 m square; both had only the inflation layer. A heavier controller, a map or a sensor would cost more and has not been measured.

The image with Nav2 is about twice the size of the main one (6.4 GB against 3.2 GB as Docker lists them), which is why it is separate (`make image-nav`).
