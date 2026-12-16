# rov_motor_sim

ROS 2 package (Python) that simulates the thruster motors of a small ROV.

It listens to `cmd_vel`, works out what RPM each thruster needs, runs a simple
motor/ESC model so the RPM ramps up and down like a real motor would, and
publishes the RPM (and thrust) back out.

I built and tested it on ROS 2 Jazzy. It only uses standard messages so Humble
should work too.

## The vehicle

6 thrusters, similar to a BlueROV2 Heavy style layout:

- 4 horizontal thrusters in the corners, angled at 45 deg. These handle forward/back
  (surge), sideways (sway) and turning (yaw).
- 2 vertical thrusters on the sides for up/down (heave).

Frame is x forward, y left, z up (REP 103). Positions and directions are all in
`config/thrusters.yaml`, so a different layout is just a config change.

## How cmd_vel becomes RPM

1. **Speed to force.** The ROV is neutrally buoyant, so at a constant speed the
   thrusters only need to cancel drag: `F = d_lin * v + d_quad * v * |v|`.
2. **Force to each thruster.** Every thruster gets a column `[direction; position x direction]`
   in a 6xN matrix `B`, so `wrench = B @ thrusts`. I use the pseudo-inverse of `B`
   to go the other way. (Plain inverse doesn't work because nothing on this layout
   can pitch the vehicle.)
3. **Limits.** If one thruster would need more than it can give, all of them get
   scaled down by the same amount. That way the ROV still goes in the direction you
   asked for, just slower, instead of veering off.
4. **Force to RPM.** Prop law `T = k * rpm * |rpm|`. Reverse uses a smaller `k`
   because props are less efficient backwards. With the defaults each thruster
   maxes out around 40 N forward and 32 N reverse at 3500 RPM.

Example: 0.5 m/s forward needs 4*0.5 + 18*0.25 = 6.5 N. Spread over 4 thrusters
at 45 deg that's about 2.3 N each, which works out to ~839 RPM.

## Motor model (ESC firmware + motor)

`motor_model.py` is meant to act like the firmware on each thruster's ESC. Every
thruster has its own speed loop running at 1 kHz (faster than the 100 Hz we publish):

1. read the speed sensor (with a bit of noise)
2. PID on the rpm error gives a PWM duty cycle from -100% to +100% (negative = reverse)
   - feedforward: the duty needed to beat back-EMF at the target speed
     (`target / (Kv * Vbat)`), so the PID only has to fix the leftover error
   - duty is clamped so the motor current never goes over 25 A (ESC current limit)
   - the integrator stops while the duty is clamped (anti-windup), otherwise it
     overshoots a lot after a long current-limited ramp
   - duty is rounded to the PWM timer resolution (1000 counts)
3. motor physics for that 1 ms tick:
   - `voltage = duty * 16 V`
   - `current = (voltage - rpm / Kv) / R`
   - `torque = Kt * current - k_prop * rpm * |rpm|`
   - `accel = torque / inertia`

On top of that, targets under 300 RPM become 0 (deadband), the target is capped at
3500 RPM, and the noise only goes on the published reading. A stopped motor reads 0.

Default motor: 4S battery (16 V), Kv 300, 0.08 ohm, rotor + prop inertia 0.001 kg m^2.
That needs about 16 A and ~80% duty to hold 3500 RPM. These are ballpark numbers for a
small ROV thruster, not a datasheet.

Step response for one thruster, 0.5 m/s forward at t=0.1s then stop at t=1.1s
(`python3 tools/step_response.py`):

```
t      target   actual   duty    current
0.10   839      69       14%     25 A   <- current limited
0.15   839      449      22%     25 A
0.20   839      753      22%     12 A
0.30   839      863      18%     1 A    <- ~3% overshoot
0.75   839      840      18%     1 A    <- settled
1.10   0        765      4%     -25 A   <- braking, current limited
1.20   0        65      -4%     -11 A
1.25   0        0        0%      0 A
```

I tuned the gains (kp 0.0003, ki 0.003, kd 0) by running steps from 0 to 3500, 3500
to 0 and +2000 to -2000. All of them settle in under 0.7 s with less than 3%
overshoot. D is off because the speed reading is noisy and it didn't help much.

## Topics

Subscribes:
- `cmd_vel` (geometry_msgs/Twist)

Publishes at 100 Hz:
- `motor/target_rpm` (Float32MultiArray): RPM we're aiming for
- `motor/rpm` (Float32MultiArray): simulated measured RPM
- `motor/thrust` (Float32MultiArray): thrust in N
- `motor/duty` (Float32MultiArray): PWM duty in %, negative = reverse
- `motor/current` (Float32MultiArray): motor current in A
- `motor/joint_states` (JointState): velocity in rad/s, effort = thrust
- `motor/saturated` (Bool): true when the command had to be scaled down

Arrays are in the same order as `thruster_names`.

If no `cmd_vel` comes in for 0.5 s the motors are told to stop. NaN/inf commands
are ignored.

## Build and run

```bash
cd rov_motor_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run it and send a command yourself:

```bash
ros2 launch rov_motor_sim motor_sim.launch.py
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic echo /motor/rpm
```

Or run the scripted demo (forward, sideways, up, turn, reverse, a too-big command,
stop, then the timeout):

```bash
ros2 launch rov_motor_sim motor_sim.launch.py demo:=true
```

`rqt_plot /motor/rpm/data[0] /motor/target_rpm/data[0]` is handy to see the ramp,
and `/motor/duty/data[0]` or `/motor/current/data[0]` to see what the ESC is doing.
Pass `params_file:=...` to use your own config.

## Tests

```bash
colcon test --packages-select rov_motor_sim
colcon test-result --verbose
```

- `test_allocation.py` - the maths: right thrusters fire for each motion, limits work, etc.
- `test_motor_model.py` - PID reaches target both ways, overshoot, current limit,
  duty range + quantisation, anti-windup, feedforward, spin down, deadband, noise
- `test_node_integration.py` - starts the actual node, sends Twists and checks the
  topics, the timeout and the saturation flag

## Limitations

- It gives the RPM needed to *hold* a speed. There's no simulation of the vehicle
  actually moving and no speed feedback.
- Drag and thrust numbers are rough values for a small ROV, not measured.
- Thrust only depends on RPM (no effect from vehicle speed or battery voltage).
- The motor is a simple DC motor model. No commutation, no coil inductance and no
  temperature, and it assumes the ESC can measure speed directly.

## Things I'd add next

- A simple 6 DOF vehicle model so cmd_vel -> thrust -> actual motion -> odometry
- Hobby-style PWM input (1100-1900 us servo pulse) as an option instead of an rpm target
- Fault injection (dead thruster) and re-allocating around it
- C++ version as a ros2_control hardware interface
