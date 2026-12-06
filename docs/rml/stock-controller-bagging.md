---
title: Bagging the Go2 Stock Controller
password: minions
tags:
  - rml
  - go2
  - logging
  - bag
  - hardware
---

# :material-record-rec: Bagging the Go2 Stock Controller

How to record everything the Go2 publishes while it runs its **stock (Unitree sport mode) controller**, and how to drive that controller with repeatable velocity commands instead of the Unitree remote. Use it to collect baseline data to compare against Quad-SDK controllers.

There are two independent pieces. You can use either one on its own.

| Piece | What it does | Where it runs |
|---|---|---|
| **Bag recorder** | Records every Go2 topic (`/lowstate`, `/lowcmd`, `/sportmodestate`, `/api/sport/request`, lidar, ...) and sends the bag to the remote computer | Jetson host, in its own Docker container |
| **Velocity commands** | Sends velocity commands to the stock controller: a scripted constant velocity, or the Quad-SDK joystick | Jetson |

!!! warning "Do not run `robot_driver` at the same time"
    `robot_driver` releases sport mode when it starts, which turns the stock controller off. If it has run since the Go2 booted, reboot the Go2 before a stock-controller session.

!!! info "Status"
    Ported from `devel_ros2_sys_id`, where the recorder was set up and checked on alvin on 2026-10-16. The full reference, including measured data rates and failure handling, is in [`quad_utils/scripts/go2_bag_recorder/README.md`](https://github.com/robomechanics/quad-sdk/blob/devel_ros2/quad_utils/scripts/go2_bag_recorder/README.md).

## How it fits together

```
Go2 stock controller ──Unitree DDS, domain 0──▶ Jetson Ethernet (192.168.123.18)
                                                   │  recorder container: ros2 bag record -a
                                                   ▼
                                          ~/unitree_bags/unitree_stock_<stamp>[_label]/
                                                   │  stop → finalize → checksums
                                                   ▼  rsync over Wi-Fi
                      rml_admin@<remote>:~/ros2_ws/rosbags/unitree_stock/<bag>/
```

The stock controller's topics live on **DDS domain 0 on the Go2's internal Ethernet**. Quad-SDK uses domain 42, so a normal Quad-SDK terminal sees none of them. The recorder joins domain 0 and only subscribes.

## One-time setup

Run steps 1–3 in a **plain shell on the Jetson host**, not inside the Quad-SDK dev container (that container has no Docker access).

**1. Build the recorder image** (needs internet):

```bash
~/ros2_ws/src/quad-sdk/quad_utils/scripts/go2_bag_recorder.sh build
```

**2. Raise the DDS socket buffers** (needs sudo):

```bash
printf 'net.core.rmem_max=134217728\nnet.core.wmem_max=134217728\n' \
  | sudo tee /etc/sysctl.d/60-cyclonedds.conf && sudo sysctl --system >/dev/null
```

**3. SSH keys from the Jetson to the remote**, so bags transfer unattended:

```bash
~/ros2_ws/src/quad-sdk/quad_utils/scripts/go2_bag_recorder.sh setup-ssh -r <remote-ip>
```

**4. SSH keys from the remote to the Jetson**, so you can start and stop from the remote. On the **remote computer**:

```bash
ssh-copy-id unitree@192.168.8.50        # enter the Jetson password once
```

**5. Check everything** from the remote:

```bash
~/ros2_ws/src/quad-sdk/quad_utils/scripts/go2_bag_remote.sh -r alvin check
```

This checks the image, the Go2 Ethernet, the MCU ping, the socket buffers, free disk, and SSH in both directions.

## Recording a run

From the **remote computer**. The robot is `alvin`, `theodore`, `simon` or an IP; the default is `alvin`.

```bash
cd ~/ros2_ws/src/quad-sdk/quad_utils/scripts
./go2_bag_remote.sh -r alvin start trot_test   # the label is optional
./go2_bag_remote.sh -r alvin status            # size, duration, topics subscribed
#   ... drive the Go2 (see "Giving velocity commands" below) ...
./go2_bag_remote.sh -r alvin stop              # finalize, transfer, wait, verify
```

`stop` returns once the bag has arrived on the remote and passed its checksum check. Ctrl-C while it waits is safe; the transfer carries on on the Jetson.

Other commands: `list`, `log [NAME]`, `topics [SECS]`, `retry` (re-send every bag not yet transferred), `verify [NAME|DIR]`, `stop --no-wait`.

You can also run the recorder directly **on the Jetson**:

```bash
S=~/ros2_ws/src/quad-sdk/quad_utils/scripts/go2_bag_recorder.sh
$S start -l trot_test -r 192.168.8.103
$S stop                 # the transfer runs in the background
$S transfer-status      # pending | running | done | failed
$S recover              # finalize a bag left by a crash or power loss
$S prune                # delete local copies already verified on the remote
```

## Giving velocity commands

Start the recording first, then use one of these.

### Option A — scripted constant velocity

Walks at a fixed body velocity for a fixed time, then stops. Best for repeatable straight-line trials. Run on the **Jetson host** (it uses the recorder image):

```bash
~/ros2_ws/src/quad-sdk/quad_utils/scripts/go2_sport_move.sh --vx 0.5 --duration 4
```

| Option | Default | Meaning |
|---|---|---|
| `--vx` | 0.5 | forward velocity, m/s (limit ±1.0) |
| `--vy` | 0 | leftward velocity, m/s (limit ±0.5) |
| `--wz` | 0 | yaw rate, rad/s (limit ±1.0) |
| `--duration` | 4 | walk time, s (at most 30) |
| `--countdown` | 3 | delay before moving, s |

It refuses values outside those limits. Ctrl-C at any point sends a stop. If it reports no subscriber on `/api/sport/request`, the Go2 is not in sport mode.

### Option B — Quad-SDK joystick

Drives the stock controller with the same joystick, filtering and velocity limits a Quad-SDK controller gets, so both controllers receive matched commands.

On the **robot**, in the Quad-SDK container after `init_robot.sh`:

```bash
ros2 launch quad_utils go2_sport_bridge.py
```

On the **remote computer**:

```bash
ros2 launch quad_utils go2_sport_joy.py
```

Then use the PS3 controller as usual:

| Button | Stock controller action |
|---|---|
| Stand | stands up and enables velocity commands |
| Sit | stops and lies down |
| Safety | damps the motors |

Velocity commands are only forwarded after Stand has been pressed. If `cmd_vel` stops arriving for 0.5 s, the bridge stops the robot.

The bridge refuses to start if no motion service is active, which is what happens after `robot_driver` has run. Reboot the Go2, or pass `select_mode:=<name>` to select one.

To also keep a Quad-SDK-side record of the joystick commands, run the Quad-SDK logger on the remote; it now records the raw `cmd_vel`:

```bash
ros2 launch quad_utils logging.py namespace:=robot_1
```

### Option C — the Unitree remote

Drive with the stock Unitree remote. Nothing extra is needed; the recorder captures `/wirelesscontroller`.

## Where the bags end up

- **Jetson:** `/home/unitree/unitree_bags/unitree_stock_YYYYMMDD_HHMMSS[_label]/`. Kept after transfer; `prune` removes the ones already verified on the remote.
- **Remote:** `/home/rml_admin/ros2_ws/rosbags/unitree_stock/<same name>/`.

Each bag holds `metadata.yaml`, the `*.mcap` files (zstd-compressed, a new file every 5 minutes), `SHA256SUMS`, and a `recorder/` folder with a coverage report and logs.

## Checking and reading a bag

On the remote:

```bash
./go2_bag_remote.sh verify                   # newest bag; or verify <name>
cd ~/ros2_ws/rosbags/unitree_stock/<bag>
cat recorder/coverage.txt                    # topics discovered vs recorded
source /opt/ros/jazzy/setup.bash && ros2 bag info -v .
```

As a rate check, `/lowstate` and `/lowcmd` should each have about 500 messages per second of recording.

The velocity commands you sent are in the bag on `/api/sport/request`, and the stock controller's motor commands are on `/lowcmd`.

MCAP embeds the message definitions, so Foxglove Studio and Python (`pip install mcap-ros2-support`) can decode the `unitree_go` types without any Unitree packages. `ros2 bag play` and `ros2 topic echo` need the `unitree_go` message package sourced.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `no interface on 192.168.123.0/24` | The Go2 internal Ethernet is down. The Jetson should have `192.168.123.18`. |
| `image ... missing` | Run `go2_bag_recorder.sh build`. |
| `key-based SSH ... failed` | Redo the SSH key step for that direction. |
| Very few topics recorded | Check the Go2 is powered and booted: `ping 192.168.123.161`. |
| Bridge: "No motion service active" | `robot_driver` has run since boot. Reboot the Go2. |
| A bag was left unfinished by a crash | `go2_bag_recorder.sh recover` (the next `start` also does this). |

Recorder and transfer logs: `go2_bag_recorder.sh log [NAME]` on the Jetson, and `~/unitree_bags/.logs/`.
