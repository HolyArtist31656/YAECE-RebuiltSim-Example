# Waypoint C HIL Bench Provisioning Pack (Team 2181)

Hardware-in-the-loop (HIL) bring-up configs and ARM64 profiling scripts for FRC Team 2181 (`10.21.81.0/24` FMS subnet).

## Static IP Map (`10.21.81.0/24`)

| Host | Static IP | Role |
| --- | --- | --- |
| SystemCore CM5 (or Desktop NT4 Host) | `10.21.81.2` | WPILib 2027 NT4 Server, YAECE/YAPL/YAMS robot loop |
| Orange Pi 5 Pro Node 1 | `10.21.81.11` | PhotonVision rear/side AprilTags (RF disabled) |
| Orange Pi 5 Pro Node 2 | `10.21.81.12` | Synapse YOLO + depth + static-CAD subtraction (RF disabled) |
| Meta Quest 3S (USB-C Eth Hub) | `10.21.81.13` | QuestNav 120 Hz VIO + forward AprilTags (Wi-Fi/BT disabled via `adb`) |
| FMS / Radio Gateway | `10.21.81.1` | Default gateway |

## Quick Bring-Up Checklist

1. Apply `netplan/opi5-node1-photonvision.yaml` to Node 1 and `netplan/opi5-node2-synapse.yaml` to Node 2.
2. Install `systemd/yaece-photonvision.service` (Node 1) and `systemd/yaece-synapse.service` (Node 2) so `rfkill block all` runs before launch.
3. Connect Quest 3S via the Cable Matters USB-C Ethernet + PD hub and run `sh hil/scripts/quest3s_disable_rf_and_check.sh`.
4. Verify connectivity across all nodes with `sh hil/scripts/bench_preflight_check.sh`.
5. Run ARM64 GC/latency profiling on OPi5 Pro or SystemCore CM5 with `sh hil/scripts/profile_arm64_systemcore.sh`.
