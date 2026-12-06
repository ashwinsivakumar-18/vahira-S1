# vahira_hardware

ros2_control `SystemInterface` (`vahira_hardware/VahiraSystemHardware`) for the Vahira-S1 hub motors on a
CiA 402 servo drive over CANopen (Linux SocketCAN). No external CANopen library.

| Layer | File |
|---|---|
| SocketCAN raw socket | `socket_can.{hpp,cpp}` |
| CANopen master: NMT, SYNC, heartbeat, SDO download | `canopen_master.{hpp,cpp}` |
| CiA 402 state machine + unit conversion | `cia402.{hpp,cpp}` (unit tested) |
| ros2_control plugin | `vahira_system.{hpp,cpp}` |

**Lifecycle** — configure: open CAN · activate: NMT pre-op → mode / accel / heartbeat consumer / 0x6007 →
PDO mapping → NMT start → walk to *Operation Enabled* (timeout → ERROR) · read: drain TPDOs, EMCY, watchdog ·
write: RPDO per axis + SYNC + heartbeat · deactivate: zero velocity, shutdown, NMT pre-op.

**PDOs** (slot s per axis; COB-ID + node id): RPDO(s+1) `0x6040 cw, 0x60FF target`, TPDO(2s+1) `0x6041 sw, 0x6064 pos`,
TPDO(2s+2) `0x606C vel`, all synchronous (type 1). Set `configure_pdo:=false` to keep the drive's own mapping (COB-IDs must then match).

**Parameters**: see `config/drive_defaults.yaml` (set in `vahira_bringup/urdf/vahira.ros2_control.xacro`).

**Test without hardware**
```bash
ros2 run vahira_bringup setup_can.sh vcan0
ros2 run vahira_hardware fake_cia402_drive.py --iface vcan0 --node 1
ros2 launch vahira_bringup vahira.launch.py mode:=real can_interface:=vcan0
candump vcan0          # see SYNC / PDO traffic
```

**First power-up on the robot** (wheels off the ground): set encoder counts, velocity unit and bitrate from the
drive manual; `candump can0` while activating; command 0.1 m/s and check both wheels turn forward (else flip `*_invert`).
