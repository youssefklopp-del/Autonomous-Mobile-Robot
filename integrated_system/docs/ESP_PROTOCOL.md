# USB serial interface to the ESP32

Version 1, proposed interface. Connection confirmed by the user: **USB serial**.
Obstacle input confirmed by the user: **digital IR HIGH/LOW**.
No existing firmware source or wire format was supplied. The Pi driver is an
implementation of this document, not a claim of compatibility with arbitrary
ESP firmware. Basyouni must implement this contract or the Pi adapter must be
changed to match his actual contract before connecting motor power.

## Transport and framing

- Default 115200 baud, 8 data bits, no parity, 1 stop bit, no hardware flow control.
- Use `/dev/serial/by-id/...` on the Pi; USB enumeration such as `ttyUSB0` can change.
- Frame: `JSON_UTF8<TAB>CRC32_HEX<LF>`; maximum 1024 bytes including framing.
- CRC32 is the standard zlib/IEEE CRC32 over the exact JSON bytes, unsigned,
  eight hexadecimal digits. No carriage return. JSON output is compact and
  sorted by key in the reference encoder; firmware verifies the received bytes,
  so its own JSON serializer does not need to reproduce that ordering.
- Reject invalid CRC, duplicate JSON keys, oversized/incomplete frames, wrong
  protocol version, missing fields, invalid types and non-finite numbers.
- `protocol_cli.py encode` and `decode` generate/check reference packets.
  `validation/protocol_vectors.json` contains exact byte strings and hex values.

## Pi to ESP: command payload

```json
{"v":1,"type":"cmd","session":"host-uuid","seq":42,"enable":false,"v_mps":0.0,"w_radps":0.0,"ttl_ms":200}
```

| Field | Meaning |
|---|---|
| `v` | Protocol version, integer 1 |
| `session` | New random host session per driver process |
| `seq` | Strictly increasing command sequence within the session |
| `enable` | False means stop and disable actuation regardless of speed fields |
| `v_mps` | Body forward speed in m/s |
| `w_radps` | Counterclockwise body yaw rate in rad/s |
| `ttl_ms` | Maximum command lifetime; reference value 200 ms |

Firmware boots disabled. A new session must first be accepted with a disabled
zero command. For a new session, clear previous commands and sequence state.
Within a session reject duplicate/reversed sequences. Validate command limits
independently of Pi validation. Disabled frames remain accepted during faults
to request zero output. Do not automatically clear a physical E-stop or motor
fault on a new command/session. Require local repair/reset as appropriate.

Firmware needs its own monotonic watchdog: if no new accepted command arrives
within `min(ttl_ms, 200)` ms, command both wheel speeds to zero and disable the
drive. This must work when the Pi is killed, USB is unplugged or serial parsing
stalls. The Pi process cannot guarantee motor shutdown after losing power.

Commands are BODY speeds. Convert once, on the ESP:

`left_radps = (v_mps - w_radps * track_width_m / 2) / wheel_radius_m`

`right_radps = (v_mps + w_radps * track_width_m / 2) / wheel_radius_m`

Wheel PID, encoder feedback, motor direction and PWM remain firmware duties.
Positive forward commands must give positive signed counts on BOTH wheels.
Use matched saturation if a wheel limit is exceeded. Do not apply this
conversion again if the existing firmware already takes wheel setpoints;
adapt one side of the interface instead.

## ESP to Pi: digital IR feedback payload

```json
{
  "v": 1,
  "type": "feedback",
  "boot_id": "unique-per-esp-boot",
  "session": "host-uuid",
  "seq": 100,
  "ack": 42,
  "uptime_ms": 12340,
  "sample_ms": 12335,
  "left_ticks": 1440,
  "right_ticks": 1440,
  "gyro_z_radps": 0.0,
  "imu_valid": true,
  "sensor_kind": "ir",
  "obstacle_detected": false,
  "obstacle_valid": true,
  "front_m": null,
  "range_valid": false,
  "estop": false,
  "fault": ""
}
```

| Field | Required behavior |
|---|---|
| `boot_id` | Unique per boot, not a constant hardcoded board name |
| `session` | Echo the current accepted host session |
| `seq` | Strictly increasing telemetry sequence |
| `ack` | Sequence of the last command actually accepted by firmware |
| `uptime_ms` | Monotonic 64-bit firmware uptime, not a wrapping 32-bit counter |
| `sample_ms` | Acquisition time of this fresh sensor sample in the SAME clock |
| `left_ticks`, `right_ticks` | Signed cumulative int64 encoder counts; no reset during a session |
| `gyro_z_radps` | Fresh gyro rate transformed into robot Z-up axes, in rad/s |
| `imu_valid` | False on sensor failure, stale data or invalid calibration |
| `obstacle_detected` | True means obstacle, after normalizing the electrical polarity |
| `obstacle_valid` | False for an unusable/stale input; HIGH alone cannot diagnose a broken digital wire |
| `front_m` | Must be null for digital IR; never a guessed distance |
| `range_valid` | Must be false for digital IR |
| `estop`, `fault` | Physical safety/fault state; empty fault means none |

Send fresh feedback near 50 Hz. The host accepts at most 100 ms firmware
sample age and uses a 250 ms link/ack watchdog. `sample_ms` must advance with
new acquired samples. Do not refresh timestamps around cached failed sensors.
If sensors run at different rates, maintain their age/valid flags in firmware;
the common sample must not claim fresher data than its oldest required input.

The driver matches ACKs against commands actually sent recently in its current
session. Replayed telemetry cannot keep the link alive. A detected ESP reboot,
transport failure or armed command/feedback timeout latches a driver fault.
Restart the stack after diagnosis; re-enabling alone does not clear that latch.

## Digital IR calibration and polarity

Determine the actual sensor model, supply voltage, output voltage and whether
its output is active LOW. Check compatibility with ESP GPIO before wiring.
Electrical LOW/HIGH is converted on the ESP to the semantic boolean above;
the Pi never assumes active LOW. Configure debouncing at the source and test
with the actual cardboard/bag surfaces and lighting.

Digital IR supplies presence only. The controller's `ir_min_detection_m` is a
separately MEASURED conservative preview bound at a clear-to-blocked transition.
It is not a sensor reading. The controller requires clear input after enabling
before trusting a new detection. After detection, while the sensor remains
blocked, encoder/IMU travel reduces that conservative bound. A small remaining
bound triggers a stop. This estimate cannot detect an unobserved new obstacle
or prove free space beside the robot; validate the specified two-lane course
and the complete swept vehicle footprint.
An additional clear-to-blocked beam entry during CHANGE/SETTLE commands a
fault stop; it cannot safely establish a new preview bound while rotating.

The shipped software peer assumes **1.10 m** preview solely for a development
test. That number makes NO claim about the user's IR range. The physical
template contains null. With shipped illustrative dimensions/gains, the
conservative required preview is about 0.995 m. If the real sensor detects at
0.80 m, these settings must be rejected. Simply slowing the robot does not
eliminate the lane-change length and vehicle-footprint constraints. Redesign
and validate a suitable shorter manoeuvre, improve sensing, or obtain an
approved sensor configuration; do not enter a fabricated calibration.

## Optional ultrasonic/LiDAR feedback

The assignment requires ultrasonic or LiDAR. A compatible distance interface
is also supported: set `sensor_kind` to `range`, `range_valid` to the measured
quality flag and `front_m` to the actual finite distance. Keep the obstacle
boolean fields present. Set `controller.obstacle_sensor` to `range` in both
task profiles. Characterize min/max range, field of view, latency and surface
response, and update the diagnostic Range metadata in `nodes.py` for the real
sensor. A missing echo is not automatically a valid maximum-range reading.

## First USB verification

1. Confirm the firmware interface and motor watchdog with Basyouni.
2. Keep the drive mechanically isolated. Find the persistent device path:

   ```bash
   ls -l /dev/serial/by-id/
   python3 tools/esp_usb_probe.py --port /dev/serial/by-id/YOUR_DEVICE --seconds 10
   ```

3. The probe sends ONLY disabled zero commands. Check at least 20 fresh valid
   telemetry packets, advancing ACKs, encoder signs while rotating wheels by
   hand, gyro sign when turning left and normalized IR booleans.
4. Bad-frame counts should remain zero on a stable link. Wrong/missing protocol
   output requires a firmware/adapter fix, not a larger watchdog timeout.
5. Validate PID and watchdog behavior independently on the ESP before floor runs.
