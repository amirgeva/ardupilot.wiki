This fork adds a new serial protocol that is used for high frequency telemetry and control, by using a compact and customizable way to request and get sensor readings at 100hz, in addition to sending RC overrides at the same rate.
This protocol attempts to reduce the overhead needed by using Mavlink for the same purpose.

By using one of the extra serial ports on the Pixhawk (e.g. Serial4), a companion computer (e.g. ODroid) can get better control over the Pixhawk.

The protocol includes a fixed 4 byte header, used for synchronization (in case of lost characters), and a CRC16 suffix to verify message correctness.

## Commands
Commands sent to the Pixhawk are always 64 bytes long, and currently contain either a Requests message or a RC-Override message.

### Requests Command

+-----------+--------+
| Bytes     | Value  |
+-----------+--------+
|           |        |
+-----------+--------+