# amiga_lora

The LoRa transport for the Amiga: a ROS2 bridge that owns the serial port to
the radio, the frame format and airtime model it relies on, and a simulated
shared medium so the same bridge runs in Gazebo without radios. The shared
pieces (`ring_queue.py`, `serial_link.py`) live here because the bridge is
their only user.

What the bytes on `/lora/rx` and `/lora/tx` mean is not this package's
business: `LoRaFrame.data` is opaque here. A coordination codec and reliable
delivery can be layered on top (the coordination stack does, in its own
repository), and nothing in this package depends on them.

## LoRa bridge

A ROS2 node that owns the serial port to the LoRa Arduino and exposes the radio
as two topics of opaque framed bytes. An identical instance runs on every robot.

```
ros2 launch amiga_lora lora_bridge.launch.py serial_port:=/dev/ttyUSB0
```

### Interface

| topic | type | direction |
| --- | --- | --- |
| `/lora/tx` | `amiga_interfaces/LoRaFrame` | in - a payload to transmit |
| `/lora/rx` | `amiga_interfaces/LoRaFrame` | out - one validated payload received |

`LoRaFrame.data` is an opaque byte array. `rssi`/`snr` are only meaningful when
`has_link_stats` is true, which current firmware never sets - subscribers must
tolerate their absence.

### Scope

This node knows about **frames, CRC and queues**, and nothing about what the
bytes mean. No message types, no task IDs, no ACKs, no dedup, no retries, no
sequence numbers. Those belong to the [codec](#coordination-codec), reliability
and coordinator layers above it. The test for whether a change belongs here: it
would work unchanged if
we shipped weather data instead of coordination messages.

Fragmentation is deliberately absent too - an oversized payload is rejected, not
split, because reassembly is a higher layer's problem.

### Concurrency

The radio is half-duplex and slow, and nothing upstream may ever block on a
serial write. Three threads around two bounded queues:

```
/lora/tx callback --> [tx ring] --> writer thread --> serial
serial --> reader thread --> [rx ring] --> publisher thread --> /lora/rx
```

The subscription callback only enqueues and returns, so a behaviour-tree tick
that publishes to `/lora/tx` returns instantly whether or not the radio is
mid-transmit. This is asserted directly in
`test_tx_callback_never_blocks_while_the_writer_is_wedged`, which wedges the
writer on a serial port nobody drains and then measures 3000 callbacks.

Overflow is a named policy, not an accident. `tx_overflow_policy` defaults to
`drop_oldest`, because a stale coordination message is worthless; `drop_newest`
is available where order beats freshness.

### Transmit priority

The outbound ring is priority-ordered; the inbound one is plain FIFO. Only the
outbound one is a real bottleneck: while the modem is busy it stops draining the
serial port, the write blocks, and frames pile up here. Whichever frame is at the
head when the port frees up gets the channel — so on a half-duplex radio the
order of this queue decides whether an ACK beats the sender's retransmit timer.

Two classes, `urgent` and `bulk`. ACK and GRANT are urgent because they are the
two messages that hold task ownership together; everything else is repeated by
the coordinator on its own schedule or is cheap to lose. Which message gets which
class is decided in
`amiga_comms/reliability/priority.py`, in
[amiga-ros2-coordination](https://github.com/ucmercedrobotics/amiga-ros2-coordination), and rides
on the `LoRaFrame.priority` field, so the bridge orders its queue by sorting on
an integer and still never reads a payload byte.

FIFO holds *within* a class, so a retransmit never overtakes the original it
repeats. Capacity is shared across classes, and **bulk can never displace
urgent** — under either overflow policy the victim is chosen from the least
urgent occupied band, or the newcomer is refused. `tx_dropped_urgent` and
`tx_dropped_bulk` in the stats line say which traffic a busy queue shed.

This is ordering only. Nothing here paces, budgets or rate-limits the link;
frames go out as fast as the radio accepts them.

### Parameters

| parameter | default | notes |
| --- | --- | --- |
| `serial_port` | `/dev/ttyUSB0` | device path of the LoRa Arduino |
| `baud` | `115200` | **assumed** - must match firmware `Serial.begin()` |
| `max_payload_bytes` | `200` | **assumed** - see the dwell-time discussion in the contract |
| `tx_queue_depth` | `32` | outbound ring capacity, in frames; one budget shared across priority classes |
| `rx_queue_depth` | `64` | inbound queue capacity, in frames |
| `tx_overflow_policy` | `drop_oldest` | or `drop_newest`; applies within a priority class |
| `rx_overflow_policy` | `drop_oldest` | or `drop_newest` |
| `rx_link_stats` | `none` | or `header`, once firmware reports RSSI/SNR |
| `read_timeout_sec` | `0.1` | |
| `write_timeout_sec` | `1.0` | on expiry the frame is dropped; the port stays open |
| `reconnect_period_sec` | `2.0` | retry interval for a missing port |
| `stats_period_sec` | `30.0` | counters log line; `0` disables |

`baud` and `max_payload_bytes` are host-side assumptions pending firmware repo
access. See [docs/lora_frame_contract.md](docs/lora_frame_contract.md).

### Wire format

Fully specified in [docs/lora_frame_contract.md](docs/lora_frame_contract.md).
In brief: `COBS(length || body || crc8(body)) || 0x00`, with CRC-8/ATM. The
contract is symmetric, which is what lets two bridge instances talk to each
other over a pty pair with no radio in the loop.

The frame CRC exists because the LoRa PHY protects the *air* link but nothing
protects the USB/UART hop. Its only job is to turn a flipped bit into a dropped
frame rather than a published bad one.

### Tests

All run without a radio:

```
colcon build --packages-select amiga_interfaces amiga_lora
source install/setup.bash
python3 -m pytest amiga_lora/test/ -q
```

`test_framing.py`, `test_ring_queue.py` and `test_airtime.py` need no ROS at
all. The node tests build their own virtual serial ports in-process
(`test/conftest.py`), which is the pure-Python equivalent of
`socat -d -d pty,raw,echo=0 pty,raw,echo=0` - same topology, no external
dependency.

## Simulated LoRa

For Gazebo, CI, or any run without radios. `lora_sim` hands every robot a serial
device that behaves like the host side of its own LoRa modem and carries frames
between them. It models exactly two things a socat pty pair does not: broadcast
minus the sender, and real time on air (including the modem going deaf to its
serial port while transmitting, which is what makes the bridge's backpressure
path testable at all).

```
ros2 launch amiga_lora lora_sim.launch.py robots:=robot1,robot2,robot3
```

The bridge is unchanged and unaware - same node, same parameters, same topics.
Only `serial_port` differs, and each robot's is `/tmp/amiga_lora_sim/<robot>`.
Launch order does not matter: a bridge whose port does not exist yet retries
until the sim creates it.

Full details, the parameter table, and what is deliberately *not* modelled are in
[docs/lora_sim.md](docs/lora_sim.md). Nothing on a real robot should launch it.

## Not done yet (blocked on firmware repo access)

- Aligning the Arduino firmware to this frame contract.
- Confirming `baud` and `max_payload_bytes` against the firmware.
- Making the firmware prepend RSSI/SNR, then switching `rx_link_stats` to
  `header`.
- The real-radio test: two machines, two radios, echo blobs across, log RSSI/SNR.
