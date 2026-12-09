# amiga_ros2_comms

Coordination messaging for the Amiga fleet, on top of the LoRa transport in
[`amiga_lora`](../amiga_lora): the **coordination codec**
(`amiga_ros2_comms/codec/`) that gives the transport's opaque bytes a meaning,
and the **reliability layer** (`amiga_ros2_comms/reliability/`) that makes them
arrive, and arrive once.

```
firmware -> serial bridge -> codec -> reliability -> coordinator
            (amiga_lora)     (codec/)  (reliability/)  (amiga_ros2_coordinator)
```

The coordinator above it lives in its own package,
[`amiga_ros2_coordinator`](../amiga_ros2_coordinator), and consumes this one
in-process.

## Coordination codec

`amiga_ros2_comms/codec/` turns a typed coordination message into one packet of
bytes and back. It is a **pure library, not a node** — no ROS, no serial, no
radio — so it imports and unit-tests anywhere.

```python
from amiga_ros2_comms.codec import (
    Capability, Heartbeat, Target, cap_mask, decode, encode, target_fields,
)

packet = encode(Heartbeat(
    src=3, seq=1024,
    cap_mask=cap_mask(Capability.MOVE_TO_TREE_ID, Capability.SAMPLE_LEAF),
    **target_fields(Target.gps(37.366449, -120.423065)),
    battery=88, cur_task=0,
))                                  # 18 bytes
msg = decode(packet)                # Heartbeat(...)
```

Six built message types. Five of them — HEARTBEAT, TASK_ANNOUNCE, BID, GRANT,
ACK — are 7 to 19 bytes, each fitting a single LoRa payload with room to spare
even at SF10. The sixth, FREEFORM (`0x07`), carries free text about a task and
is the one variable-length type: 9 bytes of header plus a slice of UTF-8, split
across several packets by the reliability layer. `0x06` is a retired gap where
HAZARD used to be.

The vocabulary is not invented. A `Capability` is a **behaviour-tree action
type** — the elements of `ActionGroup` in
[`amiga_btcpp.xsd`](../amiga_ros2_behavior_tree/schemas/amiga_btcpp.xsd), which
is the schema the mission planner writes against and `bt_runner` refuses a
mission for violating. A `Target` is a place the tree can actually name: a tree
index, an aisle index, a GPS fix, or nothing at all for work like `SampleLeaf`
that happens wherever the robot is standing.

Full byte layouts, enums, quantization and error taxonomy are in
[docs/codec_message_vocabulary.md](docs/codec_message_vocabulary.md).

### Scope

Field layout, quantization and the type tag. **Nothing about delivery.** No
ACKs, no retransmit, no dedup, no fragmentation, no coordination policy;
`encode` and `decode` are pure functions that remember nothing between calls.

The header carries `(src, seq)` so the reliability layer can dedup and ACK on
it later, but this layer never interprets those bytes — it packs and unpacks
them and stops. An oversized message is rejected, never split, for the same
reason the bridge rejects an oversized payload: a fragmentation scheme without
sequence recovery corrupts messages instead of dropping them.

## Reliability layer

`amiga_ros2_comms/reliability/` turns the fire-and-forget radio into something
task ownership can stand on. It wires the codec to the bridge's topics and gives
the coordinator a three-item contract: send reliably, send best-effort, receive
exactly once.

```
ros2 launch amiga_ros2_comms lora_reliability.launch.py node_id:=3
```

### The core rule: reliability follows addressing

| addressing | types | delivery |
| --- | --- | --- |
| **unicast** | GRANT | **reliable** — ACK + bounded retransmit |
| **broadcast** | HEARTBEAT, TASK_ANNOUNCE, BID, HAZARD | **best-effort** — sent once |

You cannot cleanly ACK a broadcast from a set of receivers nobody has
enumerated, so reliability for those is repetition by the coordinator plus
receiver-side dedup here. Losing a GRANT, by contrast, double-assigns or orphans
a task, so the winner must confirm it. GRANT carries no `dst` — its `winner_id`
*is* the address.

Addressed is not private: a GRANT is still overheard by non-winners and
delivered up to them (deduped, unACKed), which is how losing bidders learn the
auction closed.

### Interface

```python
future = reliability.send_reliable(dst, msg)   # -> Future[DELIVERED | FAILED]
reliability.send_broadcast(msg)                # returns immediately
reliability.set_on_deliver(callback)           # deduplicated inbound, once each
```

`DELIVERED` means a specific robot acknowledged a specific `(src, seq)`. That is
the signal the coordinator uses to enforce *unassigned-until-ACKed* — this layer
provides it and does **not** make the ownership decision.

The coordinator consumes this in-process (add the node to its executor) rather
than over a ROS service: the interface carries typed codec messages, and
re-encoding those into `.msg` files to cross a process boundary that does not
exist would buy a serialization hop and a second failure mode.

### Scope

**Message IDs, ACKs, retransmit timers, a dedup cache, a transmit-ordering
label, and the splitting and reassembly of notes.** No bidding, no arbitration,
no ownership decisions, no LLM — if a change involves *deciding* something it
belongs in the coordinator.

Fragmentation applies to notes and nothing else; every other built message is
one packet by construction. Notes are broadcast and therefore unACKed, so one
that loses a fragment is dropped rather than repaired — acceptable only because
the announcement a note accompanies carries the requirement by itself.

### Retransmit timing

`retransmit_timeout_sec` must exceed the round trip **on air** — the message's
time on air plus the ACK's — or retransmits go out while the first ACK is still
in flight and congest a half-duplex channel. Time on air doubles per spreading
factor (82 ms round trip at SF7, 2.15 s at SF12), so no one default spans the
range: the shipped **3.0 s** clears SF7–SF10, and the node checks the configured
value against `spreading_factor` at startup and warns rather than letting it be
discovered as a retransmit storm.

Full parameter table, the inbound path, and the bounds worth knowing (`seq`
wrap, dedup TTL and capacity) are in
[docs/reliability_layer.md](docs/reliability_layer.md).

### Tests

The engine has no ROS in it — the clock is injected and the link is a callable —
so whole retransmit campaigns and minutes of TTL behaviour run in microseconds
with no sleeping. Loss is a predicate the test writes, not a probability, so
every run drops exactly the frame the test meant.

```
python3 -m pytest amiga_ros2_comms/test/test_reliability.py -q
```

`test_reliability_node.py` adds what only a running node can show, including a
GRANT crossing the **whole transport spine**: two reliability nodes, two
bridges, one virtual serial pair, nothing mocked but the radio.


## Next layer up

The **coordinator** is built, in
[`amiga_ros2_coordinator`](../amiga_ros2_coordinator): the contract-net state
machine (announce, bid, grant, confirm) with both roles, and the two LLM
invocation points now backed by real agents in `amiga_shedding_agents` by default
(stubbable behind the same interfaces for tests and bench runs). It uses
exactly what this package offers — `send_reliable` to hold task ownership
consistent, `send_broadcast` for heartbeats, announcements and bids, and
once-only delivery inbound — and owes the transport nothing but a decision
about what to send.

Its `coordinator` executable runs a `ReliabilityNode` in its own process, so do
not launch `lora_reliability.launch.py` alongside it.

Still deferred below it, deliberately: **forward error correction for notes**.
A note that loses a fragment is dropped, and the rate at which that happens is
the measurement, not a defect to engineer around.
