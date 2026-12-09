#!/usr/bin/env python3
"""Shared wire vocabulary for the coordination codec.

Every tag, enum, sentinel and quantization constant lives here and nowhere else.
Both the encoder and the decoder import from this module, which is the only
reason they cannot drift apart. A firmware or non-Python peer implementing the
same protocol should treat this file as the normative table.

**Where the vocabulary comes from.** Not from a guess about what an orchard
robot might do. ``Capability`` is the ActionGroup of
``amiga_ros2_behavior_tree/schemas/amiga_btcpp.xsd`` -- the schema the mission
planner writes against, the arbiter validates against, and ``bt_runner`` refuses
a mission for violating. ``Target`` is the set of places a BT leaf can actually
name. If the schema gains an action, this file gains a bit; if it does not, the
fleet cannot announce work nobody can execute.

Pure data. No ROS, no serial, no I/O -- reading the schema off disk belongs to
whoever configures a robot, not here.
"""

from enum import IntEnum

# The behaviour-tree vocabulary -- capabilities, targets, reason codes, task id
# and priority ranges -- lives in the core replanning package, where the
# mission planner uses it without this codec. Re-exported here unchanged:
# every integer value below is still part of this wire format.
from amiga_bt_replanning.mission.vocabulary import (  # noqa: F401
    CAP_MASK_BITS,
    CAPABILITY_BY_ELEMENT,
    GPS_SCALE,
    INDEX_MAX,
    PRIORITY_MAX,
    TARGET_WORD_MAX,
    TARGET_WORD_MIN,
    TASK_ID_MAX,
    XML_ELEMENT,
    Capability,
    ReasonCode,
    Target,
    TargetKind,
    cap_mask,
    capabilities_in,
    has_capabilities,
    has_capability,
)

# --------------------------------------------------------------------------
# Framing-independent wire conventions
# --------------------------------------------------------------------------

# Big-endian / network order, everywhere, no exceptions. Note this deliberately
# differs from the little-endian link-stats header in lora/framing.py: that
# header is dictated by the modem firmware contract, while this vocabulary is
# ours to define and network order is the portable default for a protocol other
# implementations will have to read.
BYTE_ORDER = ">"

# tag:1, src:1, seq:2
HEADER_FORMAT = BYTE_ORDER + "BBH"
HEADER_BYTES = 4

# Budget for one encoded message. Every built type must fit in a single LoRa
# payload -- there is no fragmentation at this layer and never will be, so a
# message that does not fit is a design error rather than something to split.
# The bridge's own max_payload_bytes (200 by default) is the transport ceiling;
# this much tighter number is the design rule that keeps messages single-packet
# even at a high spreading factor.
#
# FREEFORM does not break the rule, it obeys it per fragment: one *fragment* is
# one message is one packet, and the splitting happens a layer up in
# reliability/notes.py. Nothing here ever produces two packets from one call.
DEFAULT_MAX_PAYLOAD_BYTES = 50


class MessageType(IntEnum):
    """The tag byte. Values are frozen once shipped -- never renumber."""

    HEARTBEAT = 0x01
    TASK_ANNOUNCE = 0x02
    BID = 0x03
    GRANT = 0x04
    ACK = 0x05
    # 0x06 was HAZARD. Retired, and deliberately not reused: nothing in this
    # system ever detected or published a hazard, so the type described a
    # capability the robot does not have. Decoding 0x06 now reports an
    # unallocated tag, which is the truth.
    #
    # One fragment of a *note*: free text bound to a task_id. The only type
    # with a variable-length field, and the only one a sender may emit more
    # than one of per logical message. See messages.Freeform.
    FREEFORM = 0x07


#: Tags that are allocated but not implemented. Encoding one is refused;
#: decoding one is a distinct error from an unallocated tag.
#:
#: Empty now that FREEFORM is built. Kept, along with ReservedMessageType, as
#: the mechanism rather than as a list with one entry: the next tag we allocate
#: ahead of implementing it wants exactly this treatment, and a peer running
#: ahead of us should hear "not yet" instead of "never heard of it".
RESERVED_TYPES: frozenset = frozenset()


# --------------------------------------------------------------------------
# Sentinels
# --------------------------------------------------------------------------

#: ``cur_task``/``task_id`` of 0 means "none" -- idle, or a task nobody owns.
TASK_NONE = 0

#: Robot ID 0 means "no robot". Real IDs are 1..255. The codec packs whatever it
#: is given; this is a fleet convention, not something the codec enforces.
ROBOT_ID_NONE = 0


# --------------------------------------------------------------------------
# Field ranges and quantization
# --------------------------------------------------------------------------

# Sender ID and sequence number. (src, seq) is the globally unique message ID.
# The codec packs and unpacks them and does nothing else with them -- dedup,
# ACK tracking and retransmit are all the reliability layer's business.
SRC_MAX = 0xFF
SEQ_MAX = 0xFFFF


#: Battery charge, whole percent. 0..100, not 0..255 -- a percent that can read
#: 200 is a percent nobody can sanity-check.
BATTERY_MAX = 100


#: Bid cost. Unitless, *lower is better*. Whatever scalar the bidder minimises
#: (time, energy, detour); only comparable between bids on the same task.
COST_MAX = 0xFF

# ETA carried in one byte. At 1 s/LSB that would cap at 255 s, which is under
# five minutes and shorter than a great many orchard traverses -- a robot would
# have to either lie or overflow. 4 s/LSB buys 17 minutes for the same byte, and
# 4 s of slop on an ETA that size is not a number anyone was going to act on.
# Encoding rounds half-up; worst-case error is ETA_RESOLUTION_S / 2 = 2 s.
ETA_RESOLUTION_S = 4
ETA_MAX_S = 0xFF * ETA_RESOLUTION_S  # 1020 s == 17 min


# --------------------------------------------------------------------------
# Notes: free text bound to a task
# --------------------------------------------------------------------------

#: Distinguishes two notes about the same task from the same sender, so their
#: fragments cannot interleave into one plausible-looking sentence. Wraps; the
#: reassembler only needs consecutive notes to differ, not all-time uniqueness.
NOTE_ID_MAX = 0xFF

#: Fragment index and count both live in one byte, but the real cap is
#: MAX_NOTE_FRAGMENTS below.
FRAG_MAX = 0xFF

#: How many fragments one note may be split into.
#:
#: A bound, not an airtime budget -- nothing here paces or meters the link. It
#: exists so a single note cannot become a hundred-packet monologue that starves
#: an auction it was supposed to inform, and so a receiver's reassembly buffer
#: has a size that can be stated. At the 50-byte design budget a fragment
#: carries 41 text bytes, so 8 fragments is about 328 characters: a couple of
#: sentences, which is the length the examples driving this feature actually
#: are.
MAX_NOTE_FRAGMENTS = 8
