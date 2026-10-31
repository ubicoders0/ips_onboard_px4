"""Zenoh side of the bridge: the subscription key, key and encoding parsing,
and the session whose callback feeds a queue.

ws-ips publishes on ``<device>/ws_ips/<module>[-<instance>]/zenoh/<topic>``
and stamps every sample with ``application/protobuf;ros2/<pkg>/<Msg>``.
"""

import json
import queue
from collections import namedtuple
from typing import List, Optional, Tuple

import zenoh

WORKSPACE = "ws_ips"
TRANSPORT = "zenoh"
PROTOBUF_MIME = "application/protobuf"

# One parsed five-segment key. `instance` is None for a singleton module.
TopicKey = namedtuple("TopicKey", "device workspace module instance transport topic")

# What the Zenoh callback hands to the main thread: (key, encoding, payload).
Sample = Tuple[str, str, bytes]


def subscription_key(device):
    # type: (str) -> str
    """``<device>/ws_ips/*/zenoh/*``: every Zenoh topic of every ws_ips module.

    A Zenoh ``*`` matches exactly one whole chunk, so the module chunk matches
    singleton (``ips_track``) and instanced (``ips_detect-sb00``) modules alike,
    and the trailing ``*`` keeps to the five-segment topic form. sb service keys
    (``.../<module>/zenoh/service/...``) have more chunks and stay out; ``**``
    would take them in.
    """
    return "%s/%s/*/%s/*" % (device, WORKSPACE, TRANSPORT)


def parse_key(key):
    # type: (str) -> Optional[TopicKey]
    """Split a five-segment key; the module chunk splits at its first ``-``
    (sb module names have none, instance ids may)."""
    parts = key.split("/")
    if len(parts) != 5 or not all(parts):
        return None
    device, workspace, module_chunk, transport, topic = parts
    module, _, instance = module_chunk.partition("-")
    return TopicKey(device, workspace, module, instance or None, transport, topic)


def protobuf_type(encoding):
    # type: (str) -> Optional[str]
    """``application/protobuf;ros2/custom/CubePoses`` -> ``ros2/custom/CubePoses``;
    None for any other encoding."""
    mime, _, schema = encoding.partition(";")
    return schema if mime == PROTOBUF_MIME and schema else None


def connect_endpoints(value):
    # type: (Optional[str]) -> List[str]
    """``ZENOH_CONNECT`` (comma-separated, e.g. ``tcp/192.168.1.10:7447``) as a list."""
    return [e.strip() for e in (value or "").split(",") if e.strip()]


class ZenohInput(object):
    """One Zenoh session with one subscriber on ``key_expr``.

    The callback runs on Zenoh's threads and only enqueues
    ``(key, encoding, payload)``; the main thread decodes and publishes. When
    the queue is full the new sample is dropped and counted.
    """

    def __init__(self, key_expr, endpoints, maxsize=256):
        # type: (str, List[str], int) -> None
        self.queue = queue.Queue(maxsize)  # type: queue.Queue
        self._dropped = 0
        config = zenoh.Config()  # default: peer mode, multicast scouting
        if endpoints:
            config.insert_json5("connect/endpoints", json.dumps(endpoints))
        self._session = zenoh.open(config)
        self._subscriber = self._session.declare_subscriber(key_expr, self._on_sample)

    def _on_sample(self, sample):
        # type: (zenoh.Sample) -> None
        item = (str(sample.key_expr), str(sample.encoding), sample.payload.to_bytes())
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            self._dropped += 1

    def take_dropped(self):
        # type: () -> int
        """Samples dropped on a full queue since the last call."""
        dropped, self._dropped = self._dropped, 0
        return dropped

    def close(self):
        # type: () -> None
        self._subscriber.undeclare()
        self._session.close()
