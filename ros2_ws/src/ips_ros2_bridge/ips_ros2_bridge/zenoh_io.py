"""Zenoh side of the bridge: session, the ws_ips key expression, key parsing.

ws-ips publishes every topic on a 5-segment sb key
``<device>/<workspace>/<module>[-<instance>]/<transport>/<topic>``, for example
``elcom/ws_ips/ips_track/zenoh/cube_poses`` (singleton) and
``elcom/ws_ips/ips_detect-sb00/zenoh/markers`` (one per camera instance).

The bridge declares ONE subscriber on ``<device>/ws_ips/*/zenoh/*``. In Zenoh
1.x key expressions ``*`` matches exactly one whole chunk, so the module chunk
matches both ``ips_track`` and ``ips_detect-sb00`` (``ips_detect-*`` would be
invalid; ``$*`` is the intra-chunk wildcard), and every topic any ws_ips module
publishes over Zenoh, now or later, is received. It is narrower than
``ws_ips/**`` on purpose: only 5-segment sb pub/sub keys can be parsed.
"""

import json
import os
from dataclasses import dataclass

import zenoh

WORKSPACE = "ws_ips"
TRANSPORT = "zenoh"


def key_expr(device):
    """``<device>/ws_ips/*/zenoh/*``; ``device`` ``*`` matches any device."""
    return f"{device}/{WORKSPACE}/*/{TRANSPORT}/*"


@dataclass(frozen=True)
class TopicKey:
    device: str
    workspace: str
    module: str
    instance: str | None
    transport: str
    topic: str


def parse_key(key):
    """Split an sb wire key; ``ips_detect-sb00`` -> module ``ips_detect``, instance ``sb00``.

    Returns None when the key does not have the five sb segments.
    """
    parts = str(key).split("/")
    if len(parts) != 5 or not all(parts):
        return None
    device, workspace, module_chunk, transport, topic = parts
    module, sep, instance = module_chunk.partition("-")
    return TopicKey(device, workspace, module, instance if sep else None, transport, topic)


def endpoints_from_env():
    """``ZENOH_CONNECT=tcp/192.168.1.10:7447,tcp/...`` -> list of endpoints (may be empty)."""
    raw = os.environ.get("ZENOH_CONNECT", "")
    return [e.strip() for e in raw.split(",") if e.strip()]


def make_config(endpoints):
    """Build the default config (peer, multicast scouting) unless endpoints are given.

    With endpoints the session runs in client mode and connects only to them
    (normally the IPS server's Zenoh router, which routes the ws_ips topics);
    this also works where multicast does not, for example across subnets.
    """
    conf = zenoh.Config()
    if endpoints:
        conf.insert_json5("mode", json.dumps("client"))
        conf.insert_json5("connect/endpoints", json.dumps(endpoints))
    return conf


def open_session(endpoints):
    zenoh.init_log_from_env_or("error")
    return zenoh.open(make_config(endpoints))


def subscribe(session, expr, sink):
    """Declare the subscriber; ``sink(key, encoding, payload)`` gets each PUT sample.

    ``sink`` is called on a Zenoh thread with plain ``str, str, bytes``; it must
    only hand the data over (the node queues it for the rclpy executor).
    """

    def on_sample(sample):
        if sample.kind != zenoh.SampleKind.PUT:
            return
        sink(str(sample.key_expr), str(sample.encoding), sample.payload.to_bytes())

    return session.declare_subscriber(expr, on_sample)
