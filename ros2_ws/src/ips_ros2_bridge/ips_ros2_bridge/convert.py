"""Wire tag -> message classes, and a generic protobuf -> ROS 2 message copy.

sb stamps every Zenoh sample with ``application/protobuf;<style>/<pkg>/<Msg>``.
The protobuf class is ``<pkg>.<Msg>_pb2.<Msg>`` (modules compiled from
``messages/`` with include root ``messages/``). The ROS class is
``ips_msgs.msg.<Msg>`` for the ``custom`` package (its mirror, see
``ros2_ws/src/ips_msgs``) and ``<pkg>.msg.<Msg>`` otherwise, since the standard sb
messages mirror ROS 2 packages one to one.

The copy matches fields by name and recurses into nested messages, so
``builtin_interfaces/Time`` (sec, nanosec), ``std_msgs/Header`` and the custom
types need no special cases. Rules:

- scalars are copied; numeric sequences become ``array.array`` with the ROS
  field's typecode (what rclpy stores and serialises for ``float64[]`` etc.);
- an unset proto3 sub-message leaves the ROS field at its default message;
- ROS fields missing from the proto stay default; proto fields missing from the
  ROS message are ignored.

Only the message classes are needed (no rclpy node), so this is unit-testable.
"""

import array
import functools
import importlib

PROTOBUF_MIME = "application/protobuf"

# The proto package whose ROS mirror lives in ips_msgs instead of a same-named package.
CUSTOM_PKG = "custom"
CUSTOM_ROS_PKG = "ips_msgs"


def parse_wire_tag(tag):
    """``application/protobuf;ros2/custom/CubePoses`` -> ``("custom", "CubePoses")``.

    Raises LookupError for any other encoding or a malformed type.
    """
    mime, _, schema = tag.partition(";")
    if mime != PROTOBUF_MIME:
        raise LookupError(f"encoding {tag!r} is not {PROTOBUF_MIME};<style>/<pkg>/<Msg>")
    parts = schema.split("/")
    if len(parts) != 3 or not all(parts):
        raise LookupError(f"encoding {tag!r} does not name <style>/<pkg>/<Msg>")
    return parts[1], parts[2]


def resolve_types(tag):
    """Return ``(protobuf_class, ros_class)`` for a wire tag, or raise LookupError."""
    pkg, name = parse_wire_tag(tag)
    pb_module = f"{pkg}.{name}_pb2"
    ros_pkg = CUSTOM_ROS_PKG if pkg == CUSTOM_PKG else pkg
    try:
        pb_cls = getattr(importlib.import_module(pb_module), name)
    except (ImportError, AttributeError) as e:
        raise LookupError(f"no protobuf class {pb_module}.{name} ({e})") from None
    try:
        ros_cls = getattr(importlib.import_module(f"{ros_pkg}.msg"), name)
    except (ImportError, AttributeError) as e:
        raise LookupError(f"no ROS 2 message {ros_pkg}/msg/{name} ({e})") from None
    return pb_cls, ros_cls


@functools.lru_cache(maxsize=None)
def _ros_fields(ros_cls):
    return tuple(ros_cls.get_fields_and_field_types().items())


@functools.lru_cache(maxsize=None)
def _element_class(ros_type):
    """``sequence<ips_msgs/CubePose>`` / ``pkg/Msg[3]`` -> the element message class."""
    t = ros_type
    if t.startswith("sequence<"):
        t = t[len("sequence<"):-1].split(",")[0].strip()
    pkg, _, name = t.split("[")[0].partition("/")
    return getattr(importlib.import_module(f"{pkg}.msg"), name)


def proto_to_ros(pb_msg, ros_cls):
    """Build a ``ros_cls`` instance from the protobuf message ``pb_msg`` by field name."""
    ros_msg = ros_cls()
    pb_fields = pb_msg.DESCRIPTOR.fields_by_name
    for name, ros_type in _ros_fields(ros_cls):
        fd = pb_fields.get(name)
        if fd is None:
            continue
        value = getattr(pb_msg, name)
        current = getattr(ros_msg, name)
        is_repeated = fd.label == fd.LABEL_REPEATED
        if fd.message_type is not None:
            if is_repeated:
                elem = _element_class(ros_type)
                setattr(ros_msg, name, [proto_to_ros(v, elem) for v in value])
            elif pb_msg.HasField(name):
                setattr(ros_msg, name, proto_to_ros(value, type(current)))
            # unset sub-message: keep the default ROS message
        elif isinstance(current, array.array):
            # float64[] / int32[] / uint8[] ...; also proto bytes -> uint8[]
            setattr(ros_msg, name, array.array(current.typecode, value))
        elif is_repeated:
            setattr(ros_msg, name, list(value))
        else:
            setattr(ros_msg, name, value)
    return ros_msg
