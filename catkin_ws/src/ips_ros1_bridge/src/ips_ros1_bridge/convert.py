"""Generic protobuf -> ROS 1 message conversion, by field name.

sb's ros2-style protobuf messages mirror ROS packages 1:1 by package, message
and field name, and ips_msgs mirrors messages/custom/*.proto the same way. So
one recursive walk over the ROS class's ``__slots__`` / ``_slot_types``
converts any of them:

- scalars are copied; ``bytes`` stays ``bytes`` (fits ``uint8[]``);
- repeated fields become lists, repeated messages lists of ROS messages;
- nested messages recurse; an unset proto3 sub-message keeps the default ROS
  sub-message;
- a ``time`` / ``duration`` slot takes builtin_interfaces/Time / Duration
  (``sec``, ``nanosec``) as ``genpy.Time`` / ``genpy.Duration`` (secs, nsecs);
- a ROS slot the proto lacks keeps its default (``Header.seq`` stays 0);
  a proto field the ROS class lacks is ignored.

Type names are sb's ``ros2/<pkg>/<Msg>`` (the Zenoh encoding schema). The
protobuf class is ``<pkg>.<Msg>_pb2.<Msg>`` (protoc output on sys.path); the
ROS class is ``ips_msgs.msg.<Msg>`` for ``custom`` and ``<pkg>.msg.<Msg>``
otherwise.

Importable without a ROS master: needs only genpy, protobuf and the message
packages.
"""

import importlib
import os
import sys
from typing import Any, Callable, Dict, Optional, Set, Tuple

import genpy
from google.protobuf.descriptor import FieldDescriptor

STYLE = "ros2"
CUSTOM_PKG = "custom"
CUSTOM_ROS_PKG = "ips_msgs"

TypePair = Tuple[Any, Any]  # (protobuf class, ROS message class)


def split_type(type_name):
    # type: (str) -> Tuple[str, str]
    """'ros2/custom/CubePoses' -> ('custom', 'CubePoses')."""
    parts = type_name.split("/")
    if len(parts) != 3 or parts[0] != STYLE or not parts[1] or not parts[2]:
        raise ValueError("expected %s/<pkg>/<Msg>, got %r" % (STYLE, type_name))
    return parts[1], parts[2]


def protobuf_class(type_name):
    # type: (str) -> Any
    """The protoc-generated class for an sb type name."""
    pkg, msg = split_type(type_name)
    return getattr(_import_pb2(pkg, msg), msg)


def ros_class(type_name):
    # type: (str) -> Any
    """The ROS 1 message class for an sb type name."""
    pkg, msg = split_type(type_name)
    ros_pkg = CUSTOM_ROS_PKG if pkg == CUSTOM_PKG else pkg
    cls = getattr(importlib.import_module(ros_pkg + ".msg"), msg)
    if not (isinstance(cls, type) and issubclass(cls, genpy.Message)):
        raise TypeError("%s.msg.%s is not a ROS message class" % (ros_pkg, msg))
    return cls


class TypeResolver(object):
    """Caches type name -> (protobuf class, ROS class).

    A type that cannot be resolved is reported once through ``warn`` and then
    cached as None, so its samples are skipped silently.
    """

    def __init__(self, warn=None):
        # type: (Optional[Callable[[str], Any]]) -> None
        self._warn = warn or (lambda text: sys.stderr.write(text + "\n"))
        self._cache = {}  # type: Dict[str, Optional[TypePair]]

    def resolve(self, type_name):
        # type: (str) -> Optional[TypePair]
        if type_name in self._cache:
            return self._cache[type_name]
        pair = None  # type: Optional[TypePair]
        try:
            pair = (protobuf_class(type_name), ros_class(type_name))
        except (ImportError, AttributeError, TypeError, ValueError) as exc:
            self._warn("cannot bridge type %s (%s); skipping its samples" % (type_name, exc))
        self._cache[type_name] = pair
        return pair


def pb_to_ros(pb_msg, ros_cls):
    # type: (Any, Any) -> Any
    """Convert a protobuf message into a new instance of ``ros_cls``."""
    ros_msg = ros_cls()
    _fill(ros_msg, pb_msg)
    return ros_msg


def _fill(ros_msg, pb_msg):
    # type: (Any, Any) -> None
    fields = pb_msg.DESCRIPTOR.fields_by_name
    for slot, slot_type in zip(ros_msg.__slots__, ros_msg._slot_types):
        fd = fields.get(slot)
        if fd is None:
            continue
        value = getattr(pb_msg, slot)
        if fd.label == FieldDescriptor.LABEL_REPEATED:
            if fd.type == FieldDescriptor.TYPE_MESSAGE:
                elem_cls = _ros_class_of_slot(slot_type)
                setattr(ros_msg, slot, [pb_to_ros(v, elem_cls) for v in value])
            else:
                setattr(ros_msg, slot, list(value))
        elif fd.type == FieldDescriptor.TYPE_MESSAGE:
            if not pb_msg.HasField(slot):
                continue  # unset sub-message: keep the ROS default
            if slot_type == "time":
                setattr(ros_msg, slot, genpy.Time(value.sec, value.nanosec))
            elif slot_type == "duration":
                setattr(ros_msg, slot, genpy.Duration(value.sec, value.nanosec))
            else:
                _fill(getattr(ros_msg, slot), value)
        else:
            setattr(ros_msg, slot, value)


_slot_classes = {}  # type: Dict[str, Any]


def _ros_class_of_slot(slot_type):
    # type: (str) -> Any
    """'ips_msgs/CubePose[]' -> ips_msgs.msg.CubePose (cached)."""
    cls = _slot_classes.get(slot_type)
    if cls is None:
        pkg, _, name = slot_type.split("[", 1)[0].partition("/")
        cls = getattr(importlib.import_module(pkg + ".msg"), name)
        _slot_classes[slot_type] = cls
    return cls


_grafted_roots = set()  # type: Set[str]


def _import_pb2(pkg, msg):
    # type: (str, str) -> Any
    name = "%s.%s_pb2" % (pkg, msg)
    try:
        return importlib.import_module(name)
    except ImportError:
        if not _graft_protoc_root(pkg, msg):
            raise
    return importlib.import_module(name)


def _graft_protoc_root(pkg, msg):
    # type: (str, str) -> bool
    """Make protoc output importable where a ROS package has the same name.

    protoc writes ``geometry_msgs/PoseStamped_pb2.py`` into a plain directory
    (no ``__init__.py``). ROS 1's own ``geometry_msgs`` is a regular package,
    and Python prefers a regular package to such a namespace directory wherever
    they sit on sys.path, so ``geometry_msgs.PoseStamped_pb2`` is not found.
    For the sys.path entry that holds ``<pkg>/<msg>_pb2.py``, append each of its
    protoc package directories to the ``__path__`` of the same-named regular
    package; that also covers the pb2 module's own imports
    (``std_msgs.Header_pb2``, ...). Returns True when something was grafted.
    """
    grafted = False
    for entry in list(sys.path):
        root = os.path.abspath(entry or os.curdir)
        if root in _grafted_roots or not os.path.isfile(os.path.join(root, pkg, msg + "_pb2.py")):
            continue
        _grafted_roots.add(root)
        for name in sorted(os.listdir(root)):
            sub = os.path.join(root, name)
            if not os.path.isdir(sub) or os.path.exists(os.path.join(sub, "__init__.py")):
                continue
            if not any(f.endswith("_pb2.py") for f in os.listdir(sub)):
                continue
            try:
                package = importlib.import_module(name)
            except ImportError:
                continue
            path = getattr(package, "__path__", None)
            # Only regular packages need it; a namespace package already spans sub.
            if getattr(package, "__file__", None) and isinstance(path, list) and sub not in path:
                path.append(sub)
                grafted = True
    return grafted
