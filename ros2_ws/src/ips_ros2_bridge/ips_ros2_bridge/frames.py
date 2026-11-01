"""Relabel an IPS cube pose from the convention ips_track used into FRD.

ips_track names the axis convention of every CubePoses message in its ``frame``
field (``output_frame.yaml``): ``RDF``, ``FRD`` or ``FRU``. All three are
relabellings of the same board frame, so converting between them is an exact
axis permutation with signs, no calibration involved. ips_track applies the
same relabelling to the world and to the cube body, so the stored rotation is
``R' = C R C^T`` and ``world = R' * body + t'`` holds in the named frame.

Target: FRD, PX4's convention. World: x forward (board -y), y right (board +x),
z down (board +z). Body: x out the front face, y out the right face, z out the
bottom face.

    RDF  board frame, x right, y down, z forward (the proto's default)
         p_frd = (-y, x, z)           C = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    FRU  x forward, y right, z up: FRD with the vertical axis flipped
         p_frd = (x, y, -z)           C = diag(1, 1, -1)
    FRD  no change

A quaternion changes under ``C R C^T`` by mapping its vector part through C,
and negating it when C is a reflection (FRU, det -1), which reverses the sense
of rotation. An empty label means RDF (a publisher that predates the field).

Quaternions are (x, y, z, w) tuples, vectors (x, y, z) tuples.
"""

FRD = "FRD"
FRU = "FRU"
RDF = "RDF"
LABELS = (FRD, FRU, RDF)
DEFAULT_LABEL = RDF  # CubePoses.frame of a publisher that predates the field


def normalize_label(label):
    """``" frd "`` -> ``"FRD"``; empty or None -> ``"RDF"``. Raises ValueError otherwise."""
    name = (label or DEFAULT_LABEL).strip().upper()
    if name not in LABELS:
        raise ValueError(f"unknown CubePoses.frame {label!r}; expected one of {', '.join(LABELS)}")
    return name


def to_frd_vec(label, v):
    """Position or velocity (x, y, z) in the ``label`` convention -> FRD."""
    x, y, z = v
    name = normalize_label(label)
    if name == FRD:
        return (x, y, z)
    if name == FRU:
        return (x, y, -z)
    return (-y, x, z)  # RDF


def to_frd_quat(label, q):
    """Orientation body -> world, (x, y, z, w), in the ``label`` convention -> FRD."""
    x, y, z, w = q
    name = normalize_label(label)
    if name == FRD:
        return (x, y, z, w)
    if name == FRU:
        return (-x, -y, z, w)  # reflection: axis through C, angle negated
    return (-y, x, z, w)  # RDF: proper rotation, axis through C
