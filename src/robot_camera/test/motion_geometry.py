"""Identify the panel from the image before testing its surveyed projection."""
import numpy as np

from camera_geometry import measure_mask, project_corners, raster_masks
from motion_scene import RADIUS


def identify(rgb):
    r, g, b = np.moveaxis(rgb, -1, 0)
    masks = {"A": r > np.maximum(g, b), "B": g > np.maximum(r, b),
             "C": b > np.maximum(r, g), "D": (r == b) & (r > g)}
    found = [(name, mask) for name, mask in masks.items() if mask.any()]
    assert len(found) == 1, f"missing or ambiguous landmark: {[name for name, _ in found]}"
    return found[0]


def projection(name, position, quaternion, k):
    direction = np.array({"A": (1, 0, 0), "B": (0, 1, 0),
                          "C": (-1, 0, 0), "D": (0, -1, 0)}[name])
    vertical = np.array([0, 0, 1])
    center = RADIUS * direction + .075 * vertical
    horizontal = np.cross(vertical, direction)
    corners = np.array([center + y * horizontal + z * vertical
                        for y, z in ((-.04, -.04), (.04, -.04), (.04, .04), (-.04, .04))])
    return project_corners(corners, position, quaternion, k)


def measure(rgb, expected, corners):
    observed, mask = identify(rgb)
    assert observed == expected, f"expected {expected}, saw {observed}"
    result = measure_mask(mask, corners, *raster_masks(corners, mask.shape))
    return dict(result, observed=observed, projected_corners=corners.tolist())


def optical_range(row):
    from camera_geometry import rotation_matrix
    head = np.array([float(row["head_" + axis]) for axis in "xyz"])
    q = [float(row["head_q" + axis]) for axis in "xyzw"]
    lens = head + rotation_matrix(q)[:, 0] * .046
    return float(np.linalg.norm([RADIUS, 0, .075] - lens))


def forward_extents(model, rows):
    """Support along world +X for each collision shape at every physics step."""
    import xml.etree.ElementTree as ET
    from camera_geometry import rotation_matrix

    robot = ET.parse(model)
    joints = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}

    def vector(element, key):
        return np.fromstring(element.get(key), sep=" ")

    def origin(element):
        return vector(element.find("origin"), "xyz")

    assert np.all(origin(joints["base_link"]) == 0)
    body = np.array([float(row["body_x"]) for row in rows])
    head = np.array([float(row["head_x"]) for row in rows])
    axes = np.array([rotation_matrix([float(row["body_q" + a]) for a in "xyzw"])[0]
                     for row in rows])
    extents = []
    for link in robot.findall("link"):
        name = link.get("name")
        for collision in link.findall("collision"):
            shape, = collision.find("geometry")
            center = origin(collision)
            if name == "base_link" and shape.tag == "box":
                assert np.all(vector(collision.find("origin"), "rpy") == 0)
                reach = abs(axes) @ (vector(shape, "size") / 2)
                extents.append(body + axes @ center + reach)
            elif name == "head_link" and shape.tag == "sphere":
                assert np.all(center == 0)
                extents.append(head + float(shape.get("radius")))
            elif shape.tag == "cylinder":
                # All four rollers rotate about body Y, so axle spin cancels.
                joint = joints[name]
                track = joints[joint.find("parent").get("link")]
                assert np.all(center == 0) and np.all(vector(joint.find("axis"), "xyz") == [0, 1, 0])
                assert np.allclose(vector(collision.find("origin"), "rpy"), [np.pi/2, 0, 0])
                reach = (np.hypot(axes[:, 0], axes[:, 2]) * float(shape.get("radius"))
                         + abs(axes[:, 1]) * float(shape.get("length")) / 2)
                extents.append(body + axes @ (origin(track) + origin(joint)) + reach)
            else:
                raise AssertionError(f"unmodelled collision on {name}")
    return np.maximum.reduce(extents)
