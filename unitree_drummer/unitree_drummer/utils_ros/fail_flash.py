"""Red flash markers for RViz: a red copy of every robot visual, plus a red disc on the drum.

The node publishes these on /drum_fail when a note is given up on (the planner
could not reach it, a live key was dropped, or a stroke missed). The markers are
locked to the robot's link frames and expire after FLASH_S, so the robot flashes red.
"""
import math
import xml.etree.ElementTree as ET

from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker, MarkerArray

from ..sequencing.drum_targets_sequencing import DRUM_TARGETS

FLASH_S = 0.4
RED = (1.0, 0.05, 0.05, 0.75)
GROW = 1.03  # draw slightly larger than the robot so the red sits on top of its own surfaces


def rpy_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def styled(marker):
    marker.ns = 'fail_flash'
    marker.action = Marker.ADD
    marker.frame_locked = True
    marker.lifetime = Duration(sec=0, nanosec=int(FLASH_S * 1e9))
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = RED
    return marker


def robot_flash_markers(description):
    """One red marker per visual (mesh, cylinder, box or sphere) in the URDF, in its link frame."""
    markers = []
    for link in ET.fromstring(description).findall('link'):
        for visual in link.findall('visual'):
            geometry = visual.find('geometry')
            if geometry is None or len(geometry) == 0:
                continue
            shape = geometry[0]
            marker = Marker()
            marker.header.frame_id = link.get('name')
            if shape.tag == 'mesh':
                marker.type = Marker.MESH_RESOURCE
                marker.mesh_resource = shape.get('filename')
                marker.mesh_use_embedded_materials = False
                size = [float(v) for v in shape.get('scale', '1 1 1').split()]
            elif shape.tag == 'cylinder':
                marker.type = Marker.CYLINDER
                d = 2 * float(shape.get('radius'))
                size = [d, d, float(shape.get('length'))]
            elif shape.tag == 'box':
                marker.type = Marker.CUBE
                size = [float(v) for v in shape.get('size').split()]
            elif shape.tag == 'sphere':
                marker.type = Marker.SPHERE
                size = [2 * float(shape.get('radius'))] * 3
            else:
                continue
            marker.scale.x, marker.scale.y, marker.scale.z = (GROW * s for s in size)
            origin = visual.find('origin')
            xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
            rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = xyz
            q = rpy_quaternion(*rpy)
            (marker.pose.orientation.x, marker.pose.orientation.y,
             marker.pose.orientation.z, marker.pose.orientation.w) = q
            markers.append(styled(marker))
    for i, marker in enumerate(markers):
        marker.id = i
    return markers


def drum_flash_marker(drum, marker_id):
    """A flat red disc on the drum the robot gave up on (DRUM_TARGETS are in the pelvis frame)."""
    target = DRUM_TARGETS[drum]
    marker = Marker()
    marker.header.frame_id = 'pelvis'
    marker.type = Marker.SPHERE
    marker.id = marker_id
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = target.contact
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = 0.08
    return styled(marker)


def fail_flash(robot_markers, drum):
    """MarkerArray that flashes the robot (and the drum, if given) red."""
    message = MarkerArray()
    message.markers = list(robot_markers)
    if drum in DRUM_TARGETS:
        message.markers.append(drum_flash_marker(drum, len(robot_markers)))
    return message
