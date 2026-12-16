#!/usr/bin/env python3

import sys
import math
import threading
from pathlib import Path

import numpy as np
from PIL import Image

from PyQt5.QtCore import Qt, QTimer, QRectF, QPointF, QPoint
from PyQt5.QtGui import (
    QPainter, QPen, QColor, QFont, QPainterPath,
    QLinearGradient, QPolygonF, QImage,
)
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QVBoxLayout, QHBoxLayout,
    QSizePolicy, QFrame,
)

import pyqtgraph as pg

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String


# ============================================================
# 1. File Path Config
# ============================================================

import os
TEXTURE_DIR = Path(os.environ["VTOL_GAZEBO_ROOT"]) / "materials" / "textures"

SAND_PATH = TEXTURE_DIR / "Sand_Albedo.png"
GRASS_PATH = TEXTURE_DIR / "Grass_Albedo.png"
ROCK_PATH = TEXTURE_DIR / "Rock_Albedo.png"


# ============================================================
# 2. Gazebo World Config
# ============================================================

# Gazebo world ENU:
# x = East
# y = North
# z = Up

MAP_SIZE_X = 2000.0
MAP_SIZE_Y = 2000.0
MAP_SIZE_Z = 400.0

MAP_X_MIN = -MAP_SIZE_X / 2.0
MAP_X_MAX = MAP_SIZE_X / 2.0
MAP_Y_MIN = -MAP_SIZE_Y / 2.0
MAP_Y_MAX = MAP_SIZE_Y / 2.0

WORLD_LAT0_DEG = 36.693575
WORLD_LON0_DEG = 126.580372
WORLD_ELEV0_M = 0.0

EARTH_RADIUS_M = 6378137.0


# ============================================================
# 3. Mission Object Position in Gazebo World ENU
# ============================================================

LANDING_WORLD_X = 800.0
LANDING_WORLD_Y = 800.0
LANDING_WORLD_Z = 55.0

DRONE_START_WORLD_X = 800.0
DRONE_START_WORLD_Y = 800.0
DRONE_START_WORLD_Z = 56.0

FIRE_WORLD_X = 750.0
FIRE_WORLD_Y = 800.0
FIRE_WORLD_Z = 53.0

# Scene markers must match the selected World, never legacy demo coordinates.
from .terrain_assets import terrain_assets
import json
_profile,_terrain_dir=terrain_assets(Path(os.environ['VTOL_GAZEBO_ROOT']).resolve().parent)
_terrain_metadata=json.loads((_terrain_dir/'metadata.json').read_text())
HEIGHTMAP_PATH = Path(os.environ['VTOL_GAZEBO_ROOT']).resolve().parent / _terrain_metadata['source_image']
_scene_path=_terrain_dir/'scene_placement.json'
if _scene_path.exists():
    _objects=json.loads(_scene_path.read_text())['objects']
    LANDING_WORLD_X,LANDING_WORLD_Y,LANDING_WORLD_Z=_objects['landing_pad'][:3]
    DRONE_START_WORLD_X,DRONE_START_WORLD_Y,DRONE_START_WORLD_Z=_objects['aircraft_spawn'][:3]
    FIRE_WORLD_X,FIRE_WORLD_Y,FIRE_WORLD_Z=_objects['fire'][:3]



# ============================================================
# 4. Controller NED Origin
# ============================================================

# Controller NED:
# n = North
# e = East
# d = Down
#
# Landing Sign을 제어기 NED 원점으로 사용
# Landing Sign = NED 0, 0, 0

NED_ORIGIN_WORLD_X = LANDING_WORLD_X
NED_ORIGIN_WORLD_Y = LANDING_WORLD_Y
NED_ORIGIN_WORLD_Z = LANDING_WORLD_Z


# ============================================================
# 5. ROS Topic Config
# ============================================================

NAVIGATION_TOPIC = "/tiltrotor/state/navigation"
MODE_TOPIC = "/tiltrotor/state/mode"
VEHICLE_STATUS_TOPIC = "/tiltrotor/state/vehicle_status"
VELOCITY_TOPIC = "/tiltrotor/state/velocity"
ATTITUDE_TOPIC = "/tiltrotor/state/attitude"
BATTERY_TOPIC = "/tiltrotor/state/battery"

# /tiltrotor/state/navigation index
# [0]  simtime
# [1]  Xe_x
# [2]  Xe_y
# [3]  Xe_z
# [4]  latitude
# [5]  longitude
# [6]  altitude
# [7]  ground_speed
# [8]  course
# [9]  heading_deg_180
# [10] heading_deg_360
# [11] heading_rad

# /tiltrotor/state/velocity index
# [0] simtime
# [1] Ve_x (NED north)
# [2] Ve_y (NED east)
# [3] Ve_z (NED down)
# [4] Vb_x (FRD forward)
# [5] Vb_y (FRD right)
# [6] Vb_z (FRD down)
# [7] ground_speed
# [8] airspeed

# /tiltrotor/state/attitude index
# [0]  simtime
# [1]  p (rad/s)
# [2]  q (rad/s)
# [3]  r (rad/s)
# [4]  roll  (rad)
# [5]  pitch (rad)
# [6]  yaw   (rad)
# [7]  qw
# [8]  qx
# [9]  qy
# [10] qz

# /tiltrotor/state/battery index
# [0] simtime
# [1] SOC_pack
# [2] DOD_pack
# [3] current_A
# [4] voltage_V

# controller_ned:
#   Xe_x = North
#   Xe_y = East
#   Xe_z = Down
#
# world_enu:
#   Xe_x = World X/East
#   Xe_y = World Y/North
#   Xe_z = World Z/Up
#
# lla:
#   latitude / longitude / altitude 사용
NAV_POSITION_MODE = "controller_ned"
# "controller_ned", "world_enu", "lla"

# compass:
#   0 deg = North
#   90 deg = East
#
# enu_yaw:
#   0 rad = East
#   +90 deg = North
HEADING_MODE = "compass"
HEADING_OFFSET_RAD = math.radians(90.0)
# "compass", "enu_yaw"


# ============================================================
# 6. Display Config
# ============================================================

START_VIEW = "mission"

SHOW_CONTOUR = True
SAVE_BACKGROUND_IMAGE = False

MIN_VIEW_WIDTH_M = 20.0
MIN_VIEW_HEIGHT_M = 20.0
ZOOM_SCALE = 1.2

ARROW_LENGTH_M = 35.0

FOOTPRINT_MIN_DIST_M = 0.5
MAX_ACTIVE_PATH_POINTS = 20000
MAX_COMPLETED_SEGMENTS = 20

FOLLOW_DRONE_DEFAULT = False

# Altitude bar display range (altitude is positive-up).
ALT_BAR_MIN_M = 0.0
ALT_BAR_MAX_M = 200.0


# ============================================================
# 7. Vehicle Status
# ============================================================

STATUS_DISARMED = 0
STATUS_ARMED = 1
STATUS_MC_MODE_FLYING = 2
STATUS_FW_MODE_FLYING = 3
STATUS_TRANSITION = 4
STATUS_BACKTRANSITION = 5
STATUS_INVALID_STATE = 6


def decode_vehicle_status_code(code: int) -> str:
    status_map = {
        0: "DISARMED",
        1: "ARMED",
        2: "MC_MODE_FLYING",
        3: "FW_MODE_FLYING",
        4: "TRANSITION",
        5: "BACKTRANSITION",
        6: "INVALID_STATE",
    }

    return status_map.get(int(code), "UNKNOWN")


def is_vehicle_armed_or_flying(status_code) -> bool:
    if status_code is None:
        return False

    return int(status_code) in [
        STATUS_ARMED,
        STATUS_MC_MODE_FLYING,
        STATUS_FW_MODE_FLYING,
        STATUS_TRANSITION,
        STATUS_BACKTRANSITION,
    ]


# ============================================================
# 8. Coordinate Conversion
# ============================================================

def world_enu_to_controller_ned(x_east, y_north, z_up):
    n = y_north - NED_ORIGIN_WORLD_Y
    e = x_east - NED_ORIGIN_WORLD_X
    d = NED_ORIGIN_WORLD_Z - z_up

    return n, e, d


def controller_ned_to_world_enu(north, east, down):
    x_east = NED_ORIGIN_WORLD_X + east
    y_north = NED_ORIGIN_WORLD_Y + north
    z_up = NED_ORIGIN_WORLD_Z - down

    return x_east, y_north, z_up


def world_enu_to_lla(x_east, y_north, z_up=0.0):
    lat0_rad = math.radians(WORLD_LAT0_DEG)

    d_lat_rad = y_north / EARTH_RADIUS_M
    d_lon_rad = x_east / (EARTH_RADIUS_M * math.cos(lat0_rad))

    lat_deg = WORLD_LAT0_DEG + math.degrees(d_lat_rad)
    lon_deg = WORLD_LON0_DEG + math.degrees(d_lon_rad)
    alt_m = WORLD_ELEV0_M + z_up

    return lat_deg, lon_deg, alt_m


def lla_to_world_enu(lat_deg, lon_deg, alt_m=0.0):
    lat0_rad = math.radians(WORLD_LAT0_DEG)

    d_lat_rad = math.radians(lat_deg - WORLD_LAT0_DEG)
    d_lon_rad = math.radians(lon_deg - WORLD_LON0_DEG)

    y_north = d_lat_rad * EARTH_RADIUS_M
    x_east = d_lon_rad * EARTH_RADIUS_M * math.cos(lat0_rad)
    z_up = alt_m - WORLD_ELEV0_M

    return x_east, y_north, z_up


def controller_ned_to_lla(north, east, down):
    x_east, y_north, z_up = controller_ned_to_world_enu(north, east, down)
    return world_enu_to_lla(x_east, y_north, z_up)


def lla_to_controller_ned(lat_deg, lon_deg, alt_m=0.0):
    x_east, y_north, z_up = lla_to_world_enu(lat_deg, lon_deg, alt_m)
    return world_enu_to_controller_ned(x_east, y_north, z_up)


def nav_to_world_enu(xe_x, xe_y, xe_z, latitude, longitude, altitude):
    if NAV_POSITION_MODE == "controller_ned":
        north = xe_x
        east = xe_y
        down = xe_z
        return controller_ned_to_world_enu(north, east, down)

    if NAV_POSITION_MODE == "world_enu":
        x_east = xe_x
        y_north = xe_y
        z_up = xe_z
        return x_east, y_north, z_up

    if NAV_POSITION_MODE == "lla":
        return lla_to_world_enu(latitude, longitude, altitude)

    north = xe_x
    east = xe_y
    down = xe_z
    return controller_ned_to_world_enu(north, east, down)


def heading_to_map_vector(heading_rad):

    corrected_heading = heading_rad + HEADING_OFFSET_RAD
    if HEADING_MODE == "compass":
        dx = math.sin(corrected_heading)
        dy = math.cos(corrected_heading)
        return dx, dy

    if HEADING_MODE == "enu_yaw":
        dx = math.cos(corrected_heading)
        dy = math.sin(corrected_heading)
        return dx, dy

    dx = math.sin(corrected_heading)
    dy = math.cos(corrected_heading)
    return dx, dy


# ============================================================
# 9. View Limit Utility
# ============================================================

def get_view_limits(view_name):
    if view_name == "full":
        return MAP_X_MIN, MAP_X_MAX, MAP_Y_MIN, MAP_Y_MAX

    if view_name == "close":
        return 720.0, 840.0, 740.0, 860.0

    return 650.0, 900.0, 650.0, 900.0


def clamp_limits(x_min, x_max, y_min, y_max):
    width = x_max - x_min
    height = y_max - y_min

    width = min(width, MAP_SIZE_X)
    height = min(height, MAP_SIZE_Y)

    width = max(width, MIN_VIEW_WIDTH_M)
    height = max(height, MIN_VIEW_HEIGHT_M)

    x_center = 0.5 * (x_min + x_max)
    y_center = 0.5 * (y_min + y_max)

    x_min = x_center - width / 2.0
    x_max = x_center + width / 2.0
    y_min = y_center - height / 2.0
    y_max = y_center + height / 2.0

    if x_min < MAP_X_MIN:
        shift = MAP_X_MIN - x_min
        x_min += shift
        x_max += shift

    if x_max > MAP_X_MAX:
        shift = x_max - MAP_X_MAX
        x_min -= shift
        x_max -= shift

    if y_min < MAP_Y_MIN:
        shift = MAP_Y_MIN - y_min
        y_min += shift
        y_max += shift

    if y_max > MAP_Y_MAX:
        shift = y_max - MAP_Y_MAX
        y_min -= shift
        y_max -= shift

    x_min = max(x_min, MAP_X_MIN)
    x_max = min(x_max, MAP_X_MAX)
    y_min = max(y_min, MAP_Y_MIN)
    y_max = min(y_max, MAP_Y_MAX)

    return x_min, x_max, y_min, y_max


# ============================================================
# 10. Terrain Map Generation
# ============================================================

def check_files():
    paths = [
        HEIGHTMAP_PATH,
        _terrain_dir / "terrain_height_grid.npz",
        SAND_PATH,
        GRASS_PATH,
        ROCK_PATH,
    ]

    for path in paths:
        if not path.exists():
            raise FileNotFoundError(f"File not found: {path}")


def load_heightmap(path):
    from .terrain_assets import terrain_assets
    # Reuse the installed Gazebo heightmap export; retain north-first convention
    # here because make_visual_terrain_map flips the display to south-first.
    _,directory=terrain_assets(Path(os.environ["VTOL_GAZEBO_ROOT"]).resolve().parent)
    export = directory / "terrain_height_grid.npz"
    with np.load(export) as grid:
        h_m = np.flipud(grid["z_world_m"]).copy()
    return h_m / MAP_SIZE_Z, h_m


def load_and_tile_texture(path, target_shape):
    tex = Image.open(path).convert("RGB")
    tex = np.asarray(tex).astype(np.float32) / 255.0

    target_h, target_w = target_shape

    repeat_y = int(np.ceil(target_h / tex.shape[0]))
    repeat_x = int(np.ceil(target_w / tex.shape[1]))

    tiled = np.tile(tex, (repeat_y, repeat_x, 1))
    tiled = tiled[:target_h, :target_w, :]

    return tiled


def smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / (edge1 - edge0 + 1e-6), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def make_hillshade(height_m):
    dx = MAP_SIZE_X / max(height_m.shape[1] - 1, 1)
    dy = MAP_SIZE_Y / max(height_m.shape[0] - 1, 1)

    dzdy, dzdx = np.gradient(height_m, dy, dx)

    slope = np.pi / 2.0 - np.arctan(np.sqrt(dzdx * dzdx + dzdy * dzdy))
    aspect = np.arctan2(-dzdx, dzdy)

    azimuth = np.deg2rad(315.0)
    altitude = np.deg2rad(45.0)

    shade = (
        np.sin(altitude) * np.sin(slope)
        + np.cos(altitude) * np.cos(slope) * np.cos(azimuth - aspect)
    )

    shade = (shade - shade.min()) / (shade.max() - shade.min() + 1e-6)
    shade = 0.55 + 0.45 * shade

    return shade


def make_visual_terrain_map():
    h_norm, h_m = load_heightmap(HEIGHTMAP_PATH)

    target_shape = h_norm.shape

    sand = load_and_tile_texture(SAND_PATH, target_shape)
    grass = load_and_tile_texture(GRASS_PATH, target_shape)
    rock = load_and_tile_texture(ROCK_PATH, target_shape)

    t1 = np.quantile(h_norm, 0.35)
    t2 = np.quantile(h_norm, 0.65)

    sand_to_grass = smoothstep(t1 - 0.05, t1 + 0.08, h_norm)
    grass_to_rock = smoothstep(t2 - 0.06, t2 + 0.10, h_norm)

    rgb = sand * (1.0 - sand_to_grass[..., None]) + grass * sand_to_grass[..., None]
    rgb = rgb * (1.0 - grass_to_rock[..., None]) + rock * grass_to_rock[..., None]

    shade = make_hillshade(h_m)
    rgb = rgb * shade[..., None]

    rgb = np.clip(rgb, 0.0, 1.0)

    display_rgb = np.flipud(rgb)
    display_h_m = np.flipud(h_m)

    return display_rgb, display_h_m


def world_to_array_index(x_east, y_north, array_shape):
    h, w = array_shape[:2]

    u = (x_east - MAP_X_MIN) / (MAP_X_MAX - MAP_X_MIN)
    v = (y_north - MAP_Y_MIN) / (MAP_Y_MAX - MAP_Y_MIN)

    col = int(np.clip(round(u * (w - 1)), 0, w - 1))
    row = int(np.clip(round(v * (h - 1)), 0, h - 1))

    return row, col


def terrain_height_at(display_h_m, x_east, y_north):
    row, col = world_to_array_index(x_east, y_north, display_h_m.shape)
    return float(display_h_m[row, col])


def save_background_image(display_rgb):
    out = (np.clip(display_rgb, 0.0, 1.0) * 255).astype(np.uint8)
    Image.fromarray(out).save("visual_terrain_background_2d.png")
    print("[SAVE] visual_terrain_background_2d.png")


# ============================================================
# 11. ROS GCS State Node
# ============================================================

class GCS2DMapNode(Node):
    def __init__(self):
        super().__init__("gcs_2d_map_node")

        # ---------------------------------------------------------
        # Parameters: Mission Object Positions (World ENU)
        #   defaults = module-level constants
        # ---------------------------------------------------------
        global LANDING_WORLD_X, LANDING_WORLD_Y, LANDING_WORLD_Z
        global DRONE_START_WORLD_X, DRONE_START_WORLD_Y, DRONE_START_WORLD_Z
        global FIRE_WORLD_X, FIRE_WORLD_Y, FIRE_WORLD_Z
        global NED_ORIGIN_WORLD_X, NED_ORIGIN_WORLD_Y, NED_ORIGIN_WORLD_Z

        self.declare_parameter("landing_world_x", LANDING_WORLD_X)
        self.declare_parameter("landing_world_y", LANDING_WORLD_Y)
        self.declare_parameter("landing_world_z", LANDING_WORLD_Z)

        self.declare_parameter("drone_start_world_x", DRONE_START_WORLD_X)
        self.declare_parameter("drone_start_world_y", DRONE_START_WORLD_Y)
        self.declare_parameter("drone_start_world_z", DRONE_START_WORLD_Z)

        self.declare_parameter("fire_world_x", FIRE_WORLD_X)
        self.declare_parameter("fire_world_y", FIRE_WORLD_Y)
        self.declare_parameter("fire_world_z", FIRE_WORLD_Z)

        LANDING_WORLD_X = float(self.get_parameter("landing_world_x").value)
        LANDING_WORLD_Y = float(self.get_parameter("landing_world_y").value)
        LANDING_WORLD_Z = float(self.get_parameter("landing_world_z").value)

        DRONE_START_WORLD_X = float(self.get_parameter("drone_start_world_x").value)
        DRONE_START_WORLD_Y = float(self.get_parameter("drone_start_world_y").value)
        DRONE_START_WORLD_Z = float(self.get_parameter("drone_start_world_z").value)

        FIRE_WORLD_X = float(self.get_parameter("fire_world_x").value)
        FIRE_WORLD_Y = float(self.get_parameter("fire_world_y").value)
        FIRE_WORLD_Z = float(self.get_parameter("fire_world_z").value)

        # Landing Sign defines the controller NED origin.
        NED_ORIGIN_WORLD_X = LANDING_WORLD_X
        NED_ORIGIN_WORLD_Y = LANDING_WORLD_Y
        NED_ORIGIN_WORLD_Z = LANDING_WORLD_Z

        self.lock = threading.Lock()

        self.connected_navigation = False
        self.connected_mode = False
        self.connected_velocity = False
        self.connected_attitude = False
        self.connected_battery = False

        self.simtime = 0.0

        self.world_x = DRONE_START_WORLD_X
        self.world_y = DRONE_START_WORLD_Y
        self.world_z = DRONE_START_WORLD_Z

        self.north = 0.0
        self.east = 0.0
        self.down = 0.0

        self.latitude = 0.0
        self.longitude = 0.0
        self.altitude = 0.0

        self.ground_speed = 0.0
        self.course = 0.0
        self.heading_deg_180 = 0.0
        self.heading_deg_360 = 0.0
        self.heading_rad = 0.0

        # NED earth-frame velocity (m/s).
        self.ve_x = 0.0   # north
        self.ve_y = 0.0   # east
        self.ve_z = 0.0   # down (positive = descending)

        # FRD body-frame velocity (m/s).
        self.vb_x = 0.0   # forward
        self.vb_y = 0.0   # right
        self.vb_z = 0.0   # down
        self.airspeed = 0.0

        # Attitude (rad).
        self.p = 0.0
        self.q = 0.0
        self.r = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        # Battery.
        self.soc_pack = 0.0
        self.dod_pack = 0.0
        self.current_a = 0.0
        self.voltage_v = 0.0

        self.vehicle_status_code = STATUS_DISARMED
        self.vehicle_status_text = "DISARMED"

        self.transition_active = 0
        self.transition_phase = 0
        self.flag_mode = 0

        self.path_active = False
        self.active_path_x = []
        self.active_path_y = []
        self.completed_segments = []

        self.last_path_x = None
        self.last_path_y = None

        self.sub_navigation = self.create_subscription(
            Float64MultiArray,
            NAVIGATION_TOPIC,
            self.navigation_callback,
            10
        )

        self.sub_mode = self.create_subscription(
            Float64MultiArray,
            MODE_TOPIC,
            self.mode_callback,
            10
        )

        self.sub_vehicle_status = self.create_subscription(
            String,
            VEHICLE_STATUS_TOPIC,
            self.vehicle_status_callback,
            10
        )

        self.sub_velocity = self.create_subscription(
            Float64MultiArray,
            VELOCITY_TOPIC,
            self.velocity_callback,
            10
        )

        self.sub_attitude = self.create_subscription(
            Float64MultiArray,
            ATTITUDE_TOPIC,
            self.attitude_callback,
            10
        )

        self.sub_battery = self.create_subscription(
            Float64MultiArray,
            BATTERY_TOPIC,
            self.battery_callback,
            10
        )

        self.get_logger().info("GCS 2D Map Node started.")
        self.get_logger().info(f"Subscribing: {NAVIGATION_TOPIC}")
        self.get_logger().info(f"Subscribing: {MODE_TOPIC}")
        self.get_logger().info(f"Subscribing: {VEHICLE_STATUS_TOPIC}")
        self.get_logger().info(f"Subscribing: {VELOCITY_TOPIC}")
        self.get_logger().info(f"Subscribing: {ATTITUDE_TOPIC}")
        self.get_logger().info(f"Subscribing: {BATTERY_TOPIC}")
        self.get_logger().info(f"NAV_POSITION_MODE: {NAV_POSITION_MODE}")
        self.get_logger().info(f"HEADING_MODE: {HEADING_MODE}")
        self.get_logger().info(
            f"LANDING     ENU=({LANDING_WORLD_X:.2f}, "
            f"{LANDING_WORLD_Y:.2f}, {LANDING_WORLD_Z:.2f})"
        )
        self.get_logger().info(
            f"DRONE_START ENU=({DRONE_START_WORLD_X:.2f}, "
            f"{DRONE_START_WORLD_Y:.2f}, {DRONE_START_WORLD_Z:.2f})"
        )
        self.get_logger().info(
            f"FIRE        ENU=({FIRE_WORLD_X:.2f}, {FIRE_WORLD_Y:.2f}, {FIRE_WORLD_Z:.2f})"
        )

    def navigation_callback(self, msg):
        data = list(msg.data)

        if len(data) < 12:
            self.get_logger().warn(
                f"Navigation data length too short: {len(data)} / 12"
            )
            return

        simtime = float(data[0])

        xe_x = float(data[1])
        xe_y = float(data[2])
        xe_z = float(data[3])

        latitude = float(data[4])
        longitude = float(data[5])
        altitude = float(data[6])

        ground_speed = float(data[7])
        course = float(data[8])
        heading_deg_180 = float(data[9])
        heading_deg_360 = float(data[10])
        heading_rad = float(data[11])

        world_x, world_y, world_z = nav_to_world_enu(
            xe_x,
            xe_y,
            xe_z,
            latitude,
            longitude,
            altitude
        )

        n, e, d = world_enu_to_controller_ned(
            world_x,
            world_y,
            world_z
        )

        with self.lock:
            self.connected_navigation = True

            self.simtime = simtime

            self.world_x = world_x
            self.world_y = world_y
            self.world_z = world_z

            self.north = n
            self.east = e
            self.down = d

            if abs(latitude) > 1e-6 or abs(longitude) > 1e-6:
                self.latitude = latitude
                self.longitude = longitude
                self.altitude = altitude
            else:
                lat_calc, lon_calc, alt_calc = world_enu_to_lla(
                    world_x,
                    world_y,
                    world_z
                )
                self.latitude = lat_calc
                self.longitude = lon_calc
                self.altitude = alt_calc

            self.ground_speed = ground_speed
            self.course = course
            self.heading_deg_180 = heading_deg_180
            self.heading_deg_360 = heading_deg_360
            self.heading_rad = heading_rad

            self.update_footprint_locked(world_x, world_y)

    def mode_callback(self, msg):
        data = list(msg.data)

        if len(data) < 9:
            self.get_logger().warn(
                f"Mode data length too short: {len(data)} / 9"
            )
            return

        transition_active = int(round(data[1]))
        transition_phase = int(round(data[2]))
        # V7 does not supply the legacy flag_mode. Preserve missingness.
        flag_mode = int(round(data[7])) if math.isfinite(data[7]) else None
        vehicle_status_code = int(round(data[8]))

        with self.lock:
            prev_armed = is_vehicle_armed_or_flying(self.vehicle_status_code)
            new_armed = is_vehicle_armed_or_flying(vehicle_status_code)

            self.connected_mode = True

            self.transition_active = transition_active
            self.transition_phase = transition_phase
            self.flag_mode = flag_mode

            self.vehicle_status_code = vehicle_status_code
            self.vehicle_status_text = decode_vehicle_status_code(vehicle_status_code)

            if prev_armed and not new_armed:
                self.finish_footprint_locked()

            elif not prev_armed and new_armed:
                self.start_footprint_locked(self.world_x, self.world_y)

    def vehicle_status_callback(self, msg):
        with self.lock:
            self.vehicle_status_text = msg.data

    def velocity_callback(self, msg):
        data = list(msg.data)

        if len(data) < 9:
            self.get_logger().warn(
                f"Velocity data length too short: {len(data)} / 9"
            )
            return

        with self.lock:
            self.connected_velocity = True
            self.ve_x = float(data[1])
            self.ve_y = float(data[2])
            self.ve_z = float(data[3])
            self.vb_x = float(data[4])
            self.vb_y = float(data[5])
            self.vb_z = float(data[6])
            # data[7] = ground_speed already mirrored via navigation
            self.airspeed = float(data[8])

    def attitude_callback(self, msg):
        data = list(msg.data)

        if len(data) < 7:
            self.get_logger().warn(
                f"Attitude data length too short: {len(data)} / 7"
            )
            return

        with self.lock:
            self.connected_attitude = True
            self.p = float(data[1])
            self.q = float(data[2])
            self.r = float(data[3])
            self.roll = float(data[4])
            self.pitch = float(data[5])
            self.yaw = float(data[6])

    def battery_callback(self, msg):
        data = list(msg.data)

        if len(data) < 5:
            self.get_logger().warn(
                f"Battery data length too short: {len(data)} / 5"
            )
            return

        with self.lock:
            self.connected_battery = True
            self.soc_pack = float(data[1])
            self.dod_pack = float(data[2])
            self.current_a = float(data[3])
            self.voltage_v = float(data[4])

    def start_footprint_locked(self, x, y):
        self.path_active = True
        self.active_path_x = [x]
        self.active_path_y = [y]
        self.last_path_x = x
        self.last_path_y = y

    def finish_footprint_locked(self):
        if len(self.active_path_x) >= 2:
            segment = np.column_stack([
                np.array(self.active_path_x),
                np.array(self.active_path_y)
            ])

            self.completed_segments.append(segment)

            if len(self.completed_segments) > MAX_COMPLETED_SEGMENTS:
                self.completed_segments = self.completed_segments[-MAX_COMPLETED_SEGMENTS:]

        self.path_active = False
        self.active_path_x = []
        self.active_path_y = []
        self.last_path_x = None
        self.last_path_y = None

    def update_footprint_locked(self, x, y):
        armed = is_vehicle_armed_or_flying(self.vehicle_status_code)

        if not armed:
            return

        if not self.path_active:
            self.start_footprint_locked(x, y)
            return

        if self.last_path_x is None or self.last_path_y is None:
            self.active_path_x.append(x)
            self.active_path_y.append(y)
            self.last_path_x = x
            self.last_path_y = y
            return

        dist = math.hypot(x - self.last_path_x, y - self.last_path_y)

        if dist < FOOTPRINT_MIN_DIST_M:
            return

        self.active_path_x.append(x)
        self.active_path_y.append(y)

        self.last_path_x = x
        self.last_path_y = y

        if len(self.active_path_x) > MAX_ACTIVE_PATH_POINTS:
            self.active_path_x = self.active_path_x[-MAX_ACTIVE_PATH_POINTS:]
            self.active_path_y = self.active_path_y[-MAX_ACTIVE_PATH_POINTS:]

    def clear_footprints(self):
        with self.lock:
            self.path_active = False
            self.active_path_x = []
            self.active_path_y = []
            self.completed_segments = []
            self.last_path_x = None
            self.last_path_y = None

    def get_snapshot(self):
        with self.lock:
            return {
                "connected_navigation": self.connected_navigation,
                "connected_mode": self.connected_mode,
                "connected_velocity": self.connected_velocity,
                "connected_attitude": self.connected_attitude,
                "connected_battery": self.connected_battery,

                "simtime": self.simtime,

                "world_x": self.world_x,
                "world_y": self.world_y,
                "world_z": self.world_z,

                "north": self.north,
                "east": self.east,
                "down": self.down,

                "latitude": self.latitude,
                "longitude": self.longitude,
                "altitude": self.altitude,

                "ground_speed": self.ground_speed,
                "course": self.course,
                "heading_deg_180": self.heading_deg_180,
                "heading_deg_360": self.heading_deg_360,
                "heading_rad": self.heading_rad,

                "ve_x": self.ve_x,
                "ve_y": self.ve_y,
                "ve_z": self.ve_z,
                "vb_x": self.vb_x,
                "vb_y": self.vb_y,
                "vb_z": self.vb_z,
                "airspeed": self.airspeed,

                "p": self.p,
                "q": self.q,
                "r": self.r,
                "roll": self.roll,
                "pitch": self.pitch,
                "yaw": self.yaw,

                "soc_pack": self.soc_pack,
                "dod_pack": self.dod_pack,
                "current_a": self.current_a,
                "voltage_v": self.voltage_v,

                "vehicle_status_code": self.vehicle_status_code,
                "vehicle_status_text": self.vehicle_status_text,

                "transition_active": self.transition_active,
                "transition_phase": self.transition_phase,
                "flag_mode": self.flag_mode,

                "path_active": self.path_active,
                "active_path_x": list(self.active_path_x),
                "active_path_y": list(self.active_path_y),
                "completed_segments": [seg.copy() for seg in self.completed_segments],
            }


def ros_spin_thread(node):
    try:
        rclpy.spin(node)
    except Exception:
        pass


# ============================================================
# 12. Qt Instrument Widgets
# ============================================================

INSTRUMENT_BG = QColor(20, 22, 28)
INSTRUMENT_FG = QColor(220, 224, 230)
INSTRUMENT_DIM = QColor(140, 146, 156)
INSTRUMENT_ACCENT = QColor(255, 215, 0)
INSTRUMENT_GOOD = QColor(80, 200, 120)
INSTRUMENT_WARN = QColor(240, 180, 60)
INSTRUMENT_BAD = QColor(220, 60, 60)
SKY_COLOR = QColor(70, 140, 220)
GROUND_COLOR = QColor(135, 90, 45)
HORIZON_LINE = QColor(255, 255, 255)


class BigNumberWidget(QFrame):
    """
    Stacked title + large numeric value + small unit.

    Used for horizontal/vertical speed readouts.
    """

    def __init__(self, title, unit, parent=None):
        super().__init__(parent)
        self.setFrameShape(QFrame.NoFrame)
        self.setAutoFillBackground(True)

        pal = self.palette()
        pal.setColor(self.backgroundRole(), INSTRUMENT_BG)
        self.setPalette(pal)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(4)

        self.title_label = QLabel(title)
        self.title_label.setStyleSheet(
            f"color: rgb({INSTRUMENT_DIM.red()},{INSTRUMENT_DIM.green()},{INSTRUMENT_DIM.blue()});"
            " font-weight: bold;"
        )
        f = QFont()
        f.setPointSize(6)
        self.title_label.setFont(f)
        self.title_label.setAlignment(Qt.AlignLeft)

        self.value_label = QLabel("---")
        self.value_label.setStyleSheet(
            f"color: rgb({INSTRUMENT_FG.red()},{INSTRUMENT_FG.green()},{INSTRUMENT_FG.blue()});font-size:24px;"
        )
        fv = QFont("DejaVu Sans Mono")
        fv.setPointSize(13)
        fv.setBold(True)
        self.value_label.setFont(fv)
        self.value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

        self.unit_label = QLabel(unit)
        self.unit_label.setStyleSheet(
            f"color: rgb({INSTRUMENT_DIM.red()},{INSTRUMENT_DIM.green()},{INSTRUMENT_DIM.blue()});font-size:24px;"
        )
        fu = QFont()
        fu.setPointSize(6)
        self.unit_label.setFont(fu)
        self.unit_label.setAlignment(Qt.AlignRight)

        layout.addWidget(self.title_label)
        layout.addWidget(self.value_label, 1)
        layout.addWidget(self.unit_label)

        self.setMinimumHeight(110)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

    def set_value(self, value, fmt="{:+.2f}"):
        try:
            self.value_label.setText(fmt.format(value))
        except (TypeError, ValueError):
            self.value_label.setText("---")


class AltitudeBarWidget(QWidget):
    """
    Thermometer-style vertical bar.

    Sign convention: ascent positive, descent negative (user request).
    Display range: ALT_BAR_MIN_M .. ALT_BAR_MAX_M, expands upward if exceeded.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.altitude_m = 0.0
        self.setMinimumWidth(140)
        self.setMinimumHeight(280)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)

    def set_altitude(self, altitude_m):
        self.altitude_m = float(altitude_m)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()

        painter.fillRect(self.rect(), INSTRUMENT_BG)

        title_font = QFont()
        title_font.setPointSize(7)
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(INSTRUMENT_DIM)
        painter.drawText(10, 14, "ALT [m]")

        bar_x = w * 0.22
        bar_w = w * 0.14
        bar_top = 28
        bar_bottom = h - 22
        bar_h = max(bar_bottom - bar_top, 10)

        alt_max = max(ALT_BAR_MAX_M, self.altitude_m * 1.1, 1.0)
        alt_min = min(ALT_BAR_MIN_M, self.altitude_m, 0.0)
        span = max(alt_max - alt_min, 1.0)

        painter.setPen(QPen(INSTRUMENT_DIM, 1.0))
        painter.setBrush(QColor(35, 38, 46))
        painter.drawRoundedRect(QRectF(bar_x, bar_top, bar_w, bar_h), 4, 4)

        zero_frac = (0.0 - alt_min) / span
        zero_y = bar_bottom - zero_frac * bar_h

        alt_clamped = max(min(self.altitude_m, alt_max), alt_min)
        alt_frac = (alt_clamped - alt_min) / span
        alt_y = bar_bottom - alt_frac * bar_h

        if self.altitude_m >= 0.0:
            grad = QLinearGradient(0, zero_y, 0, alt_y)
            grad.setColorAt(0.0, QColor(80, 160, 220))
            grad.setColorAt(1.0, QColor(160, 220, 255))
            painter.setBrush(grad)
            painter.setPen(Qt.NoPen)
            painter.drawRect(QRectF(bar_x + 1, alt_y, bar_w - 2, zero_y - alt_y))
        else:
            grad = QLinearGradient(0, alt_y, 0, zero_y)
            grad.setColorAt(0.0, QColor(220, 90, 60))
            grad.setColorAt(1.0, QColor(255, 160, 140))
            painter.setBrush(grad)
            painter.setPen(Qt.NoPen)
            painter.drawRect(QRectF(bar_x + 1, zero_y, bar_w - 2, alt_y - zero_y))

        tick_font = QFont()
        tick_font.setPointSize(7)
        painter.setFont(tick_font)
        painter.setPen(INSTRUMENT_DIM)
        n_ticks = 6
        for i in range(n_ticks + 1):
            frac = i / n_ticks
            val = alt_min + frac * span
            y = bar_bottom - frac * bar_h
            painter.drawLine(QPointF(bar_x - 6, y), QPointF(bar_x, y))
            painter.drawText(
                QRectF(0, y - 7, bar_x - 8, 14),
                Qt.AlignRight | Qt.AlignVCenter,
                f"{val:.0f}"
            )

        painter.setPen(QPen(QColor(255, 200, 60), 1.0, Qt.DashLine))
        painter.drawLine(QPointF(bar_x - 4, zero_y), QPointF(bar_x + bar_w + 4, zero_y))

        needle_color = QColor(255, 220, 60)
        painter.setBrush(needle_color)
        painter.setPen(QPen(QColor(60, 50, 0), 1))
        path = QPainterPath()
        path.moveTo(bar_x + bar_w + 2, alt_y)
        path.lineTo(bar_x + bar_w + 14, alt_y - 6)
        path.lineTo(bar_x + bar_w + 14, alt_y + 6)
        path.closeSubpath()
        painter.drawPath(path)

        val_font = QFont("DejaVu Sans Mono")
        val_font.setPointSize(8)
        val_font.setBold(True)
        painter.setFont(val_font)
        painter.setPen(INSTRUMENT_FG)
        val_x = bar_x + bar_w + 18
        val_w = max(w - val_x - 10, 40)
        val_h = 18
        val_y = max(bar_top, min(alt_y - val_h / 2.0, bar_bottom - val_h))
        painter.drawText(
            QRectF(val_x, val_y, val_w, val_h),
            Qt.AlignLeft | Qt.AlignVCenter,
            f"{self.altitude_m:+.1f} m"
        )

        painter.setPen(INSTRUMENT_DIM)
        painter.setFont(tick_font)
        painter.drawText(
            QRectF(0, h - 14, w, 12),
            Qt.AlignHCenter | Qt.AlignVCenter,
            "+ up / − down"
        )


class AttitudeIndicatorWidget(QWidget):
    """
    Round attitude indicator (AI).

        - sky/ground filled disc, rotated by roll, translated by pitch
        - pitch ladder at every 10 deg (labels at 10/20/30/...)
        - roll scale on top arc
        - fixed airplane symbol in the center
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.roll_rad = 0.0
        self.pitch_rad = 0.0
        self.setMinimumSize(240, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_attitude(self, roll_rad, pitch_rad):
        self.roll_rad = float(roll_rad)
        self.pitch_rad = float(pitch_rad)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        painter.fillRect(self.rect(), INSTRUMENT_BG)
        # Scale a complete dial, including fonts/ticks, as one unit. Reserve
        # separate header/footer bands so compact docks never clip readouts.
        scale = min(self.width() / 200.0, self.height() / 220.0)
        painter.translate((self.width()-200*scale)/2, (self.height()-220*scale)/2)
        painter.scale(scale, scale)
        w, h = 200.0, 220.0
        cx, cy, radius = 100.0, 110.0, 76.0

        title_font = QFont()
        title_font.setPixelSize(13)
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(INSTRUMENT_DIM)
        painter.drawText(QRectF(0, 0, w, 22), Qt.AlignCenter, "ATTITUDE")

        path = QPainterPath()
        path.addEllipse(QPointF(cx, cy), radius, radius)
        painter.setClipPath(path)

        painter.save()
        painter.translate(cx, cy)
        painter.rotate(-math.degrees(self.roll_rad))

        pitch_deg = math.degrees(self.pitch_rad)
        px_per_deg = radius / 50.0
        pitch_offset = pitch_deg * px_per_deg

        big = radius * 3
        painter.setPen(Qt.NoPen)
        painter.setBrush(SKY_COLOR)
        painter.drawRect(QRectF(-big, -big, big * 2, big + pitch_offset))
        painter.setBrush(GROUND_COLOR)
        painter.drawRect(QRectF(-big, pitch_offset, big * 2, big * 2))

        painter.setPen(QPen(HORIZON_LINE, 2.0))
        painter.drawLine(QPointF(-big, pitch_offset), QPointF(big, pitch_offset))

        ladder_font = QFont()
        ladder_font.setPixelSize(12)
        painter.setFont(ladder_font)
        painter.setPen(QPen(HORIZON_LINE, 1.0))

        for deg in range(-90, 91, 10):
            if deg == 0:
                continue
            y = pitch_offset - deg * px_per_deg
            if abs(y) > radius * 1.1:
                continue
            line_w = 25 if deg % 30 == 0 else 18
            painter.drawLine(QPointF(-line_w, y), QPointF(line_w, y))
            if deg % 10 == 0:
                painter.drawText(
                    QRectF(line_w + 2, y - 8, 24, 16),
                    Qt.AlignLeft | Qt.AlignVCenter,
                    f"{abs(deg)}"
                )
                painter.drawText(
                    QRectF(-line_w - 26, y - 8, 24, 16),
                    Qt.AlignRight | Qt.AlignVCenter,
                    f"{abs(deg)}"
                )

        painter.restore()

        painter.setClipping(False)

        painter.setPen(QPen(INSTRUMENT_DIM, 2.0))
        painter.setBrush(Qt.NoBrush)
        painter.drawEllipse(QPointF(cx, cy), radius, radius)

        painter.save()
        painter.translate(cx, cy)
        painter.setPen(QPen(INSTRUMENT_FG, 1.5))
        for deg in [-60, -30, -20, -10, 0, 10, 20, 30, 60]:
            painter.save()
            painter.rotate(deg)
            length = 10 if abs(deg) in (10, 20) else 14
            painter.drawLine(QPointF(0, -radius), QPointF(0, -radius + length))
            painter.restore()

        painter.setBrush(INSTRUMENT_ACCENT)
        tri = QPolygonF([
            QPointF(0, -radius + 16),
            QPointF(-7, -radius + 2),
            QPointF(7, -radius + 2),
        ])
        painter.save()
        painter.rotate(-math.degrees(self.roll_rad))
        painter.drawPolygon(tri)
        painter.restore()

        painter.setPen(QPen(INSTRUMENT_ACCENT, 3.0))
        painter.setBrush(Qt.NoBrush)
        painter.drawLine(QPointF(-radius * 0.55, 0), QPointF(-radius * 0.20, 0))
        painter.drawLine(QPointF(radius * 0.20, 0), QPointF(radius * 0.55, 0))
        painter.drawLine(QPointF(-radius * 0.20, 0), QPointF(-radius * 0.10, 7))
        painter.drawLine(QPointF(radius * 0.20, 0), QPointF(radius * 0.10, 7))
        painter.setBrush(INSTRUMENT_ACCENT)
        painter.drawEllipse(QPointF(0, 0), 3, 3)

        painter.restore()

        text_font = QFont("DejaVu Sans Mono")
        text_font.setPixelSize(12)
        painter.setFont(text_font)
        painter.setPen(INSTRUMENT_FG)
        painter.drawText(
            QRectF(0, h - 24, w, 22), Qt.AlignCenter,
            f"R {math.degrees(self.roll_rad):+6.1f}  P {math.degrees(self.pitch_rad):+6.1f}"
        )


class HeadingIndicatorWidget(QWidget):
    """
    Round HSI-style compass with rotating card.

    Compass card rotates inversely with yaw so that current heading
    sits at the top (12 o'clock lubber line).
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.heading_deg = 0.0
        self.setMinimumSize(240, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_heading_deg(self, heading_deg):
        self.heading_deg = float(heading_deg) % 360.0
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        painter.fillRect(self.rect(), INSTRUMENT_BG)
        # Scale a complete dial, including fonts/ticks, as one unit. Reserve
        # separate header/footer bands so compact docks never clip readouts.
        scale = min(self.width() / 200.0, self.height() / 220.0)
        painter.translate((self.width()-200*scale)/2, (self.height()-220*scale)/2)
        painter.scale(scale, scale)
        w, h = 200.0, 220.0
        cx, cy, radius = 100.0, 110.0, 76.0

        title_font = QFont()
        title_font.setPixelSize(13)
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(INSTRUMENT_DIM)
        painter.drawText(QRectF(0, 0, w, 22), Qt.AlignCenter, "HEADING")

        painter.setBrush(QColor(35, 38, 46))
        painter.setPen(QPen(INSTRUMENT_DIM, 2.0))
        painter.drawEllipse(QPointF(cx, cy), radius, radius)

        painter.save()
        painter.translate(cx, cy)
        painter.rotate(-self.heading_deg)

        tick_font = QFont()
        tick_font.setPixelSize(13)
        tick_font.setBold(True)
        painter.setFont(tick_font)

        cardinals = {0: "N", 90: "E", 180: "S", 270: "W"}

        for deg in range(0, 360, 5):
            painter.save()
            painter.rotate(deg)
            if deg % 30 == 0:
                pen = QPen(INSTRUMENT_FG, 2.0)
                painter.setPen(pen)
                painter.drawLine(QPointF(0, -radius), QPointF(0, -radius + 14))
            elif deg % 10 == 0:
                pen = QPen(INSTRUMENT_FG, 1.0)
                painter.setPen(pen)
                painter.drawLine(QPointF(0, -radius), QPointF(0, -radius + 8))
            else:
                pen = QPen(INSTRUMENT_DIM, 1.0)
                painter.setPen(pen)
                painter.drawLine(QPointF(0, -radius), QPointF(0, -radius + 5))
            painter.restore()

        for deg in range(0, 360, 30):
            painter.save()
            painter.rotate(deg)
            label = cardinals.get(deg, str(deg // 10))
            if deg in cardinals:
                painter.setPen(INSTRUMENT_ACCENT)
            else:
                painter.setPen(INSTRUMENT_FG)
            painter.drawText(
                QRectF(-16, -radius + 16, 32, 16),
                Qt.AlignHCenter | Qt.AlignVCenter,
                label
            )
            painter.restore()

        painter.restore()

        painter.setBrush(INSTRUMENT_ACCENT)
        painter.setPen(QPen(QColor(60, 50, 0), 1))
        tri = QPolygonF([
            QPointF(cx, cy - radius - 2),
            QPointF(cx - 6, cy - radius - 10),
            QPointF(cx + 6, cy - radius - 10),
        ])
        painter.drawPolygon(tri)

        painter.save()
        painter.translate(cx, cy)
        painter.setPen(QPen(INSTRUMENT_FG, 2.5))
        painter.setBrush(INSTRUMENT_FG)
        ac = QPolygonF([
            QPointF(0, -radius * 0.55),
            QPointF(-radius * 0.18, 0),
            QPointF(-radius * 0.06, -radius * 0.08),
            QPointF(-radius * 0.06, radius * 0.30),
            QPointF(-radius * 0.20, radius * 0.36),
            QPointF(-radius * 0.20, radius * 0.44),
            QPointF(0, radius * 0.34),
            QPointF(radius * 0.20, radius * 0.44),
            QPointF(radius * 0.20, radius * 0.36),
            QPointF(radius * 0.06, radius * 0.30),
            QPointF(radius * 0.06, -radius * 0.08),
            QPointF(radius * 0.18, 0),
        ])
        painter.drawPolygon(ac)
        painter.restore()

        readout_font = QFont("DejaVu Sans Mono")
        readout_font.setPixelSize(13)
        readout_font.setBold(True)
        painter.setFont(readout_font)
        painter.setPen(INSTRUMENT_FG)
        painter.drawText(
            QRectF(0, h - 24, w, 22),
            Qt.AlignHCenter | Qt.AlignVCenter,
            f"{self.heading_deg:06.2f}°"
        )


class BatterySOCWidget(QWidget):
    """
    Horizontal SOC bar with percent readout.

    Color: green > 50%, yellow 20..50%, red < 20%.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.soc_percent = 0.0
        self.voltage_v = 0.0
        self.current_a = 0.0
        self.setMinimumHeight(120)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

    def set_state(self, soc_percent, voltage_v, current_a):
        if soc_percent <= 1.5:
            soc_percent = soc_percent * 100.0
        self.soc_percent = max(0.0, min(100.0, float(soc_percent)))
        self.voltage_v = float(voltage_v)
        self.current_a = float(current_a)
        self.update()

    def soc_color(self):
        if self.soc_percent >= 50.0:
            return INSTRUMENT_GOOD
        if self.soc_percent >= 20.0:
            return INSTRUMENT_WARN
        return INSTRUMENT_BAD

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()

        painter.fillRect(self.rect(), INSTRUMENT_BG)

        title_font = QFont()
        title_font.setPointSize(7)
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(INSTRUMENT_DIM)
        painter.drawText(14, 18, "BATT SOC")

        body_x = 14
        body_y = 30
        body_w = w - 28 - 14
        body_h = h - 30 - 32

        cap_w = 6
        cap_h = body_h * 0.5

        painter.setPen(QPen(INSTRUMENT_DIM, 1.5))
        painter.setBrush(QColor(35, 38, 46))
        painter.drawRoundedRect(QRectF(body_x, body_y, body_w, body_h), 4, 4)
        painter.drawRect(QRectF(body_x + body_w, body_y + (body_h - cap_h) / 2.0, cap_w, cap_h))

        fill_w = (body_w - 4) * (self.soc_percent / 100.0)
        col = self.soc_color()
        painter.setBrush(col)
        painter.setPen(Qt.NoPen)
        painter.drawRoundedRect(
            QRectF(body_x + 2, body_y + 2, max(fill_w, 0), body_h - 4), 3, 3
        )

        val_font = QFont("DejaVu Sans Mono")
        val_font.setPointSize(8)
        val_font.setBold(True)
        painter.setFont(val_font)
        painter.setPen(INSTRUMENT_FG)
        painter.drawText(
            QRectF(body_x, body_y, body_w, body_h),
            Qt.AlignCenter,
            f"{self.soc_percent:5.1f} %"
        )

        info_font = QFont("DejaVu Sans Mono")
        info_font.setPointSize(6)
        painter.setFont(info_font)
        painter.setPen(INSTRUMENT_DIM)
        painter.drawText(
            QRectF(0, h - 24, w, 16),
            Qt.AlignHCenter | Qt.AlignVCenter,
            f"V={self.voltage_v:6.2f} V   I={self.current_a:+6.2f} A"
        )


# ============================================================
# 13. Map Widget (pyqtgraph)
# ============================================================

class MapPlotWidget(pg.PlotWidget):
    """
    pyqtgraph PlotWidget configured to mimic the matplotlib map behavior.

        - wheel zoom around cursor with ZOOM_SCALE
        - left-drag pan
        - clamped to MAP bounds with MIN_VIEW_WIDTH/HEIGHT
        - hover emits world (x, y) so the parent can update status text
    """

    def __init__(self, parent=None):
        super().__init__(parent)

        self.setBackground(QColor(10, 12, 16))
        self.setAntialiasing(True)

        self.plot_item = self.getPlotItem()
        self.plot_item.showAxis("left", True)
        self.plot_item.showAxis("bottom", True)
        self.plot_item.setLabel("bottom", "World ENU X — East [m]")
        self.plot_item.setLabel("left", "World ENU Y — North [m]")
        self.plot_item.setTitle("2D GCS Map: Realtime Drone / Heading / Arm-Disarm Footprint")
        self.plot_item.showGrid(x=True, y=True, alpha=0.35)
        self.plot_item.setAspectLocked(True, ratio=1.0)

        self.vb = self.plot_item.getViewBox()
        self.vb.setMouseMode(pg.ViewBox.PanMode)
        self.vb.setLimits(
            xMin=MAP_X_MIN, xMax=MAP_X_MAX,
            yMin=MAP_Y_MIN, yMax=MAP_Y_MAX,
            minXRange=MIN_VIEW_WIDTH_M, maxXRange=MAP_SIZE_X,
            minYRange=MIN_VIEW_HEIGHT_M, maxYRange=MAP_SIZE_Y,
        )

        self.setMouseTracking(True)
        self.scene().sigMouseMoved.connect(self._on_scene_mouse_moved)

        self._user_interacted = False
        self._on_hover = None

    def set_hover_callback(self, callback):
        self._on_hover = callback

    def consume_user_interacted(self):
        v = self._user_interacted
        self._user_interacted = False
        return v

    def wheelEvent(self, ev):
        if self._on_hover is None:
            pass

        pos = ev.position() if hasattr(ev, "position") else ev.posF()
        scene_pos = self.mapToScene(QPoint(int(pos.x()), int(pos.y())))
        view_pos = self.vb.mapSceneToView(scene_pos)
        xdata = view_pos.x()
        ydata = view_pos.y()

        if ev.angleDelta().y() > 0:
            scale_factor = 1.0 / ZOOM_SCALE
        elif ev.angleDelta().y() < 0:
            scale_factor = ZOOM_SCALE
        else:
            scale_factor = 1.0

        (cur_x_min, cur_x_max), (cur_y_min, cur_y_max) = self.vb.viewRange()
        cur_w = cur_x_max - cur_x_min
        cur_h = cur_y_max - cur_y_min

        new_w = cur_w * scale_factor
        new_h = cur_h * scale_factor

        new_w = min(max(new_w, MIN_VIEW_WIDTH_M), MAP_SIZE_X)
        new_h = min(max(new_h, MIN_VIEW_HEIGHT_M), MAP_SIZE_Y)

        relx = (cur_x_max - xdata) / cur_w if cur_w > 0 else 0.5
        rely = (cur_y_max - ydata) / cur_h if cur_h > 0 else 0.5

        x_min = xdata - new_w * (1.0 - relx)
        x_max = xdata + new_w * relx
        y_min = ydata - new_h * (1.0 - rely)
        y_max = ydata + new_h * rely

        x_min, x_max, y_min, y_max = clamp_limits(x_min, x_max, y_min, y_max)

        self.vb.setRange(
            xRange=(x_min, x_max),
            yRange=(y_min, y_max),
            padding=0,
        )

        self._user_interacted = True
        ev.accept()

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self._user_interacted = True
        super().mousePressEvent(ev)

    def set_view(self, view_name):
        x_min, x_max, y_min, y_max = get_view_limits(view_name)
        x_min, x_max, y_min, y_max = clamp_limits(x_min, x_max, y_min, y_max)
        self.vb.setRange(
            xRange=(x_min, x_max),
            yRange=(y_min, y_max),
            padding=0,
        )

    def _on_scene_mouse_moved(self, scene_pos):
        if self._on_hover is None:
            return

        view_pos = self.vb.mapSceneToView(scene_pos)
        x = view_pos.x()
        y = view_pos.y()
        if MAP_X_MIN <= x <= MAP_X_MAX and MAP_Y_MIN <= y <= MAP_Y_MAX:
            self._on_hover(x, y)


def make_rgb_qimage(display_rgb):
    """Convert (h, w, 3) float [0, 1] array to QImage (RGBA8888)."""
    arr = (np.clip(display_rgb, 0.0, 1.0) * 255).astype(np.uint8)
    h, w, _ = arr.shape
    rgba = np.empty((h, w, 4), dtype=np.uint8)
    rgba[..., 0:3] = arr
    rgba[..., 3] = 255
    rgba = np.ascontiguousarray(rgba)
    img = QImage(rgba.data, w, h, 4 * w, QImage.Format_RGBA8888).copy()
    return img


def populate_map_static(map_widget, display_rgb, display_h_m):
    """
    Add terrain background, contour, NED origin and landing/fire markers.

    Return dynamic items (drone marker, heading line, active path,
    completed path).
    """
    display_rgb_u8 = (np.clip(display_rgb, 0.0, 1.0) * 255).astype(np.uint8)
    display_rgb_u8 = np.ascontiguousarray(display_rgb_u8)
    img_item = pg.ImageItem(axisOrder="row-major")
    img_item.setImage(display_rgb_u8, autoLevels=False, levels=(0, 255))
    img_item.setRect(QRectF(MAP_X_MIN, MAP_Y_MIN, MAP_SIZE_X, MAP_SIZE_Y))
    img_item.setZValue(-100)
    map_widget.plot_item.addItem(img_item)

    if SHOW_CONTOUR:
        h_min = float(display_h_m.min())
        h_max = float(display_h_m.max())
        levels = np.linspace(h_min, h_max, 25)
        contour_pen = pg.mkPen(color=(20, 22, 28, 115), width=0.35)
        for lvl in levels:
            iso = pg.IsocurveItem(data=display_h_m, level=float(lvl), pen=contour_pen)
            iso.setParentItem(img_item)
            iso.setZValue(10)

    plus = pg.ScatterPlotItem(
        x=[NED_ORIGIN_WORLD_X],
        y=[NED_ORIGIN_WORLD_Y],
        symbol="+",
        size=26,
        pen=pg.mkPen(color=(255, 255, 255), width=2.0),
        brush=None,
    )
    map_widget.plot_item.addItem(plus)

    landing = pg.ScatterPlotItem(
        x=[LANDING_WORLD_X],
        y=[LANDING_WORLD_Y],
        symbol="s",
        size=16,
        pen=pg.mkPen(color=(0, 0, 0), width=1.2),
        brush=pg.mkBrush(255, 215, 0, 220),
    )
    map_widget.plot_item.addItem(landing)

    landing_text = pg.TextItem(
        text="Home / Landing pad" if _scene_path.exists() else _marker_label("Landing Sign", LANDING_WORLD_X, LANDING_WORLD_Y, LANDING_WORLD_Z),
        color=(240, 240, 240),
        anchor=(0.0, 1.0),
    )
    landing_text.setPos(LANDING_WORLD_X + 10, LANDING_WORLD_Y + 12)
    map_widget.plot_item.addItem(landing_text)

    fire = pg.ScatterPlotItem(
        x=[FIRE_WORLD_X],
        y=[FIRE_WORLD_Y],
        symbol="x",
        size=18,
        pen=pg.mkPen(color=(255, 80, 60), width=2.2),
        brush=None,
    )
    map_widget.plot_item.addItem(fire)

    fire_text = pg.TextItem(
        text="Fire" if _scene_path.exists() else _marker_label("Fire Box", FIRE_WORLD_X, FIRE_WORLD_Y, FIRE_WORLD_Z),
        color=(240, 240, 240),
        anchor=(1.0, 1.0),
    )
    fire_text.setPos(FIRE_WORLD_X - 62, FIRE_WORLD_Y + 12)
    map_widget.plot_item.addItem(fire_text)

    _print_marker("Landing Sign", LANDING_WORLD_X, LANDING_WORLD_Y, LANDING_WORLD_Z)
    _print_marker("Fire Box", FIRE_WORLD_X, FIRE_WORLD_Y, FIRE_WORLD_Z)

    completed_curve = pg.PlotCurveItem(
        pen=pg.mkPen(color=(190, 190, 190), width=1.2, style=Qt.DashLine),
        connect="finite",
    )
    map_widget.plot_item.addItem(completed_curve)

    active_curve = pg.PlotCurveItem(
        pen=pg.mkPen(color=(80, 180, 255), width=1.8),
    )
    map_widget.plot_item.addItem(active_curve)

    drone_marker = pg.ScatterPlotItem(
        x=[DRONE_START_WORLD_X],
        y=[DRONE_START_WORLD_Y],
        symbol="o",
        size=14,
        pen=pg.mkPen(color=(0, 0, 0), width=1.0),
        brush=pg.mkBrush(230, 60, 60, 240),
    )
    map_widget.plot_item.addItem(drone_marker)

    heading_line = pg.PlotCurveItem(
        pen=pg.mkPen(color=(230, 60, 60), width=2.5),
    )
    map_widget.plot_item.addItem(heading_line)

    heading_arrow = pg.ArrowItem(
        angle=0,
        tipAngle=30,
        baseAngle=20,
        headLen=14,
        tailLen=0,
        brush=pg.mkBrush(230, 60, 60, 255),
        pen=pg.mkPen(color=(120, 30, 30), width=1.0),
    )
    map_widget.plot_item.addItem(heading_arrow)
    heading_arrow.setPos(DRONE_START_WORLD_X, DRONE_START_WORLD_Y)

    return {
        "completed_curve": completed_curve,
        "active_curve": active_curve,
        "drone_marker": drone_marker,
        "heading_line": heading_line,
        "heading_arrow": heading_arrow,
    }


def _marker_label(label, x, y, z):
    n, e, d = world_enu_to_controller_ned(x, y, z)
    return (
        f"{label}\n"
        f"ENU=({x:.0f}, {y:.0f})\n"
        f"NED=({n:.0f}, {e:.0f}, {d:.0f})"
    )


def _print_marker(label, x, y, z):
    n, e, d = world_enu_to_controller_ned(x, y, z)
    lat, lon, alt = world_enu_to_lla(x, y, z)
    print(f"[{label}]")
    print(f"  World ENU : x={x:.2f}, y={y:.2f}, z={z:.2f}")
    print(f"  Ctrl NED  : n={n:.2f}, e={e:.2f}, d={d:.2f}")
    print(f"  LLA       : lat={lat:.8f}, lon={lon:.8f}, alt={alt:.2f}")


# ============================================================
# 14. Main Window
# ============================================================

class GCS2DMapMainWindow(QMainWindow):
    def __init__(self, gcs_node, display_rgb, display_h_m):
        super().__init__()
        self.setWindowTitle("VTOL Mission Control — Terrain / Flight / Mission")
        self.resize(1750, 1080)
        # Reuse the existing Qt application and ROS node; no second GCS process.
        from PyQt5.QtWidgets import QDockWidget, QScrollArea, QToolBar, QGroupBox, QProgressBar
        from .mission_panel import MissionPanel
        project_root = Path(os.environ["VTOL_GAZEBO_ROOT"]).resolve().parent
        self.gcs_node = gcs_node
        self.display_h_m = display_h_m
        self.follow_state = {"enabled": FOLLOW_DRONE_DEFAULT}

        central = QWidget()
        self.setCentralWidget(central)
        central.setStyleSheet("background-color: rgb(14, 16, 20); color: rgb(220, 224, 230);")

        root_layout = QHBoxLayout(central)
        root_layout.setContentsMargins(12, 12, 12, 12)
        root_layout.setSpacing(14)

        self.map_widget = MapPlotWidget()
        self.map_widget.set_hover_callback(self._on_map_hover)
        self.map_widget.setMinimumWidth(480)
        self.mission_panel=MissionPanel(project_root,ros_node=gcs_node,map_widget=self.map_widget)
        self.mission_panel.layout().removeWidget(self.mission_panel.tabs)
        root_layout.addWidget(self.mission_panel.tabs,4)
        self.status_label = QLabel("Waiting for ROS2 navigation/mode topics...", self.map_widget)
        self.status_label.setStyleSheet(
            "color: rgb(225, 228, 232);"
            "background-color: rgba(20, 22, 28, 200);"
            "padding: 4px 6px;"
            "border-radius: 4px;"
        )
        f = QFont("DejaVu Sans Mono")
        f.setPointSize(7)
        self.status_label.setFont(f)
        self.status_label.move(10, 10)
        self.status_label.adjustSize()
        self.status_label.hide()
        debug_action=self.menuBar().addAction("진단 표시");debug_action.setCheckable(True);debug_action.toggled.connect(self.status_label.setVisible)

        self.hint_label = QLabel(
            "Wheel=Zoom | Left Drag=Pan | 1=Full | 2=Mission | 3=Close | F=Follow "
            "| C=Clear Footprint | Q/ESC=Quit",
            self.map_widget,
        )
        self.hint_label.setStyleSheet(
            "color: rgb(225, 228, 232);"
            "background-color: rgba(20, 22, 28, 180);"
            "padding: 4px 6px;"
            "border-radius: 4px;"
        )
        fh = QFont()
        fh.setPointSize(7)
        self.hint_label.setFont(fh)
        self.hint_label.adjustSize()
        self.hint_label.show()

        right_panel = QWidget()
        right_panel.setMinimumWidth(300)
        right_panel.setMaximumWidth(400)
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(4, 4, 4, 4)
        right_layout.setSpacing(8)

        speed_row = QWidget()
        speed_row.setFixedHeight(110)
        speed_row_layout = QHBoxLayout(speed_row)
        speed_row_layout.setContentsMargins(0, 0, 0, 0)
        speed_row_layout.setSpacing(12)

        self.vh_widget = BigNumberWidget("HORIZ SPEED", "m/s")
        self.vv_widget = BigNumberWidget("VERT SPEED (+up)", "m/s")
        speed_row_layout.addWidget(self.vh_widget, 1)
        speed_row_layout.addWidget(self.vv_widget, 1)

        instruments_row = QWidget()
        instruments_layout = QHBoxLayout(instruments_row)
        instruments_layout.setContentsMargins(0, 0, 0, 0)
        instruments_layout.setSpacing(12)

        self.ai_widget = AttitudeIndicatorWidget()
        self.hi_widget = HeadingIndicatorWidget()
        instruments_layout.addWidget(self.ai_widget, 1)
        instruments_layout.addWidget(self.hi_widget, 1)

        self.alt_widget = AltitudeBarWidget()
        self.batt_widget = BatterySOCWidget()

        self.ai_widget.setMinimumSize(140,140);self.hi_widget.setMinimumSize(140,140)
        self.alt_widget.setMinimumHeight(220);self.batt_widget.setFixedHeight(120)
        instruments_row.setFixedHeight(200)

        right_layout.addWidget(speed_row)
        right_layout.addWidget(instruments_row)
        mission_box=QGroupBox("비행 조작");mission_box_layout=QVBoxLayout(mission_box)
        mission_box_layout.setContentsMargins(6,8,6,6)
        mission_box_layout.addWidget(self.mission_panel)
        mission_box.setSizePolicy(QSizePolicy.Preferred,QSizePolicy.Fixed)
        right_layout.addWidget(mission_box)
        right_layout.addWidget(self.alt_widget, 1)
        right_layout.addWidget(self.batt_widget)

        instrument_dock=QDockWidget("비행 계기 · 조작",self)
        instrument_scroll=QScrollArea();instrument_scroll.setWidgetResizable(True);instrument_scroll.setFrameShape(QFrame.NoFrame);instrument_scroll.setWidget(right_panel)
        instrument_dock.setWidget(instrument_scroll)
        self.addDockWidget(Qt.LeftDockWidgetArea,instrument_dock)
        self.instrument_dock=instrument_dock
        # Independent narrow, vertical observation dock; existing controls stay left.
        from .gazebo_view_panel import GazeboViewPanel
        self.gazebo_view_panel = GazeboViewPanel(gcs_node, self.mission_panel, self)
        gazebo_scroll = QScrollArea(); gazebo_scroll.setWidgetResizable(True)
        gazebo_scroll.setFrameShape(QFrame.NoFrame); gazebo_scroll.setWidget(self.gazebo_view_panel)
        self.gazebo_dock = QDockWidget("Gazebo 보기", self)
        self.gazebo_dock.setObjectName("gazebo_observation_dock")
        self.gazebo_dock.setWidget(gazebo_scroll)
        self.gazebo_dock.setMinimumWidth(230); self.gazebo_dock.setMaximumWidth(280)
        self.addDockWidget(Qt.RightDockWidgetArea, self.gazebo_dock)
        self.menuBar().addAction(self.gazebo_dock.toggleViewAction())
        self.resizeDocks([self.gazebo_dock], [250], Qt.Horizontal)
        self.menuBar().addAction(instrument_dock.toggleViewAction())
        self.setStyleSheet("""
            QMainWindow,QWidget {background:#18212c;color:#e5edf5;font-size:12px;}
            QDockWidget::title {background:#243345;padding:8px;font-weight:bold;}
            QPushButton {background:#2a3c50;border:1px solid #415a73;border-radius:5px;padding:7px;}
            QPushButton:hover {background:#355573;} QPushButton:disabled {color:#687789;background:#202b37;}
            QDoubleSpinBox,QPlainTextEdit {background:#111b25;border:1px solid #415a73;padding:5px;}
            QTabBar::tab {padding:9px 16px;background:#243345;} QTabBar::tab:selected {background:#35638b;}
            QToolBar {spacing:8px;padding:5px;} QScrollArea {border:0;}
        """)
        bar=QToolBar('지도 및 화면',self);bar.setMovable(False);self.addToolBar(bar)
        for title,callback in [('2D 지도',lambda:self.mission_panel.tabs.setCurrentIndex(0)),
                               ('3D 지형',lambda:self.mission_panel.tabs.setCurrentIndex(1)),
                               ('전체 지형',lambda:self.map_widget.set_view('full')),
                               ('경로 맞춤',self.mission_panel.fit_route)]:
            bar.addAction(title,callback)
        bar.addSeparator();bar.addAction(instrument_dock.toggleViewAction())
        self.overview=QLabel('Telemetry 연결 대기');self.statusBar().addWidget(self.overview,1)
        self.route_progress=QProgressBar();self.route_progress.setRange(0,1000);self.route_progress.setFixedWidth(250)
        self.route_progress.setToolTip('진입·Scan·FW복귀의 계획 수평거리 기준 추정. 이륙·천이·MC착륙 시간 및 촬영 Coverage와 다릅니다. 경로 변경 시 추정치가 달라질 수 있습니다. 100% 이후에도 착륙/EngineOff 단계가 남습니다.')
        self.statusBar().addPermanentWidget(self.route_progress)
        self.overview_timer=QTimer(self);self.overview_timer.timeout.connect(self._update_overview);self.overview_timer.start(250)
        self.resizeDocks([instrument_dock],[340],Qt.Horizontal)


        self.dynamic_items = populate_map_static(
            self.map_widget, display_rgb, display_h_m
        )
        self.map_widget.set_view('full')

        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._on_timer_tick)
        self.timer.start()

        self._mouse_status_cache = None

    def _update_overview(self):
        s=self.mission_panel.latest_status
        progress=self.mission_panel.whole_route_progress()
        self.route_progress.setValue(round(progress*10) if progress is not None else 0)
        self.route_progress.setFormat('전체 FW 경로 %.1f%%'%progress if progress is not None else '전체 FW 경로 —')
        self.overview.setText('  %s   |   Mode %s   |   AGL %s m   |   Va %s m/s   |   Scan %s%%' % (
            s.get('phase','UNKNOWN'),s.get('flight_mode','UNKNOWN'),s.get('terrain_agl_m','—'),
            s.get('airspeed_mps','—'),s.get('scan_route_progress_pct','—')))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "hint_label"):
            mw = self.map_widget
            self.hint_label.adjustSize()
            self.hint_label.move(12, mw.height() - self.hint_label.height() - 12)
            self.status_label.adjustSize()

    def keyPressEvent(self, event):
        key = event.key()
        if key == Qt.Key_1:
            self.follow_state["enabled"] = False
            self.map_widget.set_view("full")
        elif key == Qt.Key_2:
            self.follow_state["enabled"] = False
            self.map_widget.set_view("mission")
        elif key == Qt.Key_3:
            self.follow_state["enabled"] = False
            self.map_widget.set_view("close")
        elif key in (Qt.Key_F,):
            self.follow_state["enabled"] = not self.follow_state["enabled"]
        elif key in (Qt.Key_C,):
            self.gcs_node.clear_footprints()
        elif key in (Qt.Key_Q, Qt.Key_Escape):
            self.close()
        else:
            super().keyPressEvent(event)

    def _on_map_hover(self, x_east, y_north):
        terrain_z = terrain_height_at(self.display_h_m, x_east, y_north)
        n, e, d_ground = world_enu_to_controller_ned(x_east, y_north, terrain_z)
        lat, lon, _ = world_enu_to_lla(x_east, y_north, 0.0)
        _, _, alt_ground = world_enu_to_lla(x_east, y_north, terrain_z)
        self._mouse_status_cache = {
            "x": x_east,
            "y": y_north,
            "terrain_z": terrain_z,
            "n": n,
            "e": e,
            "d_ground": d_ground,
            "lat": lat,
            "lon": lon,
            "alt_ground": alt_ground,
        }

    def _on_timer_tick(self):
        global NED_ORIGIN_WORLD_X, NED_ORIGIN_WORLD_Y, NED_ORIGIN_WORLD_Z
        observed=self.mission_panel.latest_status.get('ned_origin_world')
        if observed is not None and len(observed)==3 and all(math.isfinite(float(v)) for v in observed):
            NED_ORIGIN_WORLD_X,NED_ORIGIN_WORLD_Y,NED_ORIGIN_WORLD_Z=map(float,observed)
        if self.map_widget.consume_user_interacted():
            self.follow_state["enabled"] = False

        data = self.gcs_node.get_snapshot()

        x = data["world_x"]
        y = data["world_y"]
        heading_rad = data["heading_rad"]

        items = self.dynamic_items
        items["drone_marker"].setData(x=[x], y=[y])

        dx_unit, dy_unit = heading_to_map_vector(heading_rad)
        tip_x = x + dx_unit * ARROW_LENGTH_M
        tip_y = y + dy_unit * ARROW_LENGTH_M
        items["heading_line"].setData([x, tip_x], [y, tip_y])

        arrow_deg = math.degrees(math.atan2(dy_unit, dx_unit))
        items["heading_arrow"].setPos(tip_x, tip_y)
        items["heading_arrow"].setStyle(angle=180.0 - arrow_deg)

        if data["active_path_x"]:
            items["active_curve"].setData(
                data["active_path_x"], data["active_path_y"]
            )
        else:
            items["active_curve"].setData([], [])

        completed = data["completed_segments"]
        if completed:
            xs = []
            ys = []
            for seg in completed:
                xs.extend(seg[:, 0].tolist())
                ys.extend(seg[:, 1].tolist())
                xs.append(float("nan"))
                ys.append(float("nan"))
            items["completed_curve"].setData(xs, ys, connect="finite")
        else:
            items["completed_curve"].setData([], [])

        if self.follow_state["enabled"]:
            (cur_x_min, cur_x_max), (cur_y_min, cur_y_max) = self.map_widget.vb.viewRange()
            width = cur_x_max - cur_x_min
            height = cur_y_max - cur_y_min
            x_min = x - width / 2.0
            x_max = x + width / 2.0
            y_min = y - height / 2.0
            y_max = y + height / 2.0
            x_min, x_max, y_min, y_max = clamp_limits(x_min, x_max, y_min, y_max)
            self.map_widget.vb.setRange(
                xRange=(x_min, x_max),
                yRange=(y_min, y_max),
                padding=0,
            )

        # Vertical speed: NED Ve_z is downward-positive → flip sign for "+up".
        vh = data["ground_speed"]
        vv = -data["ve_z"]
        self.vh_widget.set_value(vh, fmt="{:+6.2f}")
        self.vv_widget.set_value(vv, fmt="{:+6.2f}")

        self.alt_widget.set_altitude(data["altitude"])

        self.ai_widget.set_attitude(data["roll"], data["pitch"])
        self.hi_widget.set_heading_deg(data["heading_deg_360"])

        self.batt_widget.set_state(
            data["soc_pack"], data["voltage_v"], data["current_a"]
        )

        nav_state = "OK" if data["connected_navigation"] else "WAIT"
        mode_state = "OK" if data["connected_mode"] else "WAIT"
        vel_state = "OK" if data["connected_velocity"] else "WAIT"
        att_state = "OK" if data["connected_attitude"] else "WAIT"
        batt_state = "OK" if data["connected_battery"] else "WAIT"

        text = (
            f"ROS Topics\n"
            f"  Navigation: {nav_state}  {NAVIGATION_TOPIC}\n"
            f"  Mode      : {mode_state}  {MODE_TOPIC}\n"
            f"  Velocity  : {vel_state}  {VELOCITY_TOPIC}\n"
            f"  Attitude  : {att_state}  {ATTITUDE_TOPIC}\n"
            f"  Battery   : {batt_state}  {BATTERY_TOPIC}\n"
            f"\n"
            f"Drone State\n"
            f"  Status: {data['vehicle_status_text']} ({data['vehicle_status_code']})\n"
            f"  SimTime: {data['simtime']:.2f} s\n"
            f"  ENU: X={data['world_x']:.2f}, Y={data['world_y']:.2f}, Z={data['world_z']:.2f}\n"
            f"  NED: N={data['north']:.2f}, E={data['east']:.2f}, D={data['down']:.2f}\n"
            f"  LLA: {data['latitude']:.8f}, {data['longitude']:.8f}, {data['altitude']:.2f}\n"
            f"  Heading: {data['heading_deg_360']:.2f} deg / {data['heading_rad']:.3f} rad\n"
            f"  GND Speed: {data['ground_speed']:.2f} m/s\n"
            f"  Transition: {data['transition_active']}, Phase: {data['transition_phase']}\n"
            f"  Footprint active: {data['path_active']}\n"
            f"  Active points: {len(data['active_path_x'])}\n"
            f"  Completed flights: {len(data['completed_segments'])}\n"
            f"  Follow: {self.follow_state['enabled']}"
        )

        if self._mouse_status_cache is not None:
            mc = self._mouse_status_cache
            text += (
                f"\n\nMouse Position\n"
                f"  ENU: X={mc['x']:.2f}, Y={mc['y']:.2f}, TerrainZ={mc['terrain_z']:.2f}\n"
                f"  NED: N={mc['n']:.2f}, E={mc['e']:.2f}, D_ground={mc['d_ground']:.2f}\n"
                f"  LLA: {mc['lat']:.8f}, {mc['lon']:.8f}, AltGround={mc['alt_ground']:.2f}"
            )

        self.status_label.setText(text)
        self.status_label.adjustSize()


# ============================================================
# 15. Print Utility
# ============================================================

def print_origin_info():
    landing_lat, landing_lon, landing_alt = world_enu_to_lla(
        LANDING_WORLD_X,
        LANDING_WORLD_Y,
        LANDING_WORLD_Z
    )

    print("[WORLD ORIGIN LLA]")
    print(f"  lat={WORLD_LAT0_DEG:.8f}, lon={WORLD_LON0_DEG:.8f}, elev={WORLD_ELEV0_M:.2f}")

    print("[CONTROLLER NED ORIGIN = LANDING SIGN]")
    print(f"  World ENU : x={LANDING_WORLD_X:.2f}, "
          f"y={LANDING_WORLD_Y:.2f}, z={LANDING_WORLD_Z:.2f}")
    print(f"  LLA       : lat={landing_lat:.8f}, lon={landing_lon:.8f}, alt={landing_alt:.2f}")
    print("  NED       : n=0.00, e=0.00, d=0.00")


# ============================================================
# 16. Main
# ============================================================

def main(args=None):
    check_files()

    rclpy.init(args=args)

    # Mission object positions become available as overridable parameters
    # only after the node is constructed.
    gcs_node = GCS2DMapNode()

    print_origin_info()

    print("[INFO] Loading terrain map...")
    display_rgb, display_h_m = make_visual_terrain_map()

    if SAVE_BACKGROUND_IMAGE:
        save_background_image(display_rgb)

    spin_thread = threading.Thread(
        target=ros_spin_thread,
        args=(gcs_node,),
        daemon=True
    )
    spin_thread.start()

    pg.setConfigOptions(antialias=True, useOpenGL=False)

    app = QApplication.instance()
    if app is None:
        app = QApplication(sys.argv)

    window = GCS2DMapMainWindow(gcs_node, display_rgb, display_h_m)
    window.show()

    try:
        app.exec_()

    finally:
        try:
            gcs_node.destroy_node()
        except Exception:
            pass

        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
