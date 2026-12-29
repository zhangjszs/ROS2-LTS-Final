#!/usr/bin/env python3
"""把 ROS1 赛项包转成当前栈可回放的 ROS2 输入包。

只保留 /velodyne_points，并把惯导写成 /INS/ASENSING_INS
（common_msgs/msg/HuatASENSING）。

直线原始包的惯导是 /insMsg（InsMsg/ins_p2）。字段规则与已核对的
biaozhun_replay_inputs.bag 一致：
  Lat/Lon/Altitude/Ve/Vn/Heading/Pitch/Roll 原样拷贝；
  ground_velocity、角速度、加速度、标准差和状态量保持 0。
不使用 hypot(Ve, Vn)，也不拷贝陀螺。

八字和高壁原始包的惯导已是 /INS/ASENSING_INS。字段原样拷贝，
只把类型改成 common_msgs/msg/HuatASENSING。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

import rclpy
from common_msgs.msg import HuatASENSING
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import rosbag2_py


ASENSING_FIELDS = (
    "latitude",
    "longitude",
    "altitude",
    "north_velocity",
    "east_velocity",
    "ground_velocity",
    "roll",
    "pitch",
    "azimuth",
    "x_angular_velocity",
    "y_angular_velocity",
    "z_angular_velocity",
    "x_acc",
    "y_acc",
    "z_acc",
    "latitude_std",
    "longitude_std",
    "altitude_std",
    "north_velocity_std",
    "east_velocity_std",
    "ground_velocity_std",
    "roll_std",
    "pitch_std",
    "azimuth_std",
    "ins_status",
    "position_type",
    "sec_of_week",
    "gps_week_number",
    "temperature",
    "wheel_speed_status",
    "heading_type",
    "numsv",
)


def cloud_msg(msg: object) -> PointCloud2:
    out = PointCloud2()
    out.header = Header()
    out.header.stamp.sec = int(msg.header.stamp.sec)
    out.header.stamp.nanosec = int(msg.header.stamp.nanosec)
    out.header.frame_id = msg.header.frame_id
    out.height = int(msg.height)
    out.width = int(msg.width)
    for field in msg.fields:
        point_field = PointField()
        point_field.name = field.name
        point_field.offset = int(field.offset)
        point_field.datatype = int(field.datatype)
        point_field.count = int(field.count)
        out.fields.append(point_field)
    out.is_bigendian = bool(msg.is_bigendian)
    out.point_step = int(msg.point_step)
    out.row_step = int(msg.row_step)
    out.data = bytes(msg.data)
    out.is_dense = bool(msg.is_dense)
    return out


def asensing_from_p2(msg: object) -> HuatASENSING:
    out = HuatASENSING()
    out.latitude = float(msg.Lat)
    out.longitude = float(msg.Lon)
    out.altitude = float(msg.Altitude)
    out.east_velocity = float(msg.Ve)
    out.north_velocity = float(msg.Vn)
    out.ground_velocity = 0.0
    out.roll = float(msg.Roll)
    out.pitch = float(msg.Pitch)
    out.azimuth = float(msg.Heading)
    return out


def asensing_from_asensing(msg: object) -> HuatASENSING:
    out = HuatASENSING()
    for name in ASENSING_FIELDS:
        setattr(out, name, getattr(msg, name))
    return out


def detect_ins(reader: Reader) -> tuple[str, object]:
    topics = {conn.topic: conn for conn in reader.connections}
    if "/velodyne_points" not in topics:
        raise SystemExit("bag 缺少 /velodyne_points")
    if "/insMsg" in topics:
        return "/insMsg", asensing_from_p2
    if "/INS/ASENSING_INS" in topics:
        return "/INS/ASENSING_INS", asensing_from_asensing
    raise SystemExit("bag 缺少 /insMsg 和 /INS/ASENSING_INS")


def convert(src: Path, dst: Path) -> dict[str, int]:
    if dst.exists():
        raise SystemExit(f"输出已存在: {dst}")
    typestore = get_typestore(Stores.ROS1_NOETIC)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(dst), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0,
            name="/velodyne_points",
            type="sensor_msgs/msg/PointCloud2",
            serialization_format="cdr",
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=1,
            name="/INS/ASENSING_INS",
            type="common_msgs/msg/HuatASENSING",
            serialization_format="cdr",
        )
    )
    counts = {"cloud": 0, "ins": 0}
    with Reader(src) as reader:
        ins_topic, mapper = detect_ins(reader)
        ins_conn = next(conn for conn in reader.connections if conn.topic == ins_topic)
        cloud_conn = next(conn for conn in reader.connections if conn.topic == "/velodyne_points")
        typestore.register(get_types_from_msg(ins_conn.msgdef.data, ins_conn.msgtype))
        for conn, timestamp, raw in reader.messages(connections=[ins_conn, cloud_conn]):
            msg = typestore.deserialize_ros1(raw, conn.msgtype)
            if conn.topic == "/velodyne_points":
                writer.write("/velodyne_points", serialize_message(cloud_msg(msg)), timestamp)
                counts["cloud"] += 1
            else:
                writer.write("/INS/ASENSING_INS", serialize_message(mapper(msg)), timestamp)
                counts["ins"] += 1
    counts["ins_topic"] = ins_topic
    return counts


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path, help="ROS1 bag 路径")
    parser.add_argument("dst", type=Path, help="ROS2 输出目录")
    args = parser.parse_args()
    rclpy.init()
    try:
        counts = convert(args.src, args.dst)
    finally:
        rclpy.shutdown()
    print(
        f"{args.dst}: clouds={counts['cloud']} ins={counts['ins']} "
        f"ins_topic={counts['ins_topic']} type=common_msgs/msg/HuatASENSING"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
