#!/usr/bin/env python3
"""Run with ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1; never against an aircraft."""
import time, subprocess, signal, os
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleStatus, VehicleOdometry
assert os.environ['ROS_DOMAIN_ID']=='93'
rclpy.init(); node=Node('rc_bridge_isolated_test')
pub=node.create_publisher(PoseStamped,'/vrpn_mocap/TJ_aerial_manipulator/pose',10)
status=node.create_publisher(VehicleStatus,'/fmu/out/vehicle_status_v1',10)
received=[]
sub=node.create_subscription(VehicleOdometry,'/fmu/in/vehicle_visual_odometry',lambda m:received.append(m),10)
root=Path(__file__).resolve().parents[1]
proc=subprocess.Popen(['python3','scripts/mocap_bridge.py','--config','config/mocap/bridge.yaml','--enable-px4','--rc-flight','--accept-estimated-offset'],cwd=root)
def phase(seconds,armed=None,pose=True,invalid=False):
    start=time.monotonic()
    while time.monotonic()-start<seconds:
        stamp=node.get_clock().now()
        if armed is not None:
            s=VehicleStatus();s.timestamp=stamp.nanoseconds//1000;s.arming_state=2 if armed else 1;status.publish(s)
        if pose:
            m=PoseStamped();m.header.stamp=stamp.to_msg();m.pose.position.z=1.;m.pose.orientation.w=0. if invalid else 1.;pub.publish(m)
        rclpy.spin_once(node,timeout_sec=0.02)
    if proc.poll() is not None:raise RuntimeError('bridge exited')
try:
    phase(3,armed=True);assert len(received)==0,'must not start armed'
    phase(2,armed=False);assert len(received)>10,'must publish after disarmed start'
    n=len(received);phase(2,armed=True);assert len(received)>n+10,'must continue through arming'
    n=len(received);phase(2,armed=None);assert len(received)>n+10,'status interruption must not stop valid aiding'
    phase(.5,armed=True,pose=False);n=len(received)
    phase(1,armed=True,pose=False);assert len(received)==n,'must not replay missing poses'
    phase(1,armed=True,invalid=True);assert len(received)==n,'must reject invalid quaternion'
    phase(1,armed=True);assert len(received)>n+10,'must resume on valid samples'
    print('PASS: armed startup blocked, disarmed start allowed, arming/status loss continuity, tracking loss, invalid pose rejection, recovery')
finally:
    proc.send_signal(signal.SIGINT)
    try:proc.wait(timeout=5)
    except subprocess.TimeoutExpired:proc.kill();proc.wait()
    node.destroy_node();rclpy.shutdown()
