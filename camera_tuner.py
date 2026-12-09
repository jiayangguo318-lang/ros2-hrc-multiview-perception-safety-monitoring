import math
import tkinter as tk

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker


rclpy.init()
node = Node("camera_mount_tuner")
pub = node.create_publisher(Marker, "/camera_mount_preview", 10)

root = tk.Tk()
root.title("Link5 RGB-D Camera Mount Tuner")
root.geometry("520x570")

tk.Label(
    root,
    text="Camera Mount Adjustment",
    font=("Arial", 16, "bold")
).pack(pady=10)

tk.Label(
    root,
    text="Position: mm       Rotation: degrees"
).pack()

controls = {}

settings = [
    ("X", -150, 150, 10, 1),
    ("Y", -150, 150, 0, 1),
    ("Z", -150, 150, -30, 1),
    ("Roll", -180, 180, 0, 1),
    ("Pitch", -180, 180, 0, 1),
    ("Yaw", -180, 180, 0, 1),
]

for name, low, high, initial, step in settings:
    s = tk.Scale(
        root,
        from_=low,
        to=high,
        resolution=step,
        orient=tk.HORIZONTAL,
        label=name,
        length=440
    )
    s.set(initial)
    s.pack()
    controls[name] = s


def get_values():
    x = controls["X"].get() / 1000.0
    y = controls["Y"].get() / 1000.0
    z = controls["Z"].get() / 1000.0
    roll = math.radians(controls["Roll"].get())
    pitch = math.radians(controls["Pitch"].get())
    yaw = math.radians(controls["Yaw"].get())
    return x, y, z, roll, pitch, yaw


def make_quaternion(roll, pitch, yaw):
    cr = math.cos(roll / 2)
    sr = math.sin(roll / 2)
    cp = math.cos(pitch / 2)
    sp = math.sin(pitch / 2)
    cy = math.cos(yaw / 2)
    sy = math.sin(yaw / 2)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy
    )


def publish_marker():
    x, y, z, roll, pitch, yaw = get_values()
    qx, qy, qz, qw = make_quaternion(roll, pitch, yaw)

    m = Marker()
    m.header.frame_id = "link5"
    m.header.stamp = node.get_clock().now().to_msg()
    m.ns = "camera_mount_preview"
    m.id = 0
    m.type = Marker.MESH_RESOURCE
    m.action = Marker.ADD

    m.mesh_resource = (
        "package://arm_package/meshes/link5_rgbd_camera.stl"
    )
    m.mesh_use_embedded_materials = False

    m.pose.position.x = x
    m.pose.position.y = y
    m.pose.position.z = z

    m.pose.orientation.x = qx
    m.pose.orientation.y = qy
    m.pose.orientation.z = qz
    m.pose.orientation.w = qw

    m.scale.x = 0.001
    m.scale.y = 0.001
    m.scale.z = 0.001

    m.color.r = 0.10
    m.color.g = 0.75
    m.color.b = 0.95
    m.color.a = 1.0

    m.frame_locked = True
    m.lifetime.sec = 0

    pub.publish(m)
    root.after(100, publish_marker)


def print_result():
    x, y, z, r, p, yaw = get_values()
    result = (
        f'<origin xyz="{x:.3f} {y:.3f} {z:.3f}" '
        f'rpy="{r:.6f} {p:.6f} {yaw:.6f}"/>'
    )

    print("\nFINAL URDF JOINT ORIGIN:")
    print(result, flush=True)

    root.clipboard_clear()
    root.clipboard_append(result)
    root.update()
    status.config(text="URDF coordinates copied!")


tk.Button(
    root,
    text="Copy Final URDF Coordinates",
    command=print_result,
    height=2
).pack(pady=10)

status = tk.Label(root, text="Ready to adjust")
status.pack()

def close_app():
    root.destroy()
    node.destroy_node()
    rclpy.shutdown()

root.protocol("WM_DELETE_WINDOW", close_app)

publish_marker()
root.mainloop()
