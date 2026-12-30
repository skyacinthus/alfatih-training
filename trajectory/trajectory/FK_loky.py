import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def roty(theta, x, y, z):
    return np.array([
        [np.cos(theta), 0, np.sin(theta), x],
        [0, 1, 0, y],
        [-np.sin(theta), 0, np.cos(theta), z],
        [0, 0, 0, 1],
    ])


def rotz(theta, x, y, z):
    return np.array([
        [np.cos(theta), -np.sin(theta), 0, x],
        [np.sin(theta), np.cos(theta), 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1],
    ])


def translasi(x, y, z):
    return np.array([
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1],
    ])


leg_config = {
    1: (30, 0.075, 0.043301, 0.08694),
    2: (90, 0, 0.086603, 0.08694),
    3: (150, -0.075, 0.043301, 0.08694),
    4: (210, -0.075, -0.043301, 0.08694),
    5: (270, 0, -0.086603, 0.08694),
    6: (330, 0.075, -0.043301, 0.08694),
}

LEG_JOINTS = {
    leg: (f"leg{leg}_coxa_joint", f"leg{leg}_femur_joint", f"leg{leg}_tibia_joint")
    for leg in range(1, 7)
}


def FK(legnum, c, f, t):
    theta, x, y, z = leg_config[legnum] 
    t0 = translasi(x, y, z)

    t0 = translasi(x, y, z) @ rotz(np.deg2rad(theta), 0, 0, 0)
    t1 = translasi(0, 0, -0.06344) @ rotz(-c, 0, 0, 0) #axis
    t2 = translasi(0.025, 0, 0) @ roty(-f, 0, 0, 0)
    t3 = translasi(0.055, 0, 0) @ roty(t, 0, 0, 0)
    t4 = translasi(0, 0, -0.08675)
    
    return t0 @ t1 @ t2 @ t3 @ t4

class LokyFKNode(Node):
    def __init__(self):
        super().__init__("loky_fk_node")
        self.latest_joints = {}
        self.create_subscription(JointState, "/joint_states", self.callback, 10)
        self.create_timer(2.0, self.log_all_legs)

    def callback(self, msg):
        self.latest_joints = dict(zip(msg.name, msg.position))

    def log_all_legs(self):
        if not self.latest_joints:
            return

        lines = []
        for leg, (c_name, f_name, t_name) in LEG_JOINTS.items():
            if c_name in self.latest_joints and f_name in self.latest_joints and t_name in self.latest_joints:
                c_deg = self.latest_joints[c_name]
                f_deg = self.latest_joints[f_name]
                t_deg = self.latest_joints[t_name]
                T = FK(leg, c_deg, f_deg, t_deg)
                x, y, z = T[:3, 3]
                lines.append(f"L{leg}: x={x:.4f}, y={y:.4f}, z={z:.4f}")

        if lines:
            self.get_logger().info("\n" + "\n".join(lines) + "\n" + "-" * 32)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = LokyFKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()