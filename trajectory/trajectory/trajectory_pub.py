import rclpy
import time
import numpy as np
from rclpy.duration import Duration 
from rclpy.node import Node 
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from IK_trajectory import IK
from b_curve import bezier_cubic

class TrajectoryPublisher(Node): 
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(JointTrajectory, 'joint_trajectory_controller/joint_trajectory', 10)

        self.joint_names = ['joint_1', 'joint_2', 'joint_3']

        while self.publisher.get_subscription_count() == 0:
            time.sleep(0.1)
        self.get_logger().info("Trajectory Publisher Node has been started")

    def publish_joints(self):
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names

        p0 = np.array([0.6,  -0.6, -1.3375])
        p1 = np.array([0.6, -0.3, -0.5])
        p2 = np.array([0.6, 0.3, -0.5])
        p3 = np.array([0.6,  0.6, -1.3375])

        N = 50
        duration = 7.0
        t = np.linspace(0, 1, N)[:, None] 
        # period = duration/N
        curve = bezier_cubic(p0, p1, p2, p3, t)
        ts = np.linspace(0, duration, N) #timestamp by period

        for position, period in zip(curve, ts):
            c, f, t = IK(position[0], position[1], position[2])
            
            point = JointTrajectoryPoint()
            point.positions = [c, f, t] 
            point.time_from_start = Duration(seconds=float(period)).to_msg()
            msg.points.append(point)

        #what if time runs out b4 the curve

        # pointIK = JointTrajectoryPoint()
        # pointIK.positions = IK(0.1, 0, -1.335)
        # pointIK.time_from_start = Duration(seconds=2.0).to_msg()

        #point1 = JointTrajectoryPoint()
        #point1.positions = [0.9, 0, 0.5]
        #point1.time_from_start = Duration(seconds=2.0).to_msg()

        # point2 = JointTrajectoryPoint()
        # point2.positions = [-0.1, 1, -0.8]
        # point2.time_from_start = Duration(seconds=7.0).to_msg()    

        # point3 = JointTrajectoryPoint()
        # point3.positions = [0, 0, 0]
        # point3.time_from_start = Duration(seconds=10.0).to_msg()    
        
        # msg.points.append(pointIK)
        # msg.points.append(point1)
        # msg.points.append(point2)
        # msg.points.append(point3)
        self.publisher.publish(msg)
        time.sleep(0.2)


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPublisher()
    node.publish_joints()
    rclpy.shutdown()

if __name__ == '__main__':
    main()