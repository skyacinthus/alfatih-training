import rclpy
import time
from rclpy.duration import Duration 
from rclpy.node import Node 
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from IK_trajectory import IK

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


        pointIK = JointTrajectoryPoint()
        pointIK.positions = IK(0.1, 0, -1.335)
        pointIK.time_from_start = Duration(seconds=2.0).to_msg()

        #point1 = JointTrajectoryPoint()
        #point1.positions = [0.9, 0, 0.5]
        #point1.time_from_start = Duration(seconds=2.0).to_msg()

        # point2 = JointTrajectoryPoint()
        # point2.positions = [-0.1, 1, -0.8]
        # point2.time_from_start = Duration(seconds=7.0).to_msg()    

        # point3 = JointTrajectoryPoint()
        # point3.positions = [0, 0, 0]
        # point3.time_from_start = Duration(seconds=10.0).to_msg()    

        # msg.points.append(point1)
        # msg.points.append(point2)
        # msg.points.append(point3)
        msg.points.append(pointIK)
        self.publisher.publish(msg)
        time.sleep(0.2)


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPublisher()
    node.publish_joints()
    rclpy.shutdown()

if __name__ == '__main__':
    main()