import math 

import rclpy
from rclpy.node import Node

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from std_msgs.msg import Float64MultiArray

base = 0.9
coxa = 0.7
femur  = 0.5   
tibia  = 0.3     

def IK(end_x, end_y, end_z):

    c = math.atan2(-end_y, end_z-base) #pke atan2 biar aware 4 kuadran, -y bc ccw bc right hand rule          

    z0 = math.hypot(end_z-base, end_y)
    f1 = math.atan2(end_x, z0-coxa) # f1 = 0 to end
    a = math.hypot(end_x, z0-coxa)
    cos_f2 = (femur**2 + a**2 - tibia**2)/(2*femur*a)

    f2 = math.acos(max(-1.0, min(1.0, cos_f2))) # f2 = femur to end, clamp acos -> rounding error

    fv1 = f1 + f2
    fv2 = f1 - f2

    cos_t = (femur**2 + tibia**2 - a**2)/(2*femur*tibia)
    tv1 = math.acos(max(-1.0, min(1.0, cos_t))) - math.pi

    cos_t = (femur**2 + tibia**2 - a**2)/(2*femur*tibia)
    tv2 = math.pi - math.acos(max(-1.0, min(1.0, cos_t)))


    return c, fv1, tv1, fv2, tv2

class IKListener(Node):
    def __init__(self):
        super().__init__('IK_listener')

        #self.target_frame = self.declare_parameter(
        #  'target_frame', 'turtle1').get_parameter_value().string_value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)


        self.publisher = self.create_publisher(Float64MultiArray, 'ik', 10)

        # Call on_timer function every second
        self.timer = self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'end_effector', rclpy.time.Time()) #queries latest transform from base linnk to end effector (nnt ditranslasi)
        except TransformException as ex:
            self.get_logger().info(f'Could not Transform: {ex}')
            return
 
        p = t.transform.translation #offset x y z -> transform.rotation is a quaternion
        s1, s2, s3, s4, s5 = IK(p.x, p.y, p.z) 
        self.get_logger().info(
            f'position =({p.x:.3f}, {p.y:.3f}, {p.z:.3f})  '
            f'joint1 ={s1:.3f}  joint2={s2:.3f}  joint3={s3:.3f} versi 2: joint2 = {s4:.3f} joint3 = {s5:.3f}')
        self.publisher.publish(Float64MultiArray(data=[s1, s2, s3])) #publish to topic

def main():
    rclpy.init()
    node = IKListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()

if __name__ == '__main__':
    main()