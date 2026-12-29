import rclpy
import time
import math

from rclpy.node import Node 
import numpy as np
from std_msgs.msg import Float64MultiArray

base = 0.45
coxa = 0.25
femur  = 0.55   
tibia  = 0.8675     

def IK(end_x, end_y, end_z):

    c = math.atan2(end_y, end_x) #pke atan2 biar aware 4 kuadran, -y bc ccw bc right hand rule          

    x0 = math.hypot(end_x, end_y)
    f1 = math.atan2(end_z+base, x0-coxa) # f1 = 0 to end
    a = math.hypot(end_z+base, x0-coxa)
    cos_f2 = (femur**2 + a**2 - tibia**2)/(2*femur*a)

    f2 = math.acos(max(-1.0, min(1.0, cos_f2))) # f2 = femur to end, clamp acos -> rounding error

    fv1 = f1 + f2
    cos_t = (femur**2 + tibia**2 - a**2)/(2*femur*tibia)
    tv1 = math.acos(max(-1.0, min(1.0, cos_t))) - math.pi/2 #90 deg at zero (pos x sudutnya neg)

    return c, fv1, tv1

def bezier_cubic(p0, p1, p2, p3, t):
    u = 1 - t
    return ( (u**3) * p0 + 3 * (u**2) * t * p1 + 3 * u * (t**2) * p2 + (t**3) * p3)

PUBLISH_PERIOD = 0.1 

class LegPublisher(Node):
    def __init__(self):
        super().__init__('leg_publisher')

        self.publisher = self.create_publisher(
            Float64MultiArray, 'leg_controller/commands', 10) 

        self.p0 = np.array([0.6,  -0.6, -1.3375])
        self.p1 = np.array([0.6, -0.3, -0.5])
        self.p2 = np.array([0.6, 0.3, -0.5])
        self.p3 = np.array([0.6,  0.6, -1.3375])

        N = 20.0 #Hz
        duration = 1.0
        self.t = np.linspace(0, 1, 40)
        self.done = False
        self.idx = 0
        self.timer = self.create_timer(duration/N, self.on_timer)
        self.get_logger().info("halo")

    def on_timer(self):
        ts = float(self.t[self.idx])
        curve = bezier_cubic(self.p0, self.p1, self.p2, self.p3, ts)        
        c, f, t = IK(curve[0], curve[1], curve[2])
        
        msg = Float64MultiArray()
        msg.data = [c, f, t] * 6 
        self.publisher.publish(msg)

        self.idx += 1

        if self.idx >= len(self.t): 
            self.timer.cancel()
            self.done = True

        # add: biar balik p0

def main(args=None):
    rclpy.init(args=args)
    node = LegPublisher()
    try: 
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec = 0.1)
    except KeyboardInterrupt: 
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()