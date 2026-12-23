import math 

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray

base = 0.45
coxa = 0.25
femur  = 0.55   
tibia  = 0.8875     

def IK(end_x, end_y, end_z):

    c = math.atan2(end_y, end_x) #pke atan2 biar aware 4 kuadran, -y bc ccw bc right hand rule          

    x0 = math.hypot(end_x, end_y)
    f1 = math.atan2(end_z+base, x0-coxa) # f1 = 0 to end
    a = math.hypot(end_z+base, x0-coxa)
    cos_f2 = (femur**2 + a**2 - tibia**2)/(2*femur*a)

    f2 = math.acos(max(-1.0, min(1.0, cos_f2))) # f2 = femur to end, clamp acos -> rounding error

    fv1 = -(f1 + f2) #pos turun, neg naik

    cos_t = (femur**2 + tibia**2 - a**2)/(2*femur*tibia)
    tv1 = math.pi/2 - math.acos(max(-1.0, min(1.0, cos_t))) #90 deg at zero (pos x sudutnya neg)

    return c, fv1, tv1