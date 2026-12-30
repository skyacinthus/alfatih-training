import numpy as np

def roty(theta, x, y, z):
    rad = np.deg2rad(theta)
    T = np.array([
        [np.cos(rad), 0, np.sin(rad), x],
        [0, 1, 0, y],
        [-np.sin(rad), 0, np.cos(rad), z],
        [0, 0, 0, 1]
    ]) 
    return T

def rotz(theta, x, y, z):
    rad = np.deg2rad(theta)
    T = np.array([
        [np.cos(rad), -np.sin(rad), 0, x],
        [np.sin(rad), np.cos(rad), 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ])
    return T 

def translasi(x, y, z):
    T = np.array([
        [1,0,0,x],
        [0,1,0,y],
        [0,0,1,z],
        [0,0,0,1]
    ])
    return T

leg_config = {
    1: (30, 0.075, 0.043301, 0.08694),
    2: (90, 0, 0.086603, 0.08694),
    3: (150, -0.075, 0.043301, 0.08694 ),
    4: (210, -0.075, -0.043301, 0.08694 ),
    5: (270,0, -0.086603, 0.08694),
    6: (330, 0.075, -0.043301, 0.08694)
}

def FK(legnum, c, f, t):
    theta, x, y, z = leg_config[legnum] 
    t0 = translasi(x, y, z)

    t1 = rotz(theta, 0, 0, -0.06344)

    t2 = rotz(np.deg2rad(c), 0.025, 0, 0)

    t3 = roty(np.deg2rad(f), 0.055, 0, 0)

    t4 = roty(np.deg2rad(t), 0, 0, -0.08675)
    
    return t0 @ t1 @ t2 @ t3 @ t4
     

leg_num = int(input("leg: "))
c = float(input("c: "))
f = float(input("f: "))
t = float(input("t: "))

T = FK(leg_num, c, f, t)
x, y, z = T[:3, 3]
print(f"End effector: x={x:.5f}, y={y:.5f}, z={z:.5f}")