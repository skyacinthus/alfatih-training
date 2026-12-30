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
    tleg = translasi(x, y, z)

    # rad_t0 = np.deg2rad(30 + ((leg-1 )*60))
    t0 = rotz(theta, 0, 0, -0.06344)

    # tleg & t0
    #  x = 0.075 y = 0.043301 z = 0.08694 base to coxa

    rad_t1 = np.deg2rad(c)
    t1 = np.array([
        [np.cos(rad_t1), -np.sin(rad_t1), 0, 0.025],
        [np.sin(rad_t1), np.cos(rad_t1), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ]) #rotasi pitch -> translasi dari coxa ke femur (x) 

    # untuk inverse kinematics t1 translasi aja 

    rad_t2 = np.deg2rad(f)
    t2 = np.array([
        [np.cos(rad_t2), 0, np.sin(rad_t2), 0.055],
        [0, 1, 0, 0],
        [-np.sin(rad_t2), 0, np.cos(rad_t2), 0],
        [0, 0, 0, 1]
    ]) #rotasi pitch -> translasi dari femur ke femur (x) 

    rad_t3 = np.deg2rad(t)
    t3 = np.array([
            [np.cos(rad_t3), 0, np.sin(rad_t3), 0],
            [0, 1, 0, 0],
            [-np.sin(rad_t3), 0, np.cos(rad_t3), -0.08675],
            [0, 0, 0, 1]
    ]) #rotasi pitch -> translasi dari tibia ke end effector (x) 
    
    return tleg @ t0 @ t1 @ t2 @ t3
     

leg_num = int(input("leg: "))
c = float(input("c: "))
f = float(input("f: "))
t = float(input("t: "))

T = FK(leg_num, c, f, t)
x, y, z = T[:3, 3]
print(f"End effector: x={x:.5f}, y={y:.5f}, z={z:.5f}")