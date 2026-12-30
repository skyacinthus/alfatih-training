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
        [np.cos(rad), -np.sin(rad), 0, x]
        [np.sin(rad), np.cos(rad), 0, y]
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ])
    return T 

def translasi(x, y, z):
    T = np.array([
        [1,0,0,x],
        [0,1,0,y]
        [0,0,1,z]
    ])
    return T

def FK(leg, c, f, t):
    rad_tleg = np.deg2rad(30 + ((leg-1 )*60))
    tleg = np.array([
        [1, 0, 0, 0.075],
        [0, 1, 0, 0.043301],
        [0, 0, 1, 0.08694],
        [0, 0, 0, 1]
    ]) #rotasi yaw + translasi -> radius ke coxa
    
    rad_t0 = np.arctan2(0.08694, 0.075) #arctan(z/x)
    t0 = np.array([
        [np.cos(rad_tleg), -np.sin(rad_tleg), 0, 0],
        [np.sin(rad_tleg), np.cos(rad_tleg), 0, 0],
        [0, 0, 1, -0.06344],
        [0, 0, 0, 1]
    ]) # rotasi pitch aja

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
     

leg = int(input("leg: "))
c = float(input("c: "))
f = float(input("f: "))
t = float(input("t: "))

T = FK(leg, c, f, t)
x, y, z = T[:3, 3]
print(f"End effector: x={x:.5f}, y={y:.5f}, z={z:.5f}")