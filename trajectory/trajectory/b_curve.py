import matplotlib.pyplot as plt
import numpy as np

def bezier_cubic(p0, p1, p2, p3, t):
    u = 1 - t
    return ( (u**3) * p0 + 3 * (u**2) * t * p1 + 3 * u * (t**2) * p2 + (t**3) * p3)

if __name__ == "__main__":     
    p0 = np.array([0.6,  -0.6, -1.3375])
    p1 = np.array([0.6, -0.3, -0.5])
    p2 = np.array([0.6, 0.3, -0.5])
    p3 = np.array([0.6,  0.6, -1.3375])
    t = np.linspace(0, 1, 100)[:, None] 
    # [:, None] changes list of 1d points to 2d col vec -> adds col 
    # to mult against 2d coord arrays w the bezier func

    curve = bezier_cubic(p0, p1, p2, p3, t)

    fig, ax = plt.subplots()
    ax.plot(curve[:,1], curve[:,2], color = 'black')
    plt.scatter([p0[1], p1[1], p2[1], p3[1]], [p0[2], p1[2], p2[2], p3[2]], color='blue') 
    plt.show()