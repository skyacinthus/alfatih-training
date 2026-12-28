import matplotlib.pyplot as plt
import numpy as np

def bezier_cubic(p0, p1, p2, p3, t):
    u = 1 - t
    return ( (u**3) * p0 + 3 * (u**2) * t * p1 + 3 * u * (t**2) * p2 + (t**3) * p3)

p0 = np.array([0, 0])
p1 = np.array([1, 2])
p2 = np.array([3, 2])
p3 = np.array([4, 1])
t = np.linspace(0, 1, 100)[:, None] 
# [:, None] changes list of 1d points to 2d col vec -> adds col 
# to mult against 2d coord arrays w the bezier func

curve = bezier_cubic(p0, p1, p2, p3, t)

fig, ax = plt.subplots()
ax.plot(curve[:,0], curve[:,1], color = 'black')
plt.scatter([p0[0], p1[0], p2[0], p3[0]], [p0[1], p1[1], p2[1], p3[1]], color='blue') 
plt.show()