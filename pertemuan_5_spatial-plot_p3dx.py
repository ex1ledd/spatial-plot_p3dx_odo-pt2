# Nama : Laurensius Duta Wicaksono
# NRP  : 5022231070

# Import Semua Library
import time
import math
import numpy as np
import matplotlib.pyplot as plt
from datetime import datetime
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# 1. Setup Connection
client = RemoteAPIClient()
sim = client.require('sim')

# 2. Start Simulation
sim.startSimulation()
print("Simulation Started")

# 3. Simple Test: Post a message to CoppeliaSim status bar
sim.addLog(1, "Hello from Python!")
p3dx_RW = sim.getObject("/PioneerP3DX/rightMotor")
p3dx_LW = sim.getObject("/PioneerP3DX/leftMotor")
p3dx = sim.getObject('/PioneerP3DX')

# Definisi Data/Variabel
rw = 0.195/2
rb = 0.381/2
#d = 0.05

#dt = 0.01
x_dot_int = 0.0
y_dot_int = 0.0
gamma_int = 0.0

x_a = 0.0
y_a = 0.0
x_b = 0.0
y_b = 0.0
theta_b = 0.0

# Tempat Simpan Data
t_data = []
wr_data = []
wl_data = []
vx_data = []
wx_data = []

x_pose = []
y_pose = []

x_odom = []
y_odom = []

path_a_x = []
path_a_y = []
path_b_x = []
path_b_y = []

# %%,
try:
    # 4. Main Loop (Run for 30 seconds)
    start_time = time.time()
    elapsed_prev = 0.0

    while (time.time() - start_time) < 20:
        elapsed = time.time() - start_time
        print(f"Running... {elapsed:.1f}s", end="\r")

        dt = elapsed - elapsed_prev
        elapsed_prev = elapsed

        # Wheel Velocity
        wr_vel = sim.getJointTargetVelocity(p3dx_RW)
        wl_vel = sim.getJointTargetVelocity(p3dx_LW)

        # Body Velocity
        vx = (wr_vel + wl_vel) * rw/2
        wx = (wr_vel - wl_vel) * rw/rb

        # Metode A (Ground Truth)
        euler_angle = sim.getObjectOrientation(p3dx, sim.handle_world)
        theta_a = euler_angle[2]

        x_dot_a = vx*math.cos(theta_a)
        y_dot_a = vx*math.sin(theta_a)

        x_a += x_dot_a * dt
        y_a += y_dot_a * dt
        path_a_x.append(x_a)
        path_a_y.append(y_a)

        # Metode B (Integration)

        theta_b += wx * dt
        
        x_dot_b = vx * math.cos(theta_b)
        y_dot_b = vx * math.sin(theta_b)
        
        x_b += x_dot_b * dt
        y_b += y_dot_b * dt
        path_b_x.append(x_b)
        path_b_y.append(y_b)

        #x_dot_int = x_dot_int + x_dot * dt
        #y_dot_int = y_dot_int + y_dot * dt
        #gamma_int = gamma_int + wx * dt
        #x_odom.append(x_dot_int)
        #y_odom.append(y_dot_int)


        sim.addLog(1, f"x_dot_a:{x_dot_a: .1f}m/s, y_dot_a:{y_dot_a: .1f}m/s, x_a:{x_a: .1f}m, y_a:{y_a: .1f}m, dt:{dt: .1f}")
        sim.addLog(1, f"x_dot_b:{x_dot_b: .1f}m/s, y_dot_b:{y_dot_b: .1f}m/s, x_b:{x_b: .1f}m, y_b:{y_b: .1f}m, dt:{dt: .1f}")


        
        time.sleep(0.1) 

finally:
    # 5. Stop Simulation safely
    sim.stopSimulation()
    print("\nSimulation Stopped")

#Save Pose / Plot
plt.figure(figsize=(8, 6))
plt.plot(path_a_x, path_a_y, label='Method A: Orientation Data', linestyle='-')
plt.plot(path_b_x, path_b_y, label='Method B: Angular Integration', linestyle='--')
plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Spatial Plot: P3DX Path Comparison")
plt.legend()
plt.grid(True)
plt.axis('equal')
plt.show()