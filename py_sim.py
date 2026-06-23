import numpy as np
import matplotlib.pyplot as plt
import serial
import time

# Simulation
dt = 0.05              # 100ms timestep
duration = 10         # seconds
steps = int(duration / dt)

# Spacecraft
I_body = 0.1          # kg·m²
I_wheel = 0.005       # kg·m²

# Initial conditions
theta = 60.0          # degrees
omega = 0.0           # deg/sec
wheel_omega = 0.0     # rad/sec
prev_wheel_omega = 0.0  # rad/sec

# Arduino Values
pwm = 0
current_ticks = 0
goal_ticks = 0

# Sensor noise
noise_att = 0.5       # degrees
noise_rate = 0.1      # deg/sec


log_time = []
log_theta = []
log_omega = []
log_wheel_omega = []
log_control = []

ser = serial.Serial('COM5', 9600, timeout=0.05)
time.sleep(5)  # wait for Arduino to reset and start up

# for _ in range(20):
#     ser.write(f"0.00,0.00\n".encode())
#     time.sleep(0.05)

for i in range(steps):
	loop_start = time.time()
	t = i*dt
	noisy_theta = theta + np.random.normal(0, noise_att)
	# Error clipping for stable response
	noisy_theta = max(-30, min(noisy_theta, 30))
	noisy_omega = omega + np.random.normal(0, noise_rate)

	# Send attitude and rate to Arduino
	ser.write(f"{noisy_theta:.2f},{noisy_omega:.2f}\n".encode())
	time.sleep(0.02)  # give Arduino time to respond

	# Read telemetry back from Arduino
	raw = b''
	while ser.in_waiting > 0:
		raw += ser.read(ser.in_waiting)
		time.sleep(0.001)
	lines = raw.decode(errors='ignore').strip().split('\n')
	line = lines[-1].strip() if lines else ''

	if line:
		parts = line.split(',')
		if len(parts) == 3:
			try:
				c = int(parts[0])
				g = int(parts[1])
				p = int(parts[2])
				if abs(c) <= 60 and abs(p) <= 255:
					current_ticks = c
					goal_ticks = g
					pwm = p
					# Use commanded speed through lag model instead of raw ticks
					# wheel_omega_commanded = (goal_ticks / 48) * (2 * np.pi / 60) * (60000 / 50)
					# wheel_omega += (wheel_omega_commanded - wheel_omega) * 3.0 * dt
					# wheel_omega = np.clip(wheel_omega, -15, 15)

					wheel_omega_raw = (current_ticks / 48) * (2 * np.pi / 60) * (60000 / 50)
					alpha = 0.2  # lower = smoother
					wheel_omega = alpha * wheel_omega_raw + (1 - alpha) * wheel_omega
					# wheel_omega = np.clip(wheel_omega, -15, 15)
			except ValueError:
				pass

	# print(f"sent: {noisy_theta:.2f},{noisy_omega:.2f} | ticks: {current_ticks} goal: {goal_ticks} pwm: {pwm}")

	# Space craft dynamics
	# torque on wheel
	torque = I_wheel * (wheel_omega - prev_wheel_omega) / dt
	# reaction on body
	alpha_body = np.degrees(-torque / I_body)
	omega += alpha_body * dt        # update rate (deg/sec needs unit care here)
	theta += omega * dt             # update attitude
	prev_wheel_omega = wheel_omega

	log_time.append(t)
	log_theta.append(theta)
	log_omega.append(omega)
	log_wheel_omega.append(wheel_omega)
	log_control.append(pwm)

	elapsed = time.time() - loop_start
	sleep_time = dt - elapsed
	if sleep_time > 0:
		time.sleep(sleep_time)

# for _ in range(20):
#     ser.write(f"0.00,0.00\n".encode())
#     time.sleep(0.05)

ser.close()

fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)

axes[0].plot(log_time, log_theta)
axes[0].set_ylabel('Attitude (deg)')
axes[0].axhline(0, color='r', linestyle='--')

axes[1].plot(log_time, log_omega)
axes[1].set_ylabel('Rate (deg/sec)')
axes[1].axhline(0, color='r', linestyle='--')

axes[2].plot(log_time, log_wheel_omega)
axes[2].set_ylabel('Wheel speed (rad/sec)')

axes[3].plot(log_time, log_control)
axes[3].set_ylabel('Control output (RPM)')
axes[3].set_xlabel('Time (sec)')

plt.tight_layout()
plt.show()