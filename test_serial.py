import serial
import time

dt = 0.05              # 100ms timestep
duration = 10         # seconds
steps = int(duration / dt)

log_time = []
log_theta = []

ser = serial.Serial('COM5', 9600, timeout=0.05)
time.sleep(5)  # wait for Arduino reset

start = time.time()

for i in range(steps):
    t = time.time() - start
    
    # Send fixed test packet
    ser.write(f"-45.00,0.00\n".encode())
    
    # Read response
    raw = b''
    while ser.in_waiting > 0:
        raw += ser.read(ser.in_waiting)
        time.sleep(0.001)  # tiny wait to let more bytes arrive

    lines = raw.decode(errors='ignore').strip().split('\n')
    line = lines[-1].strip() if lines else ''
    
    log_time.append(t)
    log_theta.append(line)
    
    time.sleep(0.05)

for i in range(len(log_time)):
    print(f"t={log_time[i]:.2f}s | sent: -45.00,0.00 | received: {log_theta[i]}")