import serial
import time

ser = serial.Serial('COM5', 9600, timeout=0.5)
time.sleep(2)

for i in range(20):
    msg = f"10.00,0.00\n"
    ser.write(msg.encode())
    time.sleep(0.1)
    line = ser.readline().decode().strip()
    print(f"sent: {msg.strip()} | received: {line}")

ser.close()