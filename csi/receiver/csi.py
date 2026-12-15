import serial
import matplotlib.pyplot as plt
import numpy as np

SERIAL_PORT = 'COM10'      # 改为你的 RX 串口号
BAUD_RATE = 115200

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)

plt.ion()
fig, ax = plt.subplots()
x = np.arange(52)          # 52 子载波
line, = ax.plot(x, np.zeros(52))
ax.set_ylim(0, 2)          # 归一化幅度通常 0.5~1.5
ax.set_xlabel('Subcarrier')
ax.set_ylabel('Normalized Amplitude')
ax.set_title('Real-time CSI')

while True:
    try:
        data = ser.readline().decode().strip()
        if data.startswith('CSI:'):
            values = list(map(float, data[4:].split(',')))
            if len(values) == 52:
                line.set_ydata(values)
                fig.canvas.draw()
                fig.canvas.flush_events()
    except KeyboardInterrupt:
        break
    except:
        pass

ser.close()