import serial
import time

ard = None
try:
    ard = serial.Serial(port='/dev/ttyACM0', baudrate=115200, timeout=.1)
except Exception as e:
    print(f"Error opening serial port: {e}")


def sdgcode(gcode):
    if ard is None:
        print("Serial port not available; skipping:", gcode)
        return None
    try:
        ard.write(gcode.encode())
        # Give the controller a moment to act on the line before reading
        # back its acknowledgement. (Was time.sleep(100), which stalled the
        # whole program for ~1.7 minutes per G-code line.)
        time.sleep(0.5)
        res = ard.readline().decode('utf-8', errors='replace').strip()
        return res
    except Exception as e:
        print(f"Error writing G-code: {e}")
        return None
