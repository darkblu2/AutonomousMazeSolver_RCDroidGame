import sys
import datetime
import serial

if len(sys.argv) < 2:
    print("Usage: python collect.py COM5")
    sys.exit(1)

port = sys.argv[1]
filename = datetime.datetime.now().strftime("run_%Y%m%d_%H%M%S.txt")

ser = serial.Serial(port, 115200, timeout=1)
print(f"Logging {port} to {filename}. Press Ctrl+C to stop.")

with open(filename, "w", encoding="utf-8") as f:
    try:
        while True:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                stamp = datetime.datetime.now().strftime("%H:%M:%S")
                out = f"{stamp} {line}"
                print(out)
                f.write(out + "\n")
                f.flush()
    except KeyboardInterrupt:
        print("Stopped.")

ser.close()