import serial
import time

# PC-side serial configuration for the Ebyte dev board
PORT = 'COM13'
BAUD = 115200

def main():
    try:
        print(f"Opening {PORT} at {BAUD} baud...")
        ser = serial.Serial(PORT, BAUD, timeout=0.1)
        time.sleep(0.5)
        
        print("Listening for rising integer counter stream from Teensy... (Press Ctrl+C to exit)")
        print("-" * 65)
        
        while True:
            if ser.in_waiting > 0:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    try:
                        # Parse and print incoming integer counter values
                        val = int(line)
                        print(f"Received counter value: {val}")
                    except ValueError:
                        # Catch any raw debug text if present
                        print(f"Received raw data: {line}")
            time.sleep(0.01)
            
    except serial.SerialException as e:
        print(f"[ERROR] Serial port error on {PORT}: {e}")
    except KeyboardInterrupt:
        print("\n[INFO] Read test stopped by user.")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()
            print("[INFO] Serial port closed.")

if __name__ == "__main__":
    main()