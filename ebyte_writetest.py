import serial
import time

# Dev board COM port and operational baud rate
PORT = 'COM13'
BAUD = 115200

def run_tx_test():
    try:
        # Open serial connection to the Ebyte dev board
        ser = serial.Serial(PORT, BAUD, timeout=1)
        print(f"[INFO] Successfully opened {PORT} at {BAUD} baud.")
        print("[INFO] Transmitting integer counter... (Press Ctrl+C to stop)")
        print("-" * 50)

        counter = 1
        while True:
            # Format integer into a simple string payload (e.g., "1\n", "2\n", ...)
            message = f"{counter}\n"
            
            # Send byte array out over USB to the Ebyte radio
            ser.write(message.encode('utf-8'))
            ser.flush()  # Ensure serial buffer is cleared immediately
            
            print(f"Transmitted over-the-air: {counter}")
            counter += 1
            
            # 100 ms delay between transmissions (10 Hz rate)
            time.sleep(0.1)

    except serial.SerialException as e:
        print(f"[ERROR] Could not open port {PORT}: {e}")
    except KeyboardInterrupt:
        print("\n[INFO] Transmission test stopped by user.")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()
            print("[INFO] Serial port closed.")

if __name__ == "__main__":
    run_tx_test()