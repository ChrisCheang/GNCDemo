import serial
import time

PORT = 'COM11'  # Update to your port
baud_rates = [9600, 115200]

for baud in baud_rates:
    print(f"\n--- Testing at {baud} baud ---")
    try:
        ser = serial.Serial(PORT, baud, timeout=1)
        time.sleep(0.2)
        
        # Clear any stale input buffer
        ser.reset_input_buffer()
        
        # Send E28 read command: Three consecutive 0xC1 bytes
        read_cmd = bytes([0xC1, 0xC1, 0xC1])
        print("Sending read command: C1 C1 C1")
        ser.write(read_cmd)
        ser.flush()
        
        time.sleep(0.3)
        response = ser.read_all()
        
        if len(response) > 0:
            print(f"SUCCESS! Received {len(response)} bytes:")
            print(" ".join([f"0x{b:02X}" for b in response]))
            ser.close()
            break
        else:
            print("0 bytes received at this baud rate.")
            ser.close()
    except Exception as e:
        print(f"Error opening port: {e}")