import serial
import time
import threading

def read_from_serial(ser):
    """Background thread: continuously read and print messages from serial."""
    while True:
        try:
            line = ser.readline().decode('utf-8').strip()
            if line:
                print(f"[Arduino] {line}")
        except Exception as e:
            print("Error reading:", e)
            break

def main():
    # Adjust port and baudrate for your setup
    ser = serial.Serial(port='/dev/cu.usbmodemF412FA6EDE882', baudrate=9600, timeout=1)
    time.sleep(2)  # wait for Arduino reset

    print("Connected to", ser.portstr)
    print("Type messages to send. Press Ctrl+C to exit.\n")

    # Start background thread to read responses
    thread = threading.Thread(target=read_from_serial, args=(ser,), daemon=True)
    thread.start()

    try:
        while True:
            user_input = input()
            ser.write((user_input + "\n").encode('utf-8'))
    except KeyboardInterrupt:
        print("\nExiting...")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
