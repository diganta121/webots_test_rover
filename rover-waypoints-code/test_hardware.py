import serial
import time

def test_controller(port, name):
    print(f"--- Testing {name} on {port} ---")
    try:
        ser = serial.Serial(port, 115200, timeout=1)
        time.sleep(2) # Reboot wait
        
        # 1. Identity Check
        ser.write(b"IDENT?\n")
        res = ser.readline().decode().strip()
        print(f"ID Check: {res}")

        if name == "MOTOR":
            # Test Motor Speed
            print("Sending Forward M,100,100...")
            ser.write(b"M,100,100\n")
            # Listen for IMU for 2 seconds
            time.sleep(2)
            for _ in range(20):
                line = ser.readline().decode().strip()
                if line: print(f"IMU Data: {line}")
                time.sleep(0.1)
            ser.write(b"M,0,0\n") # Stop

        elif name == "ENC":
            print("Rotate wheels manually to see data...")
            time.sleep(2)
            for _ in range(50):
                line = ser.readline().decode().strip()
                if line: print(f"Encoder Data: {line}")
                time.sleep(0.1)

        elif name == "ACT":
            print("Testing Excavate...")
            ser.write(b"excavate\n")
            while True:
                line = ser.readline().decode().strip()
                if line:
                    print(f"Status: {line}")
                    if line == "complete": break

        ser.close()
    except Exception as e:
        print(f"Error: {e}")

# Usage: 
#test_controller("COM3", "MOTOR")
# test_controller("COM4", "ENC")
# test_controller("COM5", "ACT")

if __name__ == "__main__":
    #test all ports
    import serial.tools.list_ports
    ports = serial.tools.list_ports.comports()
    print("Available ports:",end="\t")
    print(ports)
    for port in ports:
        if "MOTOR" in port.description:
            test_controller(port.device, "MOTOR")
        elif "ENC" in port.description:
            test_controller(port.device, "ENC")
        elif "ACT" in port.description:
            test_controller(port.device, "ACT")
        else:
            pass 
            print(f"Unknown device on {port.device}: {port.description}")
    