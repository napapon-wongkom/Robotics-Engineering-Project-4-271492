import serial
import serial.tools.list_ports
import time
import struct

def find_ch340_port():
    """
        Find the port with USB-Serial or CH340
    """
    ports = serial.tools.list_ports.comports()
    for port in ports:
        if "USB" in port.description or "Serial" in port.description:
            return port.device
    
    return None

def get_checksum(bytes_list):
    """
        Calculate the 2-byte checksum required by strict modules.
    """
    total = sum(bytes_list)
    return (0 - total) & 0xFFFF

def send_dy_command(ser, command_bytes):
    """
    Calculates the DY-style checksum (Low 8 bits of the Sum)
    and sends the packet.
    """
    # 1. Calculate Checksum: Sum of all bytes
    checksum = sum(command_bytes) & 0xFF 
    
    # 2. Add checksum to the end
    full_packet = command_bytes + [checksum]
    
    print(f"Sending: {[hex(x) for x in full_packet]}")
    ser.write(bytes(full_packet))
    time.sleep(0.1)


def send_hex_command(ser, command):
    """
        Send a list of hex value to the module
    """
    ser.write(bytes(command))
    time.sleep(0.1)

def main():
    # 1. Find the Port
    port_name = find_ch340_port()
    if not port_name:
        print("Error: CH340/USB Serial device not found.")
        print("Check connections or run 'ls /dev/ttyUSB*' manually.")
        return

    print(f"Device found on port: {port_name}")

    try:
        # 2. Connect
        ser = serial.Serial(port_name, 9600, timeout = 1)
        time.sleep(2)

        # send_full_command(ser, 0x0C, 0x00, 0x00)
        # time.sleep(1)

        # send_full_command(ser, 0x06, 0x00, 0x0F)

        # send_full_command(ser, 0x03, 0x00, 0x01)

        # ser.close()

        # 3. Set Volume [max is 0x1E]
        volume = 15
        hex_volume = bytes([volume]).hex()
        print(f"Setting volume to {volume}...")
        vol_cmd = [0x7E, 0x04, 0x06, 0x06, 0x00, 0x00, 0X0F, 0xEF]
        send_hex_command(ser, vol_cmd)

        time.sleep(0.5)

        # 4. Send Play Command
        play_cmd = [0x7E, 0x04, 0x06, 0x03, 0x00, 0x00, 0x01, 0xEF]

        print("Sending Play command...")
        send_hex_command(ser, play_cmd)
        print("Done! Ctrl+C to exit.")

        ser.close()

    except Exception as e:
        print(f"Error: {e}")

if __name__ == "__main__":
    main()
