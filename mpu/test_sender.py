import serial
from motor_command_pb2 import MotorCommand, Response

MAX_PAYLOAD_SIZE = 128
BAUD_RATE = 115200

def read_exact(port: serial.Serial, size: int) -> bytes:
    data = port.read(size)
    if len(data) != size:
        raise TimeoutError(
            f"Expected {size} bytes, "
            f"received {len(data)} bytes"
        )

    return data

def send_command(port: serial.Serial, motor_command: MotorCommand) -> Response:
    payload = motor_command.SerializeToString()
    if len(payload) > MAX_PAYLOAD_SIZE:
        raise ValueError("Payload too large")
    
    # Prepend the actual payload with the payload size
    # This is used in the MCU receiver for constructing the message frame
    frame = bytes([len(payload)]) + payload
    
    # Transmit request
    if port.write(frame) != len(frame):
        raise IOError("Incomplete UART write")
    
    # Receive response length
    response_length = read_exact(port, 1)[0]
    if response_length > MAX_PAYLOAD_SIZE:
        raise ValueError("Invalid response length")
    
    
    # Receive response payload
    response_payload = read_exact(
        port,
        response_length,
    )

    # Deserialize response
    response = Response()
    response.ParseFromString(response_payload)
    
    if not response.success:
            raise IOError("Invalid response received")

    return response
    

def main():
    with serial.Serial(
        port="/dev/cu.usbmodem21203",
        baudrate=BAUD_RATE,
        # timeout values ar in seconds
        timeout=10,
        write_timeout=2,
    ) as port:
        port.reset_input_buffer()
        
        motor_command = MotorCommand(
            speed=100,
            ramp_interval=1,
            ramp_percentage=10
        )
        print("motor_command::\n", motor_command)
        
        response = send_command(port, motor_command)
        print("Response::\n", response)
        
if __name__ == "__main__":
    main()