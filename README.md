# Velocity controlled image based vision servoing
A ball tracker with a 3D-printable rig to mount the camera and stepper motor.

<div align="center">
  <video src="https://github.com/user-attachments/assets/186ea100-1ac4-49c2-98ed-caa6e803b10e" width="80%" controls></video>
</div>

Main purpose of this project is to breakdown the problem of velocity controlled image based vision servoing into individual parts + learn the basics of each part + integrate them to build a functioning system.

1. **Camera calibration:** Intrinsic calibration - Distortion and focal length
2. **Vision processing:** Feature extraction based on basic OpenCV operations - HSV processing, noise removal, finding basic shapes using masks and countours.
3. **Proportional control:** The `P` part of the PID loop - Find error, gain & deadband tuning, generate velocity command.
4. **Zephyr RTOS:** Handling non-blocking asynchronous command processing using DMA-based Async UART API + interface with TMC2209 board that drives the motor.
    - Note: In hindsight, Asynchronous UART is unnecessary for this project.
    - Idea was to handle the Host<->MCU communication asynchronously. But the way it is implemented, synchronous handling would have been enough.
5. **Protobuf:** Protocol used to transfer messages between and MPU (dev machine in this case) and MCU (STM32 nucleo-h563zi board)
6. **Code CAD:** CAD design using code. [build123d](https://github.com/gumyr/build123d) to build the CAD structure and generate STL/STEP files.

### Notes:
1. This is a learning project and is largely human-written. There are rough edges and is nowhere near a "production-ready" state.
1. This is a source-available project. It means that I do not expect community contribution to this project. I, however, encourage you to fork this repo and use it for your own learning.

## AI disclaimer
This project has the following modules.
1. `/cad` - AI generated. Human driven + human verified (Code review + by 3D printing and assembling the physical objects).
1. `/mcu` - Human written. Microprocessor firmware.
    - Exception: [mcu/boards/nucleo_h563zi.overlay](mcu/boards/nucleo_h563zi.overlay) is AI generated and human edited.
1. `/mpu` - Human written. Camera calibration + Main vision servoing script.
1. `/proto` - Human written. protobuf definition that serves as the handshake between mcu and mpu.

## Hardware used
1. [STM32 Nucleo-H563zi](https://www.st.com/en/evaluation-tools/nucleo-h563zi.html) - Main MCU. If you would like to use a different board,
    - Make sure that it is one of the [supported boards in Zephyr OS](https://github.com/zephyrproject-rtos/zephyr/tree/main/boards)
    - Create a new board overlay (`{board_name}.overlay` file) under `mcu/boards` folder for your board.
        - This defines the peripherals that are used inside the code.
        - Pay attention to use the same aliases used in [mcu/boards/nucleo_h563zi.overlay](mcu/boards/nucleo_h563zi.overlay)
        - Update the DMA related definitions in `host-uart` based on your board.  
    - In the `west build ...` command, replace the `-b nucleo_h563zi` with the identifier of your board.
    - This project uses `pyocd` as a Zephyr [flash runner](https://docs.zephyrproject.org/latest/develop/west/build-flash-debug.html#choosing-a-runner) to flash firmware into the board. You will need to find the correct runner for your board. You might find that information in your Zephyr board configuration docs ([similar to this](https://github.com/zephyrproject-rtos/zephyr/blob/main/boards/st/nucleo_h563zi/doc/index.rst)).
    - If you'd like to use `pyocd` for debugging, make sure the chip is also [supported in pyOCD](https://pyocd.io/docs/target_support.html)
1. Logitech C270 camera
    - If you are using a different camera, replace [cad/third-party/camera.STEP](cad/third-party/camera.STEP) file with the STEP file of your camera.
    - Point your favourite LLM to update the script based on the new `camera.STEP` file.
    - Then rerun the CAD script following the steps in CAD section below, to regenerate the rig that accomodates this camera.
1. Nema 17 pancake stepper motor
    - Theoretically all Nema 17 stepper motors should work. If you'd like to use a motor of other dimensions, replace [cad/third-party/motor.STEP](cad/third-party/motor.STEP) file with the STEP file of your motor.
    - Point your favourite LLM to update the script based on the new `motor.STEP` file.
    - Then rerun the CAD script following the steps in CAD section below, to regenerate the rig that accomodates this motor.

## To run the project
1. [Install Zephyr OS SDK](https://docs.zephyrproject.org/latest/develop/getting_started/index.html) in your machine, and initialize `west` workspace.
1. Set `ZEPHYR_BASE` variable to point to the zephyr installation folder.
1. Clone this folder with ` --recurse-submodules` flag (`git clone  --recurse-submodules <<URL>>`). Replace `<<URL>>` with the git URL of this repo.
1. Create `.venv` inside this project and activate it.
    - `python3 -m venv .venv`
    - `source .venv/bin/activate`
1. `pip install -r requirements.txt`
1. `west packages pip --install`
    - This step should install protobuf related dependencied automatically - [protobuf, grpcio-tools, pyserial].
1. If `nanopb` was not already enabled in ZephyOS,
    - `west config manifest.project-filter -- +nanopb`
    - `west update nanopb`
    - `west packages pip --install`
1. To enable `pyocd` for debugging and flashing,
    - `pyocd pack --update`
    - `pyocd pack --install stm32h5`
1. Genreate the STL files (or use the included ones if you are using the same hardware listed in the list above).
1. 3D print the rig, assemble the parts, place the camera and motor in it.
1. Wire the motor, TMC2209 and your board - as per the Wiring description mentioned below.
1. Make sure that the TMC2209 is connected to an appropriate power source.
1. Connect your board to the machine.
1. Build and flash the firmware following the steps in the sections below.
1. Calibrate your camera following the steps in the sections below.
1. Run the main vision servo script.
1. Click on the OpenCV window and press the space bar to start the vision servoing.

## For CAD
To view the renderd CAD in your browser:
1. `python -m ocp_viewer` (in a separate terminal).
    - This starts the the ocp_viewer server.
    - This is a perpetually-running server. Do not stop this if you'd like to see the CAD design from the script rendered.
1. Open `http://127.0.0.1:3939` in your browser to view ocp_viewer web application.
1. `python cad/rig.py`. This script,
    1. Builds the 3D geometry and renders it in the browser window opened above
    1. Creates the STL and STEP files inside the `cad/artefacts` directory.
1. Pre-generated STEP and STL files are available under the [cad/artefacts](cad/artefacts) directory.
1. There are no assembly guide provided. But looking at the parts list in the ocp_viewer should make this fairly straight-forward.

## Hardcoded values/artifacts that you might need to adjust in code
1. Serial port in `mpu/vision.py`, `mpu/test_sender.py`.
    - Connect your board to the dev machine using USB
    - Run `ls /dev/cu.usbmodem*` to get the list of accessories. One of them is the serial port to access the MCU from your dev machine.
2. `CAMERA_INDEX` in `mpu/vision.py` and `mpu/calibrate.py`. This is based on the number of cameras connected to your machine (`0` in case there is only one camera).
3. HSV upper and lower bounds in `mpu/vision.py` - To match the color of your arrow and ball.
4. `MOTOR_STEPS_PER_REVOLUTION`, `MICROSTEPS_PER_STEP`, `MAX_RPM` in `mcu/src/main.c` based on your motor.
5. `MOTOR_DIRECTION` in `mpu/vision.py` - Swap the sign if the motor travels in reverse.
6. Proportional controller in `mpu/vision.py`:
    1. `SERVO_GAIN` is the main tuning paraameter for `P`
    1. `SPEED_LIMIT` is another non-standard tuning parameter to limit the motor speed
    1. `DEADBAND_DEG` can be tuned if the motor never rests

## Third party libraries used in MCU
1. Official Trinamic TMC2209 API to write to registers - https://github.com/analogdevicesinc/TMC-API/tree/master/tmc/ic/TMC2209

## To re-generate protobuf related files
1. `mpu/motor_command_pb2.py` is an auto-generated file based on files inside `proto/`.
    1. Do NOT manually change the contents of this `..._pb2.py` file.
    2. The files inside `proto/` directory define the data structure that is exchanged between the host and MCU.

2. In case a change is made, the file can be re-generated using the following command.

```
python -m grpc_tools.protoc \
    --proto_path=proto \
    --python_out=mpu \
    proto/motor_command.proto
```

More details about protobuf can be found in [https://protobuf.dev/](https://protobuf.dev/)

## To build and run the MCU code
1. `west build -p always -b nucleo_h563zi -d build/mcu mcu`
2. `west flash -d build/mcu --runner pyocd`


## To view debug logs
`west rtt -d build/mcu --runner pyocd`

## To send test command from MPU to MCU
`python mpu/test_sender.py`

- This runs the motor perpetually
- To stop the motor, edit the script with `speed=0` and run it. Or reset your MCU board, which sets the motor speed to 0 during initialization.


## For calibration print
Print [checkerboard calibration PDF](./docs/calibration_checkerboard_A4_25mm.pdf) using the following settings:
- Paper size: A4.
- Orientation: Landscape.
- Scale: 100% / Actual size.
- Disable Fit to Page.
- Grayscale or black-and-white printing.

Measure the squares with a ruler after printing. Make sure that the dimensions align with `BOARD_SIZE` and `SQUARE_SIZE_MM` in `mpu/calibrate.py`.

## To perform camera calibration

`python mpu/calibrate.py`

- Take some 20 to 25 images in various positions of the checkerboard print.
- Press SPACE for each capture and Q when finished.

After the calibration is done,
- This creates `mpu/camera_calibration.npz` file, which is then used by the main `mpu/vision.py` script.
- Do not change the camera resolution, focus and zoom settings after the calibration is done. Re-run the calibration if these are changed.

## To run the actual vision servo
`python mpu/vision.py`



## Wiring

Disconnect both the USB cable and the 12 V supply before changing the wiring.

### Nucleo and power connections

| From | TMC2209 V1.3 pin | Function |
| --- | --- | --- |
| Nucleo `PB6` (`D1`, `CN10` pin 14) | `RX` | Single-wire `PDN_UART` at 115200 baud, 8N1 |
| Nucleo `PG14` (`D2`, `CN10` pin 12) | `EN` | Active-low motor enable |
| Nucleo `3V3` (`CN8` pin 7) | `VIO` | 3.3 V logic supply |
| Nucleo `GND` (`CN8` pin 11) | `GND` beside `VIO` | Logic ground |
| External 12 V DC positive | `VM` (PCB label `VS`) | Motor supply |
| External 12 V DC negative | `GND` beside `VM` | Motor supply return and common ground |
| Common ground | `MS1` and `MS2` | UART address `0` |

**Others:**
1. Add a 4.7 kΩ pull-up between the `PB6`–`RX` line and `3V3`. 
1. Add a 100 µF or larger electrolytic capacitor across TMC2209 VM and GND, physically near the driver.

### Motor connections

| TMC2209 output | Motor lead | Winding |
| --- | --- | --- |
| `A1` | Black | `A+` |
| `A2` | Blue | `A−` |
| `B1` | Green | `B+` |
| `B2` | Red | `B−` |


```
                 NUCLEO-H563ZI                TMC2209           
              +-----------------+
USB-C     ----| ST-LINK         |
              |                 |
3V3 ----------|------------------------------ VCC_IO
GND ----------|----------------+------------- GND
              |                |
D1 / PB6 -----|------o---------|------------- PDN_UART
              |      |         |
              |     4.7k       |
              |      |         |
3V3 ----------|------o         |
              |                |       TMC2209
D2 / PG14 ----|----------------|------------- EN
              +----------------+
                                                
                                                A1 -------+---- motor coil A+
                                                A2 -------+---- motor coil A-
                                                B1 -------+---- motor coil B+
                                                B2 -------+---- motor coil B-

External PSU + ------------------------------- VM
                |
                (+)
                100uF capacitor
                (-)
                |
External PSU - ------------------------------- GND
                   |
Nucleo GND --------+

MS1 ------------------------------------------ GND
MS2 ------------------------------------------ GND

STEP ----------------------------------------- NC
DIR ------------------------------------------ NC
CLK ------------------------------------------ NC
```
