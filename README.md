# Telepresence: a remote classroom robot

A ROS 2 system that lets a student follow a class from home: steer the cameras from a phone, watch the live video and read what is written on the board.

ECAM LaSalle Lyon, IT & Robotics Labs (EENG4, 2026). Full report: [docs/report.pdf](docs/report.pdf).

## Team

| Member | Role |
|---|---|
| Julien Giraud | LiDAR pen tracking and board recognition |
| Maxim You | Scrum master, cameras, main node |
| Anna Flechet | Manipulator |

## Features

- **LiDAR board reading**: an RPLIDAR A1 above the board tracks the pen, Tesseract OCR turns the strokes into text.
- **3-DOF camera head**: three Dynamixel AX-12A servos (pitch, roll, yaw), driven by the phone gyroscope or arrow keys.
- **Video**: multiple USB cameras and an optional stereo anaglyph (3D) mode.
- **Web interface**: HTTPS server gathering controls, video and board text.

## Architecture

```mermaid
flowchart LR
  L[RPLIDAR A1] --> LP[lidar_pen_node]
  LP -->|/pen_position| OCR[pen_ocr]
  LP -->|/pen_position| S[web server: main_node]
  OCR -->|/pen_text| S
  C[USB cameras] -->|images| S
  S -->|/manipulator/cmd| M[manipulator_node]
  M -->|/manipulator/state| S
  M --> D[AX-12A servos]
  S <-->|HTTPS :8443| U[Phone / laptop]
```

## How the pen tracking works

1. Each LiDAR scan is filtered: front half only, minimum distance 80 mm, then a rectangle matching the board.
2. The remaining points are averaged into one position, published on `/pen_position` (metres).
3. A new stroke starts after a 0.4 s gap or a jump of more than 10 cm.
4. After 1 s without points, the strokes are drawn into a 200×200 image and read by Tesseract (`--psm 8`, single word).

## Repository layout

| Path | Content |
|---|---|
| `Lidar_packages/lidar_pen` | C++ LiDAR node |
| `Lidar_packages/pen_recognizer` | Python OCR (`pen_ocr`) and trace viewer (`pen_viewer`) |
| `main` | HTTPS web server |
| `manipulator` | Servo control node |
| `camera_ws` | Camera launch files, anaglyph node, calibration data |
| `C++` | Standalone calibration and prototype programs |

## Installation

Tested setup: Ubuntu 22.04, ROS 2 Humble.

```bash
sudo apt install libsdl2-dev libopencv-dev libssl-dev tesseract-ocr \
  python3-opencv python3-numpy python3-pytesseract \
  ros-humble-usb-cam ros-humble-cv-bridge ros-humble-image-transport

# Dynamixel SDK (from source)
git clone https://github.com/ROBOTIS-GIT/DynamixelSDK.git ~/DynamixelSDK
cd ~/DynamixelSDK/c++/build/linux64 && make && sudo make install && sudo ldconfig
```

Then, from the repository root:

```bash
git clone https://github.com/Slamtec/rplidar_sdk.git third_party/rplidar_sdk
touch third_party/COLCON_IGNORE
source /opt/ros/humble/setup.bash
colcon build --packages-select lidar_pen pen_recognizer main manipulator video_streaming \
  --cmake-args -DRPLIDAR_SDK_DIR=$PWD/third_party/rplidar_sdk
source install/setup.bash
```

Create a self-signed certificate for the web server (never commit it):

```bash
openssl req -x509 -newkey rsa:2048 -nodes -days 365 -subj "/CN=telepresence" \
  -keyout key.pem -out cert.pem
```

## Usage

Run each command in its own terminal, after `source install/setup.bash`.

```bash
# LiDAR and OCR
ros2 run lidar_pen lidar_pen_node --ros-args -p serial_port:=/dev/ttyUSB0
ros2 run pen_recognizer pen_ocr

# Servos (use the other serial port)
ros2 run manipulator manipulator_node --ros-args -p serial_port:=/dev/ttyUSB1

# Cameras
ros2 launch video_streaming cameras.launch.py

# Web server (from the folder holding cert.pem and key.pem)
ros2 run main main_node
```

Open `https://<computer-ip>:8443` and accept the certificate warning.

For the 3D mode, run `ros2 launch video_streaming 3dMovie.launch.py` from `camera_ws` and check the camera indexes in the launch file.

### Board calibration

Set the `view_x_min_mm`, `view_x_max_mm`, `view_y_min_mm` and `view_y_max_mm` parameters of `lidar_pen_node` to your board. Click in the LiDAR window to print the coordinates of a point.

## Results and limitations

- Single large characters and short inputs such as `A` or `50` are recognised.
- Full words often fail (`LIDAR` was read as `om`).
- The LiDAR scan rate (about 10 Hz) is too slow for natural writing speed.
- The hand is detected along with the pen, which biases the averaged position.
- Camera weight reduces servo accuracy and smoothness.
- The web interface has no access control: use it on a trusted network only.

## Possible improvements

- Replace Tesseract with a model trained on online handwriting (point trajectories).
- Cluster the scan points and keep only the pen tip.
- Add authentication to the web server.
