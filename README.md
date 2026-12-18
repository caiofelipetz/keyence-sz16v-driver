# Keyence SZ-16V Driver

Unofficial, open-source Linux USB driver, **ROS 2 package**, **C++ CLI/OpenCV/CSV tool**, and **Web dashboard** for reading and visualizing 2D scan data from the **Keyence SZ-16V** laser scanner (`VID: 0x0720`, `PID: 0x2006`).

---

## Why This Project Exists

The **Keyence SZ-16V** is a 2D safety laser scanner designed primarily for industrial area monitoring rather than native point-cloud streaming for robotics or mapping. This project provides an independent Linux USB driver that reads the scanner's 2D distance frames over USB and exposes them in standard, exportable formats for research, robotics, and interoperability:

- **ROS 2 Package** (`ros2/keyence_sz16v_ros`): publishes `sensor_msgs/msg/LaserScan` (`/scan`) and `sensor_msgs/msg/PointCloud2` (`/pointcloud`) for mapping and robotics pipelines.
- **C++ OpenCV & CSV Driver** (`src/keyence_sz16v.cpp`): live point-cloud viewer, `--text` output, and `--csv` export.
- **Web Interface** (`src/keyence_sz16v_web.cpp`): embedded HTTP + WebSocket dashboard (`http://localhost:8080`) with zero OpenCV dependencies.

> **Important:** Because this data is read over the USB interface rather than a certified safety output, it is **not** safety-rated or industrial-grade for real-time safety interlocks.

---

## Features

| Component | Source | Interface / Output | Extra Flags / Topics |
| :--- | :--- | :--- | :--- |
| **ROS 2 Node** | `ros2/keyence_sz16v_ros/` | ROS 2 topics | `/scan` (`LaserScan`), `/pointcloud` (`PointCloud2`) |
| **OpenCV / CSV** (`./keyence_sz16v`) | `src/keyence_sz16v.cpp` | Live **OpenCV** point-cloud window | `--text`, `--csv <file>`, `--replay <pcap>` |
| **Web Dashboard** (`./keyence_sz16v_web`) | `src/keyence_sz16v_web.cpp` | Embedded **HTTP + WebSocket** (`http://localhost:8080`) | `--text`, `--replay <pcap>` |

- **270° scan field** (`-45°` start angle, up to `7500 mm` range)
- **Offline replay** using recorded `.pcap` files (`--replay <file>` / `replay_pcap`) — no physical hardware required to test

---

## Repository Structure

```text
.
├── src/
│   ├── keyence_sz16v.cpp       # OpenCV live viewer + CSV export driver
│   └── keyence_sz16v_web.cpp   # Lightweight WebSocket/HTML5 dashboard driver
├── ros2/
│   └── keyence_sz16v_ros/      # ROS 2 package publishing /scan and /pointcloud
├── Makefile
├── LICENSE
└── README.md
```

---

## Dependencies & Build

### System Requirements (Debian/Ubuntu)

- `g++` (C++17) and `make`
- `libusb-1.0-0-dev`
- `libssl-dev` (`-lcrypto` for WebSocket handshake in `keyence_sz16v_web`)
- `libopencv-dev` (required only for `keyence_sz16v`)

```bash
sudo apt update
sudo apt install build-essential pkg-config libusb-1.0-0-dev libssl-dev libopencv-dev
```

### Compile

```bash
make
```

This builds both `./keyence_sz16v` and `./keyence_sz16v_web`.

---

## Usage

### 1. Web Dashboard (`keyence_sz16v_web`)

```bash
# Live sensor (requires USB permissions / udev rule or sudo)
./keyence_sz16v_web

# Offline replay of a .pcap file without hardware
./keyence_sz16v_web --replay path/to/capture.pcap

# Text-only status output
./keyence_sz16v_web --text
```

Then open **http://localhost:8080** in your browser.

### 2. OpenCV Viewer & CSV Export (`keyence_sz16v`)

```bash
# Live OpenCV point-cloud plot (ESC or Ctrl-C to stop)
./keyence_sz16v

# Save last frame to CSV on exit
./keyence_sz16v --csv scan.csv

# Text-only output
./keyence_sz16v --text
```

### 3. ROS 2 Node (`keyence_sz16v_ros`)

Publishes `sensor_msgs/msg/LaserScan` on `/scan` and `sensor_msgs/msg/PointCloud2` on `/pointcloud` (tested with ROS 2 Lyrical):

```bash
source /opt/ros/<distro>/setup.bash
colcon build --base-paths ros2 --build-base ros2/build --install-base ros2/install
source ros2/install/setup.bash

# Live sensor
ros2 run keyence_sz16v_ros keyence_sz16v_node

# Offline replay of a .pcap file without hardware
ros2 run keyence_sz16v_ros keyence_sz16v_node --ros-args -p replay_pcap:=path/to/capture.pcap
```

Parameters: `frame_id` (`"laser"`), `scan_topic` (`"/scan"`), `pointcloud_topic` (`"/pointcloud"`), `publish_scan` (`true`), `publish_pointcloud` (`true`), `replay_pcap` (`""`), `replay_rate_hz` (`15.0`).

### USB Permissions (udev)

To run without `sudo`, add a udev rule (e.g. `/etc/udev/rules.d/99-keyence-sz16v.rules`):

```udev
SUBSYSTEM=="usb", ATTR{idVendor}=="0720", ATTR{idProduct}=="2006", MODE="0660", GROUP="plugdev", TAG+="uaccess"
```

Reload rules:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## Legal & Disclaimer

- **Independent Implementation:** This project is an independent implementation created for interoperability, research, and educational purposes. It contains **no proprietary source code, firmware, binaries, or confidential documentation** from Keyence Corporation.
- **No Affiliation / Trademarks:** This project is not affiliated with, endorsed by, or supported by Keyence Corporation. "Keyence" and "SZ-16V" are trademarks of Keyence Corporation and are used strictly for descriptive hardware compatibility identification.
- **Safety Warning:** The SZ-16V is an industrial safety laser scanner. **Do not use this unofficial driver for safety-critical or certified human-protection applications.** Always use manufacturer-certified software and hardware configurations for safety compliance.
- **License:** Released under the [MIT License](LICENSE).
