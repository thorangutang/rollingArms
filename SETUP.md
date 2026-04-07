# Inscription Robot — RPi5 Setup Guide

## Prerequisites
- Raspberry Pi 5 with Ubuntu 24.04 (Noble) 64-bit
- ROS2 Jazzy installed (https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

---

## 1. Boot Config (`/boot/firmware/config.txt`)

Add/ensure the following entries are present. **Do not add `dtoverlay=spi-bcm2835`** — it is a BCM2835 overlay that does not work reliably on RPi5.

```
# I2C
dtparam=i2c_arm=on
dtparam=i2c1=on
dtparam=i2c_arm_baudrate=400000

# SPI (creates /dev/spidev0.0 on GPIO 10/11)
dtparam=spi=on
dtoverlay=spi0-0cs

# UARTs
enable_uart=1
dtoverlay=uart0
dtoverlay=uart2
dtoverlay=uart3

# Disable Bluetooth (frees UART0)
dtoverlay=disable-bt
```

Reboot after editing.

---

## 2. User Groups

Add the user to the required hardware groups:

```bash
sudo usermod -aG dialout,i2c,spi,gpio $USER
```

Log out and back in for group changes to take effect.

---

## 3. Clone the Repository

```bash
cd ~
git clone git@github.com:thorangutang/rollingArms.git ros2_inscription2
cd ros2_inscription2
```

---

## 4. Python Virtual Environment

```bash
cd ~/ros2_inscription2
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

---

## 5. Build the ROS2 Workspace

```bash
cd ~/ros2_inscription2
source /opt/ros/jazzy/setup.bash
source venv/bin/activate
export PYTHONPATH=$PYTHONPATH:$(pwd)/venv/lib/python3.12/site-packages
colcon build
```

---

## 6. Systemd Auto-start Service (optional)

Copy the service file and enable it:

```bash
sudo cp /home/thor/ros2_inscription2/inscription_startup.sh /home/$USER/ros2_inscription2/inscription_startup.sh
sudo nano /etc/systemd/system/dynamixel.service
```

Service file contents:
```ini
[Unit]
Description=Run Dynamixel Control Script
After=network.target

[Service]
Type=simple
ExecStart=/home/<USER>/ros2_inscription2/inscription_startup.sh
User=<USER>
WorkingDirectory=/home/<USER>
Environment="PYTHONPATH=/home/<USER>/ros2_inscription2/venv/lib/python3.12/site-packages"

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload
sudo systemctl enable dynamixel.service
```

---

## 7. Launch

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_inscription2/venv/bin/activate
source ~/ros2_inscription2/install/local_setup.bash
export PYTHONPATH=$PYTHONPATH:~/ros2_inscription2/venv/lib/python3.12/site-packages

ros2 launch ~/ros2_inscription2/launch/launch_inscription.py
```

---

## Hardware Port Reference

| Device            | Interface         | Notes                              |
|-------------------|-------------------|------------------------------------|
| NeoPixel LEDs     | SPI0 (`/dev/spidev0.0`) | GPIO 10 (MOSI), GPIO 11 (SCLK) |
| OpenRB-150 (Dynamixel) | USB serial   | Auto-detected by ROBOTIS manufacturer name |
| DWM1001 UWB tag   | USB serial (J-Link) | Serial: `000760217785`           |
| BNO085 IMU        | I2C               | i2c_arm bus                        |
| SimpleFOC         | UART              |                                    |
