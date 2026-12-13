#!/bin/bash

# Menghidupkan mod 'exit on error' (skrip akan berhenti jika ada proses yang gagal)
set -e

echo "================================================="
# Menggunakan penanda waktu semasa tahun 2026
echo "     🤖 LAUNCHING ROS2 MOTOR BRIDGE NODE 🤖     "
echo "================================================="

# 1. Masuk ke dalam direktori workspace ROS2
echo "--> Navigating to workspace..."
cd ~/bveeta_ws

# 2. Jalankan colcon build untuk pakej motor_bridge_pkg
echo "--> Compiling motor_bridge_pkg..."
colcon build --packages-select motor_bridge_pkg

# 3. Lakukan source environment overlay
echo "--> Sourcing install/setup.bash..."
source install/setup.bash

# 4. Berikan kebenaran port USB (ttyUSB0) secara automatik
if [ -e /dev/ttyUSB0 ]; then
    echo "--> Granting permissions to /dev/ttyUSB0..."
    sudo chmod 666 /dev/ttyUSB0
else
    echo "⚠️  WARNING: /dev/ttyUSB0 not found! Please check your Arduino connection."
fi

# 5. Jalankan node ROS2
echo "--> Starting ROS2 Node..."
echo "-------------------------------------------------"
ros2 run motor_bridge_pkg motor_bridge
