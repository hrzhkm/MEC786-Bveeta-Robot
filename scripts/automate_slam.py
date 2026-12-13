#!/usr/bin/env python3
import os
import subprocess
import time

def run_in_new_terminal(title, command):
    """Membuka terminal gnome baharu dan menjalankan arahan ros2."""
    full_cmd = f'gnome-terminal --title="{title}" -- bash -c "{command}; exec bash"'
    subprocess.Popen(full_cmd, shell=True)

def main():
    print("==========================================")
    print("   AUTOMASI BVEETA SLAM & MAP SAVER     ")
    print("==========================================\n")

    # 1. Jalankan Gazebo Classic
    print("[1/3] Melancarkan Gazebo Classic (Museum World)...")
    cmd_gazebo = "source ~/bveeta_ws/install/setup.bash && ros2 launch bveeta_description classic_gazebo.launch.py"
    run_in_new_terminal("Terminal 1: Gazebo", cmd_gazebo)

    # Tunggu Gazebo dimuatkan sepenuhnya
    print("   -> Menunggu Gazebo bersedia (8 saat)...")
    time.sleep(8)

    # 2. Jalankan Cartographer SLAM & RViz2
    print("[2/3] Melancarkan Cartographer SLAM & RViz2...")
    cmd_carto = "source ~/bveeta_ws/install/setup.bash && ros2 launch bveeta_description cartographer.launch.py"
    run_in_new_terminal("Terminal 2: Cartographer & RViz2", cmd_carto)

    # Tunggu Cartographer & RViz2
    print("   -> Menunggu Cartographer & RViz2 bersedia (5 saat)...")
    time.sleep(5)

    # 3. Jalankan Teleop Keyboard
    print("[3/3] Melancarkan Teleop Keyboard...")
    cmd_teleop = "source /opt/ros/humble/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard"
    run_in_new_terminal("Terminal 3: Teleop Keyboard", cmd_teleop)

    print("\n------------------------------------------------------------------")
    print("  Robot sedia dipandu!")
    print("  Sila guna tetingkap 'Terminal 3: Teleop Keyboard' untuk pandu robot.")
    print("------------------------------------------------------------------\n")

    # 4. Simpan Peta Apabila Pengguna Bersedia
    input(">>> Tekan [ENTER] di terminal ini setelah selesai membina peta untuk MENYIMPAN PETA... <<<")

    print("\n[Langkah Akhir] Menyimpan peta ke ~/bveeta_ws/maps/museum_map ...")
    cmd_save = "source ~/bveeta_ws/install/setup.bash && cd ~/bveeta_ws && ros2 run nav2_map_server map_saver_cli -f ~/bveeta_ws/maps/museum_map"
    
    # Jalankan arahan simpan peta terus di terminal utama
    result = subprocess.run(cmd_save, shell=True, executable="/bin/bash")

    if result.returncode == 0:
        print("\n==========================================")
        print("   [BERJAYA] Peta telah disimpan!")
        print("   Fail: museum_map.yaml & museum_map.pgm")
        print("==========================================")
    else:
        print("\n[RALT] Gagal menyimpan peta. Pastikan node ROS 2 masih aktif.")

if __name__ == "__main__":
    main()