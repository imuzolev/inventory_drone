# UE5 / Cosys-AirSim patches

These patches apply to `ue5/Cosys-AirSim/` (gitignored submodule — reclone nukes it).
Re-apply after a fresh `git clone https://github.com/Cosys-Lab/Cosys-AirSim.git`
on tag `5.2-v3.3` (branch `5.2.1`).

## cosys_airsim_timer_fix.patch

Target: `ros2/src/airsim_ros_pkgs/src/airsim_ros_wrapper.cpp`

Fix: img / lidar / gpulidar / echo sensor timers were created on `nh_img_` /
`nh_lidar_` / ... sub-nodes, but only `nh_` is added to the MultiThreadedExecutor
in `airsim_node.cpp`. Result: those timers never fire → 0 Hz publishers.

Repoint all four timers to `nh_` (main node). Callback group `cb_` (Reentrant)
already lives on `nh_`.

Without this patch on our setup:
  - `/airsim_node/<veh>/lidar/points/...` → 0 Hz
  - `/airsim_node/<veh>/forward_Scene/image` → 0 Hz
  - `/airsim_node/<veh>/down_Scene/image` → 0 Hz
  - (odom + IMU still 100 Hz since those timers use `nh_`)

Apply:
    cd ue5/Cosys-AirSim
    git apply ../patches/cosys_airsim_timer_fix.patch

Rebuild:
    cd ros2
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
