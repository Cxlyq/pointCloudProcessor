cd /root/Projects/pointcloud_607_roscpp
MAKEFLAGS="-j2" colcon build --packages-select pc_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
MAKEFLAGS="-j2" colcon build --packages-select bringup --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select io_handlers --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select ground_segmentation --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select clustering --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select reconstruction --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select flow_alignment --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select visualization --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select connection_test --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
