# -*- coding: utf-8 -*-
from __future__ import print_function

import os
import stat
import sys

# find the import for catkin's python package - either from source space or from an installed underlay
if os.path.exists(os.path.join('/opt/ros/noetic/share/catkin/cmake', 'catkinConfig.cmake.in')):
    sys.path.insert(0, os.path.join('/opt/ros/noetic/share/catkin/cmake', '..', 'python'))
try:
    from catkin.environment_cache import generate_environment_script
except ImportError:
    # search for catkin package in all workspaces and prepend to path
    for workspace in '/home/gj/catkin_ws_CGI-410/devel;/home/gj/catkin_ws_FAST_LIO/devel;/home/gj/catkin_ws_KITTI/devel;/home/gj/catkin_ws_lidar_localization/devel;/home/gj/catkin_ws_imu_utils/devel;/home/gj/catkin_ws_livox_imu_calib/devel;/home/gj/catkin_ws_horizon_experiment/devel;/home/gj/catkin_ws_kiss_icp/devel;/home/gj/catkin_ws_horizon/devel;/home/gj/catkin_ws_mloam/devel;/home/gj/catkin_ws_lio-sam/devel;/home/gj/catkin_ws_lego_loam/devel;/home/gj/catkin_ws_capture_pcd_img/devel;/home/gj/catkin_ws_aloam/devel;/opt/ros/noetic'.split(';'):
        python_path = os.path.join(workspace, 'lib/python3/dist-packages')
        if os.path.isdir(os.path.join(python_path, 'catkin')):
            sys.path.insert(0, python_path)
            break
    from catkin.environment_cache import generate_environment_script

code = generate_environment_script('/mnt/f/code/vio_data_simulation-master/build_linux/devel/env.sh')

output_filename = '/mnt/f/code/vio_data_simulation-master/build_linux/catkin_generated/setup_cached.sh'
with open(output_filename, 'w') as f:
    # print('Generate script for cached setup "%s"' % output_filename)
    f.write('\n'.join(code))

mode = os.stat(output_filename).st_mode
os.chmod(output_filename, mode | stat.S_IXUSR)
