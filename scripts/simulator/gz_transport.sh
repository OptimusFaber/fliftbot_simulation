# Shared Ignition transport isolation.
# gazebo.sh AND ros_gz_bridge (./fliftbot_simulation/scripts/simulator/build.sh / ./fliftbot_simulation/scripts/simulator/bridges.sh) must source this,
# otherwise /cmd_vel never reaches the robot (teleop "does nothing").
# Also avoids mixing with another Gazebo on the LAN (black GUI / extra /stats).
export IGN_PARTITION="${IGN_PARTITION:-flifltbot}"
export GZ_PARTITION="${IGN_PARTITION}"
export IGN_IP="${IGN_IP:-127.0.0.1}"
export GZ_IP="${IGN_IP}"
