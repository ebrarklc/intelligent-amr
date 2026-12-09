# intelligent-amr ortami. Kullanim: source ~/intelligent-amr/scripts/amr_env.sh
# Sistem ayarlarina dokunmaz; yalnizca bu terminali etkiler.
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=~/intelligent-amr/scripts/fastdds_amr.xml
source /opt/ros/humble/setup.bash
if [ -f ~/intelligent-amr/ros2_ws/install/setup.bash ]; then
  source ~/intelligent-amr/ros2_ws/install/setup.bash
fi
echo "intelligent-amr ortami hazir (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
