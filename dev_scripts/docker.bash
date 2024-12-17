# This script is just a convenience for running the instructions in:
# https://github.com/micro-ROS/micro_ros_stm32cubemx_utils .

# It should be run from the root of this repository.

docker_version="jazzy"
project_directory="$(pwd)/firmware"

docker pull microros/micro_ros_static_library_builder:${docker_version}
docker run --rm -v ${project_directory}:/project --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library_ide microros/micro_ros_static_library_builder:${docker_version}
