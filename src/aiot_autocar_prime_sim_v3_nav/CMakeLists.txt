cmake_minimum_required(VERSION 3.8)
project(aiot_autocar_prime_sim_v3_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch worlds rviz behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

# The standalone desktop launch uses this map by default. Keep the YAML and
# its relative PGM image together in the package share directory.
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../maps/
  DESTINATION share/${PROJECT_NAME}/maps
)

install(
  PROGRAMS
    scripts/arrow_key_teleop
    scripts/cmd_vel_to_twist_stamped.py
    scripts/auto_amcl_global_localization.sh
    scripts/stop_navigation_simulation.sh
    scripts/run_navigation_with_logging.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
