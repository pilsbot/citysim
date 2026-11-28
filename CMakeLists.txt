cmake_minimum_required(VERSION 3.8)
project(citysim)

# A world package for Gazebo Fortress: worlds, models and media, no code yet.
# The Classic plugins in plugins/ are not built; their Fortress ports are
# pilsbot/pilsbot_simulation#8 (TrafficLights) and #9 (Bloom). LensFlare
# waits for Harmonic (#10).

find_package(ament_cmake REQUIRED)

# Source assets that nothing loads (Blender file, original terrain image).
install(DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
  PATTERN "*.blend" EXCLUDE
  PATTERN "* (original).*" EXCLUDE)
install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
  FILES_MATCHING PATTERN "*.sdf")

# model://city_terrain, model://ocean, model://actor and the wrapper models.
# Fortress reads IGN_GAZEBO_RESOURCE_PATH, Garden and later GZ_SIM_RESOURCE_PATH.
ament_environment_hooks(hooks/citysim.dsv)

if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  ament_flake8()

  find_package(ament_cmake_pytest REQUIRED)
  # The tests read the installed worlds and models.
  set(share "CITYSIM_SHARE=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}")
  ament_add_pytest_test(test_world_config test/test_world_config.py ENV ${share})
  # Headless Gazebo runs with cameras, minutes on integrated graphics (the
  # first run downloads the Fuel models). Label "gazebo":
  # `colcon test --ctest-args -LE gazebo` leaves them out.
  ament_add_pytest_test(test_world_load test/test_world_load.py
    ENV ${share} TIMEOUT 2400)
  set_tests_properties(test_world_load PROPERTIES LABELS "gazebo")
endif()

ament_package()
