# SPIKE (pilsbot_simulation#4): ament package for Gazebo Fortress. The Classic
# plugins in plugins/ are not built (their Fortress ports are tickets #8, #9).
cmake_minimum_required(VERSION 3.8)
project(citysim)

find_package(ament_cmake REQUIRED)

# SPIKE: Fortress system plugin probe (render pass on every sensor camera)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-rendering6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
add_library(CameraRenderPassProbe SHARED fortress_plugins/CameraRenderPassProbe.cc)
set_property(TARGET CameraRenderPassProbe PROPERTY CXX_STANDARD 17)
target_link_libraries(CameraRenderPassProbe
  ignition-gazebo6::ignition-gazebo6 ignition-rendering6::ignition-rendering6
  ignition-plugin1::register)
install(TARGETS CameraRenderPassProbe DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)
file(GLOB worlds worlds/*.sdf)
install(FILES ${worlds}
  DESTINATION share/${PROJECT_NAME}/worlds)

# model://city_terrain, model://ocean, model://actor
ament_environment_hooks(hooks/citysim.dsv)

ament_package()
