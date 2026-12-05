cmake_minimum_required(VERSION 3.12)
project(mio_sim)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# The simulated battery (SIM.H5): what the real ADC driver will publish, from Gazebo's poses.
add_executable(sim_battery src/sim_battery.cpp)
target_compile_features(sim_battery PRIVATE cxx_std_17)
target_link_libraries(sim_battery rclcpp::rclcpp ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} yaml-cpp::yaml-cpp)
install(TARGETS sim_battery DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

# The small house's furniture (worlds/small_house.sdf) comes from sim-assets.repos, not this repo.
# Installed next to our own models, so one GZ_SIM_RESOURCE_PATH entry resolves every model:// URI.
# The models are read at configure time, so the fetched files are configure dependencies: a later
# `vcs import`, or a bumped pin, reconfigures mio_sim on the next build instead of being ignored.
set(SIM_ASSETS ${CMAKE_CURRENT_SOURCE_DIR}/../../sim_assets)
set(HOUSE_MODELS ${SIM_ASSETS}/aws-robomaker-small-house-world/models)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../../sim-assets.repos)
if(EXISTS ${SIM_ASSETS})
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${SIM_ASSETS})
endif()
if(EXISTS ${HOUSE_MODELS})
  install(DIRECTORY ${HOUSE_MODELS}/ DESTINATION share/${PROJECT_NAME}/models PATTERN model.sdf EXCLUDE)
  # Upstream's inertial blocks don't load in gz-sim 10: 46 give a <mass> with no <inertia>, and the
  # shoe rack lists ixx twice and izz never. Gazebo Classic accepted them; gz-sim refuses the whole
  # world. Every house model is static, so mass is irrelevant: the block is dropped and sdformat's
  # defaults are used. The upstream files are left untouched.
  file(GLOB HOUSE_SDFS ${HOUSE_MODELS}/*/model.sdf)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${HOUSE_MODELS} ${HOUSE_SDFS})
  foreach(SDF ${HOUSE_SDFS})
    get_filename_component(DIR ${SDF} DIRECTORY)
    get_filename_component(NAME ${DIR} NAME)
    file(READ ${SDF} TEXT)
    string(FIND "${TEXT}" "<inertial>" START)
    while(NOT START EQUAL -1)
      string(FIND "${TEXT}" "</inertial>" END)
      if(END LESS START)  # no closing tag after the opening one: the loop would never end
        message(FATAL_ERROR "${SDF}: <inertial> with no </inertial> after it")
      endif()
      math(EXPR END "${END} + 11")
      string(SUBSTRING "${TEXT}" 0 ${START} BEFORE)
      string(SUBSTRING "${TEXT}" ${END} -1 AFTER)
      set(TEXT "${BEFORE}${AFTER}")
      string(FIND "${TEXT}" "<inertial>" START)
    endwhile()
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/house_models/${NAME}/model.sdf "${TEXT}")
  endforeach()
  install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/house_models/ DESTINATION share/${PROJECT_NAME}/models)
else()
  message(WARNING "small_house models missing — run: mkdir -p sim_assets && vcs import sim_assets < sim-assets.repos && ./build.sh --packages-select mio_sim --cmake-force-configure")
endif()

ament_package()
