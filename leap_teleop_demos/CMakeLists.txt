cmake_minimum_required(VERSION 3.8)
project(leap_teleop_demos)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/reset_scene.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME reset_scene
)

install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY mujoco/ DESTINATION share/${PROJECT_NAME}/mujoco)
install(DIRECTORY rviz/ DESTINATION share/${PROJECT_NAME}/rviz)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(mujoco_vendor REQUIRED)
  # Fails on any MJCF error: bad XML, a missing mesh, a name that does not resolve.
  # compile asks before it overwrites its output, so the old output is removed first.
  set(_scene_mjb ${CMAKE_CURRENT_BINARY_DIR}/scene.mjb)
  ament_add_test(mujoco_scene_compiles
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND sh -c "rm -f ${_scene_mjb} && ${MUJOCO_BIN_DIR}/compile ${CMAKE_CURRENT_SOURCE_DIR}/mujoco/scene.xml ${_scene_mjb}"
    ENV LD_LIBRARY_PATH=${MUJOCO_LIB_DIR}
  )
endif()

ament_package()
