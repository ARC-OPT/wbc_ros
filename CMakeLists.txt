cmake_minimum_required(VERSION 3.16)
project(wbc_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  rclcpp
  wbc_msgs
  robot_control_msgs
  rclcpp_lifecycle
  generate_parameter_library
  rclcpp_components
)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

include(FindPkgConfig)
pkg_check_modules(wbc-core REQUIRED wbc-core)
pkg_check_modules(wbc-controllers REQUIRED wbc-controllers)
pkg_check_modules(wbc-types REQUIRED wbc-types)
pkg_check_modules(wbc-tasks REQUIRED wbc-tasks)
pkg_check_modules(wbc-scenes-acceleration_reduced_tsid REQUIRED wbc-scenes-acceleration_reduced_tsid)

include_directories(
  ${wbc-core_INCLUDE_DIRS}
  ${wbc-controllers_INCLUDE_DIRS}
  ${wbc-types_INCLUDE_DIRS}
  ${wbc-tasks_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include/wbc_ros
)

link_directories(
  ${wbc-core_LIBRARIES}
  ${wbc-controllers_LIBRARIES}
  ${wbc-types_LIBRARIES}
  ${wbc-tasks_LIBRARIES}
  ${wbc-scenes-acceleration_reduced_tsid_LIBRARIES}
)

generate_parameter_library(biped_controller_parameters
  src/biped_controller_parameters.yaml
)
generate_parameter_library(quadruped_controller_parameters
  src/quadruped_controller_parameters.yaml
)

add_executable(biped_controller src/biped_controller.cpp)
ament_target_dependencies(biped_controller PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

target_link_libraries(biped_controller PUBLIC dl ${wbc-core_LIBRARIES} ${wbc-types_LIBRARIES} ${wbc-controllers_LIBRARIES} ${wbc-tasks_LIBRARIES} ${wbc-scenes-acceleration_reduced_tsid_LIBRARIES} biped_controller_parameters)
target_compile_features(biped_controller PUBLIC cxx_std_17)
target_include_directories(biped_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/wbc_ros>
)

add_executable(quadruped_controller src/quadruped_controller.cpp)
ament_target_dependencies(quadruped_controller PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

target_link_libraries(quadruped_controller PUBLIC dl ${wbc-core_LIBRARIES} ${wbc-types_LIBRARIES} ${wbc-controllers_LIBRARIES} ${wbc-tasks_LIBRARIES} ${wbc-scenes-acceleration_reduced_tsid_LIBRARIES} quadruped_controller_parameters)
target_compile_features(quadruped_controller PUBLIC cxx_std_17)
target_include_directories(quadruped_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/wbc_ros>
)

install(
  DIRECTORY include/
  DESTINATION include/wbc_ros
)
install(TARGETS biped_controller
                biped_controller_parameters
                quadruped_controller
                quadruped_controller_parameters
        EXPORT export_wbc_ros
        RUNTIME DESTINATION lib/${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib)

# Walking pattern generator (python)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/biped_pattern_generator.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME biped_pattern_generator)
install(PROGRAMS scripts/biped_squat_generator.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME biped_squat_generator)
install(PROGRAMS scripts/quadruped_pattern_generator.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME quadruped_pattern_generator)

install(DIRECTORY launch config models
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY models
        DESTINATION share/${PROJECT_NAME}/
)

ament_export_targets(export_wbc_ros HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()

#############
## Testing ##
#############

if(BUILD_TESTING)
find_package(launch_testing_ament_cmake)
find_package(ament_cmake_pytest REQUIRED)
add_launch_test(test/simple_launch.test.py)
ament_add_pytest_test(test_walking_pattern_generator test/test_walking_pattern_generator.py
                      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
ament_add_pytest_test(test_quadruped_walking_pattern_generator test/test_quadruped_walking_pattern_generator.py
                      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
ament_add_pytest_test(test_squat_generator test/test_squat_generator.py
                      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
install(DIRECTORY test
        DESTINATION share/${PROJECT_NAME})
endif()

#############
## Doxygen ##
#############

find_package(Doxygen)
if(BUILD_DOC)
  if(DOXYGEN_FOUND)
    set(doxyfile_in ${CMAKE_CURRENT_SOURCE_DIR}/Doxyfile.in)
    set(doxyfile ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile)
    configure_file(${doxyfile_in} ${doxyfile} @ONLY)
    message("Doxygen build started.")
    add_custom_target(doc ALL
                      COMMAND ${DOXYGEN_EXECUTABLE} ${doxyfile}
                      WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
                     COMMENT "Generating API documentation with Doxygen"
                      VERBATIM)
   install(DIRECTORY doc/images DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/doc)
  else(DOXYGEN_FOUND)
     message("Doxygen needs to be installed to generate the doxygen documentation")
  endif(DOXYGEN_FOUND)
endif (BUILD_DOC)
