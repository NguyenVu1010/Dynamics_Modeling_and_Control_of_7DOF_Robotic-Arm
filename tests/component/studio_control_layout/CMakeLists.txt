# Control tab layout (feature studio-control-layout): column headers over the joint and TCP
# rows, readouts that say "—" before the first sample, goal fields without spin arrows and
# narrow jog buttons. Built only with -DCOBOT_BUILD_STUDIO=ON. The main is studio_app's.
if(NOT TARGET cobot_studio_ui)
  return()
endif()
find_package(Qt5 5.15 REQUIRED COMPONENTS Widgets Charts)

add_executable(test_studio_control_layout ../studio_app/main.cpp test_studio_control_layout.cpp)
cobot_set_target_defaults(test_studio_control_layout)
target_include_directories(test_studio_control_layout PRIVATE
  ${PROJECT_SOURCE_DIR}/src/studio/app)
target_link_libraries(test_studio_control_layout PRIVATE cobot_studio_ui Qt5::Widgets Qt5::Charts
  GTest::gtest)
target_compile_definitions(test_studio_control_layout PRIVATE
  COBOT_REPO_DIR="${PROJECT_SOURCE_DIR}"
  COBOT_TEST_OUTPUT_DIR="${CMAKE_BINARY_DIR}/test_output")
target_compile_options(test_studio_control_layout PRIVATE -UNDEBUG)
add_test(NAME test_studio_control_layout COMMAND test_studio_control_layout)
set_tests_properties(test_studio_control_layout PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen
  TIMEOUT 300)
