# Screenshots of the other tabs (feature studio-tab-shots): save_tab_screenshots writes one PNG
# per tab after Configuration, in an offscreen QApplication, and restores the selected tab. Built
# only with -DCOBOT_BUILD_STUDIO=ON. The QApplication main is tests/component/studio_app's.
if(NOT TARGET cobot_studio_ui)
  return()
endif()
find_package(Qt5 5.15 REQUIRED COMPONENTS Widgets Charts)

add_executable(test_studio_tab_shots ../studio_app/main.cpp test_studio_tab_shots.cpp)
cobot_set_target_defaults(test_studio_tab_shots)
target_include_directories(test_studio_tab_shots PRIVATE ${PROJECT_SOURCE_DIR}/src/studio/app)
target_link_libraries(test_studio_tab_shots PRIVATE cobot_studio_ui Qt5::Widgets Qt5::Charts
  GTest::gtest)
target_compile_definitions(test_studio_tab_shots PRIVATE
  COBOT_REPO_DIR="${PROJECT_SOURCE_DIR}"
  COBOT_TEST_OUTPUT_DIR="${CMAKE_BINARY_DIR}/test_output")
target_compile_options(test_studio_tab_shots PRIVATE -UNDEBUG)
add_test(NAME test_studio_tab_shots COMMAND test_studio_tab_shots)
set_tests_properties(test_studio_tab_shots PROPERTIES ENVIRONMENT QT_QPA_PLATFORM=offscreen
  TIMEOUT 300)
