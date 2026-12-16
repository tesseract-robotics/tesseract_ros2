find_gtest()
find_package(tf2_msgs REQUIRED)

add_executable(${PROJECT_NAME}_environment_monitor_tf_unit environment_monitor_tf_unit.cpp)
target_link_libraries(${PROJECT_NAME}_environment_monitor_tf_unit GTest::GTest GTest::Main ${tf2_msgs_TARGETS} ${PROJECT_NAME}_environment)
target_compile_options(${PROJECT_NAME}_environment_monitor_tf_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS})
target_clang_tidy(${PROJECT_NAME}_environment_monitor_tf_unit ARGUMENTS ${TESSERACT_CLANG_TIDY_ARGS} ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(${PROJECT_NAME}_environment_monitor_tf_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
add_gtest_discover_tests(${PROJECT_NAME}_environment_monitor_tf_unit)
