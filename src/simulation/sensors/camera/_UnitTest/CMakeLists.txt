# The SWIG Python module is the only target that compiles camera.cpp. The tests
# cannot link to it as a C++ library. Thus the tests compile camera.cpp directly.
add_executable(test_cameraImageGeneration
  ../camera.cpp
  test_cameraImageGeneration.cpp
)
target_include_directories(test_cameraImageGeneration PRIVATE "${CMAKE_SOURCE_DIR}")
target_link_libraries(test_cameraImageGeneration PRIVATE
  GTest::gtest_main
  Xmera::Core
  ArchitectureUtilities
)
gtest_discover_tests(test_cameraImageGeneration)
