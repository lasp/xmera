# The SWIG Python module is the only target that compiles starTracker.cpp. The tests
# cannot link to it as a C++ library. Thus the tests compile starTracker.cpp directly.
add_executable(test_starTracker
  ../starTracker.cpp
  test_starTracker.cpp
)
target_include_directories(test_starTracker PRIVATE ".." "${CMAKE_SOURCE_DIR}")
target_link_libraries(test_starTracker PRIVATE
  GTest::gtest_main
  Xmera::Core
  ArchitectureUtilities
  Eigen3::Eigen
)
gtest_discover_tests(test_starTracker)
