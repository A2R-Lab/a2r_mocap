cmake_minimum_required(VERSION 3.16)
project(a2r_mocap VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(A2R_MOCAP_BUILD_PYTHON "Build Python bindings" OFF)

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

add_library(natnet_sdk SHARED IMPORTED GLOBAL)
set_target_properties(natnet_sdk PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/vendor/natnet/lib/libNatNet.so"
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/vendor/natnet/include")

add_library(a2r_mocap SHARED src/client.cpp src/transforms.cpp)
add_library(a2r_mocap::a2r_mocap ALIAS a2r_mocap)
target_compile_features(a2r_mocap PUBLIC cxx_std_17)
target_include_directories(a2r_mocap
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(a2r_mocap PRIVATE Eigen3::Eigen Threads::Threads natnet_sdk)
set_target_properties(a2r_mocap PROPERTIES INSTALL_RPATH "$ORIGIN")

add_executable(a2r_mocap_print apps/a2r_mocap_print.cpp)
target_compile_features(a2r_mocap_print PRIVATE cxx_std_17)
target_link_libraries(a2r_mocap_print PRIVATE a2r_mocap)
set_target_properties(a2r_mocap_print PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")

include(CTest)
if(BUILD_TESTING)
    add_executable(test_transforms tests/test_transforms.cpp)
    target_compile_features(test_transforms PRIVATE cxx_std_17)
    target_link_libraries(test_transforms PRIVATE a2r_mocap)
    add_test(NAME transforms COMMAND test_transforms)
endif()

if(A2R_MOCAP_BUILD_PYTHON)
    find_package(pybind11 CONFIG REQUIRED)
    pybind11_add_module(_a2r_mocap MODULE
        python/bindings.cpp
        src/client.cpp
        src/transforms.cpp)
    target_compile_features(_a2r_mocap PRIVATE cxx_std_17)
    target_include_directories(_a2r_mocap PRIVATE include)
    target_link_libraries(_a2r_mocap PRIVATE Eigen3::Eigen Threads::Threads natnet_sdk)
    set_target_properties(_a2r_mocap PROPERTIES INSTALL_RPATH "$ORIGIN")
    install(TARGETS _a2r_mocap LIBRARY DESTINATION a2r_mocap)
    install(DIRECTORY python/a2r_mocap/ DESTINATION a2r_mocap
        FILES_MATCHING PATTERN "*.py")
    install(FILES vendor/natnet/lib/libNatNet.so DESTINATION a2r_mocap)
else()
install(TARGETS a2r_mocap a2r_mocap_print
    EXPORT a2r_mocapTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES vendor/natnet/lib/libNatNet.so DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/a2r_mocap DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT a2r_mocapTargets
    FILE a2r_mocapTargets.cmake
    NAMESPACE a2r_mocap::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/a2r_mocap)
configure_package_config_file(cmake/a2r_mocapConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/a2r_mocapConfig.cmake"
    INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/a2r_mocap")
write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/a2r_mocapConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/a2r_mocapConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/a2r_mocapConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/a2r_mocap)
endif()
