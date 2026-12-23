# glim_fastmq and loader3d (included by CMakeLists.txt once the dependencies are built)
if(GLIM_REF_CUDA)
    set(CUDAToolkit_ROOT /usr/local/cuda)
endif()
find_package(Eigen3 3.4 CONFIG REQUIRED)
find_package(Boost 1.86 CONFIG REQUIRED COMPONENTS serialization filesystem PATHS ${Boost_ROOT} NO_DEFAULT_PATH)
find_package(GTSAM CONFIG REQUIRED)
find_package(gtsam_points CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
find_package(glim CONFIG REQUIRED)
find_package(Threads REQUIRED)

add_executable(glim_fastmq src/glim_fastmq.cpp)
target_include_directories(glim_fastmq PRIVATE ${LIO_MSGS_INCLUDE_DIR} ${FASTMQ_INCLUDE_DIR}
        ${glim_ROOT}/include                          # glim::glim exports include/glim only
        ${glim_SOURCE_DIR}/thirdparty/json/include)  # nlohmann::json, as GLIM bundles it
target_compile_definitions(glim_fastmq PRIVATE GLIM_MODULE_DIR="${glim_ROOT}/lib" $<$<BOOL:${GLIM_REF_CUDA}>:GLIM_REF_CUDA>)
target_link_libraries(glim_fastmq PRIVATE glim::glim gtsam_points::gtsam_points spdlog::spdlog Threads::Threads ${CMAKE_DL_LIBS} rt)
if(GLIM_REF_CUDA)
    target_link_libraries(glim_fastmq PRIVATE gtsam_points::gtsam_points_cuda)
endif()
# run from the build tree: every superbuilt library directory on the RUNPATH
set(rpath "")
foreach(d Boost fmt spdlog GTSAM gtsam_points glim)
    list(APPEND rpath ${${d}_ROOT}/lib)
endforeach()
set_target_properties(glim_fastmq PROPERTIES BUILD_RPATH "${rpath}" INSTALL_RPATH "${rpath}")
# DT_RPATH, not DT_RUNPATH: it also serves the libraries' own dependencies (libglim -> gtsam_points, Boost, ...) and the
# modules GLIM opens with dlopen
target_link_options(glim_fastmq PRIVATE -Wl,--disable-new-dtags)

add_executable(loader3d third_party/lio/src/loader3d.cc)
target_include_directories(loader3d PRIVATE ${LIO_MSGS_INCLUDE_DIR} ${FASTMQ_INCLUDE_DIR})
target_link_libraries(loader3d PRIVATE Threads::Threads rt)
target_compile_options(glim_fastmq PRIVATE -g)  # line numbers in backtraces
