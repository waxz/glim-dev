# glim-dev (glim_ref): GLIM (github.com/koide3/glim, MIT) without ROS on fastmq; the reference back end of the lio
# pipeline (slam-dev docs/lio_design.md, L5). Structure after github.com/waxz/cmake-template: the dependencies are built
# from source at configure time by build_external_project() (cmake/super_build.cmake) into build/_superbuild/<name>.
#
#   cmake -P cmake/build.cmake -- -S . -B build                  # dependencies, then glim_fastmq (Release)
#   build/bin/glim_fastmq --config config/ncd2021_gpu --prefix lio --out out/
#
# The archives are taken from deps/src when present (downloaded once), else from their URLs; both are checked by hash.
# GLIM_REF_CUDA (default: ON when nvcc is found): GLIM's GPU odometry and global mapping (the configuration of its paper).
cmake_minimum_required(VERSION 3.24...4.1)
project(glim_ref VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(common)
include(super_build)

find_program(NVCC nvcc HINTS /usr/local/cuda/bin)
set(cuda_default OFF)
if(NVCC)
    set(cuda_default ON)
endif()
option(GLIM_REF_CUDA "GLIM with CUDA (GPU odometry and global mapping)" ${cuda_default})
# nvcc 13.1 accepts GCC up to 15 as its host compiler
set(GLIM_REF_CUDA_HOST_COMPILER /usr/bin/g++-15 CACHE FILEPATH "host compiler for nvcc")
set(GLIM_REF_CUDA_ARCH native CACHE STRING "CUDA architectures (native: this machine's GPU)")
set(cuda_args "")
if(GLIM_REF_CUDA)
    set(cuda_args -DBUILD_WITH_CUDA=ON -DCMAKE_CUDA_COMPILER=${NVCC} -DCMAKE_CUDA_HOST_COMPILER=${GLIM_REF_CUDA_HOST_COMPILER}
            -DCMAKE_CUDA_ARCHITECTURES=${GLIM_REF_CUDA_ARCH})
else()
    set(cuda_args -DBUILD_WITH_CUDA=OFF)
endif()

function(dep_url out file url)
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/deps/src/${file})
        set(${out} ${CMAKE_CURRENT_SOURCE_DIR}/deps/src/${file} PARENT_SCOPE)
    else()
        set(${out} ${url} PARENT_SCOPE)
    endif()
endfunction()

# ---- dependencies, built from source -----------------------------------------------------------------------------------
dep_url(u eigen-3.4.0.tar.gz https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz)
build_external_project(Eigen3 URL ${u}
        URL_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
        CMAKE_ARGS -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_PKGCONFIG=ON)

# compiled Boost: GTSAM (serialization, timer, chrono, ...), gtsam_points (graph, filesystem), GLIM (serialization)
dep_url(u boost_1_86_0.tar.gz https://archives.boost.io/release/1.86.0/source/boost_1_86_0.tar.gz)
build_external_project(Boost URL ${u}
        URL_HASH SHA256=2575e74ffc3ef1cd0babac2c1ee8bdb5782a0ee672b1912da40e5b4b591ca01f
        CMD_CONFIGURE "./bootstrap.sh --prefix=@INSTALL_DIR@ --with-libraries=serialization,filesystem,graph,timer,chrono,system,date_time,thread,program_options,regex,atomic"
        CMD_BUILD "./b2 -j@NCORE@ -d0 variant=release link=shared threading=multi cxxflags=-fPIC"
        CMD_INSTALL "./b2 -j@NCORE@ -d0 variant=release link=shared threading=multi cxxflags=-fPIC install")
set(boost_args -DBoost_DIR=${Boost_ROOT}/lib/cmake/Boost-1.86.0 -DBoost_NO_SYSTEM_PATHS=ON)

# fmt on its own (GLIM includes <fmt/format.h>), spdlog on it (the version spdlog 1.15.3 bundles)
dep_url(u fmt-11.1.4.tar.gz https://github.com/fmtlib/fmt/archive/refs/tags/11.1.4.tar.gz)
build_external_project(fmt URL ${u}
        URL_HASH SHA256=ac366b7b4c2e9f0dde63a59b3feb5ee59b67974b14ee5dc9ea8ad78aa2c1ee1e
        CMAKE_ARGS -DBUILD_SHARED_LIBS=ON -DFMT_TEST=OFF -DFMT_DOC=OFF)

dep_url(u spdlog-1.15.3.tar.gz https://github.com/gabime/spdlog/archive/refs/tags/v1.15.3.tar.gz)
build_external_project(spdlog URL ${u}
        URL_HASH SHA256=15a04e69c222eb6c01094b5c7ff8a249b36bb22788d72519646fb85feb267e67
        CMAKE_ARGS -DSPDLOG_BUILD_SHARED=ON -DSPDLOG_FMT_EXTERNAL=ON -DSPDLOG_BUILD_EXAMPLE=OFF -DSPDLOG_BUILD_TESTS=OFF)

dep_url(u gtsam-4.3a0.tar.gz https://github.com/borglab/gtsam/archive/refs/tags/4.3a0.tar.gz)
build_external_project(GTSAM URL ${u}   # GLIM's documented version and options; unstable: gtsam_points needs it
        URL_HASH SHA256=5f821d3d306dc36730e2b71a78b3dd849e3e3a4cae725121cd6a9d151b894d21
        CMAKE_ARGS ${boost_args} -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TESTS=OFF -DGTSAM_WITH_TBB=OFF
        -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_BUILD_UNSTABLE=ON
        -DGTSAM_UNSTABLE_BUILD_PYTHON=OFF -DGTSAM_BUILD_PYTHON=OFF -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF
        -DGTSAM_BUILD_TIMING_ALWAYS=OFF -DGTSAM_BUILD_DOCS=OFF -DBUILD_TESTING=OFF
        -DGTSAM_COMPILE_OPTIONS_PRIVATE_COMMON=-Wall)  # its default has -Werror: GCC 16 warns falsely inside Eigen 3.4

set(GTSAM_POINTS_COMMIT 8e94654558dfbe7ddb0341de300daaf17e25ee02)
dep_url(u gtsam_points-${GTSAM_POINTS_COMMIT}.tar.gz https://github.com/koide3/gtsam_points/archive/${GTSAM_POINTS_COMMIT}.tar.gz)
build_external_project(gtsam_points URL ${u}
        URL_HASH SHA256=bf76d0bc7f2fd1cd860fb47fd24043a82addb4b83307df827e447a40d4d323b8
        CMAKE_ARGS ${boost_args} ${cuda_args} -DBUILD_WITH_MARCH_NATIVE=OFF -DBUILD_WITH_OPENMP=ON -DBUILD_WITH_TBB=OFF)

set(GLIM_COMMIT 1a197c999e4865f5cab7c9cd25474128413ebbca)
dep_url(u glim-${GLIM_COMMIT}.tar.gz https://github.com/koide3/glim/archive/${GLIM_COMMIT}.tar.gz)
build_external_project(glim URL ${u}    # the core library and its modules (libodometry_estimation_*.so, ...): no ROS, no viewer
        URL_HASH SHA256=42ef58cc5fc34c5a6f811065e4f6ea694a293da175e111d8747dbbf0b0c543ea
        CMAKE_ARGS ${boost_args} ${cuda_args} -DBUILD_WITH_VIEWER=OFF -DBUILD_WITH_OPENCV=OFF -DBUILD_WITH_MARCH_NATIVE=OFF)

# fastmq (header only): a checkout next to this one (../fastmq), else the pinned commit fetched at configure time
find_path(FASTMQ_INCLUDE_DIR fastmq/fastmq.hpp HINTS ${CMAKE_CURRENT_SOURCE_DIR}/../fastmq/include NO_DEFAULT_PATH)
if(NOT FASTMQ_INCLUDE_DIR)
    build_external_project(fastmq URL https://github.com/waxz/fastmq/archive/8a7b10fe2594a32e7a5a375bbdafbc22220c625c.tar.gz
            URL_HASH SHA256=611496b649155d2c05555020d511e8d6d4f2330eeca04a99811bcca3a0760556
            SOURCE_ONLY)
    set(FASTMQ_INCLUDE_DIR ${fastmq_ROOT}/include CACHE PATH "fastmq/include" FORCE)
endif()
set(LIO_MSGS_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/lio/include)

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/glim_fastmq.cpp)
    include(${CMAKE_CURRENT_SOURCE_DIR}/src/targets.cmake)
endif()
