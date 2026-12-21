# super_build.cmake - download (and build) third-party projects at configure time, so
# find_package() can use them in the same configure run.
#
#   build_external_project(<name>
#       URL <url-or-local-archive> [URL_HASH SHA256=<hash>]  |  GIT_REPOSITORY <url> GIT_TAG <tag>
#       [CMAKE_ARGS <-DVAR=value>...]          CMake project (default)
#       [CMD_CONFIGURE <shell command>]        non-CMake project: commands run in the source directory
#       [CMD_BUILD <shell command>]            with sh (Linux / macOS) or cmd (Windows);
#       [CMD_INSTALL <shell command>]          @SOURCE_DIR@, @INSTALL_DIR@, @CMAKE_COMMAND@ are replaced
#       [SOURCE_ONLY]                          download + extract only (header-only / plain sources)
#       [JOBS <n>]                             parallel jobs for this dependency (default SUPERBUILD_JOBS)
#       [FORCE])                               rebuild on every configure (remove it afterwards)
#
# SUPERBUILD_JOBS (cache) defaults to the number of CPUs, at most one per 2 GB of memory.
# A failed or interrupted build is resumed by the next configure instead of starting over.
#
# Results in the caller:
#   <name>_SOURCE_DIR   extracted sources            ${CMAKE_BINARY_DIR}/_superbuild/<name>/src
#   <name>_ROOT         install prefix (not with SOURCE_ONLY), also appended to CMAKE_PREFIX_PATH,
#                       so find_package(<name>) works right after
#
# Built with the same generator and compiler. Later configure runs skip a dependency while its
# recipe (stored in _superbuild/<name>/.superbuild_key) is unchanged; when it changes, the first
# changed line is printed. FORCE, or deleting _superbuild/<name>, rebuilds it. Not part of the
# recipe: the project's CMAKE_BUILD_TYPE (single-config generators use SUPERBUILD_BUILD_TYPE,
# default Release), other superbuilt dependencies in CMAKE_PREFIX_PATH, the path of cmake itself.
# Step logs are in _superbuild/<name>/build/<name>-prefix/src/<name>-stamp/, printed when a step fails.
#
# Multi-config generators (Visual Studio) build CMake projects in Debug and Release side by side
# ("d" postfix on Debug libraries), because MSVC cannot link Debug code against Release libraries.

include_guard(GLOBAL)
include(ProcessorCount)
# Single-config generators: one build type for all dependencies, independent of CMAKE_BUILD_TYPE,
# so switching the project between Debug and Release does not rebuild them (GCC / Clang / MinGW
# link Debug code against Release libraries fine).
set(SUPERBUILD_BUILD_TYPE Release CACHE STRING "Build type of superbuilt dependencies (single-config generators)")

get_property(_ct_sb_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(_ct_sb_multi_config)
    set(_ct_sb_configs Debug Release)
    # RelWithDebInfo / MinSizeRel builds link the Release libraries
    set(CMAKE_MAP_IMPORTED_CONFIG_RELWITHDEBINFO Release "")
    set(CMAKE_MAP_IMPORTED_CONFIG_MINSIZEREL Release "")
else()
    set(_ct_sb_configs ${SUPERBUILD_BUILD_TYPE})
endif()

# Parallel compile jobs per dependency. An unlimited "make -j" on heavy template code (pinocchio,
# Eigen, ...) runs out of memory; on WSL the OOM killer then takes down the whole distribution.
# Default: number of CPUs, but at most one job per 2 GB of memory.
if(NOT DEFINED SUPERBUILD_JOBS)
    ProcessorCount(_ct_cpus)
    cmake_host_system_information(RESULT _ct_mem_mib QUERY TOTAL_PHYSICAL_MEMORY)
    math(EXPR _ct_jobs "${_ct_mem_mib} / 2048")
    if(_ct_cpus GREATER 0 AND _ct_cpus LESS _ct_jobs)
        set(_ct_jobs ${_ct_cpus})
    endif()
    if(_ct_jobs LESS 1)
        set(_ct_jobs 1)
    endif()
    set(SUPERBUILD_JOBS ${_ct_jobs} CACHE STRING
            "Parallel jobs when building a superbuilt dependency (default: CPUs, at most 1 per 2 GB of memory)")
endif()

# Print the first line where the stored key (what the dependency was built from) differs from the new one
function(_ct_sb_explain_change name old new)
    if(old STREQUAL "")
        message(STATUS "Superbuild: ${name}: not built yet")
        return()
    endif()
    foreach(var old new)
        string(REPLACE ";" "<semicolon>" ${var} "${${var}}")
        string(REPLACE "\n" ";" ${var} "${${var}}")
    endforeach()
    list(LENGTH old n_old)
    list(LENGTH new n_new)
    set(i 0)
    while(i LESS n_old OR i LESS n_new)
        set(a "")
        set(b "")
        if(i LESS n_old)
            list(GET old ${i} a)
        endif()
        if(i LESS n_new)
            list(GET new ${i} b)
        endif()
        if(NOT a STREQUAL b)
            message(STATUS "Superbuild: ${name}: recipe changed, rebuilding\n     was: ${a}\n     now: ${b}")
            return()
        endif()
        math(EXPR i "${i} + 1")
    endwhile()
endfunction()

function(build_external_project name)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "SOURCE_ONLY;FORCE"
            "URL;URL_HASH;GIT_REPOSITORY;GIT_TAG;CMD_CONFIGURE;CMD_BUILD;CMD_INSTALL;JOBS" "CMAKE_ARGS")
    if(ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "build_external_project(${name}): unknown arguments ${ARG_UNPARSED_ARGUMENTS}")
    endif()
    set(dir ${CMAKE_BINARY_DIR}/_superbuild/${name})
    set(source_dir ${dir}/src)
    set(install_dir ${dir}/install)
    file(MAKE_DIRECTORY ${dir})
    # "key": everything the result depends on, one item per line; a change triggers a rebuild
    set(key "")
    ProcessorCount(NCORE)
    message(STATUS "Running on ${NCORE} core cpu")


    # Where the sources come from
    if(ARG_URL)
        set(source "URL [==[${ARG_URL}]==] DOWNLOAD_EXTRACT_TIMESTAMP TRUE")
        if(ARG_URL_HASH)
            string(APPEND source " URL_HASH ${ARG_URL_HASH}")
        else()
            message(STATUS "build_external_project(${name}): no URL_HASH, the download is not verified")
        endif()
    elseif(ARG_GIT_REPOSITORY)
        if(NOT ARG_GIT_TAG)
            message(FATAL_ERROR "build_external_project(${name}): GIT_TAG is required (tag, branch or commit)")
        endif()
        set(source "GIT_REPOSITORY [==[${ARG_GIT_REPOSITORY}]==] GIT_TAG ${ARG_GIT_TAG}")
        if(NOT ARG_GIT_TAG MATCHES "^[0-9a-f]{40}$") # shallow clones work for tags / branches only
            string(APPEND source " GIT_SHALLOW TRUE")
        endif()
    else()
        message(FATAL_ERROR "build_external_project(${name}): URL or GIT_REPOSITORY is required")
    endif()
    string(APPEND key "source: ${source}\n")

    # How it is built
    if(ARG_SOURCE_ONLY)
        set(mode source)
        set(steps "CONFIGURE_COMMAND \"\" BUILD_COMMAND \"\" INSTALL_COMMAND \"\"")
        set(configs Release) # nothing is compiled; one pass downloads
    elseif(ARG_CMD_CONFIGURE OR ARG_CMD_BUILD OR ARG_CMD_INSTALL)
        set(mode commands)
        # Each command goes into a script file, so quotes / && / redirections reach the shell unchanged
        set(steps "BUILD_IN_SOURCE TRUE")
        foreach(step CONFIGURE BUILD INSTALL)
            set(command "${ARG_CMD_${step}}")
            string(APPEND key "${step}: ${command}\n") # before substitution: tool paths do not count
            if(NOT command)
                string(APPEND steps "\n    ${step}_COMMAND \"\"")
                continue()
            endif()
            string(REPLACE "@NCORE@" "${NCORE}" command "${command}")
            string(REPLACE "@SOURCE_DIR@" "${source_dir}" command "${command}")
            string(REPLACE "@INSTALL_DIR@" "${install_dir}" command "${command}")
            string(REPLACE "@CMAKE_COMMAND@" "\"${CMAKE_COMMAND}\"" command "${command}")
            string(TOLOWER "${step}" script)
            if(CMAKE_HOST_WIN32)
                set(script "${dir}/${script}.bat")
                file(WRITE "${script}" "@echo off\r\n${command}\r\nexit /b %ERRORLEVEL%\r\n")
                string(APPEND steps "\n    ${step}_COMMAND cmd /c [==[${script}]==]")
            else()
                set(script "${dir}/${script}.sh")
                file(WRITE "${script}" "set -e\n${command}\n")
                string(APPEND steps "\n    ${step}_COMMAND sh [==[${script}]==]")
            endif()
        endforeach()
        set(configs Release) # the commands choose their own build type
    else()
        set(mode cmake)
        # Same toolchain as this project; lists are passed with '|' (LIST_SEPARATOR)
        set(args "-DCMAKE_INSTALL_PREFIX=${install_dir}" "-DCMAKE_POLICY_VERSION_MINIMUM=3.5")
        if(_ct_sb_multi_config)
            list(APPEND args "-DCMAKE_DEBUG_POSTFIX=d")
        else()
            list(APPEND args "-DCMAKE_BUILD_TYPE=${_ct_sb_configs}")
        endif()
        foreach(var CMAKE_C_COMPILER CMAKE_CXX_COMPILER CMAKE_TOOLCHAIN_FILE CMAKE_MSVC_RUNTIME_LIBRARY
                CMAKE_POSITION_INDEPENDENT_CODE CMAKE_PREFIX_PATH)
            if(${var})
                string(REPLACE ";" "|" value "${${var}}")
                list(APPEND args "-D${var}=${value}")
            endif()
        endforeach()
        # Other superbuilt dependencies in CMAKE_PREFIX_PATH do not count: enabling one more
        # dependency must not rebuild all those after it. The user's own prefixes do count.
        set(user_prefixes ${CMAKE_PREFIX_PATH})
        list(FILTER user_prefixes EXCLUDE REGEX "^${CMAKE_BINARY_DIR}/_superbuild/")
        foreach(arg IN LISTS args ARG_CMAKE_ARGS)
            if(NOT arg MATCHES "^-DCMAKE_PREFIX_PATH=")
                string(APPEND key "arg: ${arg}\n")
            endif()
        endforeach()
        string(APPEND key "prefix path: ${user_prefixes}\n")
        set(steps "LIST_SEPARATOR |\n    CMAKE_ARGS")
        foreach(arg IN LISTS args ARG_CMAKE_ARGS)
            string(APPEND steps " [==[${arg}]==]")
        endforeach()
        set(configs ${_ct_sb_configs})
    endif()
    string(APPEND key "mode: ${mode}\ngenerator: ${CMAKE_GENERATOR} ${CMAKE_GENERATOR_PLATFORM}\nconfigs: ${configs}\n")

    set(recipe "cmake_minimum_required(VERSION 3.21)
project(${name}_superbuild NONE)
include(ExternalProject)
ExternalProject_Add(${name}
    ${source}
    SOURCE_DIR [==[${source_dir}]==]
    INSTALL_DIR [==[${install_dir}]==]
    LOG_DOWNLOAD TRUE LOG_CONFIGURE TRUE LOG_BUILD TRUE LOG_INSTALL TRUE LOG_OUTPUT_ON_FAILURE TRUE
    ${steps})
")
    set(generator -G "${CMAKE_GENERATOR}")
    if(CMAKE_GENERATOR_PLATFORM)
        list(APPEND generator -A "${CMAKE_GENERATOR_PLATFORM}")
    endif()
    if(CMAKE_MAKE_PROGRAM)
        list(APPEND generator "-DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}")
    endif()

    # Configure + build the small trigger project; its build downloads, builds and installs.
    #   .superbuild_key      recipe of the last successful build -> skip while unchanged
    #   .superbuild_pending  recipe of a build that has not finished (failed / interrupted) -> resume it
    set(stamp ${dir}/.superbuild_key)
    set(pending ${dir}/.superbuild_pending)
    set(old_key "")
    set(pending_key "")
    if(EXISTS ${stamp})
        file(READ ${stamp} old_key)
    endif()
    if(EXISTS ${pending})
        file(READ ${pending} pending_key)
    endif()
    if(ARG_FORCE OR NOT old_key STREQUAL key)
        if(NOT ARG_FORCE AND pending_key STREQUAL key)
            # Same recipe as the unfinished build: continue it, keeping what was already compiled
            message(STATUS "Superbuild: ${name}: resuming the unfinished build")
        else()
            if(ARG_FORCE)
                message(STATUS "Superbuild: ${name}: FORCE, rebuilding (remove FORCE afterwards)")
            else()
                _ct_sb_explain_change(${name} "${old_key}" "${key}")
            endif()
            # Start clean: a previous recipe's build tree may point at other source / install paths
            file(REMOVE ${stamp} ${dir}/.superbuild_stamp) # (.superbuild_stamp: older versions of this file)
            file(REMOVE_RECURSE ${dir}/build ${source_dir} ${install_dir})
            file(WRITE ${pending} "${key}")
        endif()
        file(WRITE ${dir}/CMakeLists.txt "${recipe}")

        if(ARG_JOBS)
            set(jobs ${ARG_JOBS})
        else()
            set(jobs ${SUPERBUILD_JOBS})
        endif()
        message(STATUS "Superbuild: ${name} (${mode}, ${configs}, ${jobs} jobs)")
        execute_process(COMMAND ${CMAKE_COMMAND} ${generator} -S ${dir} -B ${dir}/build
                RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
        foreach(config IN LISTS configs)
            if(result EQUAL 0)
                # --parallel limits make (its jobserver reaches the dependency's own make);
                # CMAKE_BUILD_PARALLEL_LEVEL limits the dependency's "cmake --build" (Ninja, MSBuild)
                execute_process(
                        COMMAND ${CMAKE_COMMAND} -E env CMAKE_BUILD_PARALLEL_LEVEL=${jobs}
                                ${CMAKE_COMMAND} --build ${dir}/build --config ${config} --parallel ${jobs}
                        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
            endif()
        endforeach()
        if(NOT result EQUAL 0)
            message(FATAL_ERROR "Superbuild: ${name} failed:\n${output}\n"
                    "Logs: ${dir}/build/${name}-prefix/src/${name}-stamp/\n"
                    "The next configure resumes this build. If the compiler was killed (out of memory), "
                    "use fewer jobs: JOBS <n> or -DSUPERBUILD_JOBS=<n>.")
        endif()
        file(WRITE ${stamp} "${key}")
        file(REMOVE ${pending})
    endif()

    set(${name}_SOURCE_DIR ${source_dir} PARENT_SCOPE)
    if(ARG_SOURCE_ONLY)
        message(STATUS "Superbuild: ${name} sources -> ${source_dir}")
        set(${name}_ROOT ${source_dir} PARENT_SCOPE)
        list(APPEND CMAKE_PREFIX_PATH ${source_dir})
        set(CMAKE_PREFIX_PATH "${CMAKE_PREFIX_PATH}" PARENT_SCOPE)
    else()
        message(STATUS "Superbuild: ${name} -> ${install_dir}")
        set(${name}_ROOT ${install_dir} PARENT_SCOPE)
        list(APPEND CMAKE_PREFIX_PATH ${install_dir})
        set(CMAKE_PREFIX_PATH "${CMAKE_PREFIX_PATH}" PARENT_SCOPE)
    endif()
endfunction()
