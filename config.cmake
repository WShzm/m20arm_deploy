find_package(Git REQUIRED)
# if(GIT_FOUND)
#     execute_process(
#         COMMAND ${GIT_EXECUTABLE} rev-parse --short=6 HEAD
#         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
#         OUTPUT_VARIABLE GIT_COMMIT_SHORT
#         ERROR_QUIET
#         OUTPUT_STRIP_TRAILING_WHITESPACE
#     )
#     execute_process(
#       COMMAND git log -1 --format=%ci
#       OUTPUT_VARIABLE GIT_COMMIT_DATE
#       OUTPUT_STRIP_TRAILING_WHITESPACE
#     )
#     execute_process(
#       COMMAND git rev-parse --abbrev-ref HEAD
#       WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
#       OUTPUT_VARIABLE CURRENT_GIT_BRANCH
#       OUTPUT_STRIP_TRAILING_WHITESPACE
#     )
#     message(STATUS "Current Git branch: ${CURRENT_GIT_BRANCH}, git hash = ${GIT_COMMIT_SHORT}, commit time = ${GIT_COMMIT_DATE}")
#     string(TOLOWER ${CURRENT_GIT_BRANCH} LOWERCASE_GIT_BRANCH)

# else()
#     message(FATAL_ERROR "Git not found, cannot set package version.")
# endif()

# --- Git info (optional) ---
find_package(Git QUIET)

# defaults if not in a git repo
set(GIT_COMMIT_SHORT "nogit")
set(GIT_COMMIT_DATE  "unknown")
set(CURRENT_GIT_BRANCH "nogit")

if(GIT_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --is-inside-work-tree
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    RESULT_VARIABLE _git_ok
    OUTPUT_QUIET
    ERROR_QUIET
  )

  if(_git_ok EQUAL 0)
    execute_process(
      COMMAND ${GIT_EXECUTABLE} rev-parse --short=6 HEAD
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      OUTPUT_VARIABLE GIT_COMMIT_SHORT
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET
    )
    execute_process(
      COMMAND ${GIT_EXECUTABLE} log -1 --format=%ci
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      OUTPUT_VARIABLE GIT_COMMIT_DATE
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET
    )
    execute_process(
      COMMAND ${GIT_EXECUTABLE} rev-parse --abbrev-ref HEAD
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      OUTPUT_VARIABLE CURRENT_GIT_BRANCH
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET
    )
  endif()
endif()

message(STATUS "Current Git branch: ${CURRENT_GIT_BRANCH}, git hash = ${GIT_COMMIT_SHORT}, commit time = ${GIT_COMMIT_DATE}")

# IMPORTANT: quote to avoid empty-arg issues
string(TOLOWER "${CURRENT_GIT_BRANCH}" LOWERCASE_GIT_BRANCH)
# --- end git info ---

set(DEV_TYPE "dev")  
set(DEFAULT_TYPE "")
string(REGEX MATCH "(^|/)dev(/|$)" MATCHED_DEV "${LOWERCASE_GIT_BRANCH}")

if(MATCHED_DEV)
    set(BRANCH_TYPE .${DEV_TYPE})
else()
    set(BRANCH_TYPE ${DEFAULT_TYPE})
endif()


SET(DEB_NAME m20arm_deploy)
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT
   OR CMAKE_INSTALL_PREFIX STREQUAL "/usr/local"
   OR CMAKE_INSTALL_PREFIX STREQUAL "/home/ysc/dros/m20arm_deploy")
    set(CMAKE_INSTALL_PREFIX "${CMAKE_BINARY_DIR}/install" CACHE PATH "安装目录" FORCE)
endif()

set(CPACK_PACKAGING_INSTALL_PREFIX ${CMAKE_INSTALL_PREFIX})
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/interface/deb_pack/change_log.md VERSION_FILE)

string(REGEX MATCH "[0-9]+\\.[0-9]+\\.[0-9]+" DEEPRCS_VERSION_STRING "${VERSION_FILE}")

string(REGEX MATCHALL "[A-Za-z0-9_]+" VERSION_PARTS "${DEEPRCS_VERSION_STRING}")
list(GET VERSION_PARTS 0 VERSION_MAJOR)
list(GET VERSION_PARTS 1 VERSION_MINOR)
list(GET VERSION_PARTS 2 VERSION_PATCH)
message("${PROJECT_NAME} Version: ${VERSION_MAJOR}.${VERSION_MINOR}.${VERSION_PATCH}")

string(TIMESTAMP CURRENT_TIME "%y%m%d%H%M")
message(STATUS "Current Make Time: ${CURRENT_TIME}")
execute_process(
    COMMAND date +%s
    OUTPUT_VARIABLE CURRENT_TIME_UNIX
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
message(STATUS "Current Make Time: ${CURRENT_TIME_UNIX}")

set(CPACK_PACKAGE_VERSION_MAJOR ${VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR ${VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH ${VERSION_PATCH})
set(CPACK_PACKAGE_VERSION ${VERSION_MAJOR}.${VERSION_MINOR}.${VERSION_PATCH})
# 判断当前编译器是否为aarch64
if (CMAKE_C_COMPILER MATCHES ".*aarch64-linux-gnu-gcc" AND CMAKE_CXX_COMPILER MATCHES ".*aarch64-linux-gnu-g\\+\\+")
  set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "arm64")    #ARM_64
    # 在这里添加针对 aarch64 编译器的特定设置和操作
else()
  set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "amd64")
    # 在这里添加其他设置和操作
endif()
set(CPACK_PACKAGE_NAME ${PROJECT_NAME})
set(CPACK_DEBIAN_PACKAGE_NAME ${DEB_NAME})
# set(PACKAGE_ID "97")

add_compile_definitions(
   CURRENT_GIT_BRANCH="${CURRENT_GIT_BRANCH}" 
   GIT_COMMIT_SHORT="${GIT_COMMIT_SHORT}" 
   GIT_COMMIT_DATE="${GIT_COMMIT_DATE}" 
   CURRENT_TIME="${CURRENT_TIME}"   
   CURRENT_TIME_UNIX="${CURRENT_TIME_UNIX}"  
   CPACK_PACKAGE_VERSION="${CPACK_PACKAGE_VERSION}"  
   BRANCH_TYPE="${BRANCH_TYPE}"
   CPACK_PACKAGE_NAME="${CPACK_PACKAGE_NAME}"
  #  package_id int类型
  # #  PACKAGE_ID="${PACKAGE_ID}"
   )
# SET(CPACK_DEBIAN_PACKAGE_CONTROL_EXTRA "${CMAKE_CURRENT_SOURCE_DIR}/interface/deb_pack/postinst")
set(CPACK_DEBIAN_PACKAGE_VERSION "${CPACK_PACKAGE_VERSION}")
set(CPACK_PACKAGE_FILE_NAME "${CPACK_PACKAGE_NAME}.v${CPACK_PACKAGE_VERSION}+${GIT_COMMIT_SHORT}${BRANCH_TYPE}.${CPACK_DEBIAN_PACKAGE_ARCHITECTURE}.${CURRENT_TIME}")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "${CPACK_PACKAGE_NAME} Project built using CMake. Pushed v${CPACK_PACKAGE_VERSION} on ${GIT_COMMIT_DATE}((${CURRENT_TIME_UNIX})) on branch ${CURRENT_GIT_BRANCH}(${GIT_COMMIT_SHORT})")
set(CPACK_PACKAGE_CONTACT "deeprobotics.cn")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "deeprobotics.cn")
set(CPACK_DEBIAN_PACKAGE_DEPENDS "")
set(CPACK_GENERATOR "DEB")

INCLUDE(CPack)

# install(DIRECTORY ./policy ./interface/deb_pack/lib ./interface/deb_pack/scripts DESTINATION ${CMAKE_INSTALL_PREFIX})
# install(DIRECTORY ./interface/deb_pack/log ./interface/deb_pack/data DESTINATION ${CMAKE_INSTALL_PREFIX})
# install(FILES ./interface/deb_pack/change_log.md DESTINATION ${CMAKE_INSTALL_PREFIX})
# install(FILES ./log/conf/log.properties DESTINATION ${CMAKE_INSTALL_PREFIX}/log/conf)
# # install(FILES third_party/onnxruntime/arm/lib/* DESTINATION ${CMAKE_INSTALL_PREFIX}/lib/onnxruntime)
