cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Tenere uguale a FW_SW_BUILD_ID in main/config.h
set(PROJECT_VER "v1.0.1")
project(fancoil_cnwired)
