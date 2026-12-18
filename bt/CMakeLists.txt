# BTL Ear with the BabyTalk speech engine (MIT code, NVIDIA Citrinet-256 model under CC-BY-4.0).
# The build fetches BabyTalk at a fixed commit and passes its folder in BABYTALK_DIR.
cmake_minimum_required(VERSION 3.16)
if(NOT DEFINED ENV{BABYTALK_DIR})
    message(FATAL_ERROR "Set BABYTALK_DIR to a BabyTalk checkout (github.com/tlack/babytalk)")
endif()
set(EXTRA_COMPONENT_DIRS "$ENV{BABYTALK_DIR}/components/stt_engine" "$ENV{BABYTALK_DIR}/components/mmrt"
                         "$ENV{BABYTALK_DIR}/components/sram_pool")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(btl_ear_bt)
