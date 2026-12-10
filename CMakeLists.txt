cmake_minimum_required(VERSION 3.20)
project(JUST LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(JUST WIN32 main.cpp)
target_link_libraries(JUST PRIVATE opengl32 user32 gdi32 winmm)

if(MSVC)
    target_compile_options(JUST PRIVATE /O1 /Os /GL)
    target_link_options(JUST PRIVATE /LTCG /OPT:REF /OPT:ICF)
else()
    target_compile_options(JUST PRIVATE -Os -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti)
    target_link_options(JUST PRIVATE -static -s -Wl,--gc-sections)
endif()
