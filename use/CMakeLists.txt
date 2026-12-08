# User code module: motor / pid / ...
# 自动收集本目录下所有 .c，新增文件无需修改此文件
file(GLOB USER_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.c)

add_library(motor STATIC ${USER_SOURCES}
    uart.h)

# PUBLIC: 链接 motor 的目标会自动获得 -Iuse
target_include_directories(motor PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# 继承 HAL 头文件路径与 USE_HAL_DRIVER / STM32F407xx 宏
target_link_libraries(motor PUBLIC stm32cubemx)
