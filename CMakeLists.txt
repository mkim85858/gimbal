cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gimbal_ecu)

target_include_directories(app PRIVATE include)
target_sources(app PRIVATE
  app/src/main.c
  drivers/sensor/icm20948/icm20948_bus.c
  drivers/sensor/icm20948/icm20948_core.c
  drivers/sensor/icm20948/icm20948_zephyr.c
)

set(BOARD_FLASH_RUNNER openocd)