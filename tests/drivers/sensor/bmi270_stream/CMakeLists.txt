cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(bmi270_stream_tests LANGUAGES C)

set(BMI270_DIR ${ZEPHYR_BASE}/drivers/sensor/bosch/bmi270)
target_sources(app PRIVATE
  src/main.c
  ${BMI270_DIR}/bmi270_bmm150.c
  ${BMI270_DIR}/bmi270_decoder.c
)
target_include_directories(app PRIVATE ${BMI270_DIR})
