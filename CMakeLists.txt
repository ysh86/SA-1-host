cmake_minimum_required(VERSION 3.13)

# Needs PICO_SDK_PATH pointing at a pico-sdk checkout.
# Pins: see README, "Wiring". Options: -DSA1_CIC=0 (no CIC lock), -DSA1_PICO_CLOCK=0 (external clock).
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(sa1_host C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(sa1_host sa1_host.c cic/cic_lock.c)
target_include_directories(sa1_host PRIVATE cic)
target_link_libraries(sa1_host pico_stdlib pico_multicore hardware_gpio hardware_clocks hardware_pwm hardware_pio)

# The CIC lock (core 1: GP21, GP22, GP23, GP26) and the Pico-made SYSTEM CLK / PHI2 are on by default.
if(DEFINED SA1_CIC)
  target_compile_definitions(sa1_host PRIVATE SA1_CIC=${SA1_CIC})
endif()
if(DEFINED SA1_PICO_CLOCK)
  target_compile_definitions(sa1_host PRIVATE SA1_PICO_CLOCK=${SA1_PICO_CLOCK})
endif()

# Whole program in RAM (copied at boot): core 1 (CIC lock timing) must never wait for the flash cache while
# core 0 runs USB/printf code from flash.
pico_set_binary_type(sa1_host copy_to_ram)

pico_enable_stdio_usb(sa1_host 1)
pico_enable_stdio_uart(sa1_host 0)
pico_add_extra_outputs(sa1_host)
