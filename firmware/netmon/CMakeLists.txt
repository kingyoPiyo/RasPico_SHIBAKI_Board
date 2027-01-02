# pico-sdk 2.1.1 で確認
cmake_minimum_required(VERSION 3.13)

set(target_name netmon)

include(pico_sdk_import.cmake)
project(${target_name} C CXX ASM)

pico_sdk_init()

add_executable(${target_name} main.c decode.S)

pico_generate_pio_header(${target_name} ${CMAKE_CURRENT_LIST_DIR}/netmon.pio)

target_link_libraries(${target_name} PRIVATE
    pico_stdlib
    pico_stdio_usb
    pico_multicore
    hardware_pio
    hardware_dma
    hardware_uart
    hardware_vreg
    hardware_watchdog
    hardware_clocks
    )

target_compile_options(${target_name} PRIVATE -O3)
target_compile_definitions(${target_name} PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000
    PICO_STACK_SIZE=0x1000)      # 既定の 2KB では、Web 画面の作成中に余裕がない

# 375MHz 動作でもフラッシュの上限を超えないよう、フラッシュのクロックを 1/4 にする
pico_define_boot_stage2(${target_name}_boot2 ${PICO_DEFAULT_BOOT_STAGE2_FILE})
target_compile_definitions(${target_name}_boot2 PRIVATE PICO_FLASH_SPI_CLKDIV=4)
pico_set_boot_stage2(${target_name} ${target_name}_boot2)

# 標準出力は USB だけを使う
pico_enable_stdio_usb(${target_name} 1)
pico_enable_stdio_uart(${target_name} 0)

# 速度のため、プログラム全体を RAM に置いて実行する
pico_set_binary_type(${target_name} copy_to_ram)

pico_add_extra_outputs(${target_name})
