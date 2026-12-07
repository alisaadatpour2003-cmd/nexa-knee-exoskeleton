# FSR Acquisition Firmware

[STM32F103 firmware](fsr-stm32f103) uses ADC/DMA to sample eight channels.
It selects the left or right configuration at compile time in
Core/Src/main.c. The CAN receive callback filters motor messages, then
publishes eight raw 16-bit ADC readings in two little-endian frames. To
configure the source, install CMake, Ninja and GNU Arm Embedded and run
the Debug configure and build presets from that directory.

[Legacy Keil firmware](fsr-legacy-keil) uses six ADC channels and periodic
CAN frames. Use the included CubeMX configuration and Keil project to
inspect that version. The original force calibration and center-of-pressure
notes are in NEWCODE.txt.

STMicroelectronics HAL and ARM CMSIS retain their source notices. The
CubeMX .ioc configurations describe the MCU peripherals.
