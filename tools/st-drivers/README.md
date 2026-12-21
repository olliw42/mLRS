# STM Drivers #

## CMSIS and HAL Drivers ##

STM32Cube_MCU_Overall_Offer: https://github.com/STMicroelectronics/STM32Cube_MCU_Overall_Offer

STM32Cube_MCU_Overall_Offer/STM32Cube_HAL1_Offer: https://github.com/STMicroelectronics/STM32Cube_MCU_Overall_Offer/blob/master/STM32Cube_HAL1_Offer.md
The STM32Cube_MCU_Overall_Offer page offers under HAL1-based software a table to branch into high-performance, mainstream, mixed-signal, ultra-low-power, wireless. However, any choice there leads to the same HAL1-based software page here.

For each MCU there are three loactions
- STM32Cube MCU Packages -> STM32Cube MCU Packages (https://github.com/STMicroelectronics/STM32Cube_MCU_Overall_Offer/blob/master/STM32Cube_HAL1_Offer.md#stm32cube-mcu-packages)
- STM32Cube MCU Components -> STM32Cube CMSIS -> STM32Cube CMSIS Devices (https://github.com/STMicroelectronics/STM32Cube_MCU_Overall_Offer/blob/master/STM32Cube_HAL1_Offer.md#stm32cube-cmsis-device)
- STM32Cube MCU Components -> STM32Cube HAL Drivers (https://github.com/STMicroelectronics/STM32Cube_MCU_Overall_Offer/blob/master/STM32Cube_HAL1_Offer.md#stm32cube-hal-drivers)

In addition there is
- STM32Cube MCU Components -> STM32Cube CMSIS -> STM32Cube CMSIS Core (leads to https://github.com/STMicroelectronics/cmsis-core)

Each of these sources come with their own set of version numbers. In total 4 version numbers are involved:
- version of MCU Package
- version of HAL Drivers
- version of CMSIS Devices
- version of CMSIS Core

As of 16.Dez.2026: It has become difficult to piece together the versions from ST's github pages. For the CMSIS Devices they are listed, for the HAL Drivers it says one should inspect the MCU Offers page, but nothing is listed on any other page.

For instance, on the "STM32Cube CMSIS -> STM32F1 CMSIS Device files" page one may find listed:

CMSIS Device F1 | CMSIS Core |	Was delivered in the full MCU package
--------------- | ---------- |  -------------------------------------
Tag v4.3.3 | Tag v5.4.0_cm3 | Tag v1.8.4

The versions for one and the same item may not always be consistent across the different sources.

In this folder, the files of these sources are included as git submodules:
- "STM32Cube MCU Components -> STM32Cube CMSIS -> STM32Cube CMSIS Devices" 
- "STM32Cube MCU Components -> STM32Cube HAL Drivers"

Uusally the latest release is submoduled by their tag. E.g. git fetch --tags, git checkout v1.2.6.
It is worthwhile however to check the latest commits as they may be relevant.

The CMSIS core is not included as git submodule, due to the size of the content in https://github.com/STMicroelectronics/cmsis_core, but by downloading the zip and deleting all unneeded content. Current version: release 6.4.0, downloaded 5.Dez.2026, @1f0cb46299afcb71934d25ce1763915d407c2a5b

## USB Device Library ##

STM32Cube_MCU_Overall_Offer -> STM32Cube Middleware Libraries and Applications ->  stm32_mw_usb_device: https://github.com/STMicroelectronics/stm32_mw_usb_device

The folders /Core and /Class/CDC and their content need to be copied to the respective target folder, to /target/Drivers/STM32_USB_Device_Library.

Unfortunately they are not easily included as git submodules, since one would have to do a lot of excludes.

NOTE: In Class/CDC/Inc/usbd_dcd.h the define CDC_DATA_HS_MAX_PACKET_SIZE is changed from 512U to 64U.


