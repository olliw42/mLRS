# Targets

This page documents in detail the steps with which the targets in this repository were created.

It can, and should, serve as manual for creating new targets. For some steps it is very important to do them in the correct sequence. So it is best to just follow all steps exactly as given below.

Quotation marks "" are used to enclose text, but should never be entered. '->' is used to indicate to goto a certain field, option, or menu.

Some steps depend on the STM32 part.

Notation:
- 'part' refers to the STM32 chip family and version. Example: STM32G431KB.
- 'target' refers to the source code folder specific for the board/device. Example: tx-diy-E22-g431kb. The target thus also implies a specific part.

It is assumed that the build environment for mLRS was set up as described in [Software: Installation Bits and Bops](https://github.com/olliw42/mLRS#software-installation-bits-and-bops).

The description refers to STM32CubeIDE 2.3.0 and STM32CubeMX 6.19.0.



## I. STM32CubeMX: Create Target

The steps in this chapter are target and part dependent. Pay attention to the details.

Open STM32CubeMX.


### 1. ACCESS TO MCU SELECTOR

This opens the "New Project from a MCU/MPU" dialog (note: this can take a while, be patient).


### 2. MCU/MPU Filters -> Commercial Part Number: enter the part (e.g. STM32G491RE)

The part to enter here depends on the specific target which shall be created.

On the right side a selection of compatible parts will be shown, which differ by their package, e.g., may have an extension like T6 or U6 (e.g. STM32G491RET6). It doesn't matter which of them you chose, but these are the preferred choices ('x' stands for a number like 3 or 6, choose whatever you like):
- STM32G4: T6
- STM32F103: T6
- STM32L433: U6
- STM32F303: T6
- STM32WLE5: CCU6, JCI6

Then hit "Start Project" (located in the right top corner).

This opens the "STM32CubeMX Untitled: xxx" dialog.


### 3. Pinout & Configuration

- STM32G4
  - -> System Core -> SYS -> Debug: select "Serial Wire"
  - -> System Core -> RCC -> High Speed Clock (HSE): select "Crystal/Ceramic Resonator"

- STM32F103
  - -> System Core -> SYS -> Debug: select "Serial Wire"
  - -> System Core -> RCC -> High Speed Clock (HSE): select "Crystal/Ceramic Resonator"

- STM32WLE5 (WLE5JC in WioE5 module, WLE5CC in E77 module with TCXO)
  - -> System Core -> SYS -> Timebase Source: select "SysTick"
  - -> System Core -> RCC -> High Speed Clock (HSE): select "TCXO"
  - -> Trace and Debug -> DEBUG -> JTAG and Trace: select "Serial Wire"

- STM32L433
Note: only used by R9MX, hence this is R9MX specific!
  - -> System Core -> SYS -> check "Debug Serial Wire"
  - -> System Core -> RCC -> don't do anything

- STM32F303
Note: only used by R9MLitePro, hence this is R9MLitePro specific!
  - -> System Core -> SYS -> check "Debug Serial Wire"
  - -> System Core -> RCC -> High Speed Clock (HSE): select "Crystal/Ceramic Resonator"


### 4. Clock Configuration

- STM32G4
  - -> Input frequency: enter 8
  - -> select check buttons such that HSE & PLLCLK is selected for SYSCLK
  - -> HCLK (Mhz): set PLLM = /2, PLLN = x85, PLLR = /2, results in HCLK = 170 MHz

- STM32F1
  - -> Input frequency: enter 8
  - -> select check buttons such that HSE & PLLCLK is selected for SYSCLK
  - -> HCLK (Mhz): set PLLMul = x9, APB1 Prescaler = /2, results in HCLK = 72 MHz

Note: R9M has 12 MHz, and hence PLLMul = x6

- STM32WLE5 (E77 and WioE5)
  - -> Input frequency: enter 32
  - -> select check buttons such that HSE & PLLCLK is selected for SYSCLK
  - -> HCLK1 (Mhz): set PLLM = /2, PLLN = x6, PLLR = /2, results in HCLK1 = 48 MHz

- STM32L4
Note: only used by R9MX, hence this is R9MX specific!
  - -> HSI RC: is 16
  - -> select check buttons such that HSI RC & PLLCLK is selected for SYSCLK
  - -> HCLK (Mhz): set PLLM = /1, PLLN = x10, PLLR = /2, results in HCLK = 80 MHz

- STM32F303
Note: only used by R9MLitePro, hence this is R9MLitePro specific!
  - -> Input frequency: enter 12
  - -> select check buttons such that HSE & PLLCLK is selected for SYSCLK
  - -> HCLK (Mhz): set PLLMul = x6, results in 72 MHz


### 5. Project Manager

-> Project -> Project Settings
  -> Project Name: enter the targe name (e.g. "tx-diy-e22dual-module02-g491re")
  -> Project Location: browse to the location "...\GitHub\mlrs\mLRS"
  -> Application Structure: Advanced
  -> Do not generate the main(): the checkbox MUST be unchecked
  -> Toolchain / IDE: STM32CubeIDE
  -> Generate Under Root: the check box should be clicked (enabled)

-> Project -> Linker Settings
  -> Minimum Heap Size: change to 0x0
  -> Minimum Stack Size: should be 0x400

-> Code Generator -> Generated files: un-check "Delete previously generated files when not re-generated"

-> Advanced Settings -> Driver Selector 
  -> RCC: should be "HAL" 
  -> GPIO: select "LL"

Then hit "GENERATE CODE" (located in top right corner).

When the final "Code Generation" dialog opens, finsih with hitting "Close".

Close STM32CubeMX.



## II. STM32CubeIDE: Import Target

The steps in this chapter are basically equal for all targets and parts, with few exceptions.

Open STM32CubeIDE.

Choose a workspace of your liking (e.g. "...\STM32CubeIDE\mlrs") and hit "Launch".

Click "Create / Import STM32 project" or go to File -> STM32 Project Create/Import.

This opens the "Create / Import STM32 Project" dialog.


### 6. "Create / Import STM32 Project" Dialog

Select
  -> Import STM32 Project -> STM32CubeMX/STM32CubeID Project

Then hit "Next".

This opens the "Import Projects form File System or Archive" dialog.


### 7. "Import Projects from File System or Archive" Dialog

-> Import source: browse to the directory by clicking "Directory"

Click "Finish".

This closes the dialog and returns to STM32CubeIDE.



## III. STM32CubeIDE: Prepare Target

### 8. In the IDE Project explorer: 

-> right-mouse click project, and do "Convert to C++"

-> unfold "Core", unfold "Src", right-mouse click main.c -> Rename

This opens the "Rename Resource" dialog.

-> New name: change to "main.cpp"

Then hit "OK".

-> Double-click on "main.cpp" to open file in editor
  -> find section "/\* USER CODE BEGIN PFP \*/" and insert "int main_main();"
  -> find section "/\* USER CODE BEGIN 2 \*/" and insert "return main_main();"

- STM32G4 parts only
  - -> find section "/\* USER CODE BEGIN 1 \*/" and insert "__HAL_FLASH_DATA_CACHE_DISABLE();"

- STM32WLE5 parts only
  - -> find section "/\* USER CODE BEGIN 1 \*/" and insert 
       __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
       __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
       __HAL_FLASH_DATA_CACHE_DISABLE();


### 9. hammer icon -> down arrow: select Release

This starts the compiler. Let it run, don't worry about the errors which result.


### 10. Right-mouse click on newly created target (e.g. "tx-diy-e22-g431kb") -> New -> Folder

This opens the "New Folder" dialog.

-> Advanced -> check "Link to alternate folder (Linked Folder)"
-> hit "Browse"

This opens the select folder dialog.

-> select the folder "Common" and accept
-> hit "Finish"

This should add a folder "Common" to the project.

Repeat these steps for "CommonRx" or "CommonTx", depending on whether it is a rx or tx target.

Repeat these steps also for "modules".


### 11. Unfold "modules" folder, to see "fastmavlink", "mavlink", "stm32ll-lib", "sx12xx-lib"

Right-mouse click on "fastmavlink" -> Properties.

This opens the "Properties for fastmavlink" dialog.

-> C/C++ Build -> Settings: check "Exclude resource from build"

Then hit "Apply and Close".

Repeat these steps for "mavlink".


### 12. Go to "mlrs/Tools" folder

-> run the Python script "run_replace_names_by_variables.py"
-> run the Python script "run_copy_st_drivers.py"



## IV. Create Target: Target HAL

These steps are equal for all targets and parts, except of course that values need to be entered as appropriate for the target and part.


### 13. In the IDE, unfold "Common", unfold "hal"

-> double-click "device_conf.h" to open this file in the editor
-> enter new target in appropriate place, with define e.g. TX_DIY_E22_G431KB

-> double-click "hal.h" to open this file in the editor
-> enter new target in appropriate place, with define e.g. TX_DIY_E22_G431KB, tx-hal-diy-e22-g431kb.h


### 14. Create decvice hal file (e.g. tx-hal-diy-e22-g431kb.h) with appropriate entries

The hal file for the target contains (nearly) all information on the specific board/device. Creating it with the proper content thus represents a most important step.


### 15. Right-mouse click created target (e.g. "tx-hal-diy-e22-g431kb") -> Properties

This opens the "Properties for tx-hal-diy-e22-g431kb" dialog.

-> C/C++ Build -> Settings -> Tool Settings -> MCU/MPU G++ Compiler -> Preprozessor -> Define Symbols -> "+" icon: add e.g. "TX_DIY_E22_G431KB"

Then hit "Apply and Close".



## V. Create Target: Finalize

The project should now compile without errors, and only some intentional warnings. 

Some tx targets need the I2C and/or the USB peripheral. Some rx targets will need the FDCAN peripheral. These targets will show compile warnings at this point, and the following steps need to be done in addition.

Comment: mLRS does not use tabs for indenting but only spaces, and uses indention size 4. It is advicable to set the formatter accordingly.



## A1. Targets which need I2C

-> Project Explorer -> unfold "Core" -> unfold "Inc" -> double-click "stm32XXX_hal_conf.h"

This opens the stm32XXX_hal_conf.h file in the editor.

Uncomment #define HAL_I2C_MODULE_ENABLED



## A2. Targets which need FDCAN

-> Project Explorer -> unfold "Core" -> unfold "Src" -> double-click "main.cpp"

This opens the main.cpp file in the editor.

  -> change "RCC_OscInitStruct.PLL.PLLN = 85;" to "RCC_OscInitStruct.PLL.PLLN = PLL_PLLN;"
  -> change "RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;" to "RCC_OscInitStruct.PLL.PLLQ = PLL_PLLQ;"

-> Project Explorer -> unfold "Core" -> unfold "Inc" -> double-click "main.h"

This opens the main.h file in the editor.

  -> find section "/* USER CODE BEGIN EM */" and insert 
     #define PLL_PLLN  80
     #define PLL_PLLQ  RCC_PLLQ_DIV4

-> Project Explorer -> unfold "Core" -> unfold "Inc" -> double-click "stm32XXX_hal_conf.h"

This opens the stm32XXX_hal_conf.h file in the editor.

Uncomment #define HAL_FDCAN_MODULE_ENABLED



## A3. Targets with USB

Targets which use the native USB peripheral (e.g. for the COM port) involve some additional steps.


### 1. STM32 USB Device Library files

The STM32 USB Device Library files need to be copied to the target folder. Two approaches are availabe.

- Targets which are registered in run_make_firmware3.py can add 'STDSTM32_USE_USB' to 'extra_D_list'. Calling run_copy_drivers.py then also copies the STM32 USB Device Library files to the respective target.

- The STM32 USB Device Library files can be also copied manually to a specific target by calling run_copy_st_drivers.py with the command line option "--usb". Example: run_copy_st_drivers.py -t tx-diy-yourtarget-g431cb --usb, if the target name is "tx-diy-yourtarget-g431cb".


### 2. Include Paths and Defines

In the IDE, right-mouse click the target (e.g. "tx-diy-yourtarget-g431cb")

-> Properties

This opens the "Properties for tx-diy-yourtarget-g431cb" dialog.

-> C/C++ Build -> Settings

This brings you to the settings tab.

Three include paths need to be added to both the GCC and G++ compilers. Namely

- ../Drivers/STM32_USB_Device_Library/Core/Inc
- ../Drivers/STM32_USB_Device_Library/Class/CDC/Inc
- ${workspace_loc:/${ProjName}/modules/stm32-usb-device}

-> MCU/MPU GCC Compiler -> Include Paths: select "+" icon, enter path, click down arrow to move it to last position

repeat this 3 times for each include path

-> MCU/MPU G++ Compiler -> Include Paths: select "+" icon, enter path, click down arrow to move it to last position

repeat this 3 times for each include path

The define STDSTM32_USE_USB needs to be added to both the GCC and G++ compilers:

-> MCU/MPU GCC Compiler -> Preprozessor: select "+" icon, enter STDSTM32_USE_USB, click down arrow to move it to last position

-> MCU/MPU G++ Compiler -> Preprozessor: select "+" icon, enter STDSTM32_USE_USB, click down arrow to move it to last position


### 3. Set HAL_PCD_MODULE_ENABLED

In the IDE, unfold the "Core" folder, unfold the "Inc" folder, and double-click "stm32yyxx_hal_conf.h" to open it in the editor.

Un-comment the line with #define HAL_PCD_MODULE_ENABLED.





