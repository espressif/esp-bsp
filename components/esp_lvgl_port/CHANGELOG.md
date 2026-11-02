# Changelog

## 2.9.3

### Fixes

- Fixed build of DPI displays with `avoid_tearing` on IDF v5.5.0 - v5.5.4 and v6.0.0 - v6.0.2, which have no `on_frame_buf_complete` callback for DPI panels

## 2.9.2

### Fixes

- Fixed build with LVGL 9.0 - 9.2 (`LV_COLOR_FORMAT_RGB565_SWAPPED` needs LVGL 9.3)
- Replaced LVGL v8 API names in the LVGL9 port with the LVGL 9 names (the v8 names are deprecated aliases in LVGL 9)
- Fixed build with `CONFIG_LVGL_PORT_ENABLE_PPA` on ESP32-S31

## 2.9.1

### Fixes

- Fixed double RGB565 byte swap when PPA rotation and `swap_bytes` are both enabled

## 2.9.0

### Features

- Support for CherryUSB stack (input device)

### Fixes

- Fixed callbacks for DPI by IDF update (`on_refresh_done` --> `on_frame_buf_complete`)

## 2.8.0

### Features

- Supported RGB/MIPI-DSI interfaces for chips by SOC_*
- Added ESP32P4 support to RGB Example
- Updated support for RGB565 swapped color format
- Supported LCD_RGB_ISR_IRAM_SAFE for RGB panels

## 2.7.2

### Features

- Added a new event type for encoder events

### Fixes

- Encoder usage no longer causes unexpected touch controller readings - https://github.com/espressif/esp-bsp/issues/700

## 2.7.1

### Features
- Added option to include a rounder callback

### Fixes
- Fixed deinitialization of the task which was created with caps - https://github.com/espressif/esp-bsp/issues/680
- Call lv_deinit() - https://github.com/espressif/esp-bsp/issues/635
- Fixed PPA rotation for IDF6

## 2.7.0

### Features

- Added support for multi-touch gestures.

## 2.6.3

### Fixes
- Improved and fixed deinit function (remove semaphore) - https://github.com/espressif/esp-bsp/issues/673

## 2.6.2

- Changed minimum IDF version to IDF5.1

## 2.6.1

### Features
- Added option to place LVGL task stack to external RAM
- Fixed callback for RGB display for IDF6

### Fixes
- Register button callbacks only if encoder_enter is set https://github.com/espressif/esp-bsp/pull/571/files

## 2.6.0

### Features
- Scaling feature in touch
- Added support for PPA rotation in LVGL9 (available for ESP32-P4)

## 2.5.0

### Features (Functional change for button v4 users)
- Updated LVGL port for using IoT button component v4 (LVGL port not anymore creating button, need to be created in app and included handle to LVGL port)

### Fixes
- Fixed buffer size by selected color format
- Fixed memory leak in LVGL8 in display removing https://github.com/espressif/esp-bsp/issues/462
- Fixed draw buffer alignment

## 2.4.4

### Features
- Changed queue to event group in main LVGL task for speed up https://github.com/espressif/esp-bsp/issues/492
- Reworked handling encoder (knob) https://github.com/espressif/esp-bsp/pull/450

### Fixes
- Fixed a crash when esp_lvgl_port was initialized from high priority task https://github.com/espressif/esp-bsp/issues/455
- Allow to swap bytes when used SW rotation https://github.com/espressif/esp-bsp/issues/497

## 2.4.3

### Fixes
- Fixed a display context pointer bug
- Fixed I2C example for using with LVGL9

### Features
- Support for LV_COLOR_FORMAT_I1 for monochromatic screen

## 2.4.2

### Fixes
- Fixed SW rotation in LVGL9.2
- Fixed freeing right buffers when error

## 2.4.1

### Fixes
- Fixed the issue of the DPI callback function not being initialized.

## 2.4.0

### Features
- Added support for direct mode and full refresh mode in the MIPI-DSI interface.
- Optimized avoid-tear feature and LVGL task.

## 2.3.3

### Features
- Updated RGB screen flush handling in LVGL9.

## 2.3.2

### Fixes
- Fixed rotation type compatibility with LVGL8.

## 2.3.1

### Fixes
- Fixed LVGL version resolution if LVGL is not a managed component
- Fixed link error with LVGL v9.2
- Fixed event error with LVGL v9.2

## 2.3.0

### Fixes
- Fixed LVGL port for using with LVGL9 OS FreeRTOS enabled
- Fixed bad handled touch due to synchronization timer task

### Features
- Added support for SW rotation in LVGL9

## 2.2.2

### Fixes
- Fixed missing callback in IDF4.4.3 and lower for LVGL port

## 2.2.1

### Fixes
- Added missing includes
- Fixed watchdog error in some cases in LVGL9

## 2.2.0

### Features
- Added RGB display support
- Added support for direct mode and full refresh mode

### Breaking changes
- Removed MIPI-DSI from display configuration structure - use `lvgl_port_add_disp_dsi` instead

## 2.1.0

### Features
- Added LVGL sleep feature: The esp_lvgl_port handling can sleep if the display and touch are inactive (only with LVGL9)
- Added support for different display color modes (only with LVGL9)
- Added script for generating C array images during build (depends on LVGL version)

### Fixes
- Applied initial display rotation from configuration https://github.com/espressif/esp-bsp/pull/278
- Added blocking wait for LVGL task stop during esp_lvgl_port de-initialization https://github.com/espressif/esp-bsp/issues/277
- Added missing esp_idf_version.h include

## 2.0.0

### Features

- Divided into files per feature
- Added support for LVGL9
- Added support for MIPI-DSI display

## 1.4.0

### Features

- Added support for USB HID mouse/keyboard as an input device

## 1.3.0

### Features

- Added low power interface

## 1.2.0

### Features

- Added support for encoder (knob) as an input device

## 1.1.0

### Features

- Added support for navigation buttons as an input device
