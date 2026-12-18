#ifndef SYSTEM_COMMON_H
#define SYSTEM_COMMON_H

/**
 * This is a system wide common header file that shall contain any system wide defined types or
 * macros that will be used Unlike the other headers in the rest of the common directory this file
 * contains general wide definition not tied to any specific part of the system
 */

#define PERIPHERAL_ACCESSIBLE_MEMORY_DATA __attribute__((section(".ramd1_data")))
#define PERIPHERAL_ACCESSIBLE_MEMORY_BSS __attribute__((section(".ramd1_bss")))
#define RAMD3_ACCESSIBLE_MEMORY __attribute__((section(".sram4")))

#endif
