/*
 * Platform layer of the ST VL53L7CX ULD driver (vl53l7cx_api.c) for Zephyr.
 * Written for this project; replaces ST's porting/platform.h (same function set).
 */

#ifndef _PLATFORM_H_
#define _PLATFORM_H_
#pragma once

#include <stdint.h>
#include <string.h>

struct device;

typedef struct {
	uint16_t address;           /* 8-bit address as used by ST (0x52 default) */
	const struct device *i2c;   /* Zephyr I2C bus */
} VL53L7CX_Platform;

/* Only one target per zone: closest first, enough for obstacles */
#define VL53L7CX_NB_TARGET_PER_ZONE (1U)

/* Fewer outputs = shorter I2C transfers per frame. Kept: distance, status, nb targets. */
#define VL53L7CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L7CX_DISABLE_NB_SPADS_ENABLED
#define VL53L7CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L7CX_DISABLE_RANGE_SIGMA_MM
#define VL53L7CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L7CX_DISABLE_MOTION_INDICATOR

#define PROCESSOR_LITTLE_ENDIAN
#define SWAP_UINT16(x) (x)
#define SWAP_UINT32(x) (x)

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_value);
uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t value);
uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
			 uint8_t *p_values, uint32_t size);
uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAdress,
			 uint8_t *p_values, uint32_t size);
void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p_platform, uint32_t TimeMs);

#endif /* _PLATFORM_H_ */
