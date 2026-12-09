/*
 * Platform layer of the ST VL53L7CX ULD driver for Zephyr (I2C, 16-bit register addresses).
 */

#include "platform.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/byteorder.h>

/* The driver writes the sensor firmware in blocks of up to 32 KB; the bus gets it in chunks
 * (the register address auto-increments inside the sensor). */
#define WRITE_CHUNK 256

static uint8_t wbuf[2 + WRITE_CHUNK];

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *value)
{
	return VL53L7CX_RdMulti(p, reg, value, 1);
}

uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value)
{
	return VL53L7CX_WrMulti(p, reg, &value, 1);
}

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size)
{
	const uint16_t addr = p->address >> 1;

	while (size > 0) {
		const uint32_t n = MIN(size, WRITE_CHUNK);

		sys_put_be16(reg, wbuf);
		memcpy(&wbuf[2], values, n);
		if (i2c_write(p->i2c, wbuf, n + 2, addr) != 0) {
			return 255;
		}
		reg += n;
		values += n;
		size -= n;
	}
	return 0;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size)
{
	uint8_t r[2];

	sys_put_be16(reg, r);
	return i2c_write_read(p->i2c, p->address >> 1, r, 2, values, size) == 0 ? 0 : 255;
}

void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
	for (uint32_t i = 0; i + 3 < size; i += 4) {
		const uint32_t tmp = sys_get_be32(&buffer[i]);

		memcpy(&buffer[i], &tmp, 4);
	}
}

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p, uint32_t ms)
{
	(void)p;
	k_msleep(ms);
	return 0;
}
