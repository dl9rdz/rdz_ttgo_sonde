#ifndef _SPILOCKS_H
#define _SPILOCKS_H

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

/*
 * One mutex per SPI bus. Devices on the same pins share a mutex; the other bus does not wait.
 *
 *   radioSpiLock: VSPI (Arduino SPI): SX1278, and a TFT wired to those pins (M5 Core/Core2)
 *   hspiLock:     SPI2/HSPI (IDF spi_master): SD card and TFT on other boards
 *
 * sdSpiLock()/tftSpiLock() return the radio lock when that device's clock pin is the radio clock.
 */
extern SemaphoreHandle_t radioSpiLock;
extern SemaphoreHandle_t hspiLock;

SemaphoreHandle_t sdSpiLock();
SemaphoreHandle_t tftSpiLock();

#define SPI_BUS_LOCK(l) \
	do { \
	} while (xSemaphoreTake((l), portMAX_DELAY) != pdPASS)
#define SPI_BUS_UNLOCK(l) xSemaphoreGive(l)

#endif
