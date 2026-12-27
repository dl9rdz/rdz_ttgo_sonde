#ifndef _SPILOCKS_H
#define _SPILOCKS_H

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

/*
 * One mutex per SPI bus. Devices on the same pins share a mutex; the other bus does not wait.
 *
 *   radioSpiLock: SPI3/VSPI (IDF spi_master): SX1278, and a TFT wired to those pins (M5 Core/Core2)
 *   hspiLock:     SPI2/HSPI (IDF spi_master): SD card and TFT on other boards
 *
 * tftSpiLock() returns the radio lock when the TFT's clock pin is the radio clock.
 *
 * SD card on the radio's bus: the SD code holds its lock for whole file operations, which is too long for
 * the radio. So sdSpiLock() then is a separate lock (sdFileLock), and the bus is shared by the IDF driver,
 * which locks it for each single SD command.
 */
extern SemaphoreHandle_t radioSpiLock;
extern SemaphoreHandle_t hspiLock;
extern SemaphoreHandle_t sdFileLock;

bool sdOnRadioBus();

SemaphoreHandle_t sdSpiLock();
SemaphoreHandle_t tftSpiLock();

#define SPI_BUS_LOCK(l) \
	do { \
	} while (xSemaphoreTake((l), portMAX_DELAY) != pdPASS)
#define SPI_BUS_UNLOCK(l) xSemaphoreGive(l)

#endif
