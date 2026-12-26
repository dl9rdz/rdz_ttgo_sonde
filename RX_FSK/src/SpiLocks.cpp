#include "SpiLocks.h"
#include "Sonde.h"

SemaphoreHandle_t radioSpiLock = xSemaphoreCreateMutex();
SemaphoreHandle_t hspiLock = xSemaphoreCreateMutex();

static bool sharesRadioPins(int clk) {
	return clk >= 0 && clk == sonde.config.sx1278_sck;
}

SemaphoreHandle_t sdSpiLock() {
	return sharesRadioPins(sonde.config.sd.clk) ? radioSpiLock : hspiLock;
}

SemaphoreHandle_t tftSpiLock() {
	/* DisplayTFT puts the M5 panel on VSPI with the radio, even if the clock pin was edited. */
	if (sonde.config.board == BOARD_M5_CORE2 || sonde.config.board == BOARD_M5_CORE_GRAY) return radioSpiLock;
	return sharesRadioPins(sonde.config.oled_scl) ? radioSpiLock : hspiLock;
}
