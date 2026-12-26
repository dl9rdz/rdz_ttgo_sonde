#define TAG "Startup"
#include "logger.h"

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <U8x8lib.h>

#include "Startup.h"
#include "Sonde.h"
#include "pmu.h"
#include "SX1278FSK.h"
#include "Radio.h"
#include "SpiLocks.h"

extern int initlevels[40];
extern PMU *pmu;
extern void flashLed(int ms);

// I2C addresses used for board detection (all on GPIO 21, 22)
#define BM8563_ADDRESS 0x51   // RTC, M5Stack Core2
#define BMM150_ADDRESS 0x10   // magnetometer, M5Stack Core Gray
#define SSD1306_ADDRESS 0x3c  // OLED

static bool i2cProbe(uint8_t addr);

static const char *oledInfo = "";   // result of the T-Beam 1.x OLED check, for the web interface

// Set default configuration (mostly pins) for a specific board. Everything can be changed in config.txt
static void applyBoardDefaults(BoardTypes board) {
	switch(board) {
	default:
		break;
	case BOARD_TTGO_LORA_2:
		// TODO: Maybe find some other default values for touch buttons?
		sonde.config.button_pin = -1;  // not good with SD-Card: 2 + 128;	 // GPIO2 / T2
		sonde.config.button2_pin = -1;  // not good with SD-Card: 14 + 128;   // GPIO14 / T6
		sonde.config.led_pout = 25;
		sonde.config.batt_adc = 35;
		sonde.config.sd.cs = 13;
		sonde.config.sd.miso = 2;
		sonde.config.sd.mosi = 15;
		sonde.config.sd.clk = 14;
		break;
	case BOARD_TBEAM_0_7:
		sonde.config.button_pin = 39;
		sonde.config.button2_pin = T4 + 128;  // T4 == GPIO13
		sonde.config.gps_rxd = 12;
		// Check if we possibly have a large display
		if(initlevels[21]==0) {
			LOG_I(TAG, "T-Beam v0.7 board with large TFT display\n");
			sonde.config.disptype = 1;
			sonde.config.oled_sda = 4;
			sonde.config.oled_scl = 21;
			sonde.config.oled_rst = 22;
			sonde.config.tft_rs = 2;
			sonde.config.tft_cs = 0;
			sonde.config.spectrum = -1; // no spectrum for now on large display
			sonde.config.screenfile = 2;
		}
		break;
	case BOARD_TBEAM_1_X:
	       {
		sonde.config.button_pin = 38;
		sonde.config.button2_pin = 15 + 128; //T4 + 128;  // T4 = GPIO13
		// Maybe in future use as default only PWR as button2?
		//config.button2_pin = 255;
		sonde.config.button2_axp = 1;
		sonde.config.gps_rxd = 34;
		sonde.config.gps_txd = 12;
		// Check for I2C-Display@21,22
		i2cProbe(SSD1306_ADDRESS);
		delay(100);  // otherwise its too fast?!
		bool oled = i2cProbe(SSD1306_ADDRESS);
		Wire.end();
		if(!oled && sonde.fingerprint!=17) {  // hmm. 17 after powerup with oled commected and no i2c answer!?!?
			oledInfo = ", no OLED found";
			LOG_I(TAG, "T-Beam, no I2C display found, assuming large TFT display\n");
			// CS=0, RST=14, RS=2, SDA=4, CLK=13
			sonde.config.disptype = 1;
			sonde.config.oled_sda = 4;
			sonde.config.oled_scl = 13;
			sonde.config.oled_rst = 14;
			sonde.config.tft_rs = 2;
			sonde.config.tft_cs = 0;
			sonde.config.spectrum = -1; // no spectrum for now on large display
			sonde.config.screenfile = 2;
		} else {
			// OLED display, pins 21,22 ok...
			oledInfo = ", OLED";
			LOG_I(TAG, "T-Beam with I2C OLED display\n");
		}
	       }
	       break;
	case BOARD_M5_CORE2:
		sonde.config.button_pin = 255;
		sonde.config.button2_pin = 255;
		sonde.config.button2_axp = 1;
		sonde.config.disptype = 4;  // ILI9342
		sonde.config.oled_sda = 23;
		sonde.config.oled_scl = 18;
		sonde.config.oled_rst = -1;
		sonde.config.tft_rs = 15;
		sonde.config.tft_cs = 5;
		sonde.config.screenfile = 4;
		sonde.config.gps_rxd = 13;
		sonde.config.gps_txd = -1;  // 14
		sonde.config.sx1278_ss = 33;
		sonde.config.sx1278_miso = 38;
		sonde.config.sx1278_mosi = 23; //MOSI;
		sonde.config.sx1278_sck = 18; // SCK;
		break;
	case BOARD_M5_CORE_GRAY:
		sonde.config.button_pin = 39;
		sonde.config.button2_pin = 38;
		sonde.config.button2_axp = 0;
		sonde.config.disptype = 4;  // ILI9342
		sonde.config.oled_sda = 23;
		sonde.config.oled_scl = 18;
		sonde.config.oled_rst = 33;
		sonde.config.tft_rs = 27;
		sonde.config.tft_cs = 14;
		sonde.config.power_pout = 32+128;
		// gpio32 is backlight of tft
		sonde.config.screenfile = 4;
		sonde.config.gps_rxd = 16;
		sonde.config.gps_txd = -1;  // 17
		sonde.config.sx1278_ss = 5;
		sonde.config.sx1278_miso = 19;
		sonde.config.sx1278_mosi = 23; //MOSI;
		sonde.config.sx1278_sck = 18; // SCK;
		break;
	case BOARD_TTGOv1_HELTEC:
		sonde.config.oled_sda = 4;
		sonde.config.oled_scl = 15;
		sonde.config.oled_rst = 16;
		sonde.config.button_pin = 0;
		sonde.config.button2_pin = T4 + 128;	 // T4 == GPIO13
		sonde.config.power_pout = 21;		   // for Heltec v2
		sonde.config.led_pout = 2;	
		LOG_W(TAG, "WARNING: v1 boards with 26 MHz crystal are NOT supported any more!\n");
		// Note: binary image compiled for other boards (40 MHz crystal) will no longer work for v1 board (26 MHz crystal)
		// -- serial speed is wrong (staring arduino-idf 3.0.4), and WiFi also is partially broken.
		// So if using that old board, you need to recompile specifically for the 26 MHz.
		break;
	case BOARD_CYD_E32R28T:
	       {
		SPIClass *hspi = new SPIClass(HSPI);
		// SPI.begin(SCK, MISO, MOSI, SS);
		hspi->begin(14, 12, 13, -1);
		pinMode(27, OUTPUT);
		digitalWrite(27, 1);  // radio CS (radio might be on the same bus)
	 	pinMode(2, OUTPUT);
		digitalWrite(15, 1);  // CS
		pinMode(15, OUTPUT);
		char buf[4];

		digitalWrite(2, 0); // cmd/data -> cmd
                hspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
                digitalWrite(15, 0);  // CS
                hspi->transfer(0xD3); // cmd query identification (ID4)
                digitalWrite(2, 1);
		buf[0]=buf[1]=buf[2]=buf[3]=0;
                hspi->transfer(buf, 4);
                digitalWrite(15, 1);
                hspi->endTransaction();
		LOG_D(TAG, "Device ID4:  %x %x %x\n",  buf[1], buf[2], buf[3]);
		// ST7789 identifes as 00 00 00
		// ILI9341 should identify as 00 93 41 but also returns 00 00 00
		//
		digitalWrite(2, 0); // cmd/data -> cmd
  		hspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
		digitalWrite(15, 0);  // CS
		hspi->transfer(0x04); // cmd query identification (ID1-3)
		digitalWrite(2, 1);
		buf[0] = buf[1] = buf[2] = buf[3] = {0};
		hspi->transfer(buf, 4);
		digitalWrite(15, 1);
                hspi->endTransaction();

		// Is the radio wired to the display's SPI pins? (SX1278 RegVersion 0x42 reads 0x12)
		hspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
		digitalWrite(27, 0);
		hspi->transfer(0x42);
		bool radioOnTftBus = hspi->transfer(0) == 0x12;
		digitalWrite(27, 1);
		hspi->endTransaction();
                hspi->end();
		LOG_D(TAG, "Device ID: %x %x %x\n", buf[1], buf[2], buf[3]);
		// my ST7789 identifies as c0 d9 ff
		// my ILI9341 identifies as 00 00 00
		
		sonde.config.disptype = buf[2]==0xd9? 5 : 3; // could be 3 or 5, both versions exist...
		sonde.config.oled_sda = 13;
		sonde.config.oled_scl = 14;
		sonde.config.oled_rst = -1;
		sonde.config.tft_rs = 2;
		sonde.config.tft_cs = 15;
		sonde.config.power_pout = 21 + 128;
		sonde.config.gps_rxd = 35;
		sonde.config.gps_txd = -1;
		sonde.config.sx1278_ss = 27;
		if(radioOnTftBus) {
			LOG_I(TAG, "Radio found on TFT SPI bus, SD card slot available\n");
			sonde.config.sx1278_miso = 12;
			sonde.config.sx1278_mosi = 13;
			sonde.config.sx1278_sck = 14;
			sonde.config.sd.cs = 5;
			sonde.config.sd.miso = 19;
			sonde.config.sd.mosi = 23;
			sonde.config.sd.clk = 18;
		} else {  // external SPI connector (shared with SD card slot, so no SD card)
			sonde.config.sx1278_miso = 19;
			sonde.config.sx1278_mosi = 23;
			sonde.config.sx1278_sck = 18;
		}
		sonde.config.button_pin = 0;
		sonde.config.button2_pin = -1;
	       }
	       break;
	}
}


static bool i2cProbe(uint8_t addr) {
	Wire.begin(21, 22);
	Wire.beginTransmission(addr);
	return Wire.endTransmission() == 0;
}

static bool i2cProbeRetry(uint8_t addr) {
	if(i2cProbe(addr)) return true;
	delay(400);
	return i2cProbe(addr);
}

// The pin levels at startup are not fully reliable, so an answer from an I2C chip has priority.
// But no answer does not prove anything (e.g. T-Beam 1.0 sometimes has no working I2C after power up)
static BoardTypes detectBoard() {
	// CYD (new boards with USB-C, E32R28T&E32N28T)
	// GPIO4 is pulled high (pull up on audio enable) and GPIO21 is pulled low (pulldown on TFT backlight control)
	// GPIO 12, 16, 17 can be 0 or 1. GPIO22=0: T-Beam with I2C not working, GPIO23=0: TTGO v1
	if(initlevels[4]==1 && initlevels[21]==0 && initlevels[22]==1 && initlevels[23]==1 && !i2cProbe(AXP192_SLAVE_ADDRESS))
		return BOARD_CYD_E32R28T;

	if(initlevels[16]==0) {
		// Plain M5 Core Gray sometimes ends up here (without Lora/GPS board attached, or after reboot)
		// 71 w/o GPS, 79 after reboot via flash utility
		if(sonde.fingerprint == 79 || sonde.fingerprint==71)
			return BOARD_M5_CORE_GRAY;
		return BOARD_TTGOv1_HELTEC;
	}
	if(initlevels[17]==0) {
		// T-Beam 1.0, M5Stack Core2: GPIO12=0.  T-Beam 1.1: GPIO4=1, GPIO12=1.  T-Beam 0.7: GPIO4=0, GPIO12=1
		if(initlevels[12]==0 || initlevels[4]==1)
			return i2cProbeRetry(BM8563_ADDRESS) ? BOARD_M5_CORE2 : BOARD_TBEAM_1_X;
		// PMU answers: T-Beam 1.x with unexpected pin levels
		return i2cProbeRetry(AXP192_SLAVE_ADDRESS) ? BOARD_TBEAM_1_X : BOARD_TBEAM_0_7;
	}
	// Looks like a TTGO V2.1_1.6, could also be a M5 Core or CYD, or a T-Beam 1.x / Core2 with wrong GPIO17 level
	// M5 core has I2C devices 0x10 0x68 0x75
	if(i2cProbeRetry(BMM150_ADDRESS)) return BOARD_M5_CORE_GRAY;
	if(i2cProbe(AXP192_SLAVE_ADDRESS)) // Same for AXP2101
		return i2cProbe(BM8563_ADDRESS) ? BOARD_M5_CORE2 : BOARD_TBEAM_1_X;
	if(initlevels[4]==1 && initlevels[21]==0) return BOARD_CYD_E32R28T;
	return BOARD_TTGO_LORA_2;
}

const char *boardName(int board) {
	switch(board) {
	case BOARD_AUTO: return "autodetect";
	case BOARD_OTHER: return "other";
	case BOARD_TTGO_LORA_2: return "TTGO LORA32 v2.1_1.6";
	case BOARD_TTGOv1_HELTEC: return "TTGO v1 / Heltec v1/v2";
	case BOARD_TBEAM_0_7: return "T-Beam 0.7";
	case BOARD_TBEAM_1_X: return "T-Beam 1.0/1.1/1.2";
	case BOARD_M5_CORE_GRAY: return "M5Stack Core Gray";
	case BOARD_M5_CORE2: return "M5Stack Core2";
	case BOARD_CYD_E32R28T: return "CYD (USB-C) E32R28T";
	default: return "invalid";
	}
}

// Board info for the web interface
void boardInfo(char *buf, size_t len) {
	const char *pmutype = !pmu ? "none" : pmu->type == TYPE_AXP192 ? "AXP192" : pmu->type == TYPE_AXP2101 ? "AXP2101" : "unknown";
	snprintf(buf, len, "%s, PMU: %s%s, Fingerprint: %d", boardName(sonde.config.board), pmutype, oledInfo, sonde.fingerprint);
}

// Detect the board and set its default pins. Returns the detected board. Called before config.txt is read, so everything set there has priority
int startupBoardDetect() {
	static const int fppins[] = { 4, 12, 16, 17, 21, 22, 23 };
	sonde.fingerprint = 0;
	for(int pin : fppins) sonde.fingerprint = (sonde.fingerprint<<1) | initlevels[pin];
	LOG_I(TAG, "Board fingerprint is %d\n", sonde.fingerprint);

	BoardTypes board = detectBoard();
	Wire.end();
	applyBoardDefaults(board);
	return board;
}

bool ssd1306_found = false;
bool axp_found = false;

int scanI2Cdevice(void)
{
  byte err, addr;
  int nDevices = 0;
  for (addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    err = Wire.endTransmission();
    if (err == 0) {
      const char *what = "";
      nDevices++;

      if (addr == SSD1306_ADDRESS) {
        ssd1306_found = true;
        what = "(ssd1306 display)";
      }
      if (addr == AXP192_SLAVE_ADDRESS) {  // Same for AXP2101
        axp_found = true;
        what = "(axp2101 PMU)";
      }
      LOG_D(TAG, "I2C device found at address 0x%02X %s!\n", addr, what);
    } else if (err == 4) {
      LOG_W(TAG, "Unknown error at address 0x%02X\n", addr);
    }
  }
  if (nDevices == 0)
    LOG_I(TAG, "No I2C devices found\n");
  else
    LOG_D(TAG, "I2C scan done\n");
  return nDevices;
}

void startupPower() {
  // Boards with AXP192 / AXP2101 PMU
  if (sonde.config.board == BOARD_TBEAM_1_X || sonde.config.board == BOARD_M5_CORE2) {
    for (int i = 0; i < 2; i++) { // try multiple times
      // Note: the PMU code (PMU::getInstance) joins the I2C bus created here by Wire.begin(),
      // so Wire.begin() must stay before PMU::getInstance()
      Wire.begin(21, 22);
      // Make sure the whole thing powers up!?!?!?!?!?
      U8X8 *u8x8 = new U8X8_SSD1306_128X64_NONAME_HW_I2C(0, 22, 21);
      u8x8->initDisplay();
      delay(100);

      scanI2Cdevice();

      if (!pmu) {
        pmu = PMU::getInstance();
        if (pmu) {
          LOG_I(TAG, "PMU found\n");
          pmu->init();
          if (sonde.config.button2_axp ) {
            //axp.enableIRQ(AXP202_VBUS_REMOVED_IRQ | AXP202_VBUS_CONNECT_IRQ | AXP202_BATT_REMOVED_IRQ | AXP202_BATT_CONNECT_IRQ, 1);
            //axp.enableIRQ( AXP202_PEK_LONGPRESS_IRQ | AXP202_PEK_SHORTPRESS_IRQ, 1 );
            //axp.clearIRQ();
            pmu->disableAllIRQ();
            pmu->enableIRQ();
          }
          int ndevices = scanI2Cdevice();
          if (sonde.fingerprint != 17 || ndevices > 0) break; // only retry for fingerprint 17 (startup problems of new t-beam with oled)
          delay(100);
        }
      }
    }
  }
  if (sonde.config.batt_adc >= 0) {
    pinMode(sonde.config.batt_adc, INPUT);
  }
  if (sonde.config.power_pout >= 0) { // for a heltec v2, pull GPIO21 low for display power
    pinMode(sonde.config.power_pout & 127, OUTPUT);
    digitalWrite(sonde.config.power_pout & 127, sonde.config.power_pout & 128 ? 1 : 0);
  }

  if (sonde.config.led_pout >= 0) {
    pinMode(sonde.config.led_pout, OUTPUT);
    flashLed(1000); // testing
  }
}

void startupRadio() {
#if 1
  sx1278.setup(radioSpiLock);

  int i = 0;
  while (++i < 10) {
    // == check the radio chip by setting default frequency =========== //
    radio.ON();
    if (radio.setFrequency(402700000) == 0) {
      LOG_D(TAG, "Setting freq: returned 0\n");
    } else {
      LOG_W(TAG, "Setting freq: ERROR\n");
    }
    float f = radio.getFrequency();
    LOG_D(TAG, "Frequency set to %.0f", f);
    // == check the radio chip by setting default frequency =========== //
    int tol = 1000 + abs(sonde.config.freqofs);
    if( f>402700000-tol && f<402700000+tol ) break;
    delay(500);
  }
#endif

  //radio.setLNAGain(-48);
  radio.setLNAGain(0);

  int gain = radio.getLNAGain();
  LOG_D(TAG, "RX LNA Gain is %d\n", gain);

  // Print a success message
  LOG_I(TAG, "SX1278 configuration finished\n");
}
