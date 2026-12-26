/*
 * IMS100.h
 * Functions for decoding Meisei iMS-100 radiosondes with SX127x chips
 *
 * Signal: 2-FSK (+-3.6 kHz), 2400 raw symbols/s biphase-S (=1200 bit/s).
 * Frame (600 bit, 0.5 s) = 2 subframes of 300 bit (24 bit header 0x049DCE / 0xFB6230 + 6 BCH(46,34) blocks).
 * Frame/field layout after rs1729/RS "meisei/meisei_ims.c" (zilog80, GPL-3.0).
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */

#ifndef IMS100_h
#define IMS100_h

#include <stdlib.h>
#include <stdint.h>
#include <Arduino.h>
#ifndef inttypes_h
        #include <inttypes.h>
#endif
#include "DecoderBase.h"

/* Main class */
class IMS100 : public DecoderBase
{
private:
	void processIMS100data(uint8_t data);
	int decodeFrameIMS100(const uint8_t *raw);
public:
	IMS100();
	int setup(float frequency, int type = 0);
	int receive();
	int waitRXcomplete();
};

extern IMS100 ims100;

#endif
