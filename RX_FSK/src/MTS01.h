/*
 * MTS01.h
 * Functions for decoding Meteosis MTS01 radiosonde
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */

#ifndef MTS01_h
#define MTS01_h

#include <stdlib.h>
#include <stdint.h>
#include <Arduino.h>
#ifndef inttypes_h
        #include <inttypes.h>
#endif
#include "DecoderBase.h"

/* Internal key for ser-keyed storage (SD log name, history): "MTS01-<ser>".
 * MTS01 serials are plain numbers like DFM serials, so the prefix keeps them unique. */
#define MTS01_KEY_PREFIX "MTS01-"
#define MTS01_KEY_PREFIX_LEN 6

/* APRS id as used by auto_rx: "MTS" + last 6 hex digits of the numeric serial (9 chars). */
void mts01FormatId(const char *ser, char *id /* >= 10 bytes */);

/* Main class */
class MTS01 : public DecoderBase
{
private:
	void printRaw(const uint8_t *data, int len);
	int decodeframe(uint8_t *data);
public:
	MTS01();
	int setup(float frequency, int type = 0);
	int receive();
	int waitRXcomplete();
};

extern MTS01 mts01;

#endif
