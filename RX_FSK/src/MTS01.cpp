/* MTS01 decoder functions
 *
 * Meteosis MTS01 (Turkey): 1200 Bd NRZ 2-FSK, ±600 Hz, one burst every 2 s.
 * On air: ~8 bytes 0xAA preamble | B4 2B | 0x80 | 128 bytes ASCII CSV | CRC16 (LE)
 * Format description: notes/mts01-format.md, design: notes/mts01-design.md.
 * Field interpretation follows auto_rx demod/mod/mts01mod.c.
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */

#include "MTS01.h"
#include "Radio.h"
#include "Sonde.h"

#define TAG "MTS01"
#include "logger.h"

#include <math.h>
#include <string.h>

#define MTS01_DATLEN 128
#define MTS01_CRCPOS (1 + MTS01_DATLEN)        /* CRC offset in payload, after 0x80 header byte + text */
#define MTS01_PAYLOAD (MTS01_CRCPOS + 2 + 1)   /* + CRC + 1 extra byte, holds the CRC tail after a +1 bit slip */
#define MTS01_HDRBYTE 0x80
#define MTS01_MAXFIELDS 20

/* receivePacketTimeout() guards at 520 bytes; keep the buffer larger than that. */
static uint8_t data[528];

/* Hardware sync on "AA B4 2B" (last preamble byte + sync word). The following 0x80
 * is probably a length/header byte, so it is received as payload, not used as sync. */
decoderSetupCfg mts01SetupCfg = {
	.bitrate = 1200,
	.rx_cfg = 0x1E,       // Enable auto-AFC, auto-AGC, RX Trigger by preamble
	.sync_cfg = 0x52,     // autostart_RX 01, preamble polarity 0xAA, SYNC detect on, syncsize=2 (==3 bytes)
	.sync_len = 3,
	.sync_data = (const uint8_t *)"\xAA\xB4\x2B",
	.preamble_cfg = 0xA8,  // preamble detector on, 2 bytes, tolerance 8 chips (0xC4 = 3 bytes/tol 4 tested worse with noise)
};

MTS01::MTS01() {
}

int MTS01::setup(float frequency, int /*type*/)
{
	if(radio.ON()!=0) {
		LOG_W(TAG, "Setting SX1278 power on FAILED");
		return 1;
	}
	if(DecoderBase::setup(mts01SetupCfg, sonde.config.mts01.agcbw, sonde.config.mts01.rxbw)!=0 ) {
		return 1;
	}
	// Packet config 1: fixed len, no manchester, no crc, no address filter
	// Packet config 2: packet mode, no home ctrl, no beacon, msb(packetlen)=0
	if(radio.setPacketConfig(0x08, 0x40)!=0) {
		LOG_W(TAG, "Setting Packet config FAILED");
		return 1;
	}
	int retval = radio.setFrequency(frequency);
	radio.clearIRQFlags();
	return retval;
}

/* CRC-16 poly 0x8005, init 0xFFFF, MSB first, result bit-reversed (auto_rx crc16_re) */
static uint16_t crc16mts01(const uint8_t *buf, int len) {
	uint16_t rem = 0xFFFF;
	for(int i=0; i<len; i++) {
		rem ^= (uint16_t)buf[i] << 8;
		for(int j=0; j<8; j++) {
			rem = (rem & 0x8000) ? (uint16_t)((rem<<1) ^ 0x8005) : (uint16_t)(rem<<1);
		}
	}
	uint16_t re = 0;
	for(int j=0; j<16; j++) {
		if(rem & (1<<(15-j))) re |= (1<<j);
	}
	return re;
}

void mts01FormatId(const char *ser, char *id) {
	uint32_t n = strtoul(ser, NULL, 10);
	snprintf(id, 10, "MTS%06lX", (unsigned long)(n & 0xFFFFFF));
}

void MTS01::printRaw(const uint8_t *buf, int len)
{
	// header byte + text (printable part only); full hex only on CRC error
	char txt[MTS01_DATLEN+1];
	int i;
	for(i=0; i<MTS01_DATLEN && buf[1+i]; i++) {
		uint8_t c = buf[1+i];
		txt[i] = (c>=0x20 && c<0x7F) ? (char)c : '.';
	}
	txt[i] = 0;
	LOG_D(TAG, "[%02X] %s\n", buf[0], txt);
	(void)len;
}

/* days since 1970-01-01 for a proleptic Gregorian date (Howard Hinnant's algorithm) */
static int32_t daysFromCivil(int y, unsigned m, unsigned d) {
	y -= m <= 2;
	const int32_t era = (y >= 0 ? y : y-399) / 400;
	const unsigned yoe = (unsigned)(y - era * 400);
	const unsigned doy = (153*(m + (m > 2 ? -3 : 9)) + 2)/5 + d-1;
	const unsigned doe = yoe * 365 + yoe/4 - yoe/100 + doy;
	return era * 146097 + (int32_t)doe - 719468;
}

/* "YYMMDDhhmmss" -> unix time, 0 if malformed */
static uint32_t parseDateTime(const char *s) {
	int v[6];
	for(int i=0; i<12; i++) { if(s[i]<'0' || s[i]>'9') return 0; }
	if(s[12]!=0) return 0;
	for(int i=0; i<6; i++) { v[i] = (s[2*i]-'0')*10 + (s[2*i+1]-'0'); }
	if(v[1]<1 || v[1]>12 || v[2]<1 || v[2]>31 || v[3]>23 || v[4]>59 || v[5]>60) return 0;
	int32_t days = daysFromCivil(2000+v[0], v[1], v[2]);
	return (uint32_t)days*86400UL + v[3]*3600UL + v[4]*60UL + v[5];
}

/* strict numeric field parsing: whole field must be consumed */
static bool fieldFloat(const char *f, double *out) {
	if(!f || !*f) return false;
	char *end;
	*out = strtod(f, &end);
	return *end==0;
}
static bool fieldInt(const char *f, long *out) {
	if(!f || !*f) return false;
	char *end;
	*out = strtol(f, &end, 10);
	return *end==0;
}

/* thermistor approximation from auto_rx: 1/T = 1/T0 + 1/B ln(R/R0), B=3000, T0=0°C, R0=15 */
static float thermistorTemp(double r) {
	if(r <= 0) return NAN;
	double t = 1.0/(1.0/273.15 + log(r/15.0)/3000.0) - 273.15;
	return (t > -120 && t < 80) ? (float)t : NAN;
}

/* 16 bits MSB first starting at bit offset 'bitpos' in buf, as CRC (low byte first on air) */
static uint16_t getCrcBits(const uint8_t *buf, int bitpos) {
	uint32_t w = 0;
	for(int i=0; i<16; i++) {
		int b = bitpos + i;
		w = (w<<1) | ((buf[b>>3] >> (7-(b&7))) & 1);
	}
	return (uint16_t)((w >> 8) | ((w & 0xFF) << 8));
}

/* Bit slip repair.
 * The text is followed by a long run of 0x00 padding (~200 bits without transitions), in which the
 * SX1278 bit synchronizer can slip by one bit. The data bytes then are still correct (all-zero
 * padding stays zero) but the CRC is shifted. Variants tried after a CRC mismatch:
 *   +1: one bit inserted, CRC starts one bit later (its last bit is in the extra payload byte)
 *   -1: one bit dropped, CRC starts one bit earlier (its first bit is the LSB of the last data byte,
 *       which really is a padding 0)
 * Returns the slip (+1/-1; for -1 buf[MTS01_CRCPOS-1] is fixed), or 0 if no variant matches. */
static int repairSlip(uint8_t *buf) {
	const int crcbit = MTS01_CRCPOS * 8;
	uint16_t crc;
	// +1: data unchanged
	crc = crc16mts01(buf+1, MTS01_DATLEN);
	if(getCrcBits(buf, crcbit + 1) == crc) return 1;
	// -1: CRC read one bit earlier; data with the last byte's LSB cleared (true padding)
	uint8_t last = buf[MTS01_CRCPOS-1];
	uint16_t rx = getCrcBits(buf, crcbit - 1);
	buf[MTS01_CRCPOS-1] = last & 0xFE;
	crc = crc16mts01(buf+1, MTS01_DATLEN);
	if(rx == crc) return -1;
	buf[MTS01_CRCPOS-1] = last;
	return 0;
}

// returns RX_OK, RX_NOPOS (CRC ok, no valid position) or RX_ERROR
int MTS01::decodeframe(uint8_t *buf) {
	printRaw(buf, MTS01_PAYLOAD);

	uint16_t crcdat = buf[MTS01_CRCPOS] | (buf[MTS01_CRCPOS+1]<<8);
	uint16_t crcval = crc16mts01(buf+1, MTS01_DATLEN);
	if(crcdat != crcval) {
		int slip = repairSlip(buf);
		if(slip == 0) {
			LOG_D(TAG, "CRC ERROR [%04X:%04X] tail %02X | %02X %02X %02X\n", crcdat, crcval,
				buf[MTS01_CRCPOS-1], buf[MTS01_CRCPOS], buf[MTS01_CRCPOS+1], buf[MTS01_CRCPOS+2]);
			return RX_ERROR;
		}
		LOG_I(TAG, "CRC ok after bit slip repair (%s)\n", slip==1 ? "+1" : "-1");
	}
	if(buf[0] != MTS01_HDRBYTE) {
		// only one sonde seen so far, always 0x80 (probably length 128). Log, but accept.
		LOG_W(TAG, "unexpected header byte %02X (CRC ok)\n", buf[0]);
	}

	// split the NUL-terminated CSV text into fields (copy, the radio buffer stays untouched)
	char txt[MTS01_DATLEN+1];
	memcpy(txt, buf+1, MTS01_DATLEN);
	txt[MTS01_DATLEN] = 0;
	const char *f[MTS01_MAXFIELDS];
	int nf = 0;
	f[nf++] = txt;
	for(char *p = txt; *p && nf < MTS01_MAXFIELDS; p++) {
		if(*p == ',') { *p = 0; f[nf++] = p+1; }
	}
	if(nf < 10) {
		LOG_W(TAG, "only %d fields\n", nf);
		return RX_ERROR;
	}

	SondeInfo *si = sonde.si();
	SondeData *sd = &(si->d);

	// 0: serial (digits only)
	int idlen = strlen(f[0]);
	if(idlen < 1 || idlen > 10 || strspn(f[0], "0123456789") != (size_t)idlen) {
		LOG_W(TAG, "bad serial field '%s'\n", f[0]);
		return RX_ERROR;
	}
	if(sd->validID && strcmp(sd->ser, f[0]) != 0) {
		// new sonde on the same frequency
		sonde.clearAllData(si);
	}
	// previous values (same sonde) for the vertical speed estimate
	bool prevOk = sd->validID && VALIDALT(sd->validPos) && !(sd->validPos & 0x80) && sd->validTime;
	float prevAlt = sd->alt;
	uint32_t prevTime = sd->time;

	strncpy(sd->ser, f[0], sizeof(sd->ser)-1);
	sd->ser[sizeof(sd->ser)-1] = 0;
	mts01FormatId(sd->ser, sd->id);
	sd->validID = true;

	// 2: frame counter
	long l;
	if(fieldInt(f[2], &l) && l >= 0) { sd->vframe = sd->frame = (uint32_t)l; }

	// 3: YYMMDDhhmmss (UTC)
	uint32_t t = parseDateTime(f[3]);
	if(t) {
		sd->time = t;
		sd->validTime = true;
	}

	// 4: battery mV
	if(fieldInt(f[4], &l) && l > 0 && l < 20000) { sd->batteryVoltage = l / 1000.0f; }

	// 5..7: lat, lon, alt
	double lat, lon, alt, v;
	uint8_t valid = 0;
	if(fieldFloat(f[5], &lat) && fieldFloat(f[6], &lon) && fabs(lat) <= 90 && fabs(lon) <= 180
	   && !(lat == 0 && lon == 0)) {
		sd->lat = lat;
		sd->lon = lon;
		valid |= 0x03;
		if(fieldFloat(f[7], &alt) && alt > -1000 && alt < 80000) {
			sd->alt = alt;
			valid |= 0x04;
		}
		// 8: heading (deg), 9: horizontal speed (m/s) -- order as in auto_rx, unverified in flight
		if(fieldFloat(f[8], &v) && v >= 0 && v <= 360) { sd->dir = v; valid |= 0x20; }
		if(fieldFloat(f[9], &v) && v >= 0 && v < 300) { sd->hs = v; valid |= 0x10; }
		// vertical speed is not transmitted: derive from consecutive frames (2 s apart)
		if((valid & 0x04) && prevOk && t > prevTime && t - prevTime <= 10) {
			sd->vs = (sd->alt - prevAlt) / (float)(t - prevTime);
			valid |= 0x08;
		}
	}
	// 10: unknown small integer (6..9 in the recording), possibly number of sats.
	// Unverified, so not used (like auto_rx); only logged below for later analysis.
	const char *f10 = nf > 10 ? f[10] : "";
	// 11: thermistor raw value (11 and 12 identical in all frames seen)
	if(nf > 11 && fieldFloat(f[11], &v)) { sd->temperature = thermistorTemp(v); }

	if(valid & 0x03) {
		sd->validPos = valid;
	} else if(sd->validPos & 0x7f) {
		sd->validPos |= 0x80;   // keep last position, mark as old
	}
	LOG_D(TAG, "#%u %s (%s) %.6f %.6f %.0fm hs=%.1f dir=%.0f vs=%.1f f10=%s batt=%.2fV T=%.1f\n",
		(unsigned)sd->frame, sd->ser, sd->id, sd->lat, sd->lon, sd->alt, sd->hs, sd->dir,
		sd->vs, f10, sd->batteryVoltage, sd->temperature);
	return (valid & 0x03) ? RX_OK : RX_NOPOS;
}

int MTS01::receive() {
	radio.setPayloadLength(MTS01_PAYLOAD);
	// one burst every 2 s: wait up to 2.3 s for the next one
	// (Sonde::waitRXcomplete waits up to 3 s for the result)
	int e = radio.receivePacketTimeout(2300, data);
	if(e) { return RX_TIMEOUT; }
	return decodeframe(data);
}

int MTS01::waitRXcomplete() {
	return 0;
}

MTS01 mts01 = MTS01();
