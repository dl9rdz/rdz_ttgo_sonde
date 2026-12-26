/* Meisei iMS-100 decoder functions */

#include "IMS100.h"
#include "SX1278FSK.h"
#include "Radio.h"
#include "rsc.h"
#include "Sonde.h"

#define TAG "IMS100"
#include "logger.h"
#include <math.h>

/* ------------------------------------------------------------------------------------------
 * Radio setup: raw symbols (2400/s) are read from the FIFO in unlimited-length packet mode.
 * The hardware sync word (0xAA = alternating symbols) just starts the FIFO; header search,
 * bit alignment and biphase-S decoding are done in software (polarity independent).
 * ------------------------------------------------------------------------------------------ */
decoderSetupCfg ims100SetupCfg = {
	.bitrate = 2400,
	.rx_cfg = 0x10,    // AfcAutoOn: measure the frequency offset when RX starts (sondes are several kHz off nominal)
	.sync_cfg = 0x10,
	.sync_len = 1,
	.sync_data = (const uint8_t *)"\xAA",
	.preamble_cfg = 0x00 | 0x00 | 0x1F,
};

static void resetIms100State();

int IMS100::setup(float frequency, int /*type*/)
{
	resetIms100State();
	LOG_D(TAG, "Setup sx1278 for IMS100 sonde\n");
	if(radio.ON()!=0) {
		LOG_W(TAG, "Setting SX1278 power on FAILED\n");
		return 1;
	}
	if(radio.setFSK()!=0) {
		LOG_W(TAG, "Setting FSK mode FAILED\n");
		return 1;
	}
	LOG_D(TAG, "IMS100: setting RX frequency to %f\n", frequency);
	int res = radio.setFrequency(frequency);

	if(DecoderBase::setup(ims100SetupCfg, sonde.config.ims100.agcbw, sonde.config.ims100.rxbw)!=0) {
		return 1;
	}
	// Packet config 1: fixed len, no manchester, no crc, no address filter
	// Packet config 2: packet mode
	if(radio.setPacketConfig(0x08, 0x40)!=0) {
		LOG_W(TAG, "Setting Packet config FAILED\n");
		return 1;
	}
	sx1278.writeRegister(0x1A, 0x01);   // RegAfcFei: AfcAutoClearOn, so every RX start measures the offset from scratch
	radio.setPayloadLength(0);  // unlimited
	radio.startRX();
	delay(50);
	LOG_D(TAG, "Setting SX1278 config for IMS100 finished\n");
	return res;
}

IMS100::IMS100() {
}

/* ------------------------------------------------------------------------------------------
 * Frame decoder
 * ------------------------------------------------------------------------------------------ */

// 0x049DCE as biphase-S raw symbols, as sent on air (rs1729: header0x049DCE)
static const char HDR_RAW[] = "101010101011010100101011001101001100101011001101";
#define HDR_SYMS      48
#define FRAME_RAWSYMS 1152          // 600 bit frame - 24 bit header = 576 bit = 1152 symbols
#define HDR_TOL       4             // tolerated symbol errors in header
static const uint64_t MASK48 = (1ULL<<48) - 1;
static const uint32_t HDR0_BITS = 0x049DCE;

// BCH(63,51) shortened to (46,34), generator x^12+x^10+x^8+x^5+x^4+x^3+1
static const uint16_t BCH_GEN = (1<<12)|(1<<10)|(1<<8)|(1<<5)|(1<<4)|(1<<3)|1;
static uint16_t bchRem1[46];        // syndrome of a single bit error at position j (bit 0 = first received)
static uint16_t bchErr[4096];       // syndrome -> error positions: (a+1) | (b+1)<<6, 0xFFFF = not correctable
static bool tablesReady = false;
static uint64_t hdrPattern = 0;

static void initTables() {
	if(tablesReady) return;
	hdrPattern = 0;
	for(int i=0; i<HDR_SYMS; i++) hdrPattern = (hdrPattern<<1) | (HDR_RAW[i]=='1' ? 1 : 0);
	uint16_t p = 1, pw[46];
	for(int i=0; i<46; i++) { pw[i] = p; p <<= 1; if(p & 0x1000) p ^= BCH_GEN; }
	for(int j=0; j<46; j++) bchRem1[j] = pw[45-j];
	for(int i=0; i<4096; i++) bchErr[i] = 0xFFFF;
	bchErr[0] = 0;
	for(int a=0; a<46; a++) bchErr[bchRem1[a]] = a+1;
	for(int a=0; a<46; a++)
		for(int b=a+1; b<46; b++) {
			uint16_t sy = bchRem1[a] ^ bchRem1[b];
			if(bchErr[sy] == 0xFFFF) bchErr[sy] = (a+1) | ((b+1)<<6);
		}
	tablesReady = true;
}

// Boundary-aware block decoder.
// In biphase-S every symbol boundary toggles, so a symbol error produces a "violation" at one of the two
// neighbouring boundaries and flips one of the two data bits around it. For each violated boundary we try both
// explanations, run the BCH(46,34) decoder (t=2) plus the two parity bits on every combination and keep the
// explanation that needs the fewest assumed symbol errors (cost = violations + 2 * BCH corrections).
//   blk:  46 data bits (corrected in place on success)
//   viol: viol[i] = symbol boundary between data bit (i-1) and i of this block is violated, i = 0..46
// returns the cost (>=0) or -1 if no unambiguous valid codeword was found
#define AWARE_MAXV 10
#define IMS_OK_COST   7      // max assumed symbol errors for a block to count as decoded
#define IMS_CONF_COST 4      // ... for a block used for calibration / serial / sensor words
static int decodeBlockAware(uint8_t *blk, const uint8_t *viol) {
	uint16_t sb = 0;
	uint64_t word = 0;
	for(int i=0; i<46; i++) { sb = (sb<<1) | blk[i]; if(sb & 0x1000) sb ^= BCH_GEN; word = (word<<1) | blk[i]; }
	int vi[AWARE_MAXV], nv = 0;
	for(int i=0; i<47; i++) if(viol[i]) { if(nv >= AWARE_MAXV) return -1; vi[nv++] = i; }
	int bestCost = 1000, secondCost = 1000;
	uint64_t bestWord = 0;
	for(uint32_t mask=0; mask < (1u<<nv); mask++) {
		uint16_t sy = sb;
		uint64_t w = word;
		for(int k=0; k<nv; k++) {
			int j = (mask>>k & 1) ? vi[k] : vi[k]-1;     // flip bit j (pair right of the boundary, or left of it)
			if(j < 0 || j > 45) continue;
			sy ^= bchRem1[j];
			w ^= 1ULL << (45-j);
		}
		uint16_t e = bchErr[sy];
		if(e == 0xFFFF) continue;
		int ncorr = 0;
		if(e & 0x3F)  { w ^= 1ULL << (45-((e&0x3F)-1));  ncorr++; }
		if(e >> 6)    { w ^= 1ULL << (45-((e>>6)-1));    ncorr++; }
		// parity bits: bit 16 = 1 if the number of ones in bits 0..15 is even, bit 33 likewise for bits 17..32
		uint32_t hi  = (w >> 30) & 0xFFFF;                // bits 0..15
		uint32_t pb1 = (w >> 29) & 1;                     // bit 16
		uint32_t lo  = (w >> 13) & 0xFFFF;                // bits 17..32
		uint32_t pb2 = (w >> 12) & 1;                     // bit 33
		if(pb1 != (uint32_t)!(__builtin_popcount(hi)&1) || pb2 != (uint32_t)!(__builtin_popcount(lo)&1)) continue;
		int cost = nv + 2*ncorr;
		if(cost < bestCost) {
			if(w != bestWord) secondCost = bestCost;
			bestCost = cost; bestWord = w;
		} else if(w != bestWord && cost < secondCost) {
			secondCost = cost;
		}
	}
	if(bestCost >= 1000 || secondCost <= bestCost) return -1;       // none, or ambiguous
	for(int i=0; i<46; i++) blk[i] = (bestWord >> (45-i)) & 1;
	return bestCost;
}

static uint32_t bitsVal(const uint8_t *b, int n) {
	uint32_t v = 0;
	for(int i=0; i<n; i++) v = (v<<1) | b[i];
	return v;
}

// state of the symbol stream
static uint64_t shiftreg = 0;
static bool collecting = false;
static uint16_t nsym = 0;
static uint8_t rawsyms[FRAME_RAWSYMS/8];
static int haveNewFrame = 0;
static uint32_t framesDone = 0;     // number of frames (even or odd) decoded since boot
static int headerDetected = 0;

// state collected over several frames
static struct st_ims100state {
	bool snok;
	uint32_t sn;
	uint32_t snPending;
	uint32_t lastCounter;
	bool haveCounter;
	// PTU calibration (same scheme as radiosonde_auto_rx): config floats indexed by counter%64
	float cfg[64];
	uint64_t cfgValid;
	uint16_t fref;
	float vV;               // vertical speed in m/s, from odd frames
	bool vVvalid;
} ims100state;

static void resetIms100State() { memset(&ims100state, 0, sizeof(ims100state)); }

// days since 1970-01-01 for a civil date
static int32_t daysFromCivil(int y, int m, int d) {
	y -= m <= 2;
	int era = (y >= 0 ? y : y-399) / 400;
	unsigned yoe = (unsigned)(y - era*400);
	unsigned doy = (153*(m + (m > 2 ? -3 : 9)) + 2)/5 + d-1;
	unsigned doe = yoe*365 + yoe/4 - yoe/100 + doy;
	return era*146097 + (int)doe - 719468;
}


// iMS-100 config temperature table sanity check (as in auto_rx): R must increase, T must decrease
static bool ims100TempCfgSane() {
	float Rold = 0, Told = INFINITY;
	for(int i=0; i<12; i++) {
		if(ims100state.cfg[33+i] <= Rold) return false;
		Rold = ims100state.cfg[33+i];
	}
	for(int i=0; i<12; i++) {
		if(ims100state.cfg[17+i] >= Told) return false;
		Told = ims100state.cfg[17+i];
	}
	return true;
}

// raw sensor words -> temperature (deg C) / relative humidity (%), NAN if unknown. Same formulas as auto_rx.
static float ims100Temperature(uint16_t traw) {
	const float *cfg = ims100state.cfg;
	if(!ims100state.fref) return NAN;
	if((ims100state.cfgValid & 0x01E01FFE1FFE0000ULL) != 0x01E01FFE1FFE0000ULL) return NAN;
	if(!ims100TempCfgSane()) return NAN;
	float f = ((float)traw / (float)ims100state.fref) * 4.0f;
	if(!(f > 1.0f)) return NAN;
	f = 1.0f / (f - 1.0f);
	float R = cfg[53] + cfg[54]*f + cfg[55]*f*f - cfg[56];
	if(R <= cfg[33]) return cfg[17];
	if(R >= cfg[44]) return cfg[28];
	for(int j=0; j<11; j++) {
		if(R < cfg[34+j]) {
			float g = (logf(R) - logf(cfg[33+j])) / (logf(cfg[34+j]) - logf(cfg[33+j]));
			return cfg[17+j] - g*(cfg[17+j] - cfg[18+j]);
		}
	}
	return NAN;
}

static float ims100Humidity(uint16_t uraw) {
	const float *cfg = ims100state.cfg;
	if(!ims100state.fref) return NAN;
	if((ims100state.cfgValid & 0x001E000000000000ULL) != 0x001E000000000000ULL) return NAN;
	float f = ((float)uraw / (float)ims100state.fref) * 4.0f;
	float rh = cfg[49] + cfg[50]*f + cfg[51]*f*f + cfg[52]*f*f*f;
	if(isnan(rh)) return NAN;
	if(rh < 0.0f) rh = 0.0f;
	if(rh > 100.0f) rh = 100.0f;
	return rh;
}

// ret: 1 = frame ok, position and time updated; 2 = frame with errors; 0 = valid frame without position (odd counter)
int IMS100::decodeFrameIMS100(const uint8_t *raw)
{
	uint8_t bits[600];
	for(int i=0; i<24; i++) bits[i] = (HDR0_BITS >> (23-i)) & 1;
	// biphase-S: bit is 1 if both symbols of a pair are equal
	for(int j=0; j<576; j++) {
		int a = (raw[(2*j)>>3]   >> (7-((2*j)&7)))   & 1;
		int b = (raw[(2*j+1)>>3] >> (7-((2*j+1)&7))) & 1;
		bits[24+j] = (a==b);
	}
	uint8_t *sub[2] = { bits, bits+300 };
	// violated symbol boundaries: in biphase-S the second symbol of a pair must differ from the first of the next
	uint8_t violG[576];
	for(int j=0; j<576; j++) {
		int bb = (raw[(2*j+1)>>3] >> (7-((2*j+1)&7))) & 1;
		int an = (j < 575) ? (raw[(2*j+2)>>3] >> (7-((2*j+2)&7))) & 1 : !bb;
		violG[j] = (bb == an);
	}
	bool blockOk[2][6];      // block decoded (cost <= IMS_OK_COST): enough for fields protected by a checksum
	bool blockConf[2][6];    // block decoded with high confidence (cost <= IMS_CONF_COST): used for config / serial / sensors
	int nok = 0, nconf = 0;
	for(int sf=0; sf<2; sf++) {
		for(int k=0; k<6; k++) {
			uint8_t *blk = sub[sf] + 24 + 46*k;
			int s0 = sf*300 + 46*k;                       // index of this block's first bit pair
			uint8_t v[47];
			for(int i=0; i<47; i++) { int g = s0-1+i; v[i] = (g >= 0 && g < 576) ? violG[g] : 0; }
			int cost = decodeBlockAware(blk, v);
			blockOk[sf][k]   = cost >= 0 && cost <= IMS_OK_COST;
			blockConf[sf][k] = cost >= 0 && cost <= IMS_CONF_COST;
			if(blockOk[sf][k]) nok++;
			if(blockConf[sf][k]) nconf++;
		}
	}
	uint16_t w[2][12];
	for(int sf=0; sf<2; sf++)
		for(int j=0; j<12; j++)
			w[sf][j] = bitsVal(sub[sf] + 24 + 46*(j/2) + 17*(j%2), 16);

	LOG_D(TAG, "blocks ok: %d/12 (confident %d) counter %u\n", nok, nconf, w[0][0]);
	// the counter and the variant marker (0x30C1/0x31C1; RS-11G would be < 0xC0) live in blocks 0 and 3
	if(!blockOk[0][0]) return 2;
	uint16_t counter = w[0][0];
	if(!blockOk[0][3]) return 2;
	if((w[0][7] & 0xFF) < 0xC0) {
		LOG_D(TAG, "Not an iMS-100 frame layout (RS-11G?), ignored\n");
		return 2;
	}
	SondeData *si = &(sonde.si()->d);

	// config word (every frame): index = counter%64. [0,16,32,48]=serial number, [15]=sonde frequency
	// the serial number is accepted when two confident readings agree
	if(blockConf[0][0] && blockConf[0][1] && (counter%16) == 0) {
		uint32_t raw32 = ((uint32_t)w[0][3]<<16) | w[0][2];
		float sn; memcpy(&sn, &raw32, 4);
		if(sn > 0 && sn < 1e9) {
			uint32_t v = (uint32_t)(sn + 0.5f);
			if(v == ims100state.snPending) {
				ims100state.sn = v;
				ims100state.snok = true;
				LOG_D(TAG, "serial number %u\n", ims100state.sn);
			}
			ims100state.snPending = v;
		}
	}
	if(ims100state.snok) {
		snprintf(si->id, 10, "I%u", ims100state.sn);
		snprintf(si->ser, 12, "%u", ims100state.sn);
		si->validID = true;
	}
	si->frame = counter;

	// config float (blocks 0/1 of subframe 0, every frame) -> calibration table, and the PTU reference frequency
	if(blockConf[0][0] && blockConf[0][1]) {
		uint32_t rawcfg = ((uint32_t)w[0][3]<<16) | w[0][2];
		float fc; memcpy(&fc, &rawcfg, 4);
		ims100state.cfg[counter%64] = fc;
		ims100state.cfgValid |= 1ULL << (counter%64);
		if((counter%4) == 0) ims100state.fref = w[0][1];
	}
	if((counter%4) == 3 && blockConf[0][3]) ims100state.fref = w[0][6];      // block 3

	if(counter & 1) {
		// odd frames: vertical speed (knots*19.44) in the first block of subframe 1
		if(blockConf[1][0]) {
			ims100state.vVvalid = (w[1][1] != 0);
			ims100state.vV = w[1][1] / 19.4384f;
		}
		return 0;     // odd frames: status/config only
	}

	// ---- even frames: time + GPS ----
	bool gpsBlocks = true;
	for(int k=0; k<6; k++) gpsBlocks &= blockOk[1][k];
	if(!gpsBlocks || !blockOk[0][5]) return 2;
	// checksum over w16[10..11] of subframe 0 and w16[0..10] of subframe 1 == w16[11] of subframe 1
	uint32_t sum = w[0][10] + w[0][11];
	for(int j=0; j<11; j++) sum += w[1][j];
	if((sum & 0xFFFF) != w[1][11]) {
		LOG_D(TAG, "GPS checksum error\n");
		return 2;
	}
	uint32_t ms = (bitsVal(sub[0]+24+5*46, 8)<<8) | bitsVal(sub[0]+24+5*46+8, 8);
	uint8_t hh = bitsVal(sub[0]+24+5*46+17, 8);
	uint8_t mm = bitsVal(sub[0]+24+5*46+25, 8);
	if(hh >= 24 || mm >= 60 || ms >= 60000) return 2;

	uint32_t d = w[1][0];
	int day = d/1000, month = (d/10)%100;
	// Only the last digit of the year is transmitted. Pick the year with that digit closest to the
	// current year if the system clock is valid (NTP/GPS), otherwise assume 2020..2029.
	int year = 2020 + (d%10);
	{
		time_t nowt = time(NULL);
		if(nowt > 1700000000) {
			struct tm tmnow;
			gmtime_r(&nowt, &tmnow);
			int cy = tmnow.tm_year + 1900;
			int base = cy - cy%10 + (int)(d%10);          // year with the right last digit in this decade
			int best = base;
			if(abs(base - 10 - cy) < abs(best - cy)) best = base - 10;
			if(abs(base + 10 - cy) < abs(best - cy)) best = base + 10;
			year = best;
		}
	}
	if(day < 1 || day > 31 || month < 1 || month > 12) return 2;

	int32_t lat = (int32_t)(((uint32_t)w[1][1]<<16) | w[1][2]);
	int32_t lon = (int32_t)(((uint32_t)w[1][3]<<16) | w[1][4]);
	uint32_t alt = ((uint32_t)w[1][5]<<8) | (w[1][6]>>8);
	// DD.mmmmmm-style packed value: degrees = v/1e6 (truncated), the remainder is minutes/100
	int latdeg = lat/1000000, londeg = lon/1000000;
	double latv = latdeg + (lat/1e6 - latdeg)*100.0/60.0;
	double lonv = londeg + (lon/1e6 - londeg)*100.0/60.0;
	si->lat = (float)latv;
	si->lon = (float)lonv;
	si->alt = alt/100.0f;
	si->dir = w[1][9]/100.0f;
	si->hs  = w[1][10]/194.384f;       // knots*100 -> m/s
	si->sats = 0;
	if(ims100state.vVvalid) { si->vs = ims100state.vV; si->validPos = 0x3F; }
	else { si->vs = 0; si->validPos = 0x37; }   // lat, lon, alt, hs, dir (+vs when known); no sat count in this protocol

	// temperature / humidity (raw words of subframe 0, blocks 2 and 3)
	si->temperature = blockConf[0][2] ? ims100Temperature(w[0][5]) : NAN;
	si->relativeHumidity = blockConf[0][3] ? ims100Humidity(w[0][6]) : NAN;

	si->time = (uint32_t)(daysFromCivil(year, month, day)*86400L + hh*3600L + mm*60L + (ms/1000));
	si->msec = ms%1000;
	si->vframe = si->time - 315964800;
	si->validTime = true;
	LOG_D(TAG, "Pos: %f %f alt %f dir %f hs %f  %04d-%02d-%02d %02d:%02d:%06.3f\n", si->lat, si->lon, si->alt, si->dir, si->hs,
	      year, month, day, hh, mm, ms/1000.0);
	return 1;
}

// Feed 8 raw symbols (MSB first) into the header search / frame collector
void IMS100::processIMS100data(uint8_t dt)
{
	initTables();
	for(int i=0; i<8; i++) {
		uint8_t s = (dt&0x80) ? 1 : 0;
		dt <<= 1;
		shiftreg = ((shiftreg<<1) | s) & MASK48;
		if(collecting) {
			if(s) rawsyms[nsym>>3] |= 0x80 >> (nsym&7);
			if(++nsym >= FRAME_RAWSYMS) {
				collecting = false;
				haveNewFrame = decodeFrameIMS100(rawsyms);
				framesDone++;
			}
			continue;
		}
		// biphase-S does not depend on polarity: accept header and inverted header
		int e1 = __builtin_popcountll(shiftreg ^ hdrPattern);
		int e2 = __builtin_popcountll(shiftreg ^ (~hdrPattern & MASK48));
		if(e1 <= HDR_TOL || e2 <= HDR_TOL) {
			collecting = true;
			nsym = 0;
			memset(rawsyms, 0, sizeof(rawsyms));
			headerDetected = 1;
			int rssi = radio.getRSSI();
			int afc = radio.getAFC();
			LOG_D(TAG, "SYNC: RSSI=%d AFC=%d\n", rssi, afc);
			sonde.si()->rssi = rssi;
			sonde.si()->afc = afc;
		}
	}
}

#define IMS100_RX_WINDOW 2200      // ms; a frame is sent every 0.5 s, position every 1 s
int IMS100::receive() {
	uint8_t retval = RX_TIMEOUT;
	static uint32_t lastReturned = 0xFFFFFFFF;

	collecting = false; shiftreg = 0; haveNewFrame = 0; headerDetected = 0;
	unsigned long t0 = millis();
	LOG_D(TAG, "IMS100::receive() start at %ld\n", t0);
	// After a good even frame (time + position) we keep listening until the following odd frame
	// (calibration words, serial number, vertical speed) has been decoded too, and only then return.
	// Otherwise the odd frame starts while the main loop is busy and is lost.
	bool pendingOk = false;
	uint32_t evenFrame = 0, framesAtEven = 0;
	unsigned long tEven = 0;
	while( millis() - t0 < IMS100_RX_WINDOW ) {
		uint8_t status = radio.fifoStatus();
		if ( status & FIFO_OVERRUN ) {
			LOG_W(TAG, "FIFO overflow\n");
			radio.clearIRQFlags();
		}
		if(!(status & FIFO_EMPTY)) {
			byte data = radio.readFifoByte();
			processIMS100data(data);
		} else {
			if(headerDetected) {
				if(retval == RX_TIMEOUT) retval = RX_ERROR;   // header seen => something is there
				headerDetected = 0;
			}
			if(haveNewFrame) {
				int r = haveNewFrame;
				haveNewFrame = 0;
				if(r == 1 && !pendingOk) {
					if(sonde.si()->d.frame == lastReturned) continue;   // same frame again
					lastReturned = sonde.si()->d.frame;
					pendingOk = true;
					evenFrame = lastReturned;
					framesAtEven = framesDone;
					tEven = millis();
					continue;
				}
				if(r == 2) retval = RX_ERROR;
			}
			if(pendingOk && (framesDone != framesAtEven || millis() - tEven > 650)) {
				sonde.si()->d.frame = evenFrame;     // the odd frame overwrote the counter
				LOG_D(TAG, "Good frame %u\n", evenFrame);
				return RX_OK;
			}
			delay(2);
		}
	}
	if(pendingOk) {
		sonde.si()->d.frame = evenFrame;
		return RX_OK;
	}
	LOG_D(TAG, "IMS100::receive() timed out (result %d)\n", retval);
	return retval;
}

int IMS100::waitRXcomplete() {
	return 0;
}

IMS100 ims100 = IMS100();
