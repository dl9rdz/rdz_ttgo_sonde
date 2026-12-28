#include "../features.h"
#if FEATURE_RS92

#define TAG "geteph"
#include "logger.h"

#include "time.h"
#include "geteph.h"
#include <LittleFS.h>
#include <WiFi.h>
#include <miniz.h>
#include <inttypes.h>
#include <WiFi.h>
#include "esp_heap_caps.h"
#include "Display.h"
#include "Sonde.h"

extern WiFiClient client;

//static const char *ftpserver = "www.ngs.noaa.gov";
char outbuf[128];
uint8_t ephstate = EPH_NOTUSED;
//enum EPHSTATE { EPH_NOTUSED, EPH_PENDING, EPH_TIMEERR, EPH_ERROR, EPH_EPHERROR, EPH_GOOD };
const char *ephtxt[] = { "Disabled (no RS92 in QRG list or Wi-Fi mode not 3)", "Pending", "Time error", "Fetch error", "Read error", "Good" };

char eph_nowstr[12];

uint8_t getreply() {
	String s = client.readStringUntil('\n');
	Serial.println(s);
	const char *str = s.c_str();
	if(strlen(str)<4) return 255; // something unusual...
	if(str[3]=='-') { // multi-line resonse...
		String s2;
		const char *str2;
		do {
			s2 = client.readStringUntil('\n');
			Serial.println(s2);
			str2 = s2.c_str();
			if(strlen(str2)<4) return 255; // something is wrong
		} while( str[0]!=str2[0] || str[1]!=str2[1] || str[2]!=str2[2] || str2[3]!=' ' );
	}
	return str[0];
}

static void eph_heap(const char *where) {
	Serial.printf("eph %s: free=%u largest=%u min=%u\n", where,
		(unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
		(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
		(unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT));
}

void writeFully(File &file, uint8_t *buf, size_t len)
{
	size_t olen;

	while(len) {
		olen = file.write(buf, len);
		Serial.printf("written: %d of %d\n", olen, len);
		len -= olen;
		buf += olen;
	}
}

/** Expand $Y $D $y in path_tmpl into out. $Y=4-digit year, $D=3-digit day, $y=2-digit year. */
static void eph_fmt_path(char *out, size_t outsz, const char *path_tmpl, int year, int day, int yy)
{
	char y4[8], d3[8], y2[8];
	snprintf(y4, sizeof(y4), "%04d", year);
	snprintf(d3, sizeof(d3), "%03d", day);
	snprintf(y2, sizeof(y2), "%02d", yy);
	size_t n = 0;
	if (outsz == 0) return;
	outsz--;
	for (const char *p = path_tmpl; *p && n < outsz; p++) {
		if ((*p == '$' ) && p[1]) {
			char c = p[1];
			const char *sub = NULL;
			if (c == 'Y') sub = y4;
			else if (c == 'D') sub = d3;
			else if (c == 'y') sub = y2;
			if (sub) {
				p++;
				while (*sub && n < outsz) out[n++] = *sub++;
				continue;
			}
		}
		out[n++] = *p;
	}
	out[n] = '\0';
}

void geteph() {
	eph_heap("entry");
	// Set current time via network...	
	ephstate = EPH_PENDING;
	struct tm tinfo;
	configTime(0, 0, "pool.ntp.org");
	bool ok = getLocalTime(&tinfo, 5000);  // wait max 5 seconds to get current time via ntp
	if(!ok) {
		ephstate = EPH_TIMEERR;
		LOG_W(TAG, "Failed to get current date/time");
		return;
	}

	// Check time of last update
	int year = tinfo.tm_year + 1900;
	int day = tinfo.tm_yday + 1;
	LOG_D(TAG, "year %d, day %d", year, day);
	snprintf(eph_nowstr, 12, "%04d%03d%02d", year, day, tinfo.tm_hour);
	File status = LittleFS.open("/brdc.time", "r");
	if(status) {
		String ts = status.readStringUntil('\n');
		const char *tsstr = ts.c_str();
		if(tsstr && strlen(tsstr)>=9) {
			if(strcmp(eph_nowstr, ts.c_str())<=0) {
				LOG_I(TAG, "local brdc is up to date");
				ephstate = EPH_GOOD;
				return;
			}
		}
		LOG_I(TAG, "now: %s, existing: %s => updating", eph_nowstr, tsstr);
	}
	status.close();
	File fh = LittleFS.open("/brdc.gz","w");
	if(!fh) {	
		LOG_E(TAG, "cannot open file /brdc.gz for writing");
		return;
	}
        char host[100];
        char buf[200];
        char *ptr = strchr(sonde.config.ephftp, '/');
	if(!ptr) { LOG_E(TAG, "Invalid FTP host config"); return; }
        int hlen = ptr - sonde.config.ephftp;
        strncpy(host, sonde.config.ephftp, hlen);
        host[hlen] = 0;
        eph_fmt_path(buf, sizeof(buf), ptr+1, year, day, year-2000);
	uint8_t dispw, disph, dispxs, dispys;
  	disp.rdis->getDispSize(&disph, &dispw, &dispxs, &dispys);
	disp.rdis->clear();
	disp.rdis->setFont(FONT_SMALL);
	disp.rdis->drawString(0, 0, host);
	LOG_I(TAG, "running geteph");
	disp.rdis->drawString(0, 1*dispys, buf+9);

	if(!client.connect(host, 21)) {
		LOG_W(TAG, "FTP connection to %s failed", host);
		return;
	}
	if(getreply()>='4') { LOG_W(TAG, "FTP connect failed"); client.stop(); return; }
	client.print("USER anonymous\r\n");
	if(getreply()>='4') { LOG_W(TAG, "FTP USER failed"); client.stop(); return; }
	client.print("PASS anonymous\r\n");
	if(getreply()>='4') { LOG_W(TAG, "FTP PASS failed"); client.stop(); return; }
	client.print("TYPE I\r\n");
	if(getreply()>='4') { LOG_W(TAG, "FTP TYPE I failed"); client.stop(); return; }
	client.print("PASV\r\n");
	int len = 0;
	{
	String s = client.readStringUntil('\n');
	Serial.println(s);
	if(s.c_str()[0]>='4') { LOG_W(TAG, "FTP PASV failed"); client.stop(); return; }
	int array_pasv[6];
	char *tStr = strtok((char *)s.c_str(), "(,");
	for(int i=0; i<6; i++) {
		tStr = strtok(NULL, "(,");
		if(tStr==NULL) {
			LOG_W(TAG, "strange response to PASV");
			client.stop();
			return;
		}
		array_pasv[i] = atoi(tStr);  
		Serial.println(array_pasv[i]);
	}
	uint16_t port = (array_pasv[4]<<8) | (array_pasv[5]&0xff);
	WiFiClient dclient;
	LOG_I(TAG, "connecting to %s:%d", host, port);
	dclient.connect(host, port);
	if(!dclient) {
		LOG_W(TAG, "FTP data connection failed");
		client.stop();
		return;
	}
	client.print("RETR ");
	LOG_I(TAG, "fetching %s with FTP...", buf);
	client.println(buf);
	s = client.readStringUntil('\n');
	Serial.println(s);
	if(s.c_str()[0]>='4') {
	   LOG_W(TAG, "FTP RETR failed, retrying with previous day");
           // retry with the previous day
           eph_fmt_path(buf, sizeof(buf), ptr+1, year, day-1, year-2000);
	   client.print("RETR ");
	   client.println(buf);
	   s = client.readStringUntil('\n');
	   Serial.println(s);
	   if(s.c_str()[0]>='4') {
             LOG_W(TAG, "FTP RETR failed (2)");
             client.stop();
             return;
           }
        }
	while(dclient.connected()) {
		while(dclient.available()) {
			int c = dclient.read();
			if(c==-1) {
				LOG_W(TAG, "dclient.read() returned -1 inspite of available() being true?!");
			} else {
				fh.write(c);
				len++;
			}
		}
	}
	dclient.stop();
	LOG_I(TAG, "fetched %d bytes", len);
	}
	client.stop();
	fh.close();
	snprintf(buf, 16, "Fetched %d B    ",len);
	buf[16]=0;
	disp.rdis->drawString(0,2*dispys,buf);

	disp.rdis->drawString(0,4*dispys,"Decompressing...");
	// decompression
	tinfl_decompressor *decomp = (tinfl_decompressor *)malloc(sizeof(tinfl_decompressor));
	if(!decomp) {
		LOG_E(TAG, "eph: no memory for decompressor");
		ephstate = EPH_ERROR;
		return;
	}
	tinfl_init(decomp);
	File file = LittleFS.open("/brdc.gz","r");
	if(!file) {	
		LOG_E(TAG, "cannot open file /brdc.gz for reading");
		free(decomp);
		ephstate = EPH_ERROR;
		return;
	}
	File ofile = LittleFS.open("/brdc", "w");
	if(!ofile) {
		LOG_E(TAG, "cannot open file /brdc for writing");
		free(decomp);
		file.close();
		ephstate = EPH_ERROR;
		return;
	}
	file.readBytes(buf, 10);  // skip gzip header
	char flags = buf[3];
	if(flags&0x07) {
		LOG_W(TAG, "Unsupported flags in gzip header, may or may not cause a problem");
	}
	if(flags&0x08) { // skip file name extra header
		do {
			int res=file.readBytes(buf, 1);
			if(res!=1) return;
		} while(*buf);
	}
	if(flags&0x10) { // skip file name extra header
		do {
			int res=file.readBytes(buf, 1);
			if(res!=1) return;
		} while(*buf);
	}
	int opos = 0;
	int total = 0;
	LOG_I(TAG, "Decompressing ephemeris data...");
	eph_heap("before malloc");
	char *obuf =(char *)malloc(32768);
	char *ibuf =(char *)malloc(8192);
	if(!obuf || !ibuf) {
		LOG_E(TAG, "eph: no memory for decompress buffers");
		free(obuf);
		free(ibuf);
		free(decomp);
		file.close();
		ofile.close();
		ephstate = EPH_ERROR;
		return;
	}
	while(file.available()) {
		size_t len = file.readBytes(ibuf, 8192);
		size_t inofs = 0;
		size_t inlen = len;
		while(inofs<len) {
			size_t outlen=32768-opos;
			int res = tinfl_decompress(decomp, (const mz_uint8 *)ibuf+inofs, &inlen, (uint8_t *)obuf, (mz_uint8 *)obuf+opos, &outlen, TINFL_FLAG_HAS_MORE_INPUT);
			if(res<0) break;
			if(outlen==0) break;
			Serial.printf("... (res=%d) decompressed %d into %d bytes\n", res, inlen, outlen);
			inofs += inlen;
			inlen = len - inofs;
			//size_t retv = ofile.write((uint8_t *)(obuf+opos), outlen);
			//Serial.printf("write %d bytes\n", retv);
			writeFully(ofile, (uint8_t *)(obuf+opos), outlen);
			//Serial.write((uint8_t *)(obuf+opos), outlen);
			total += outlen;
			opos += outlen;
			if(res==0) break; // done indication
			if(opos>=32768) {
				Serial.printf("... decompressed %d bytes\n", total);
				opos=0;
			}
		}
	}
	// maybe todo: check crc?!?
	LOG_I(TAG, "done extracting content (total length: %d)", total);
	status = LittleFS.open("/brdc.time","w");
	status.println(eph_nowstr);
	status.close();
        snprintf(buf, 16, "Done: %d B    ",total);
        buf[16]=0;
        disp.rdis->drawString(0,5*dispys,buf);
	ephstate = EPH_GOOD;
	delay(1000);

	free(obuf);
	free(ibuf);
	free(decomp);
	file.close();
	ofile.close();
}
#endif
