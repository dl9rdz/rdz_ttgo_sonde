#include "../features.h"
#include <sstream>
#include <iomanip>

#define TAG "conn-sondehub"
#include "logger.h"

#if FEATURE_SONDEHUB

#include "conn-sondehub.h"
#include "posinfo.h"
#include "../core.h"
#include "DFM.h"
#include "RS41.h"
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include "ShFreqImport.h"
#include "netmgr.h"

#include <sys/socket.h>
#include <lwip/dns.h>
#include <stdarg.h>
#include <unistd.h>

extern const char *version_name;
extern const char *version_id;

// newer idf use picolib that does not have dprintf any more...
static int fdprintf(int fd, const char *fmt, ...) {
    char buf[640];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) return -1;
    size_t len = ((size_t)n >= sizeof(buf)) ? sizeof(buf) - 1 : (size_t)n;
    return write(fd, buf, len);
}


#define SONDEHUB_STATION_UPDATE_TIME (60*60*1000) // 60 min
#define SONDEHUB_MOBILE_STATION_UPDATE_TIME (30*1000) // 30 sec

#define ERROR_RETRY_DELAY 10  // seconds

static int shclient = -1;    // Sondehub v2
static ip_addr_t shclient_ipaddr;

static unsigned long time_next_import = 0;
static unsigned long time_last_update = 0;
static unsigned long time_wait_start = 0;
static time_t time_last_import = 0;
static int last_import_count = -1;
static bool import_result_noted = false;

enum SHState { SH_DISCONNECTED, SH_DNSLOOKUP, SH_DNSRESOLVED, SH_CONNECTING, SH_CONN_IDLE, SH_CONN_APPENDING, SH_CONN_WAITACK, SH_CONN_WAITIMPORTRES, SH_ERROR_RETRY };

SHState shclient_state = SH_DISCONNECTED;
time_t shStart = 0;
static int shFrames = 0;

/* Hold a telemetry batch at least 15s. Keep collecting until 10 frames, but send by 60s. */
#define SONDEHUB_MIN_AGE 15
#define SONDEHUB_MAX_AGE 60
#define SONDEHUB_MIN_FRAMES 10

static bool sh_batch_ready(time_t now) {
    if (shStart == 0) return false;
    time_t age = now - shStart;
    if (age >= SONDEHUB_MAX_AGE) return true;
    return age >= SONDEHUB_MIN_AGE && shFrames >= SONDEHUB_MIN_FRAMES;
}

#define RS_STATUS_SIZE 512
typedef struct { char buf[RS_STATUS_SIZE]; int len; } rs_buf_t;
static rs_buf_t _rs_ack;
static rs_buf_t _rs_import;

/* NONE = NULL; otherwise pointer to _rs_ack or _rs_import */
static rs_buf_t *_rs_next_target = NULL;
static rs_buf_t *_rs_current_target = &_rs_ack;

static void _sh_set_next_target(rs_buf_t *target) {
    _rs_next_target = target;
    /* Drop any leftover target so the next bytes start in this buffer. */
    _rs_current_target = NULL;
    if (target) target->len = 0;
}

static String response;

static const char *state2str(SHState state) {
    switch(state) {
        case SH_DISCONNECTED: return "Disconnected";
        case SH_DNSLOOKUP: return "DNS lookup";
        case SH_DNSRESOLVED: return "DNS resolved";
        case SH_CONNECTING: return "Connecting";
        case SH_CONN_IDLE: return "Connected: Idle";
        case SH_CONN_APPENDING: return "Connected: Sending data";
        case SH_CONN_WAITACK: return "Connected: Waiting for ACK from server";
        case SH_CONN_WAITIMPORTRES: return "Connected: Waiting for import reply";
        case SH_ERROR_RETRY: return "Failure, retrying in a few seconds";
        default: return "??";
    }
}

/* Response parser: status line (until \n) + skip headers until blank line + first 2 body lines. */
enum { _RS_STATUS_LINE, _RS_SKIP_HEADERS, _RS_BODY, _RS_DONE };
#define NLINES 3
static int _rs_state = _RS_STATUS_LINE;
static int _rs_body_lines = NLINES;
static int _rs_status_line_end = 0;
static int _content_length = -1;
static int _body_bytes_seen = 0;


/* Process one chunk. Returns 1 if status line started with "HTTP/1" (caller sets IDLE), 0 otherwise. */
static int _sh_process_response_chunk(const char *buf, int len) {
    int ret = 0;

    for (int i = 0; i < len; i++) {
        // switch to target if new request has been made (next target)
        if (_rs_current_target == NULL ) {
            _rs_current_target = _rs_next_target;
            if(_rs_current_target == NULL) return 0;  // do nothing if we do not have any target
            _rs_current_target->len = 0;

            _rs_state = _RS_STATUS_LINE;
            _content_length = -1;
            _rs_status_line_end = 0;
            _body_bytes_seen = 0;
            _rs_current_target->buf[0] = '\0';
        }
        char *cur_buf = _rs_current_target->buf;
        int *cur_len = &_rs_current_target->len;

        char c = buf[i];
        if (_rs_state == _RS_STATUS_LINE) {
            if (c == '\n') {
                if (strncmp(cur_buf, "HTTP/1", 6) == 0) {
                    ret = 1;
                    _rs_state = _RS_SKIP_HEADERS;
                    _rs_status_line_end = *cur_len;
                } else
                    *cur_len = 0;
            } else if (c != '\r' && *cur_len < RS_STATUS_SIZE - 1)
                cur_buf[(*cur_len)++] = c;
        } else if (_rs_state == _RS_SKIP_HEADERS) {
            if (c == '\n') {
                if (*cur_len == _rs_status_line_end) {
                    /* Empty line => start of body (if any) */
                    _rs_state = _RS_BODY;
                    _rs_body_lines = NLINES;
                    _body_bytes_seen = 0;
                    if (_content_length == 0) {
                        cur_buf[*cur_len] = '\0';
                        _rs_current_target = NULL;
                        continue;   // continue, there might be data for the next in the same buf
                    }
                } else {
                    /* Check if its content length line */
                    cur_buf[*cur_len] = '\0';
                    const char *line = cur_buf + _rs_status_line_end;
                    if (strncasecmp(line, "Content-Length:", 15) == 0)
                        _content_length = atol(line + 15);
                    *cur_len = _rs_status_line_end;
                }
            } else if (c != '\r' && *cur_len < RS_STATUS_SIZE - 1) {
                cur_buf[(*cur_len)++] = c;
            }
        } else if (_rs_state == _RS_BODY) {
            _body_bytes_seen++;
            /* Append this byte first so the last body byte is not dropped */
            if (_rs_body_lines > 0 && c != '\r' && *cur_len < RS_STATUS_SIZE - 1) {
                cur_buf[(*cur_len)++] = c;
                if (c == '\n')
                    _rs_body_lines--;
            }
            if (_content_length >= 0 && _body_bytes_seen >= _content_length) {
                cur_buf[*cur_len] = '\0';
                _rs_current_target = NULL;
                continue;
            }
            if (_rs_body_lines == 0 && _content_length < 0) {
                cur_buf[*cur_len] = '\0';
                _rs_current_target = NULL;
                continue;
            }
        }
        /* _RS_DONE: consume byte, do nothing */
        cur_buf[*cur_len] = '\0';
    }
    return ret;
}


void ConnSondehub::init() {
}

void ConnSondehub::netsetup() {
    if ((sonde.config.sondehub.active||sonde.config.sondehub.fiactive) && netmgr.status() == NetStatus::Uplink) {
        // start connecting...
        sondehub_client_fsm();
        time_last_update = 0; /* force sending update */ 

        // SH import: initial refresh on connect, even if configured interval is longer
        time_next_import = millis() + 5000;
    } 
}

void ConnSondehub::netshutdown() {
    if(shclient>0) {
        close(shclient);
        shclient = -1;
    }
    shclient_state = SH_DISCONNECTED;
}

// Imitating the old non-modular code
// updateSonde is called once per second
// old code called
//   each second: sondehub_reply_handler
//   each second, if good decode: sondehub_send_data
//   each second, if no good decode: sondehub_finish_data
void ConnSondehub::updateSonde( SondeInfo *si ) {
    if (!sonde.config.sondehub.active && !sonde.config.sondehub.fiactive) {
        netshutdown();
        return;
    }
    sondehub_client_fsm();
    if (!sonde.config.sondehub.active)
        return;
    LOG_D(TAG, "updateSonde: si:%s, SH_FSM in state %d (%s), next import in %d s\n", si?"yes":"null", shclient_state, state2str(shclient_state), (time_next_import-millis())/1000);

    if(si==NULL) {
        sondehub_finish_data();
    } else {
        sondehub_send_data(si);
    }
}


// no logging in dns callback. this may crash if debug logging over network is enabled....
static void _sh_dns_found(const char * name, const ip_addr_t *ipaddr, void * /*arg*/) {
    //LOG_I(TAG, "dns callback for %s\n", name);
    if (ipaddr) {
        shclient_ipaddr = *ipaddr;
        //LOG_I(TAG, "dns addr: %x (%d)\n", ipaddr->u_addr.ip4, ipaddr->type);
        shclient_state = SH_DNSRESOLVED;    // DNS lookup success
    } else {
        memset(&shclient_ipaddr, 0, sizeof(shclient_ipaddr));
        shclient_state = SH_ERROR_RETRY;   // DNS lookup failed
        shStart = 0;
        // TODO: set "reply messge" to "DNS lookup failed"
        //LOG_I(TAG, "dns_failed for %s\n", name);
        snprintf(_rs_ack.buf, RS_STATUS_SIZE, "DNS lookup failed for %s", name);
        _rs_ack.len = strlen(_rs_ack.buf);
    }
}

#define TO_WAITACK 15000
#define TO_WAITIMPORT 30000

static void _sh_wait_cktimeout() {
    // This is also called when IDLE state checks for data, in this case data is arriving
    // and we stopped the timeout... (TODO: double-check...)
    if(time_wait_start == 0) return; 

    unsigned long now = millis();
    LOG_D(TAG, "tws=%d now=%d  diff=%d\n", time_wait_start, now, now-time_wait_start);
    if(now - time_wait_start > (shclient_state==SH_CONN_WAITACK?TO_WAITACK:TO_WAITIMPORT)) {
        LOG_W(TAG, "timeout waiting for %s", shclient_state==SH_CONN_WAITACK?"ACK":"IMPORTRES");
        close(shclient);
        shclient_state = SH_ERROR_RETRY;
        time_wait_start = 0;
        shStart = 0;
    }
}

// Sondehub client asynchronous FSM...
void ConnSondehub::sondehub_client_fsm() {
    LOG_D(TAG, "SH_FSM in state %d (%s), next import in %d s", shclient_state, state2str(shclient_state), (int)(time_next_import-millis())/1000);

    switch(shclient_state) {
        case SH_ERROR_RETRY:
            {
                time_t now;
                time(&now);
                // Something went wrong. Wait for ERROR_RETRY_DELAY, then restart in state DISCONNECTED
                if(shStart == 0) {
                    shStart = now;
                } else if (now - shStart > ERROR_RETRY_DELAY ) {
                    shclient_state = SH_DISCONNECTED;
                }
                break;
            }
        case SH_DISCONNECTED:
            {
                // We are disconnected. Try to connect, starting with a DNS lookup
                shclient_state = SH_DNSLOOKUP;  // Set state already here to avoid potential race with callback
                err_t res = dns_gethostbyname_addrtype( sonde.config.sondehub.host, &shclient_ipaddr, _sh_dns_found, NULL, LWIP_DNS_ADDRTYPE_IPV4 );
                if(res == ERR_OK) { // returns immediately if host is IP or in cache
                    shclient_state = SH_DNSRESOLVED;
                    // fall through to next switch case
                } else if(res == ERR_INPROGRESS) { 
                    // state is DNSLOOKUP, so wait for response....
                    break;
                } else {
                    shclient_state = SH_ERROR_RETRY;
                    shStart = 0;
                    break;
                }
            }
        case SH_DNSLOOKUP:
            {
                // DNS lookup still in progress. callback should switch to DNSRESOLVED or ERROR_RETRY, so just wait
                // TODO: Maybe in case of stuck here, abort and retry?
                LOG_I(TAG, "SH_FSM: Waiting for DNS response\n");
                break;
            }
        case SH_DNSRESOLVED:
            {
                // We have got the IP address, start the connection (asynchronously)
                shclient = socket(AF_INET, SOCK_STREAM, 0);
                int flags  = fcntl(shclient, F_GETFL);
                if (fcntl(shclient, F_SETFL, flags | O_NONBLOCK) == -1) {
                    LOG_E(TAG, "Setting O_NONBLOCK failed\n");
                }

                struct sockaddr_in sock_info;
                memset(&sock_info, 0, sizeof(struct sockaddr_in));
                sock_info.sin_family = AF_INET;
                sock_info.sin_addr.s_addr = shclient_ipaddr.u_addr.ip4.addr;
                sock_info.sin_port = htons( 80 );
                err_t res = connect(shclient, (struct sockaddr *)&sock_info, sizeof(sock_info));
                if(res) {
                    if (errno == EINPROGRESS) { // Should be the usual case, go to connecting state
                        shclient_state = SH_CONNECTING;
                    } else {
                        close(shclient);
                        shclient = -1;
                        shclient_state = SH_ERROR_RETRY;
                        shStart = 0;
                    }
                } else {
                    shclient_state = SH_CONN_IDLE;
                    time_wait_start = 0;
                    // ok, ready to send data...
                }
            }
            break;

        case SH_CONNECTING:
            {
                // Poll to see if we are now connected
                fd_set fdset, fdeset;
                FD_ZERO(&fdset);
                FD_SET(shclient, &fdset);
                FD_ZERO(&fdeset);
                FD_SET(shclient, &fdeset);
                struct timeval selto = {0};

                int res = select(shclient+1, NULL, &fdset, &fdeset, &selto);
                if(res<0) {
                    LOG_E(TAG, "SH_CONNECTING: select error\n");
                    goto error;
                } else if (res==0) { // still pending
                    break;
                }
                // Socket has become ready (or something went wrong, check for error first)

                int sockerr;
                socklen_t len = (socklen_t)sizeof(int);
                if (getsockopt(shclient, SOL_SOCKET, SO_ERROR, (void*)(&sockerr), &len) < 0) {
                    goto error;
                }
                LOG_D(TAG, "select returning %d. isset:%d iseset:%d sockerr:%d\n", res, FD_ISSET(shclient, &fdset), FD_ISSET(shclient, &fdeset), sockerr);
                if(sockerr) {
                    LOG_E(TAG, "SH connect error: %s\n", strerror(sockerr));
                    goto error;
                }
                shclient_state = SH_CONN_IDLE;
                time_wait_start = 0;
                // ok, ready to send data...
            }
            break;

        case SH_CONN_APPENDING:
            break; /* do nothing.. */

        case SH_CONN_IDLE:
            // if idle, check if we might want to send freq import request
            if (sonde.config.sondehub.fiactive)  {
                unsigned long now = millis();
                if(now > time_next_import) {
                    sondehub_send_fimport();
                }
            }

            // Intentional fall-through: in idle state, read any data out of connection
            // in CONN_WAITACK we switch to IDLE as soon as we see the HTTP header

        case SH_CONN_WAITACK:
        case SH_CONN_WAITIMPORTRES:
            {
                // In CONN_WAITACK:
                // If data starts with HTTP/1 this is the expected response, move to state CONN_IDLE
                //   noise tolerant - should not be needed:
                //   if the data contains HTTP/1 copy that to the start of the buffer, ignore anything up to that point
                //   if not find the last \0 and append next response after the part afterwards
                fd_set fdset, fdeset;
                FD_ZERO(&fdset);
                FD_SET(shclient, &fdset);
                FD_ZERO(&fdeset);
                FD_SET(shclient, &fdeset);
                struct timeval selto = {0};
                for(int k=0; k<10; k++) { // read more data...
                    int res = select(shclient+1, &fdset, NULL, NULL, &selto);
                    if(res<0) {
                        LOG_E(TAG, "SH_CONN_IDLE: select error\n");
                        goto error;
                    } else if (res==0) { //  no data
                        _sh_wait_cktimeout();
                        break;
                    }
                    // Read data
                    char buf[512+1]; 
                    res = read(shclient, buf, 512);
                    if(res<=0) {
                        close(shclient);
                        LOG_W(TAG, "Read failed (%d, %d)\n", res, errno);
                        shclient = -1;
                        shclient_state = SH_ERROR_RETRY;
                        time_wait_start = 0;
                        shStart = 0;
                        break;
                    } else {
                        // Copy to status
                        int http1_ok = _sh_process_response_chunk(buf, res);
                        if (shclient_state == SH_CONN_WAITACK && http1_ok) {
                            shclient_state = SH_CONN_IDLE;
                            time_wait_start = 0;
                        }
                        if( shclient_state == SH_CONN_WAITIMPORTRES ) {   // we are waiting for a reply to a sondehub frequency import request
                            int import_res = ShFreqImport::shImportHandleReply(buf, res);
                            LOG_D(TAG, "shImportHandleReply: ret=%d\n", import_res);
                            // import_ress==0 means more data is expected, import_res==1 means complete reply received (or error)
                            if (!import_result_noted && strncmp(_rs_import.buf, "HTTP/1.", 7) == 0 &&
                                strncmp(_rs_import.buf, "HTTP/1.1 200", 12) != 0) {
                                time_last_import = time(NULL);
                                last_import_count = -1;
                                import_result_noted = true;
                            }
                            if (import_res == 1) {
                                shclient_state = SH_CONN_IDLE;
                                time_wait_start = 0;
                                time_next_import = millis() + sonde.config.sondehub.fiinterval * 60000;
                                time_last_import = time(NULL);
                                last_import_count = ShFreqImport::importedCount();
                                import_result_noted = true;
                            }
                        }
                    }
                    buf[res] = 0;

                    LOG_D(TAG, "client_fsm: got data (len=%d): %s\n", res, (char *)buf);
                    // TODO: Maybe timestamp last received data?
                    // TODO: Maybe repeat
                }//for k=0..10
            }
            break;

        default:
            LOG_I(TAG, "SH_FSM in state %d (%s)\n", shclient_state, state2str(shclient_state));
            LOG_E(TAG, "UNHANDLED CASE: SHOULD NOT HAPPEN*****");
    }
    LOG_D(TAG, "FSM RETURNING");
    return;

error:
    close(shclient);
    shclient = -1;
    shclient_state = SH_ERROR_RETRY;
    shStart = 0;
}


/*
   Update station data to the sondehub v2 DB
   */
/* which_pos: 0=none, 1=fixed, 2=gps */
static bool sh_append(char **w, char *end, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(*w, (size_t)(end - *w), fmt, ap);
    va_end(ap);
    if (n < 0 || *w + n >= end)
        return false;
    *w += n;
    return true;
}

void ConnSondehub::updateStation( PosInfo *pi ) {
    if (!sonde.config.sondehub.active && !sonde.config.sondehub.fiactive) {
        netshutdown();
        return;
    }
    sondehub_client_fsm();
    if (!sonde.config.sondehub.active)
        return;
    LOG_D(TAG, "updateStation\n");
    // Currently, internal handler uses gpsInfo global variable instead of this pi

    struct st_sondehub *conf = &sonde.config.sondehub;
#define STATION_DATA_LEN 512
    char data[STATION_DATA_LEN];
    char *w = data;
    char *end = data + STATION_DATA_LEN;

    sondehub_client_fsm();  // let's handle the connection state..
    if(shclient_state != SH_CONN_IDLE) return;  // Only if connected and idle can we send data...

    unsigned long time_now = millis();

    // time_delta will be correct, even if time_now overflows
    unsigned long time_delta = time_now - time_last_update;

    int chase = conf->chase;
    // automatically decided if CHASE or FIXED mode is used (for config AUTO)
    if (chase == SH_LOC_AUTO) {
        if (posInfo.chase) chase = SH_LOC_CHASE; else chase = SH_LOC_FIXED;
    }

    // Use 30sec update time in chase mode, 60 min in station mode.
    unsigned long update_time = (chase == SH_LOC_CHASE) ? SONDEHUB_MOBILE_STATION_UPDATE_TIME : SONDEHUB_STATION_UPDATE_TIME;

    LOG_D(TAG, "tlu:%d  delta:%d upd=%d\n", time_last_update, time_delta, update_time);
    // If it is not yet time to send another update. do nothing....
    if(time_last_update != 0) {  // if 0, force update
        if ( (time_delta <= update_time) ) return;
    }

    LOG_D(TAG, "sondehub_station_update: send update\n");
    time_last_update = time_now;

    if (!sh_append(&w, end,
            "{"
            "\"software_name\": \"%s\","
            "\"software_version\": \"%s\","
            "\"uploader_callsign\": \"%s\",",
            version_name, version_id, conf->callsign))
        return;

    // Only send email if provided
    if (strlen(conf->email) != 0) {
        if (!sh_append(&w, end, "\"uploader_contact_email\": \"%s\",", conf->email))
            return;
    }

    // Only send antenna if provided
    if (strlen(conf->antenna) != 0) {
        if (!sh_append(&w, end, "\"uploader_antenna\": \"%s\",", conf->antenna))
            return;
    }

    // We send GPS position: (a) in CHASE mode, (b) in AUTO mode if no fixed location has been specified in config
    if (chase == SH_LOC_CHASE) {
        if (gpsPos.valid) {
            if (!sh_append(&w, end,
                    "\"uploader_position\": [%.6f,%.6f,%d],"
                    "\"mobile\": true",
                    gpsPos.lat, gpsPos.lon, gpsPos.alt))
                return;
        } else if (!sh_append(&w, end, "\"uploader_position\": [null,null,null]")) {
            return;
        }
    }
    // Otherweise, in FIXED mode we send the fixed position from config (if specified)
    else if (chase == SH_LOC_FIXED) {
        if ((!isnan(sonde.config.rxlat)) && (!isnan(sonde.config.rxlon))) {
            if (isnan(sonde.config.rxalt)) {
                if (!sh_append(&w, end, "\"uploader_position\": [%.6f,%.6f,null]", sonde.config.rxlat, sonde.config.rxlon))
                    return;
            } else if (!sh_append(&w, end, "\"uploader_position\": [%.6f,%.6f,%d]", sonde.config.rxlat, sonde.config.rxlon, (int)sonde.config.rxalt)) {
                return;
            }
        } else if (!sh_append(&w, end, "\"uploader_position\": [null,null,null]")) {
            return;
        }
    } else if (!sh_append(&w, end, "\"uploader_position\": [null,null,null]")) {
        return;
    }

    // otherwise (in SH_LOC_NONE mode) we dont include any position info
    if (!sh_append(&w, end, "}"))
        return;

    fdprintf( shclient, "PUT /listeners HTTP/1.1\r\n"
            "Host: %s\r\n"
            "accept: text/plain\r\n"
            "Content-Type: application/json\r\n"
            "User-agent: %s/%s\r\n"
            "Content-Length: %d\r\n\r\n",
            conf->host, version_name, version_id, (int)strlen(data));
    write(shclient, data, strlen(data));

    LOG_I(TAG, "PUT /listeners HTTP/1.1\n"
            "Host: %s\n"
            "accept: text/plain\n"
            "Content-Type: application/json\n"
            "User-agent: %s/%s\n"
            "Content-Length: %d\n\n%s",
            conf->host, version_name, version_id, (int)strlen(data), data);

    LOG_D(TAG, "Waiting for response");
    _sh_set_next_target(&_rs_ack);
    shclient_state = SH_CONN_WAITACK;
    time_wait_start = millis();

    sondehub_client_fsm();
}

/*
   Update sonde data to the sondehub v2 DB
   */

void ConnSondehub::sondehub_send_fimport() {
    if (shclient_state != SH_CONN_IDLE) {
        // Only send import if connection is idle (connected but no reply pending or partial request sent)
        return;
    }
    // It's time to run, so check prerequisites
    float lat = sonde.config.rxlat, lon = sonde.config.rxlon;
    if (gpsPos.valid) {
        lat = gpsPos.lat;
        lon = gpsPos.lon;
    }

    int maxdist = sonde.config.sondehub.fimaxdist;      // km
    int maxage = sonde.config.sondehub.fimaxage * 60;   // fimaxage is hours, shImportSendRequest uses minutes
    int time_to_next_import = time_next_import - millis();
    LOG_D(TAG, "shimp : %f %f %d %d %d\n", lat, lon, maxdist, maxage, time_to_next_import/1000);
    if ( !isnan(lat) && !isnan(lon) && maxdist > 0 && maxage > 0 && time_to_next_import < 0 ) {
        int res = ShFreqImport::shImportSendRequest(shclient, lat, lon, maxdist, maxage);
        if (res == 0) {
            _sh_set_next_target(&_rs_import);
            shclient_state = SH_CONN_WAITIMPORTRES;
            time_wait_start = millis();
            import_result_noted = false;
        }
    }
}


// in hours.... max allowed diff UTC <-> sonde time
#define SONDEHUB_TIME_THRESHOLD (3)
void ConnSondehub::sondehub_send_data(SondeInfo * s) {
    struct st_sondehub *conf = &sonde.config.sondehub;

    LOG_D(TAG, "sondehub_send_data: shclient_state = %d\n", shclient_state);

    sondehub_client_fsm();
    // Only send data when in idle or appending state....
    if(shclient_state != SH_CONN_IDLE && shclient_state != SH_CONN_APPENDING) { 
        LOG_W(TAG, "Not in right state for sending next request...\n");
        return;
    }

#define MSG_SIZE 1024
    char rs_msg[MSG_SIZE];
    char *w;
    struct tm ts;
    // config setting M10 and M20 will both decode both types, so use the real type that was decoded
    uint8_t realtype = sonde.realType(s);

    // For DFM, s->d.time is data from subframe DAT8 (gps date/hh/mm), and sec is from DAT1 (gps sec/usec)
    // RS41 classic frames carry milliseconds in s->d.msec; other types and RS41-X leave it 0
    time_t t = s->d.time;
    unsigned sonde_msec = (realtype == STYPE_RS41) ? s->d.msec : 0;

    int chase = conf->chase;
    // automatically decided if CHASE or FIXED mode is used (for config AUTO)
    if (chase == SH_LOC_AUTO) {
        if (posInfo.chase) chase = SH_LOC_CHASE; else chase = SH_LOC_FIXED;
    }


    struct tm timeinfo;
    time_t now;
    time(&now);
    gmtime_r(&now, &timeinfo);
    if (timeinfo.tm_year <= (2016 - 1900)) {
        LOG_E(TAG, "Failed to obtain time\n");
        return;
    }

    // Check if current sonde data is valid. If not, don't do anything....
    if (*s->d.ser == 0 || s->d.validID == 0 ) return;     // Don't send anything without serial number
    if (((int)s->d.lat == 0) && ((int)s->d.lon == 0)) return;     // Sometimes these values are zeroes. Don't send those to the sondehub
    if ((int)s->d.alt > 50000) return;    // If alt is too high don't send to SondeHub
                                          // M20 data does not include #sat information
    if ( realtype != STYPE_M20 && realtype != STYPE_IMS100 && (int)s->d.sats < 4) return;     // If not enough sats don't send to SondeHub

    if ( abs(now - (time_t)s->d.time) > (3600 * SONDEHUB_TIME_THRESHOLD) ) {
        LOG_E(TAG, "Sonde time %d too far from current UTC time %ld", s->d.time, now);
        return;
    }

    //  DFM uses UTC. Most of the other radiosondes use GPS time
    // SondeHub expect datetime to be the same time sytem as the sonde transmits as time stamp
    if ( realtype == STYPE_RS41 || realtype == STYPE_RS92 || realtype == STYPE_M20 ) {
        t += 18;    // convert back to GPS time from UTC time +18s
    }

    gmtime_r(&t, &ts);

    memset(rs_msg, 0, MSG_SIZE);
    w = rs_msg;
    char serialbuf[24];   // SondeHub expects "IMS100-<sn>" for Meisei iMS-100
    if (realtype == STYPE_IMS100) snprintf(serialbuf, sizeof(serialbuf), "IMS100-%s", s->d.ser);
    else snprintf(serialbuf, sizeof(serialbuf), "%s", s->d.ser);

    // SondeHub wants "PS-15" as type and subtype, all other DFMs have type "DFM"
    const char *type = sondeTypeStrSH[realtype];
    if ( TYPE_IS_DFM(s->type) && s->d.subtype == DFM_PS15 ) type = dfmSubtypeLong[DFM_PS15];

    sprintf(w,
            " {"
            "\"software_name\": \"%s\","
            "\"software_version\": \"%s\","
            "\"uploader_callsign\": \"%s\","
            "\"time_received\": \"%04d-%02d-%02dT%02d:%02d:%02d.000Z\","
            "\"manufacturer\": \"%s\","
            "\"serial\": \"%s\","
            "\"datetime\": \"%04d-%02d-%02dT%02d:%02d:%02d.%03uZ\","
            "\"lat\": %.5f,"
            "\"lon\": %.5f,"
            "\"alt\": %.5f,"
            "\"frequency\": %.3f,"
            "\"vel_h\": %.5f,"
            "\"vel_v\": %.5f,"
            "\"heading\": %.5f,"
            "\"rssi\": %.1f,"
            "\"frame\": %d,"
            "\"type\": \"%s\",",
            version_name, version_id, conf->callsign,
            timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday, timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec,
            manufacturer_string[realtype], serialbuf,
            ts.tm_year + 1900, ts.tm_mon + 1, ts.tm_mday, ts.tm_hour, ts.tm_min, ts.tm_sec, sonde_msec,
            (float)s->d.lat, (float)s->d.lon, (float)s->d.alt, (float)s->freq, (float)s->d.hs, (float)s->d.vs,
            (float)s->d.dir, -((float)s->rssi / 2), s->d.vframe, type
                );
    w += strlen(w);

    // Only send sats if the sonde type transmits it (not M20, not iMS-100)
    if (realtype != STYPE_M20 && realtype != STYPE_IMS100) {
        sprintf(w, "\"sats\": %d,", (int)s->d.sats);
        w += strlen(w);
    }

    /* if there is a subtype (DFM only) */
    if ( TYPE_IS_DFM(s->type) && s->d.subtype > 0 ) {
        if ( (s->d.subtype & 0xF) != DFM_UNK) {
            const char *t = dfmSubtypeLong[s->d.subtype & 0xF];
            sprintf(w, "\"subtype\": \"%s\",", t);
        }
        else {
            sprintf(w, "\"subtype\": \"DFMx%X\",", s->d.subtype >> 4); // Unknown subtype
        }
        w += strlen(w);
    } else if ( s->type == STYPE_RS41 ) {
        char buf[11];
        if (RS41::getSubtype(buf, 11, s) == 0) {
            sprintf(w, "\"subtype\": \"%s\",", buf);
            w += strlen(w);
        }
    }

    // Only send temp if provided
    if (!isnan(s->d.temperature)) {
        sprintf(w, "\"temp\": %.1f,", s->d.temperature);
        w += strlen(w);
    }

    // Only send humidity if provided
    if (!isnan(s->d.relativeHumidity)) {
        sprintf(w, "\"humidity\": %.1f,", s->d.relativeHumidity);
        w += strlen(w);
    }

    // Only send pressure if provided
    if (!isnan(s->d.pressure)) {
        sprintf(w, "\"pressure\": %.2f,", s->d.pressure);
        w += strlen(w);
    }

    // Only send burst timer if RS41 and fresh within the last 51s
    if ((realtype == STYPE_RS41) && (s->d.crefKT > 0) && (s->d.vframe - s->d.crefKT < 51)) {
        sprintf(w, "\"burst_timer\": %d,", (int)s->d.countKT);
        w += strlen(w);
    }

    // Only send battery if provided
    if (s->d.batteryVoltage > 0) {
        sprintf(w, "\"batt\": %.2f,", s->d.batteryVoltage);
        w += strlen(w);
    }

    // Only send antenna if provided
    if (strlen(conf->antenna) != 0) {
        sprintf(w, "\"uploader_antenna\": \"%s\",", conf->antenna);
        w += strlen(w);
    }

    // We send GPS position: (a) in CHASE mode, (b) in AUTO mode if no fixed location has been specified in config
    if (chase == SH_LOC_CHASE) {
        if (gpsPos.valid) {
            sprintf(w, "\"uploader_position\": [%.6f,%.6f,%d]", gpsPos.lat, gpsPos.lon, gpsPos.alt);
        } else {
            sprintf(w, "\"uploader_position\": [null,null,null]");
        }
        w += strlen(w);
    }
    // Otherweise, in FIXED mode we send the fixed position from config (if specified)
    else if (chase == SH_LOC_FIXED) {
        if ((!isnan(sonde.config.rxlat)) && (!isnan(sonde.config.rxlon))) {
            if (isnan(sonde.config.rxalt))
                sprintf(w, "\"uploader_position\": [%.6f,%.6f,null]", sonde.config.rxlat, sonde.config.rxlon);
            else
                sprintf(w, "\"uploader_position\": [%.6f,%.6f,%d]", sonde.config.rxlat, sonde.config.rxlon, (int)sonde.config.rxalt);
        } else {
            sprintf(w, "\"uploader_position\": [null,null,null]");
        }
        w += strlen(w);
    } else {
        sprintf(w, "\"uploader_position\": [null,null,null]");
        w += strlen(w);
    }

    // otherwise (in SH_LOC_NONE mode) we dont include any position info
    sprintf(w, "}");

    if (shclient_state != SH_CONN_APPENDING) {
        sondehub_send_header(s, &timeinfo);
        sondehub_send_next(s, rs_msg, strlen(rs_msg), 1);
        shclient_state = SH_CONN_APPENDING;
        shStart = now;
        shFrames = 1;
    } else {
        sondehub_send_next(s, rs_msg, strlen(rs_msg), 0);
        shFrames++;
    }
    if (sh_batch_ready(now)) {
        sondehub_close_batch();
    }
}

void ConnSondehub::sondehub_close_batch() {
    sondehub_send_last();
    _sh_set_next_target(&_rs_ack);
    shclient_state = SH_CONN_WAITACK;
    time_wait_start = millis();
    shStart = 0;
    shFrames = 0;
}

void ConnSondehub::sondehub_finish_data() {
    /* No new frame this second. Send a batch that already has 10 frames after 15s,
       or whatever has been collected once the batch is 60s old. */
    if (shclient_state == SH_CONN_APPENDING) {
        time_t now;
        time(&now);
        if (sh_batch_ready(now)) {
            sondehub_close_batch();
        }
    }
}

static const char *DAYS[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"};
static const char *MONTHS[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};

void ConnSondehub::sondehub_send_header(SondeInfo * s, struct tm * now) {
    struct st_sondehub *conf = &sonde.config.sondehub;
    fdprintf(shclient, "PUT /sondes/telemetry HTTP/1.1\r\n"
            "Host: %s\n"
            "accept: text/plain\r\n"
            "Content-Type: application/json\r\n"
            "Transfer-Encoding: chunked\r\n", conf->host);
    LOG_D(TAG, "PUT /sondes/telemetry HTTP/1.1\r\n"
            "Host: %s\n"
            "accept: text/plain\r\n"
            "Content-Type: application/json\r\n"
            "Transfer-Encoding: chunked\r\n", conf->host);
    if (now) {
        LOG_D(TAG,        "Date: %s, %02d %s %04d %02d:%02d:%02d GMT\r\n",
                DAYS[now->tm_wday], now->tm_mday, MONTHS[now->tm_mon], now->tm_year + 1900,
                now->tm_hour, now->tm_min, now->tm_sec);
        fdprintf(shclient, "Date: %s, %02d %s %04d %02d:%02d:%02d GMT\r\n",
                DAYS[now->tm_wday], now->tm_mday, MONTHS[now->tm_mon], now->tm_year + 1900,
                now->tm_hour, now->tm_min, now->tm_sec);
    }
    fdprintf(shclient, "User-agent: %s/%s\n\n", version_name, version_id);
    // another cr lf as indication of end of header
}
void ConnSondehub::sondehub_send_next(SondeInfo * s, char *chunk, int chunklen, int first) {
    // send next chunk of JSON request
    fdprintf(shclient, "%x\r\n%c", chunklen + 1, first ? '[' : ',');
    write(shclient, chunk, chunklen);
    write(shclient, "\r\n", 2);

    LOG_D(TAG, "%x\r\n%c", chunklen + 1, first ? "[" : ",");
    Serial.write((const uint8_t *)chunk, chunklen);
    LOG_D(TAG, "\r\n");
}
void ConnSondehub::sondehub_send_last() {
    // last chunk. just the closing "]" of the json request
    write(shclient, "1\r\n]\r\n0\r\n\r\n", 11);
    LOG_D(TAG, "1\r\n]\r\n0\r\n\r\n");
}


static int append_import_status(char *info, int n, int cap)
{
    if (n < 0 || n >= cap) {
        return n;
    }
    if (!sonde.config.sondehub.fiactive) {
        return n + snprintf(info + n, cap - n, "<br>Import: off");
    }
    if (time_next_import == 0) {
        n += snprintf(info + n, cap - n, "<br>Import: on");
    } else {
        long left = (long)(time_next_import - millis()) / 1000;
        if (left > 60) {
            n += snprintf(info + n, cap - n, "<br>Import: on, next in %ld min", left / 60);
        } else if (left > 0) {
            n += snprintf(info + n, cap - n, "<br>Import: on, next in %ld s", left);
        } else {
            n += snprintf(info + n, cap - n, "<br>Import: on, due");
        }
    }
    if (n < 0 || n >= cap) {
        return n;
    }
    if (time_last_import == 0) {
        return n + snprintf(info + n, cap - n, ", last: none");
    }
    time_t now;
    time(&now);
    long ago = (long)(now - time_last_import);
    if (ago < 0) {
        ago = 0;
    }
    const char *unit = "s";
    long shown = ago;
    if (ago >= 60) {
        shown = ago / 60;
        unit = "min";
    }
    if (last_import_count >= 0) {
        n += snprintf(info + n, cap - n, ", last: %ld %s ago, %d channel%s (",
                      shown, unit, last_import_count, last_import_count == 1 ? "" : "s");
    } else {
        n += snprintf(info + n, cap - n, ", last: %ld %s ago (", shown, unit);
    }
    if (n < 0 || n >= cap) {
        return n;
    }
    if (strncmp(_rs_import.buf, "HTTP/1.1 200", 12) == 0) {
        /* if ok only show beginning. if error show more */
        strcpy(_rs_import.buf + 17, "...");
    }
    Conn::escapeJson(info + n, _rs_import.buf, cap - n);
    n = strlen(info);
    if (n + 1 < cap) {
        info[n++] = ')';
        info[n] = '\0';
    }
    return n;
}

String ConnSondehub::getStatus() {
    char info[1200];
    int active = sonde.config.sondehub.active;
    int fi = sonde.config.sondehub.fiactive;
    if (!active && !fi) {
        strcpy(info, "disabled");
        return String(info);
    }
    int n;
    if (active) {
        time_t now;
        time(&now);
        if (shStart == 0) {
            now = -1;
        }
        n = snprintf(info, sizeof(info), "State: %s. Last upload start: %ld s ago<br>Last reply: ",
                     state2str(shclient_state), (uint32_t)(now - shStart));
        if (n < 0 || n >= (int)sizeof(info)) {
            return String(info);
        }
        escapeJson(info + n, _rs_ack.buf, sizeof(info) - n);
        n = strlen(info);
    } else {
        n = snprintf(info, sizeof(info), "Upload: off<br>State: %s", state2str(shclient_state));
    }
    append_import_status(info, n, sizeof(info));
    return String(info);
}

String ConnSondehub::getName() {
    return String("Sondehub");
}



ConnSondehub connSondehub;

#endif




