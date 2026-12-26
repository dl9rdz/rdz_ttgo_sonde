#ifndef Startup_h
#define Startup_h

int startupBoardDetect();
const char *boardName(int board);
void boardInfo(char *buf, size_t len);
void startupPower();
void startupRadio();

#endif

