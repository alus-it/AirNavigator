//============================================================================
// Name        : TSreader.c
// Since       : 3/11/2013
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 31/12/2026
// Description : Touch screen reader
//============================================================================

#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <barcelona/Barc_ts.h>
//#include <barcelona/Barc_Battery.h>
#include "TSreader.h"

struct TSreaderStruct {
	bool reading;
	int tsfd;
	pthread_t thread;
	pthread_mutex_t lastTouchMutex;
	pthread_cond_t lastTouchSignal;
	TS_EVENT lastTouch;
	bool touchMutexCreated;
	bool touchSignalCreated;
	bool touchPending;
	bool threadCreated;
	pthread_mutex_t readingMutex;
};

static bool TSreaderIsReading(void);
static bool setTSreaderReading(const bool reading);
static void TSreaderRelease(void);
static bool initializeTSreader(void);
static void* run(void *arg);

static struct TSreaderStruct TSreader = {
	.reading = false,
	.tsfd = -1,
	.touchMutexCreated = false,
	.touchSignalCreated = false,
	.touchPending = false,
	.threadCreated = false,
	.readingMutex = PTHREAD_MUTEX_INITIALIZER
};

static bool TSreaderIsReading(void) {
	if(pthread_mutex_lock(&TSreader.readingMutex)) {
		printLog("TSreader: ERROR unable to lock reading-state mutex.\n");
		return false;
	}
	const bool reading = TSreader.reading;
	if(pthread_mutex_unlock(&TSreader.readingMutex)) printLog("TSreader: ERROR unable to unlock reading-state mutex.\n");
	return reading;
}

static bool setTSreaderReading(const bool reading) {
	if(pthread_mutex_lock(&TSreader.readingMutex) != 0) {
		printLog("TSreader: ERROR unable to lock reading-state mutex.\n");
		return false;
	}
	TSreader.reading = reading;
	if(pthread_mutex_unlock(&TSreader.readingMutex) != 0) {
		printLog("TSreader: ERROR unable to unlock reading-state mutex.\n");
		return false;
	}
	return true;
}

static void TSreaderRelease(void) {
	if(TSreader.touchSignalCreated) {
		if(pthread_cond_destroy(&TSreader.lastTouchSignal) == 0) TSreader.touchSignalCreated = false;
		else printLog("TSreader: ERROR unable to destroy touch condition variable.\n");
	}
	if(TSreader.touchMutexCreated) {
		if(pthread_mutex_destroy(&TSreader.lastTouchMutex) == 0) TSreader.touchMutexCreated = false;
		else printLog("TSreader: ERROR unable to destroy touch mutex.\n");
	}
	if(TSreader.tsfd >= 0) close(TSreader.tsfd);
	TSreader.tsfd = -1;
	TSreader.touchPending = false;
	setTSreaderReading(false);
}

static bool initializeTSreader(void) {
	if(pthread_mutex_init(&TSreader.lastTouchMutex,NULL) != 0) {
		printLog("TSreader: ERROR while initializing touch mutex.\n");
		return false;
	}
	TSreader.touchMutexCreated = true;
	if(pthread_cond_init(&TSreader.lastTouchSignal,NULL) != 0) {
		printLog("TSreader: ERROR while initializing touch condition variable.\n");
		TSreaderRelease();
		return false;
	}
	TSreader.touchSignalCreated = true;
	TSreader.tsfd = open("/dev/ts",O_RDONLY|O_NOCTTY|O_NONBLOCK);
	if(TSreader.tsfd < 0) {
		printLog("TSreader: ERROR can't open the device: /dev/ts\n");
		TSreaderRelease();
		return false;
	}
	ioctl(TSreader.tsfd,TS_SET_RAW_OFF,NULL);
	if(!setTSreaderReading(false)) {
		TSreaderRelease();
		return false;
	}
	return true;
}

static void* run(void *arg) { //This is the thread listening for input on the touch screen
	fd_set fdset;
	const int maxfd = TSreader.tsfd+1;
	while(TSreaderIsReading()) { //loop while waiting for input
		FD_ZERO(&fdset);
		FD_SET(TSreader.tsfd, &fdset);
		struct timeval timeout;
		timeout.tv_sec = 1;
		timeout.tv_usec = 0;
		const int ready = select(maxfd,&fdset,NULL,NULL,&timeout);
		if(ready == 0) continue;
		if(ready < 0) {
			if(errno == EINTR) continue;
			printLog("TSreader: ERROR select failed: %s\n",strerror(errno));
			break;
		}
		if(!TSreaderIsReading()) break;
		TS_EVENT event;
		const int read_len = read(TSreader.tsfd,&event,sizeof(TS_EVENT));
		if(read_len == sizeof(TS_EVENT)) {
			if(event.pressure == 0) { //to detect when the finger is going away from the screen so the touch is completed
				if(pthread_mutex_lock(&TSreader.lastTouchMutex) != 0) {
					printLog("TSreader: ERROR unable to lock touch mutex.\n");
					break;
				}
				TSreader.lastTouch = event; //it's a simple struct no need to use memcpy
				TSreader.touchPending = true;
				pthread_cond_signal(&TSreader.lastTouchSignal); //signal that there is a new touch
				if(pthread_mutex_unlock(&TSreader.lastTouchMutex) != 0) {
					printLog("TSreader: ERROR unable to unlock touch mutex.\n");
					break;
				}
			}
		} else if(read_len < 0 && errno != EAGAIN && errno != EINTR) {
			printLog("TSreader: ERROR read failed: %s\n",strerror(errno));
			break;
		}
	}
	setTSreaderReading(false);
	if(TSreader.touchMutexCreated && pthread_mutex_lock(&TSreader.lastTouchMutex) == 0) {
		pthread_cond_broadcast(&TSreader.lastTouchSignal);
		pthread_mutex_unlock(&TSreader.lastTouchMutex);
	}
	return NULL;
}

bool TSreaderStart() {
	if(TSreaderIsReading()) return true;
	if(TSreader.tsfd == -1 && !initializeTSreader()) return false;
	if(!TSreaderIsReading()) {
		if(TSreader.threadCreated) {
			if(pthread_join(TSreader.thread,NULL) != 0) {
				printLog("TSreader: ERROR unable to join the previous reading thread.\n");
				return false;
			}
			TSreader.threadCreated = false;
		}
		TSreader.touchPending = false;
		if(!setTSreaderReading(true)) return false;
		if(pthread_create(&TSreader.thread,NULL,run,NULL)) {
			setTSreaderReading(false);
			printLog("TSreader: ERROR unable to create the reading thread.\n");
			TSreaderRelease();
		} else TSreader.threadCreated = true;
	}
	return TSreaderIsReading();
}

void TSreaderClose() {
	if(TSreaderIsReading()) {
		if(!setTSreaderReading(false)) return;
		if(TSreader.touchMutexCreated && !pthread_mutex_lock(&TSreader.lastTouchMutex)) {
			pthread_cond_broadcast(&TSreader.lastTouchSignal);
			pthread_mutex_unlock(&TSreader.lastTouchMutex);
		}
	}
	if(TSreader.threadCreated) {
		if(pthread_join(TSreader.thread,NULL)) {
			printLog("TSreader: ERROR unable to join the reading thread.\n");
			return;
		}
		TSreader.threadCreated = false;
	}
	TSreaderRelease();
}

bool TSreaderGetTouch(TS_EVENT *lastTouch) {
	if(lastTouch == NULL || !TSreader.touchMutexCreated || !TSreader.touchSignalCreated) return false;
	if(pthread_mutex_lock(&TSreader.lastTouchMutex)) return false;
	while(!TSreader.touchPending && TSreaderIsReading()) {
		if(pthread_cond_wait(&TSreader.lastTouchSignal,&TSreader.lastTouchMutex) != 0) {
			pthread_mutex_unlock(&TSreader.lastTouchMutex);
			return false;
		}
	}
	if(!TSreader.touchPending) {
		pthread_mutex_unlock(&TSreader.lastTouchMutex);
		return false;
	}
	*lastTouch = TSreader.lastTouch; //get a copy of the coordinates of the last touch
	TSreader.touchPending = false;
	if(pthread_mutex_unlock(&TSreader.lastTouchMutex)) return false;
	return true;
}

/*
//Other useful function for TomTom devices but not working
short checkBattery(short *batVolt, short *refVolt, short *chargeCurr) {
	int battery=open("/dev/battery",O_RDONLY|O_NOCTTY);
	if(battery<0) return 0;
	else {
		BATTERY_STATUS bs;
		if(ioctl(battery,IOR_BATTERY_STATUS,&bs)==-1) { //if the return values is -1 it means fault
			close(battery);
			return -1;
		}
		*batVolt=(short)bs.u16BatteryVoltage;   // battery voltage
		*refVolt=(short)bs.u16ReferenceVoltage; // reference voltage
		*chargeCurr=(short)bs.u16ChargeCurrent; // Charge current
		//What kind of units do we have here?
		close(battery);
	}
	return 1;
}
*/
