//============================================================================
// Name        : GPSreceiver.c
// Since       : 9/2/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 1/1/2027
// Description : Reads from GPS serial device NMEA sentences and parse them
//============================================================================

//#define SERIAL_DEVICE //to be enabled if reading from a real serial device
//#define PRINT_RECEIVED_DATA

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <fcntl.h>
#include <time.h>
#include <sys/time.h>
#ifdef SERIAL_DEVICE
#include <termios.h>
#endif
#include "GPSreceiver.h"
#include "Configuration.h"
#include "AirCalc.h"
#include "Geoidal.h"
#include "NMEAparser.h"
#include "FBrender.h"
#include "HSI.h"
#include "BlackBox.h"
#include "Navigator.h"

struct GPSreceiverStruct {
	pthread_t thread;
	bool running;
	bool mutexCreated;
	bool threadCreated;
	pthread_mutex_t runningMutex;
#ifdef SERIAL_DEVICE
	long BAUD;
	int DATABITS,STOPBITS,PARITYON,PARITY;
#endif
};

static bool GPSreceiverIsRunning(void);
static bool setGPSreceiverRunning(const bool running);
static void configureGPSreceiver(void);
static void* run(void *ptr);

static struct GPSreceiverStruct GPSreceiver = {
	.running = false,
	.mutexCreated = false,
	.threadCreated = false,
	.runningMutex = PTHREAD_MUTEX_INITIALIZER
};

struct GPSdata gps = {
	.timestamp = -1,
	.speedKmh = -100,
	.speedKnots = -100,
	.altMt = -100,
	.altFt = -100,
	.realAltMt = -100,
	.realAltFt = -100,
	.trueTrack = 0,
	.uncorrectedDay = -65,
	.day = -65,
	.second = -65,
	.latMinDecimal = -70,
	.lonMinDecimal = -70,
	.lat = 100,
	.pdop = 50,
	.hdop = 50,
	.vdop = 50,
	.fixMode = MODE_UNKNOWN
};

static bool GPSreceiverIsRunning(void) {
	if(pthread_mutex_lock(&GPSreceiver.runningMutex)) {
		printLog("GPSreceiver: ERROR unable to lock reading-state mutex.\n");
		return false;
	}
	const bool running = GPSreceiver.running;
	if(pthread_mutex_unlock(&GPSreceiver.runningMutex)) printLog("GPSreceiver: ERROR unable to unlock reading-state mutex.\n");
	return running;
}

static bool setGPSreceiverRunning(const bool running) {
	if(pthread_mutex_lock(&GPSreceiver.runningMutex)) {
		printLog("GPSreceiver: ERROR unable to lock reading-state mutex.\n");
		return false;
	}
	GPSreceiver.running = running;
	if(pthread_mutex_unlock(&GPSreceiver.runningMutex)) {
		printLog("GPSreceiver: ERROR unable to unlock reading-state mutex.\n");
		return false;
	}
	return true;
}

static void configureGPSreceiver(void) {
	if(config.GPSdevName == NULL) config.GPSdevName = strdup("/var/run/gpsfeed"); //Default value
#ifdef SERIAL_DEVICE
	switch(config.GPSbaudRate) { //configuration of the serial port
		case 230400:
			BAUD = B230400;
			break;
		case 115200:
		default:
			BAUD = B115200;
			break;
		case 57600:
			BAUD = B57600;
			break;
		case 38400:
			BAUD = B38400;
			break;
		case 19200:
			BAUD = B19200;
			break;
		case 9600:
			BAUD = B9600;
			break;
		case 4800:
			BAUD = B4800;
			break;
		case 2400:
			BAUD = B2400;
			break;
		case 1800:
			BAUD = B1800;
			break;
		case 1200:
			BAUD = B1200;
			break;
		case 600:
			BAUD = B600;
			break;
		case 300:
			BAUD = B300;
			break;
		case 200:
			BAUD = B200;
			break;
		case 150:
			BAUD = B150;
			break;
		case 134:
			BAUD = B134;
			break;
		case 110:
			BAUD = B110;
			break;
		case 75:
			BAUD = B75;
			break;
		case 50:
			BAUD = B50;
			break;
	} //end of switch baud_rate
	switch(config.GPSdataBits) {
		case 8:
		default:
			DATABITS = CS8;
			break;
		case 7:
			DATABITS = CS7;
			break;
		case 6:
			DATABITS = CS6;
			break;
		case 5:
			DATABITS = CS5;
			break;
	} //end of switch data_bits
	switch(config.GPSstopBits) {
		case 1:
		default:
			STOPBITS = 0;
			break;
		case 2:
			STOPBITS = CSTOPB;
			break;
	} //end of switch stop bits
	switch(config.GPSparity) {
		case 0:
		default: //none
			PARITYON = 0;
			PARITY = 0;
			break;
		case 1: //odd
			PARITYON = PARENB;
			PARITY = PARODD;
			break;
		case 2: //even
			PARITYON = PARENB;
			PARITY = 0;
			break;
	} //end of switch parity
#endif
	GeoidalOpen();
	if(!GPSreceiver.mutexCreated) GPSreceiver.mutexCreated = !pthread_mutex_init(&gps.mutex, NULL);
	updateNumOfTotalSatsInView(0); //Display: at the moment we have no info from GPS
	updateNumOfActiveSats(0);
	FBrenderFlush();
}

static void* run(void *ptr) { //listening function, it will be ran in a separate thread
	static int fd = -1;
	fd = open(config.GPSdevName,O_RDONLY|O_NOCTTY|O_NONBLOCK); //read only, non blocking
	if(fd >= 0) {
		#ifdef SERIAL_DEVICE
		struct termios oldtio,newtio; //place for old and new port settings for serial port
		tcgetattr(fd,&oldtio); // save current port settings
		newtio.c_cflag = BAUD|CRTSCTS|DATABITS|STOPBITS|PARITYON|PARITY|CLOCAL|CREAD; // set new port settings for canonical input processing
		newtio.c_iflag = IGNPAR;
		newtio.c_oflag = 0;
		newtio.c_lflag = 0; //ICANON;
		newtio.c_cc[VMIN] = 1;
		newtio.c_cc[VTIME] = 0;
		tcsetattr(fd,TCSANOW,&newtio); // Set the new options for the port...
		tcflush(fd,TCIFLUSH);
		#endif
		static unsigned char* buf = NULL; //read buffer
		buf = (unsigned char*) malloc(NMEA_BUFFER_SIZE*sizeof(unsigned char));
		if(buf != NULL) {
			const int maxfd = fd+1;
			fd_set readfs;
			int toRead_redBytes = 0; // return flag of select() or number of bytes red
			struct timeval timeout;
			while(read(fd,buf,NMEA_BUFFER_SIZE) > 0); // flush the stream
			while(GPSreceiverIsRunning()) { // loop while waiting for input
				FD_ZERO(&readfs);
				FD_SET(fd, &readfs);
				timeout.tv_sec = 5; // reset the timeout
				timeout.tv_usec = 0;
				toRead_redBytes = select(maxfd,&readfs,NULL,NULL,&timeout); //wait to read because the read is now non-blocking
				if(GPSreceiverIsRunning()) { // further check if we want still to read after waiting
					if(toRead_redBytes == 1) {
						toRead_redBytes = read(fd,buf,NMEA_BUFFER_SIZE);
						NMEAparserProcessBuffer(buf,toRead_redBytes);
					} else {
						setGPSreceiverRunning(false);
						if(toRead_redBytes == 0) printLog("GPSreceiver: WARNING Nothing received on GPS serial port or pipe within 5 seconds, closing device.\n");
						else printLog("GPSreceiver: ERROR Unable to wait for input on GPS serial port or pipe on the chosen device.\n");
					}
				}
			}
			#ifdef SERIAL_DEVICE
			tcsetattr(fd,TCSANOW,&oldtio); //restore old port settings
			#endif
			free(buf);
			buf = NULL;
		} else printLog("GPSreceiver: ERROR unable to allocate read buffer.\n");
		close(fd); //close the serial port
	} else {
		fd = -1;
		printLog("ERROR: Can't open the GPS serial port or pipe on the chosen device.\n");
	}
	setGPSreceiverRunning(false);
	pthread_exit(NULL);
	return NULL;
}

bool GPSreceiverStart(void) { //function to start the listening thread
	if(GPSreceiverIsRunning()) return true;
	if(!GPSreceiver.mutexCreated) configureGPSreceiver();
	if(GPSreceiver.threadCreated) {
		if(pthread_join(GPSreceiver.thread,NULL)) {
			printLog("GPSreceiver: ERROR unable to terminate existing reading thread prior to restart it.\n");
			return false;
		}
		else GPSreceiver.threadCreated = false;
	}
	if(GPSreceiver.mutexCreated && setGPSreceiverRunning(true)) {
		if(pthread_create(&GPSreceiver.thread,NULL,run,(void*)NULL)) {
			setGPSreceiverRunning(false);
			printLog("GPSreceiver: ERROR unable to create the reading thread.\n");
		}
		else GPSreceiver.threadCreated = true;
	}
	return GPSreceiverIsRunning();
}

void GPSreceiverClose(void) {
	if(GPSreceiverIsRunning()) setGPSreceiverRunning(false);
	if(GPSreceiver.threadCreated) {
		if(pthread_join(GPSreceiver.thread,NULL)) printLog("GPSreceiver: ERROR unable to terminate the reading thread.\n");
		else GPSreceiver.threadCreated = false;
	}
	if(GPSreceiver.mutexCreated && !GPSreceiver.threadCreated) GPSreceiver.mutexCreated = pthread_mutex_destroy(&gps.mutex);
	if(!GPSreceiver.threadCreated) GeoidalClose();
}

/*void updateHdiluition(float hDiluition) {
	if(gps.hdop!=hDiluition) {
		gps.hdop=hDiluition;
		if(getMainStatus()==MAIN_DISPLAY_HSI) PrintDiluitions(gps.pdop,gps.hdop,gps.vdop);
	}
}

void updateDiluition(float pDiluition, float hDiluition, float vDiluition) {
	if(gps.pdop!=pDiluition||gps.hdop!=hDiluition||gps.vdop!=vDiluition) {
		gps.pdop=pDiluition;
		gps.hdop=hDiluition;
		gps.vdop=vDiluition;
		if(getMainStatus()==MAIN_DISPLAY_HSI) PrintDiluitions(pDiluition,hDiluition,vDiluition);
	}
}*/

bool updateDateTime(const float timestamp, const int hour, const int min, const float sec, const int day, const int month, int year, const bool syncClock) {
	bool allOK = true;
	pthread_mutex_lock(&gps.mutex);
	if(gps.timestamp != timestamp  || syncClock) {
		gps.timestamp = timestamp;
		gps.hour = hour;
		gps.minute = min;
		gps.second = sec;
		if(gps.uncorrectedDay != day || syncClock) {
			if(year < 2000) year += 2000;
			struct tm utc = {0};
			utc.tm_year = year - 1900;
			utc.tm_mon = month - 1;
			utc.tm_mday = day;
			utc.tm_hour = hour;
			utc.tm_min = min;
			utc.tm_sec = sec;
			const time_t epoch = timegm(&utc) + (time_t)config.GPStimeDayCorrection * 86400; // 24 * 60 * 60 = 86400 seconds in a day
			if(gmtime_r(&epoch, &utc)) {
				gps.uncorrectedDay = day;
				gps.day = utc.tm_mday;
				gps.month = utc.tm_mon + 1;
				gps.year = utc.tm_year + 1900;
				if(syncClock) {
					const struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
					if(settimeofday(&tv, NULL)) printLog("Warning: unable to synchronize internal clock.");
				}
			} else {
				printLog("ERROR: unable to convert corrected GPS date.\n");
				allOK = false;
			}
		}
	}
	const bool warningNoFix = (gps.fixMode <= MODE_NO_FIX);
	pthread_mutex_unlock(&gps.mutex);
	if(getMainStatus() == MAIN_DISPLAY_HSI) {
		PrintTime(hour, min, sec, warningNoFix);
		FBrenderFlush();
	} else if(getMainStatus() == MAIN_DISPLAY_SUNRISE_SUNSET) {
		NavRedrawEphemeridalInfo();
		FBrenderFlush();
	}
	return allOK;
}

void updateTime(const float timestamp, const int newHour, const int newMin, const float newSec) {
	pthread_mutex_lock(&gps.mutex);
	if(gps.timestamp == timestamp) {
		pthread_mutex_unlock(&gps.mutex);
		return;
	}
	gps.timestamp = timestamp;
	gps.hour = newHour;
	gps.minute = newMin;
	gps.second = newSec;
	pthread_mutex_unlock(&gps.mutex);
	if(getMainStatus() == MAIN_DISPLAY_HSI) {
		pthread_mutex_lock(&gps.mutex);
		PrintTime(newHour, newMin, newSec, gps.fixMode <= MODE_NO_FIX);
		pthread_mutex_unlock(&gps.mutex);
		FBrenderFlush();
	}
	if(getMainStatus() == MAIN_DISPLAY_SUNRISE_SUNSET) {
		NavRedrawEphemeridalInfo();
		FBrenderFlush();
	}
}

void updateGroundSpeedAndDirection(const float newSpeedKmh, const float newSpeedKnots, const float newTrueTrack, const float newMagneticTrack) {
	pthread_mutex_lock(&gps.mutex);
	if(newSpeedKnots != gps.speedKnots) {
		gps.speedKnots = newSpeedKnots;
		gps.speedKmh = newSpeedKmh;
		if(getMainStatus() == MAIN_DISPLAY_HSI) PrintSpeed(newSpeedKmh,newSpeedKnots);
	}
	if(newSpeedKmh > 2) if(newTrueTrack != gps.trueTrack) {
		gps.trueTrack = newTrueTrack;
		gps.magneticTrack = newMagneticTrack;
		if(getMainStatus() == MAIN_DISPLAY_HSI) HSIupdateDir(newTrueTrack);
	}
	BlackBoxRecordSpeed(Kmh2ms(newSpeedKmh));
	if(gps.speedKmh > 4) BlackBoxRecordCourse(newTrueTrack);
	pthread_mutex_unlock(&gps.mutex);
}

void updateSpeed(const float newSpeedKnots) {
	pthread_mutex_lock(&gps.mutex);
	if(newSpeedKnots != gps.speedKnots) {
		gps.speedKnots = newSpeedKnots;
		gps.speedKmh = Nm2Km(newSpeedKnots);
		if(getMainStatus() == MAIN_DISPLAY_HSI) PrintSpeed(gps.speedKmh,gps.speedKnots);
	}
	BlackBoxRecordSpeed(Kmh2ms(gps.speedKmh));
	pthread_mutex_unlock(&gps.mutex);
}

void updateNumOfTotalSatsInView(const int totalSats) {
	pthread_mutex_lock(&gps.mutex);
	if(gps.satsInView != totalSats) {
		gps.satsInView = totalSats;
		if(getMainStatus() == MAIN_DISPLAY_HSI) PrintNumOfSats(gps.activeSats,gps.satsInView);
	}
	pthread_mutex_unlock(&gps.mutex);
}

void updateNumOfActiveSats(const int workingSats) {
	pthread_mutex_lock(&gps.mutex);
	if(gps.activeSats != workingSats) {
		gps.activeSats = workingSats;
		if(getMainStatus() == MAIN_DISPLAY_HSI) PrintNumOfSats(gps.activeSats,gps.satsInView);
	}
	pthread_mutex_unlock(&gps.mutex);
}

void updateFixMode(const int fixMode) {
	pthread_mutex_lock(&gps.mutex);
	if(gps.fixMode != fixMode) {
		if(fixMode == MODE_GPS_FIX && (gps.fixMode == MODE_2D_FIX || gps.fixMode == MODE_3D_FIX)) {
			pthread_mutex_unlock(&gps.mutex);
			return;
		}
		gps.fixMode = fixMode;
		if(getMainStatus() == MAIN_DISPLAY_HSI) {
			PrintFixMode(fixMode);
			if(fixMode == MODE_NO_FIX) FBrenderFlush(); //because we want to show it immediately
		}
	}
	pthread_mutex_unlock(&gps.mutex);
}
