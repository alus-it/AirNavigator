//============================================================================
// Name        : Common.c
// Since       : 3/12/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 1/1/2027
// Description : Common functions of AirNavigator
//============================================================================

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <pthread.h>
#include "Common.h"

static pthread_mutex_t logMutex = PTHREAD_MUTEX_INITIALIZER;
static FILE *logFile = NULL;

bool openLog(void) {
	char *logPath;
	asprintf(&logPath,"%slog.txt",BASE_PATH);
	logFile = fopen(logPath,"w"); //create log file
	free(logPath);
	if(logFile != NULL) return true;
	else return false;
}

void printLog(const char *texts, ...) {
	if(logFile == NULL) return;
	va_list arg;
	va_start(arg,texts);
	pthread_mutex_lock(&logMutex);
	vfprintf(logFile,texts,arg);
	fflush(logFile); //flush the log to ensure last message is written to file before a potential crash
	pthread_mutex_unlock(&logMutex);
	va_end(arg);
}

void closeLog(void) {
	if(logFile != NULL) fclose(logFile);
}

float getCurrentTime(void) {
	const time_t currTime = time(NULL); //get current time
	struct tm time_str;
	gmtime_r(&currTime, &time_str);
	return time_str.tm_hour*3600 + time_str.tm_min*60 + time_str.tm_sec;
}
