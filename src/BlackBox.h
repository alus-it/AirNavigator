//============================================================================
// Name        : BlackBox.h
// Since       : 14/9/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 30/12/2013
// Description : Produces tracelogFiles as XML GPX files
//============================================================================

#ifndef BLACKBOX_H_
#define BLACKBOX_H_

#include "Common.h"

void BlackBoxStart(void);
bool BlackBoxIsStarted(void);
bool BlackBoxRecordPos(const double lat, const double lon, const float timestamp, const int hour, const int min, const float sec, const int day, const int month, const int year);
bool BlackBoxRecordAlt(const double altMt);
bool BlackBoxRecordSpeed(const double speedMTSec);
bool BlackBoxRecordCourse(const double course);
bool BlackBoxCommit(void);
void BlackBoxPause(void);
bool BlackBoxIsPaused(void);
void BlackBoxResume(void);
void BlackBoxClose(void);

#endif /* BLACKBOX_H_ */
