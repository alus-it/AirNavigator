//============================================================================
// Name        : Ephemerides.h
// Since       : 2/8/2014
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 18/12/2026
// Description : Functions to manage sunrise and sunset times
//============================================================================

#ifndef EPHEMERIDES_H_
#define EPHEMERIDES_H_

#include "Common.h"

enum sunriseSunsetCases { //Sunrise/sunset algorithm return values
	SUN_RISES_AND_SETS,
	SUN_NEVER_RISES,    //The sun never rises on this location (on the specified date)
	SUN_NEVER_SETS      //The sun never sets on this location (on the specified date)
};

enum sunriseSunsetCases calcSunriseSunset(double lat, double lon, int day, int month, int year, double *riseTime, double *setTime);
enum sunriseSunsetCases calcSunriseSunsetDayOfYear(double lat, double lon, double dayOfYear, double zenith, int localOffset, double *riseTime, double *setTime);
enum sunriseSunsetCases calcSunriseSunsetWithInternalClockTime(double lat, double lon, double *riseTime, double *setTime);
void getClockDate(int *year, int *month, int *day);
bool setClockDate(const int year, const int month, const int day);
bool setClockTime(const int hour, const int minute, const int second);

#endif /* EPHEMERIDES_H_ */
