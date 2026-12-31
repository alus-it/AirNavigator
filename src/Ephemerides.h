//============================================================================
// Name        : Ephemerides.h
// Since       : 2/8/2014
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 31/12/2026
// Description : Functions to manage sunrise and sunset times
//============================================================================

#ifndef EPHEMERIDES_H_
#define EPHEMERIDES_H_

#include "Common.h"

enum sunriseSunsetCases { //Sunrise/sunset algorithm return values
	EPHEMERIDES_ERROR,
	SUN_RISES_AND_SETS,
	SUN_NEVER_RISES,    //The sun never rises on this location (on the specified date)
	SUN_NEVER_SETS      //The sun never sets on this location (on the specified date)
};

enum sunriseSunsetCases calcSunriseSunset(const double lat, const double lon, const int day, const int month, const int year, double *riseTime, double *setTime);
enum sunriseSunsetCases calcSunriseSunsetDayOfYear(double lat, const double lon, const double dayOfYear, const double zenith, const int localOffset, double *riseTime, double *setTime);
enum sunriseSunsetCases calcSunriseSunsetWithInternalClockTime(const double lat, const double lon, double *riseTime, double *setTime);
void getClockDateUTC(int *year, int *month, int *day);

#endif /* EPHEMERIDES_H_ */
