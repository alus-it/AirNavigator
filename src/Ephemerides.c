//============================================================================
// Name        : Ephemerides.c
// Since       : 2/8/2014
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 30/12/2026
// Description : Functions to manage sunrise and sunset times
//============================================================================

#include <math.h>
#include <stdlib.h>
#include <time.h>
#include <pthread.h>
#include "Ephemerides.h"
#include "AirCalc.h"
#include "Configuration.h"
#include "GPSreceiver.h"

static double absAngleMod360(double angle);

enum sunriseSunsetCases calcSunriseSunset(double lat, double lon, int day, int month, int year, double *riseTime, double *setTime) {
	const int dayOfYear = floor(275*month/9)-(floor((month+9)/12)*(1+floor((year-4*floor(year/4)+2)/3)))+day-30;
	return calcSunriseSunsetDayOfYear(lat, lon, dayOfYear, config.sunZenith, 0, riseTime, setTime); // Times in UTC, use config.timeZone if needed
}

enum sunriseSunsetCases calcSunriseSunsetDayOfYear(double lat, double lon, double dayOfYear, double zenith, int localOffset, double *riseTime, double *setTime) {
	int retVal = SUN_RISES_AND_SETS;
	const double lngHour = -lon / 15; // Because here longitudes to E are to be considered as positive
	lat = Deg2Rad(lat);  // Lat and lon are expected in degrees
	double localT = -1;
	for(short i=0; i<2; i++) { // i=0 calc rising, i=1 calc setting
		const double t = i==0 ? dayOfYear+((6-lngHour)/24) : dayOfYear+((18-lngHour)/24);
		const double M = (0.9856 * t) - 3.289;
		const double L = absAngleMod360(M + (1.916 * sin(Deg2Rad(M))) + (0.02 * sin(Deg2Rad(M*2))) + 282.634);
		double RA = absAngleMod360(Rad2Deg(atan(0.91764 * tan(Deg2Rad(L)))));
		RA += (floor(L/90))*90 - (floor(RA/90))*90;
		RA /= 15;
		const double sinDec = 0.39782 * sin(Deg2Rad(L));
		const double cosDec = cos(asin(sinDec));
		const double cosH = (cos(Deg2Rad(zenith)) - (sinDec * sin(lat))) / (cosDec * cos(lat));
		if(cosH>=-1 && cosH<=1) { // to avoid cases where the sun never rises or never sets
			const double H = (i==0 ? 360 - Rad2Deg(acos(cosH)) : Rad2Deg(acos(cosH))) / 15;
			localT = H + RA - (0.06571 * t) - 6.622 - lngHour + localOffset;
			if (localT < 0) localT += 24;
			else if(localT > 24) localT -= 24;
		} else retVal = i==0 ? SUN_NEVER_RISES : SUN_NEVER_SETS;
		if (i == 0) *riseTime = localT;
		else *setTime = localT;
	}
	return retVal;
}

enum sunriseSunsetCases calcSunriseSunsetWithInternalClockTime(double lat, double lon, double *riseTime, double *setTime) {
	const time_t timestamp = time(NULL); //get current time
	struct tm t;
	if(!gmtime_r(&timestamp, &t)) return EPHEMERIDES_ERROR; //to obtain day of year
	return calcSunriseSunsetDayOfYear(lat,lon,t.tm_yday,config.sunZenith,0,riseTime,setTime); // Times in UTC
}

double absAngleMod360(double angle) { //to put angle in the range between 0 and 360
	if(isinf(angle)) return 360;
	double absangle = fmod(angle, 360);
	if(absangle<0) absangle += 360;
	return absangle;
}

void getClockDateUTC(int *year, int *month, int *day) {
	const time_t timestamp = time(NULL); //get current time
	struct tm t;
	if(gmtime_r(&timestamp, &t)) {
		*year = t.tm_year + 1900;
		*month = t.tm_mon + 1;
		*day = t.tm_mday;
		return;
	}
	printLog("ERROR: unable to get UTC date from internal clock.\n");
}
