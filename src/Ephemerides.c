//============================================================================
// Name        : Ephemerides.c
// Since       : 2/8/2014
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 18/12/2026
// Description : Functions to manage sunrise and sunset times
//============================================================================

#include <math.h>
#include <stdlib.h>
#include <time.h>
#include <pthread.h>
#include "Ephemerides.h"
#include "AirCalc.h"
#include "Common.h"
#include "Configuration.h"
#include "GPSreceiver.h"

struct EphemeridesData {
	enum sunriseSunsetCases situation;
	int sunriseHour;
	int sunsetHour;
	int sunriseMin;
	int sunsetMin;
	float sunriseSec;
	float sunsetSec;
};

static double absAngleMod360(double angle);

static struct EphemeridesStruct {
	struct EphemeridesData departure;
	struct EphemeridesData currentPosition;
	struct EphemeridesData destination;
} Ephemerides;

enum sunriseSunsetCases calcSunriseSunset(double lat, double lon, int day, int month, int year, double zenith, int localOffset, double *riseTime, double *setTime) {
	const int dayOfYear = floor(275*month/9)-(floor((month+9)/12)*(1+floor((year-4*floor(year/4)+2)/3)))+day-30;
	return calcSunriseSunsetDayOfYear(lat, lon, dayOfYear, zenith, localOffset, riseTime, setTime);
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
	struct tm time_str;
	long timestamp = time(NULL); //get current time
	time_str = *localtime(&timestamp); //to obtain day, month, year, hour and minute	
	printLog("Date according to internal clock: %2d/%02d/%04d\n", time_str.tm_mday, time_str.tm_mon+1, time_str.tm_year+1900);
	return calcSunriseSunsetDayOfYear(lat,lon,time_str.tm_yday,config.sunZenith,config.timeZone,riseTime,setTime);
}

void calcFlightPlanEphemerides(double lat, double lon, bool isDeparture) {
	double riseTime, setTime;
	if(gps.fixMode > MODE_NO_FIX) {
		//TODO: can we avoid to lock the mutex here?
		pthread_mutex_lock(&gps.mutex);
		calcSunriseSunset(lat,lon,gps.day,gps.month,gps.year,config.sunZenith,0,&riseTime,&setTime);
		pthread_mutex_unlock(&gps.mutex);
	}
	else calcSunriseSunsetWithInternalClockTime(lat,lon,&riseTime,&setTime);
	if(isDeparture) {
		//Ephemerides.departurePresent=true;
		convertDecimal2DegMinSec(riseTime,&Ephemerides.departure.sunriseHour,&Ephemerides.departure.sunriseMin,&Ephemerides.departure.sunriseSec);
		convertDecimal2DegMinSec(setTime,&Ephemerides.departure.sunsetHour,&Ephemerides.departure.sunsetMin,&Ephemerides.departure.sunsetSec);
	} else {
		convertDecimal2DegMinSec(riseTime,&Ephemerides.destination.sunriseHour,&Ephemerides.destination.sunriseMin,&Ephemerides.destination.sunriseSec);
		convertDecimal2DegMinSec(setTime,&Ephemerides.destination.sunsetHour,&Ephemerides.destination.sunsetMin,&Ephemerides.destination.sunsetSec);
	}
}

double absAngleMod360(double angle) { //to put angle in the range between 0 and 360
	if (isinf(angle)) return 360;
	double absangle = fmod(angle, 360);
	if (absangle<0) absangle += 360;
	return absangle;
}
