//============================================================================
// Name        : AirCalc.c
// Since       : 19/2/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 31/12/2026
// Description : Collection of functions for air navigation calculation
//============================================================================

//Useful functions:  Verify not getting NaN:      if(isnan(number))
//                   Verify not getting infinity: if(isinf(number))

#include <math.h>
#include "AirCalc.h"

// Common calculation constants
const double TWO_PI = M_PI * 2;
const double SIXTYTH = 1.0 / 60;
const int MILE_FT = 5280; //1 Mile = 5280 Ft (1760 Yards)

// Internal AirCalc calculation constants
static const double TWO             = 2.0;
static const int    EARTH_RADIUS_KM = 6371;
static const double EARTH_RADIUS_MI = 3958.755865744;
static const int    EARTH_RADIUS_M  = 6371000;
static const double NM_KM           = 1.852;    //1 Knots = 1.852 Km/h
static const double NM_M            = 1852.0;   //1 NM = 1852 m
static const double MILE_KM         = 1.609344; //1 Mile = 1.609344 Km
static const double FT_M            = 0.3048;   //1 Ft = 0.3048 m
static const double FTMIN_MSEC      = 0.00508;  //1 Ft/min = 0.00508 m/s
static const double YARD_M          = 0.9144;   //1 yard = 0.9144 m (3 Ft)
static const double SEC_HOUR        = 1.0 / 3600.0;
static const double DEG2RAD         = M_PI / 180;
static const double RAD2DEG         = 180.0 / M_PI;
static const double RAD2NM          = (180.0 * 60) / M_PI;

double Km2Nm(const double valueKmh) {
	return valueKmh/NM_KM;
}

double Nm2Km(const double valueNm) {
	return valueNm*NM_KM;
}

double Km2Miles(const double valueKm) {
	return valueKm/MILE_KM;
}

double Miles2Km(const double valueMiles) {
	return valueMiles*MILE_KM;
}

double m2Ft(const double valueMt) {
	return valueMt/FT_M;
}

double Ft2m(const double valueFt) {
	return valueFt*FT_M;
}

double m2Nm(const double valueMt) {
	return valueMt/NM_M;
}

double Kmh2ms(const double valueKmh) {
	return valueKmh/3.6;
}

double ms2Kmh(const double valueMs) {
	return valueMs*3.6;
}

double FtMin2ms(const double valueFtMin) {
	return valueFtMin*FTMIN_MSEC;
}

double ms2FtMin(const double valueMs) {
	return valueMs/FTMIN_MSEC;
}

double calcTotalSpeed(const double hSpeed, const double vSpeed) {
	return sqrt(pow(hSpeed,TWO)+pow(vSpeed,TWO));
}

double degMin2decimal(const int deg, const double min) {
	return deg + min*SIXTYTH;
}

double degMinSec2decimal(const int deg, const int min, const double sec) {
	return deg + min*SIXTYTH + sec*SEC_HOUR;
}

double latDegMin2rad(const int degrees, const double minutes, const bool N) {
	return (N? degMin2decimal(degrees, minutes): -degMin2decimal(degrees, minutes))*DEG2RAD; //North latitudes positive
}

double lonDegMin2rad(const int degrees, const double minutes, const bool E) {
	return (E? -degMin2decimal(degrees, minutes): degMin2decimal(degrees, minutes))*DEG2RAD; //Here we consider East longitudes as negative
}

double latDegMinSec2rad(const int deg, const int min, const double sec, const bool N) {
	return (N? degMinSec2decimal(deg, min, sec): -degMinSec2decimal(deg, min, sec))*DEG2RAD;
}

double lonDegMinSec2rad(const int deg, const int min, const double sec, const bool E) {
	return (E? -degMinSec2decimal(deg, min, sec): degMinSec2decimal(deg, min, sec))*DEG2RAD;
}

double absAngle(const double angle) { //to put angle in the range between 0 and 2PI
	if(isinf(angle)) return TWO_PI;
	double absangle = fmod(angle,TWO_PI);
	if(absangle < 0) absangle += TWO_PI;
	return absangle;
}

//double calcRhumbLineRoute(const double lat1, const double lon1, const double lat2, const double lon2, double *d) { //Loxodrome: not used
//TOL is a small number of order machine precision- say 1e-15 (here 1e-16).
//this is used in calcRhumbLineRoute to avoid 0/0 indeterminacy on E-W courses.
//#define SQRT_TOL 1e-8 //sqrt(TOL)=sqrt(1e-16)=1e-8 (6.4 cm)
//	double dlon_W=absAngle(lon2-lon1);
//	double dlon_E=absAngle(lon1-lon2);
//	double dphi=log(tan(lat2/TWO+M_PI_4)/tan(lat1/TWO+M_PI_4));
//	double q,tc;
//	if(fabs(lat2-lat1)>SQRT_TOL) q=(lat2-lat1)/dphi;
//	else q=cos(lat1);
//	if(dlon_W<dlon_E) { // Westerly rhumb line is the shortest
//		tc=absAngle(atan2(-dlon_W,dphi));
//		*d=sqrt(pow(q,TWO)*pow(dlon_W,TWO)+pow(lat2-lat1,TWO));
//	} else {
//		tc=absAngle(atan2(dlon_E,dphi));
//		*d=sqrt(pow(q,TWO)*pow(dlon_E,TWO)+pow(lat2-lat1,TWO));
//	}
//	return tc;
//}

double calcGreatCircleRoute(const double lat1, const double lon1, const double lat2, const double lon2, double *d) { //Ortodrome
	*d = calcAngularDist(lat1,lon1,lat2,lon2);
	if(lat1+lat2 == 0 && fabs(lon1-lon2) == M_PI && fabs(lat1) != M_PI_2) return 0; //Course between antipodal points is undefined!
	if(d == 0 || lat1 == -M_PI_2) return TWO_PI; // distance null or starting from S pole
	if(lat1 == M_PI_2) return M_PI; //starting from N pole
	if(lon1 == lon2) {
		if(lat1 > lat2) return M_PI;
		else return TWO_PI;
	}
	double tc = acos((sin(lat2)-sin(lat1)*cos(*d))/(sin(*d)*cos(lat1)));
	if(sin(lon2-lon1) > 0) tc = TWO_PI-tc;
	return tc;
}

double calcGreatCircleCourse(const double lat1, const double lon1, const double lat2, const double lon2) { //not require pre-computation of distance
	if(lat2 == M_PI_2) return TWO_PI; //we are going to N pole
	if(lat2 == -M_PI_2) return M_PI; //we are going to S pole
	if(lon1 == lon2) return lat1 > lat2 ? M_PI : TWO_PI;
	return absAngle(atan2(sin(lon1-lon2)*cos(lat2),cos(lat1)*sin(lat2)-sin(lat1)*cos(lat2)*cos(lon1-lon2)));
}

double calcGreatCircleFinalCourse(const double lat1, const double lon1, const double lat2, const double lon2) {
	return absAngle(calcGreatCircleCourse(lat2,lon2,lat1,lon1)+M_PI);
}

double calcAngularDist(const double lat1, const double lon1, const double lat2, const double lon2) {
	return acos(sin(lat1)*sin(lat2)+cos(lat1)*cos(lat2)*cos(lon1-lon2));
}

double calcSmallAngularDist(const double lat1, const double lon1, const double lat2, const double lon2) { //less subject to rounding error for short distances
	return TWO*asin(sqrt(pow(sin((lat1-lat2)/TWO),TWO)+cos(lat1)*cos(lat2)*pow(sin((lon1-lon2)/TWO),TWO)));
}

double Rad2Km(const double rad) {
	return rad*EARTH_RADIUS_KM;
}

double Km2Rad(const double km) {
	return km/EARTH_RADIUS_KM;
}

double Rad2m(const double rad) {
	return rad*EARTH_RADIUS_M;
}

double m2Rad(const double mt) {
	return mt/EARTH_RADIUS_M;
}

double Rad2Mi(const double rad) {
	return rad*EARTH_RADIUS_MI;
}

double Rad2Nm(const double rad) {
	return rad*RAD2NM;
}

double Rad2Deg(const double rad) {
	return rad*RAD2DEG;
}

double Deg2Rad(const double deg) {
	return deg*DEG2RAD;
}

bool calcIntermediatePoint(const double lat1, const double lon1, const double lat2, const double lon2, const double atd, const double d, double *latI, double *lonI) {
	if(atd > d) return false;
	const double A = sin(d-atd)/sin(d);
	const double B = sin(atd)/sin(d);
	const double x = A*cos(lat1)*cos(lon1)+B*cos(lat2)*cos(lon2);
	const double y = A*cos(lat1)*sin(lon1)+B*cos(lat2)*sin(lon2);
	const double z = A*sin(lat1)+ B*sin(lat2);
	*latI = atan2(z,sqrt(pow(x,TWO)+pow(y,TWO)));
	*lonI = atan2(y,x);
	return true;
}

bool isAngleBetween(double low, double angle, double hi) {
	if(low == TWO_PI) low = 0;
	if(hi == 0) hi = TWO_PI;
	if(low > hi) {
		hi += TWO_PI;
		if(0 <= angle && angle <= M_PI) angle += TWO_PI;
	}
	return(low <= angle && angle <= hi);
}

double calcGCCrossTrackError(const double lat1, const double lon1, const double lon2, const double latX, const double lonX, const double course12, double *atd) {
	double dist1X,xtd; //positive XTD means right of course, negative means left
	double course1X = calcGreatCircleRoute(lat1,lon1,latX,lonX,&dist1X);
	if(lat1 != M_PI_2 && lat1 != -M_PI_2) xtd = asin(sin(dist1X)*sin(course1X-course12));
	else { //If the point 1 is the N or S Pole replace crs_1X-crs_12 with lonX-lon2 or lon2-lonX, respectively
		double diff;
		if(lat1 == M_PI_2) diff = lonX-lon2;
		else diff = lon2-lonX;
		xtd = asin(sin(dist1X)*sin(diff));
	}
	if(isAngleBetween(course12+M_PI_4,course1X,course12+M_PI)) *atd = -acos(cos(dist1X)/cos(xtd));
	else *atd = acos(cos(dist1X)/cos(xtd)); //to have cos(xtd)=0 xtd=PI so we are terribly out of track, in this case doesn't matter to have a NaN
	//For very short distances
	// *atd=asin(sqrt(pow(sin(dist1X),TWO)-pow(sin(xtd),TWO))/cos(xtd));
	return xtd;
}

void convertDecimal2DegMin(const double dec, int *deg, double *min) {
	*deg = (int)floor(dec);
	*min = (dec-*deg)/SIXTYTH;
}

void convertDecimal2DegMinSec(const double dec, int *deg, int *min, double *sec) {
	double decimalMin;
	convertDecimal2DegMin(dec,deg,&decimalMin);
	*min = (int)floor(decimalMin);
	*sec = (decimalMin-*min)/SIXTYTH;
}

void convertRad2DegMinSec(const double rad, int *deg, int *min, double *sec) {
	convertDecimal2DegMinSec(Rad2Deg(rad),deg,min,sec);
}

void convertTimestamp2HourMinSec(const double timestamp, int *hour, int *min, double *sec) {
	*hour = (int)floor(timestamp/3600);
	const double temp = timestamp-(*hour)*3600;
	*min = (int)floor(temp/60);
	*sec = temp-(*min)*60;
}

double calcWindDirSpeed(const double crs, const double hd, const double tas, const double gs, double *ws) {
	const double diffSpeed = tas-gs;
	const double diffAngle = hd-crs;
	*ws = sqrt(pow(diffSpeed,TWO)+4*tas*gs*pow(sin(diffAngle/TWO),TWO));
	const double wd = crs+atan2(tas*sin(diffAngle),tas*cos(diffAngle)-gs); //assumes atan2(y,x), reverse arguments if your implementation has atan2(x,y) )
	return absAngle(wd);
}

bool calcHeadingGroundSpeed(const double crs, const double wd, const double tas, const double ws, double *hd, double *gs) {
	const double diffAngle = wd-crs;
	const double swc = (ws/tas)*sin(diffAngle);
	if(fabs(swc) > 1) return false; //course cannot be flown! wind too strong
	else {
		*hd = crs+asin(swc);
		*hd = absAngle(*hd);
		*gs = tas*sqrt(1-pow(swc,TWO))-ws*cos(diffAngle);
		if(*gs < 0) return 0;  //course cannot be flown-- wind too strong
	}
	return true;
}

double calcCourseGroundSpeed(const double hd, const double wd, const double tas, const double ws, double *gs) {
	const double diffAngle = hd-wd;
	*gs = sqrt(pow(ws,TWO)+pow(tas,TWO)-TWO*ws*tas*cos(diffAngle));
	const double wca = ws < tas? asin((ws/(*gs))*sin(diffAngle)): //if the wind correction angle is less than 90 degrees
		atan2(ws*sin(diffAngle),tas-ws*cos(diffAngle)); //general case formula
	return absAngle(hd+wca);
}

void calcHeadCrossWindComp(const double ws, const double wd, const double rd, double *hw, double *xw) {
	const double diffAngle = wd-rd;
	*hw = ws*cos(diffAngle);	//tailwind negative
	*xw = ws*sin(diffAngle);	//positive=wind from right
}

void calcBisector(double currCourse, const double nextCourse, double *bisector, double *bisectorOpposite) {
	currCourse = absAngle(currCourse+M_PI); //to see the direction from current WP
	double diff = currCourse-nextCourse; //angle between the directions
	if(diff > 0) { //positive difference: the internal angle in on the right
		diff = absAngle(diff);
		*bisector = absAngle(currCourse-diff/TWO);
	} else { //negative difference: the internal angle is on the left
		diff = absAngle(-diff);
		*bisector = absAngle(currCourse+diff/TWO);
	}
	*bisectorOpposite = absAngle(*bisector+M_PI);
}

bool bisectorOverpassed(const double currCourse, const double actualCurrCourse, const double bisector1, const double bisector2) {
	if(absAngle(currCourse-bisector1) < M_PI) //if currCourse is between bisector1 and bisector2 (bisector1 used as 0)
		return isAngleBetween(bisector2,actualCurrCourse,bisector1);
	else //currCourse is between bisector2 and bisector1
		return isAngleBetween(bisector1,actualCurrCourse,bisector2);
}

double absAngleMod360(const double angle) { //to put angle in the range between 0 and 360
	if(isinf(angle)) return 360;
	double absangle = fmod(angle, 360);
	if(absangle<0) absangle += 360;
	return absangle;
}
