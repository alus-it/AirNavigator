//============================================================================
// Name        : HSI.h
// Since       : 16/9/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 1/1/2027
// Description : Header of HSI.c to manage the Horizontal Situation Indicator
//============================================================================

#ifndef HSI_H_
#define HSI_H_

#include "Common.h"

void HSIinitialize(void);
void HSIfirstTimeDraw(const double direction, const double course, const double cdiMt, const bool onlyDirection, const bool validCrossTrackError, const double bearing);
void HSIupdateDir(const double trueDirectionDeg);
void HSIupdateCDI(const double courseDeg, const double courseDeviationMt, const bool validCrossTrackError, const double bearing);
void HSIdrawVSIscale(const double altFt);
void HSIupdateVSI(const double expectedAltFt);

#endif /* HSI_H_ */
