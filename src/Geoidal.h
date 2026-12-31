//============================================================================
// Name        : Geoidal.h
// Since       : 24/1/2013
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 31/12/2026
// Description : Header file of Geoidal.c
//============================================================================

#ifndef GEOIDAL_H_
#define GEOIDAL_H_

#include "Common.h"

bool GeoidalOpen(void);
bool GeoidalIsOpen(void);
double GeoidalGetSeparation(const double lat, const double lon);
void GeoidalClose(void);

#endif
