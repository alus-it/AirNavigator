//============================================================================
// Name        : NMEAparser.h
// Since       : 9/2/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 18/12/2026
// Description : Parses NMEA sentences from a GPS device
//============================================================================

#ifndef NMEAPARSER_H_
#define NMEAPARSER_H_

extern const unsigned long NMEA_BUFFER_SIZE;

void NMEAparserProcessBuffer(const unsigned char* buf, int redBytes);

#endif
