//============================================================================
// Name        : SiRFparser.h
// Since       : 6/7/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 18/12/2026
// Description : Parses SiRF messages from a GPS device
//============================================================================

#ifndef SIRFPARSER_H_
#define SIRFPARSER_H_

#define SIRF_BUFFER_SIZE        1034

void SiRFparserProcessBuffer(const unsigned char* buf, long timestamp, int redBytes);

#endif
