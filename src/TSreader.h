//============================================================================
// Name        : TSreader.h
// Since       : 3/11/2013
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 15/12/2026
// Description : Header of TSreader.c the touch screen reader
//============================================================================

#ifndef TSREADER_H_
#define TSREADER_H_

#include <pthread.h>
#include <barcelona/Barc_ts.h>
#include "Common.h"

bool TSreaderStart(void);
void TSreaderClose(void);
bool TSreaderGetTouch(TS_EVENT *lastTouch);
//short checkBattery(short *batVolt, short *refVolt, short *chargeCurr);

#endif /* TSREADER_H_ */
