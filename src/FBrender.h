//============================================================================
// Name        : FBrender.h
// Since       : 8/7/2011
// Author      : Alberto Realis-Luc <alberto.realisluc@gmail.com>
// Web         : https://www.alus.it/airnavigator/
// Copyright   : (C) 2010 Alberto Realis-Luc
// License     : GNU GPL v2
// Repository  : https://github.com/alus-it/AirNavigator.git
// Last change : 31/12/2026
// Description : Header of FBrender.c the FrameBuffer renderer
//============================================================================

#ifndef FBRENDER_H_
#define FBRENDER_H_

#include "Common.h"

extern struct screenConfig {
	int height,width; //size of screen in pixel
} screen;

int FBrenderBpp(void);
void FBrenderFlush(void);
bool FBrenderOpen(void);
void FBrenderClose(void);
void FBrenderClear(const int aFromY, const int aNrLines, const unsigned short aColor);
void FBrenderBlitCharacter(const int x, const int y, const unsigned short aColor, const unsigned short aBackColor, char character);
void FBrenderBlitCharacterItalic(const int x, const int y, const unsigned short aColor, const unsigned short aBackColor, char character);
int FBrenderBlitText(int x, int y, const unsigned short aColor, const unsigned short aBackColor, const bool italic, const char* const args, ...);
void FBrenderPutPixel(const int x, const int y, const unsigned short color);
void DrawHorizontalLine(int X, const int Y, const int width, const unsigned short color);
void FillCircle(const int cx, const int cy, const int aRad, const unsigned short color);
void PutLinePoint(const int x, const int y, const unsigned short color, const int width);
void DrawTwoPointsLine(const int ax, const int ay, const int bx, const int by, const unsigned short color);
void FillRect(const int ulx, const int uly, const int drx, const int dry, const unsigned short color);
void DrawButton(const int x, const int y, const bool active, const char* const label, ...);
//void FillTriangle(int ax, int ay, int bx, int by, int cx, int cy, unsigned short color);
//void FillQuadrangle(int ax, int ay, int bx, int by, int cx, int cy, int dx, int dy, unsigned short color);
void PrintPosition(const int latD, const int latM, const double latS, const short N, const int lonD, const int lonM, const double lonS, const short E);
void PrintSpeed(const double speedKmh, const double speedKnots);
void PrintAltitude(const double altMt, const double altFt);
//void PrintVerticalSpeed(double FtMin);
//void PrintTurnRate(double DegMin);
void PrintDate(const int day, const int month, const int year);
void PrintTime(const int hour, const int minute, const float second, const short warning);
void PrintSunriseSunsetTimes(const int riseH, const int riseM, const double riseS, const int setH, const int setM, const double setS, const int hDiff, const int mDiff, const double sDiff, const char * const dest);
void PrintFixMode(const int fixMode);
void PrintNumOfSats(const int activeSats, const int satsInView);
//void PrintDiluitions(float pDiluition, float hDiluition, float vDiluition);
void PrintNavStatus(const int navStatus, const char* const WPname);
void PrintNavTrackATD(const double atdRad);
void PrintNavRemainingDistWP(const double dist, const double averageSpeed, const double hours);
void PrintNavRemainingDistDST(const double dist, const double averageSpeed, double hours);
void PrintNavDTG(const double distRad);

#endif /* FBRENDER_H_ */
