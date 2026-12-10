/**
 * main.h — VeloLib competition template umbrella header.
 * PROS requires this to sit in include/ ; it pulls the SDK + VeloLib.
 */
#ifndef _PROS_MAIN_H_
#define _PROS_MAIN_H_

#include "api.h"          // PROS kernel umbrella (pros/*)
#include "velolib/api.hpp" // VeloLib public surface

// Shared between main.cpp translation units:
int selectorAuton();       // chosen via brain buttons in initialize()

#endif // _PROS_MAIN_H_
