#pragma once
#include "driveSettings.h"
#include <array>

std::array<float, 8> calculateWheelSpeeds(const DriveSettings& settings, float forwardVelocity, 
    float leftVelocity, float angularVelocity);
