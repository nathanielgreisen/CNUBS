#pragma once
#include "CNUBS.h"
#include "heading.h"
#include <vector>

struct SplineSample {
    float u;
    Point position; // in millimeters
    float heading; // in radians
};

std::vector<SplineSample> splinePointVector(const std::vector<Point>& controlPoints, const std::vector<float>& knots, 
    const HeadingSettings& settings, int sampleCount = 101);