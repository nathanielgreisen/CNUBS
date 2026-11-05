#ifndef CNUBS_H
#define CNUBS_H

struct Point {
    float x;
    float y;
};

Point evaluateSinglePoint(float u);
float recursion(int i, int degrees, float u);

#endif