#include "editor/motion/PathEditing.hpp"
#include "CNUBS/pathing.h"
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace cnubs;
namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
void close(double actual, double expected, double tolerance, const char* message) {
    require(std::abs(actual - expected) <= tolerance, message);
}
void geometry() {
    const std::vector<Vec2> points{{-40,0},{-25,30},{0,-10},{20,35},{40,0},{55,10}};
    const std::vector<double> knots{2,2,2,2,2,3,6,6,6,6,6};
    QuarticCNUBS spline(points, knots);
    const std::vector<Point> motionPoints{{-40,0},{-25,30},{0,-10},{20,35},{40,0},{55,10}};
    const std::vector<float> motionKnots{0,0,0,0,0,.25f,1,1,1,1,1};
    const auto samples = spline.sampleByParameter(20);
    const auto reference = splinePointVector(motionPoints, motionKnots, ConstantHeadingSetting{0}, 21);
    require(samples.size() == reference.size(), "Intervals convert to sample count");
    for (int i = 0; i <= 20; ++i) {
        const double u = 2 + 4 * i / 20.0;
        const auto position = spline.evaluate(u);
        const auto derivative = elaluateDerivative(motionPoints, motionKnots, static_cast<float>(i / 20.0));
        close(position.x, reference[i].position.x, 1e-5, "Position uses motion library");
        close(samples[i].position.y, reference[i].position.y, 1e-5, "Samples use motion library");
        close(samples[i].u, u, 1e-12, "Original parameter domain retained");
        close(spline.derivative(u, 1).x, derivative.x / 4.0, 1e-6, "Derivative domain scaling");
        close(spline.basisSum(u), 1, 1e-6, "Motion basis partition");
    }
    const auto before = spline.evaluate(3.5);
    require(spline.insertKnot(4), "Knot insertion retained");
    require(spline.evaluate(3.5).distanceTo(before) < 1e-4, "Insertion preserves curve");
    require(PathEditing::addPoint(spline, KnotMode::OpenUniform, 2, {5,5}), "Point addition retained");
    require(PathEditing::removePoint(spline, KnotMode::OpenUniform, 2), "Point removal retained");
    require(spline.isValid(), "Motion cache follows edits");
    QuarticCNUBS line({{0,0},{25,0},{50,0},{75,0},{100,0}},
                      KnotGenerator::generateOpenUniform(5, 2, 6));
    close(line.derivative(3, 1).x, 25, 1e-6, "Linear derivative");
    close(line.derivative(3, 2).length(), 0, 1e-6, "Acceleration retained");
    close(line.derivative(3, 3).length(), 0, 1e-6, "Jerk retained");
    close(line.totalArcLength(), 100, 1e-4, "Arc length retained");
    require(line.sampleByArcLength(20).size() == 21, "Arc-length sample count retained");
    QuarticCNUBS quartic({{0,0},{25,0},{50,0},{75,0},{100,100}},
                         KnotGenerator::generateOpenUniform(5, 2, 6));
    close(quartic.derivative(4, 1).y, 12.5, 1e-6, "Curved first derivative scaling");
    close(quartic.derivative(4, 2).y, 18.75, 1e-6, "Curved second derivative scaling");
    close(quartic.derivative(4, 3).y, 18.75, 1e-6, "Curved third derivative scaling");
    close(quartic.derivative(6, 2).y, 75, 1e-6, "Endpoint acceleration");
    close(quartic.derivative(6, 3).y, 37.5, 1e-6, "Endpoint jerk");
}
void headings() {
    QuarticCNUBS spline;
    const double radians = std::numbers::pi / 180;
    for (auto mode : {HeadingMode::Constant, HeadingMode::Linear, HeadingMode::Tangent, HeadingMode::Lock}) {
        HeadingPlan plan;
        plan.initialHeadingDeg = 30;
        plan.sections = {{1, mode, 90, {0,60}, 15}};
        HeadingProfile profile(spline, plan);
        require(profile.valid(), "All motion heading modes supported");
        const double u = .4;
        const auto point = spline.evaluate(u), derivative = spline.derivative(u, 1);
        double expected = 0;
        switch (mode) {
        case HeadingMode::Constant: expected = constantHeading({30}); break;
        case HeadingMode::Linear: expected = linearHeading({30,90}, .4f); break;
        case HeadingMode::Tangent: expected = tangentHeading({15}, static_cast<float>(derivative.x), static_cast<float>(derivative.y)); break;
        case HeadingMode::Lock: expected = lockHeading({{0,60}}, {static_cast<float>(point.x), static_cast<float>(point.y)}); break;
        }
        close(std::remainder(profile.evaluate(u).angle - expected * radians, 2 * std::numbers::pi),
              0, 1e-6, "Motion degrees convert to visualizer radians");
    }
    QuarticCNUBS stationary({{0,0},{0,0},{0,0},{0,0},{0,0}}, KnotGenerator::generateOpenUniform(5));
    require(!HeadingProfile(stationary, HeadingPlan{}).valid(), "Undefined tangent remains an editor error");
}
}
int main() {
    try { geometry(); headings(); std::cout << "Motion adapter integration passed.\n"; }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
