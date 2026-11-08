#pragma once

#include "editor/motion/QuarticCNUBS.hpp"

namespace cnubs {

enum class HeadingMode { Constant, Tangent, Linear, Lock };
const char* headingModeName(HeadingMode mode);
const char* headingModeId(HeadingMode mode);
bool parseHeadingMode(const std::string& id, HeadingMode& mode);

// Sections cover the whole u domain, in order. Each start is the previous end.
struct HeadingSection {
    double endU{1.0};
    HeadingMode mode{HeadingMode::Tangent};
    double endHeadingDeg{0.0}; // Linear: desired heading at endU (shortest turn).
    Vec2 target{0.0, 0.0};     // Lock: fixed field point, in inches.
    double tangentOffsetDeg{0.0};
};

struct HeadingPlan {
    double initialHeadingDeg{0.0}; // Used by the first Constant or Linear section.
    std::vector<HeadingSection> sections{HeadingSection{}};
};

struct HeadingSample {
    double angle{0.0};  // Unwrapped radians.
    double first{0.0};  // d theta / du, NOT angular velocity.
    double second{0.0}; // d² theta / du², NOT angular acceleration.
};

// Compiled once after editing, shared by inspector/playback/export. Geometry is
// unchanged. Tangent/lock entries blend smoothly; constant/linear remain exact.
class HeadingProfile {
public:
    HeadingProfile() = default;
    HeadingProfile(const QuarticCNUBS& spline, const HeadingPlan& plan);

    [[nodiscard]] bool valid() const { return m_error.empty() && !m_pieces.empty(); }
    [[nodiscard]] const std::string& error() const { return m_error; }
    [[nodiscard]] HeadingSample evaluate(double u) const;
    // Exact constant/linear joins can require a stop when time is added later.
    [[nodiscard]] const std::vector<double>& requiredStops() const { return m_requiredStops; }
    [[nodiscard]] static double entryBlendEnd(double start, double end);

private:
    struct Piece {
        double start{}, end{}, blendEnd{};
        HeadingSection section;
        double startAngle{}, endAngle{};
        HeadingSample correction;
        std::vector<double> referenceU, referenceAngle;
    };
    QuarticCNUBS m_spline;
    std::vector<Piece> m_pieces;
    std::string m_error;
    std::vector<double> m_requiredStops;

    [[nodiscard]] HeadingSample raw(const Piece& piece, double u) const;
    [[nodiscard]] HeadingSample evaluatePiece(const Piece& piece, double u) const;
    [[nodiscard]] Vec2 direction(const Piece& piece, double u, int order = 0) const;
    bool buildReferences(Piece& piece);
};

} // namespace cnubs
