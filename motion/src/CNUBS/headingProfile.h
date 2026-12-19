#pragma once
#include "heading.h"
#include "headingTransition.h"
#include <variant>
#include <vector>

using PreparedHeadingMode = std::variant<
    ConstantHeadingSetting, 
    LinearHeadingSetting,
    PreparedHeadingTransition
>;

struct PreparedHeadingRange {
    double endU;
    PreparedHeadingMode mode;
};

class PreparedHeadingProfile {
    public:
        explicit PreparedHeadingProfile(std::vector<PreparedHeadingRange> ranges);

        EvaluatedHeading evaluate(double u) const;

    private:
        std::vector<PreparedHeadingRange> ranges;
};
