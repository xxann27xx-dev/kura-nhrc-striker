#pragma once

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <string>
#include <unordered_set>

inline std::string normalizeTeamColorName(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (value == "grey") {
        return "gray";
    }
    return value;
}

inline bool isRobotLikeDetectionLabel(const std::string &label)
{
    return normalizeTeamColorName(label) == "opponent";
}

inline std::string gameControllerColorIdToName(uint8_t colorId)
{
    switch (colorId) {
        case 0: return "blue";
        case 1: return "red";
        case 2: return "yellow";
        case 3: return "black";
        case 4: return "white";
        case 5: return "green";
        case 6: return "orange";
        case 7: return "purple";
        case 8: return "brown";
        case 9: return "gray";
        default: return "";
    }
}

inline std::string mapDetectedRobotRole(
    const std::string &detectionLabel,
    const std::string &predictedColor,
    const std::string &fieldColor,
    const std::string &goalkeeperColor,
    bool enabled)
{
    if (!enabled || !isRobotLikeDetectionLabel(detectionLabel)) {
        return "Unknown";
    }

    const std::string robotColor = normalizeTeamColorName(predictedColor);
    const std::string normalizedFieldColor = normalizeTeamColorName(fieldColor);
    const std::string normalizedGoalkeeperColor = normalizeTeamColorName(goalkeeperColor);
    if (robotColor.empty() || normalizedFieldColor.empty() || normalizedGoalkeeperColor.empty()) {
        return "Unknown";
    }

    static const std::unordered_set<std::string> supportedColors = {
        "blue", "red", "yellow", "black", "white",
        "green", "orange", "purple", "brown", "gray"};
    if (supportedColors.find(robotColor) == supportedColors.end()) {
        return "Unknown";
    }

    if (robotColor == normalizedFieldColor || robotColor == normalizedGoalkeeperColor) {
        return "Teammate";
    }
    return "Opponent";
}
