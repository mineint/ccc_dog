/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef GAMEPAD_MAPPING_HPP
#define GAMEPAD_MAPPING_HPP

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <string>

struct GamepadMapping
{
    std::string profile_name = "ps3";

    int button_a = -1;
    int button_b = -1;
    int button_x = -1;
    int button_y = -1;
    int button_lb = -1;
    int button_rb = -1;
    int button_lstick = -1;
    int button_rstick = -1;

    // 某些手柄的方向键走 buttons[]，某些走 axes[]。
    int button_dpad_up = -1;
    int button_dpad_down = -1;
    int button_dpad_left = -1;
    int button_dpad_right = -1;
    int axis_dpad_x = -1;
    int axis_dpad_y = -1;

    int axis_left_x = 0;
    int axis_left_y = 1;
    int axis_right_x = 2;
};

inline GamepadMapping GetGamepadMappingFromEnv()
{
    GamepadMapping mapping;

    const char* env_value = std::getenv("RL_SAR_GAMEPAD_TYPE");
    std::string profile = env_value != nullptr ? env_value : "ps3";
    std::transform(profile.begin(), profile.end(), profile.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (profile == "xbox" || profile == "f710")
    {
        mapping.profile_name = "xbox";
        mapping.button_a = 0;
        mapping.button_b = 1;
        mapping.button_x = 2;
        mapping.button_y = 3;
        mapping.button_lb = 4;
        mapping.button_rb = 5;
        mapping.button_lstick = 9;
        mapping.button_rstick = 10;
        mapping.axis_dpad_x = 6;
        mapping.axis_dpad_y = 7;
        mapping.axis_left_x = 0;
        mapping.axis_left_y = 1;
        mapping.axis_right_x = 3;
        return mapping;
    }

    // 默认采用常见的 PS3 / DualShock 3 映射：
    // Cross=14, Circle=13, Square=15, Triangle=12
    // L1=10, R1=11, L3=1, R3=2
    // DPad: Up=4, Right=5, Down=6, Left=7
    // Sticks: LX=0, LY=1, RX=2
    mapping.profile_name = "ps3";
    mapping.button_a = 14;      // Cross
    mapping.button_b = 13;      // Circle
    mapping.button_x = 15;      // Square
    mapping.button_y = 12;      // Triangle
    mapping.button_lb = 10;     // L1
    mapping.button_rb = 11;     // R1
    mapping.button_lstick = 1;  // L3
    mapping.button_rstick = 2;  // R3
    mapping.button_dpad_up = 4;
    mapping.button_dpad_right = 5;
    mapping.button_dpad_down = 6;
    mapping.button_dpad_left = 7;
    mapping.axis_left_x = 0;
    mapping.axis_left_y = 1;
    mapping.axis_right_x = 2;
    return mapping;
}

#endif // GAMEPAD_MAPPING_HPP
