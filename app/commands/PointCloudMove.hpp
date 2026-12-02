// SPDX-License-Identifier: MIT
#pragma once

// Move Point Cloud with handles (FORK.md; app/COMMANDS.md "Move Point Cloud
// with handles"): MitCad's Move Point Cloud given Free Move's arrows and
// rings, so that a scan is dragged and turned with the mouse, the cloud
// drawn where it goes while the panel is open.

#include "../framework/Command.hpp"
#include "PointCloudTools.hpp"

#include <array>

#include <QJsonObject>

namespace mitcad {

class DocumentHost;

// MitCad's definition (`base`: its id, name, icon, texts and `load`) with
// the fork's inputs, handles, preview and build.
CommandDef pointCloudMoveCommand(DocumentHost& host, const CommandDef& base, ChosenCloud chosen);

// The motion a panel describes, about the middle of the cloud's box
// (`middle`): turned about X, then Y, then Z, then moved by `distances`
// (mm, design axes; angles in radians). {linear (row by row), translation}
// in the design.
QJsonObject pointCloudMotion(const std::array<double, 3>& middle, const std::array<double, 3>& distances,
                             const std::array<double, 3>& angles);

} // namespace mitcad
