// SPDX-License-Identifier: MIT
#pragma once

// Slice Point Cloud (app/COMMANDS.md "Slice Point Cloud"; commands.md
// "Point cloud slices"): a point cloud shown only within thin slabs about a
// plane, one, several parallel ones or several turned about an axis, so
// that a section of a scan can be traced in a sketch on that plane.
// Registered by MainWindow::registerPointCloudCommands after the point
// cloud tools.

#include "../framework/Command.hpp"
#include "PointCloudTools.hpp"

namespace mitcad {

class DocumentHost;

CommandDef pointCloudSliceCommand(DocumentHost& host, ChosenCloud chosen);

} // namespace mitcad
