// SPDX-License-Identifier: MIT
#pragma once

// Align Point Cloud to Origin (FORK.md; app/COMMANDS.md "Align Point Cloud
// to Origin"): squares a scan to the design's origin by clicks on its
// points. A flat area clicked becomes the XY plane, the scan standing on
// it; a side face, a round face or two points set the X axis; the middle
// of the scan or a picked point goes to the origin. The cloud is drawn
// where it goes while the panel is open; OK is one `move_point_cloud`.

#include "../framework/Command.hpp"
#include "PointCloudTools.hpp"

namespace mitcad {

class DocumentHost;

CommandDef pointCloudOriginCommand(DocumentHost& host, ChosenCloud chosen);

} // namespace mitcad
