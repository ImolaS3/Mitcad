// SPDX-License-Identifier: MIT
// A window selection in the view over the shown point clouds (FORK.md):
// point clouds are never picked there, so MainWindowScanTools.cpp asks
// which ones a window takes and selects their Browser rows.
#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include <QPointF>
#include <QRectF>
#include <QStringList>

#include "view/PointClouds.hpp"

namespace mitcad {

// A point of a drawn cloud in the design (its transform applied).
std::array<double, 3> pointInDesign(const PointCloudDrawn& cloud, std::size_t i);
// The clouds a window selection in the view takes (point clouds are
// otherwise never picked): dragged to the left (`crossing`), one with any
// of its points in the window; dragged to the right, one with nearly all
// of them in it (kWindowShare: a scan's few stray points are let off).
// `toWidget` gives a design point's place in the view's pixels (none:
// behind the camera). A large cloud is tested on every n-th point, at most
// `samples` of them.
inline constexpr double kWindowShare = 0.95;
QStringList cloudsInWindow(const std::vector<PointCloudDrawn>& clouds,
                           const std::function<std::optional<QPointF>(const std::array<double, 3>&)>& toWidget,
                           const QRectF& window, bool crossing, std::size_t samples = 20000);

} // namespace mitcad
