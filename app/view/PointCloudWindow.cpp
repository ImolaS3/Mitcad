// SPDX-License-Identifier: MIT
// A window selection over shown point clouds (FORK.md): see
// PointCloudWindow.hpp.
#include "PointCloudWindow.hpp"

#include <algorithm>

namespace mitcad {

std::array<double, 3> pointInDesign(const PointCloudDrawn& cloud, std::size_t i) {
  const float* p = cloud.points.data() + i * 3;
  std::array<double, 3> at{};
  for (std::size_t r = 0; r < 3; ++r) {
    at[r] = cloud.translation[r] + cloud.linear[r][0] * static_cast<double>(p[0]) +
            cloud.linear[r][1] * static_cast<double>(p[1]) + cloud.linear[r][2] * static_cast<double>(p[2]);
  }
  return at;
}

QStringList cloudsInWindow(const std::vector<PointCloudDrawn>& clouds,
                           const std::function<std::optional<QPointF>(const std::array<double, 3>&)>& toWidget,
                           const QRectF& window, bool crossing, std::size_t samples) {
  QStringList taken;
  const QRectF box = window.normalized();
  if (box.isEmpty()) {
    return taken;
  }
  for (const PointCloudDrawn& cloud : clouds) {
    const std::size_t count = cloud.count();
    if (count == 0 || cloud.unmeasured || taken.contains(cloud.name)) {
      continue;
    }
    const std::size_t step = std::max<std::size_t>(1, count / std::max<std::size_t>(1, samples));
    // Dragged to the left: any point in. To the right: nearly all of them,
    // since a scan keeps a few stray points far from the rest that a
    // window drawn around what is seen leaves out.
    std::size_t sampled = 0;
    std::size_t inside = 0;
    for (std::size_t i = 0; i < count; i += step) {
      const std::optional<QPointF> at = toWidget(pointInDesign(cloud, i));
      ++sampled;
      if (at && box.contains(*at)) {
        ++inside;
        if (crossing) {
          break;
        }
      }
    }
    const bool taker = crossing ? inside > 0 : static_cast<double>(inside) >= kWindowShare * static_cast<double>(sampled);
    if (taker) {
      taken << cloud.name;
    }
  }
  return taken;
}

} // namespace mitcad
