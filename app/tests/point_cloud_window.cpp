// SPDX-License-Identifier: MIT
// The scan tools' view helpers (FORK.md): a sliced cloud's answer marked as
// sliced, and the clouds a window selection in the view takes.
#include "UnitTests.hpp"
#include "view/PointCloudWindow.hpp"
#include "view/PointClouds.hpp"

#include <array>
#include <cstdio>
#include <optional>

#include <QJsonObject>
#include <QPointF>
#include <QRectF>
#include <QStringList>

namespace {

int failures = 0;

void check(bool condition, const char* expression, int line) {
  if (!condition) {
    std::fprintf(stderr, "point_cloud_window.cpp:%d: check failed: %s\n", line, expression);
    ++failures;
  }
}

#define CHECK(expr) check((expr), #expr, __LINE__)

void slicedAnswerTests() {
  // A sliced cloud's answer (`point_cloud_points` with `sliced`) is marked.
  QJsonObject answer{{QStringLiteral("name"), QStringLiteral("Scan")}};
  CHECK(!mitcad::pointCloudDrawnOf(answer).sliced);
  answer.insert(QStringLiteral("sliced"), true);
  CHECK(mitcad::pointCloudDrawnOf(answer).sliced);
}

void windowTests() {
  // A window selection takes a cloud (seen from above, a pixel per mm): to
  // the right with all its points inside, to the left with any.
  mitcad::PointCloudDrawn square;
  square.name = QStringLiteral("Square");
  square.points = {0, 0, 0, 10, 0, 0, 10, 10, 0, 0, 10, 0};
  const auto above = [](const std::array<double, 3>& p) -> std::optional<QPointF> { return QPointF(p[0], p[1]); };
  CHECK(mitcad::cloudsInWindow({square}, above, QRectF(-1, -1, 12, 12), false) == QStringList{QStringLiteral("Square")});
  CHECK(mitcad::cloudsInWindow({square}, above, QRectF(-1, -1, 5, 12), false).isEmpty());
  CHECK(mitcad::cloudsInWindow({square}, above, QRectF(-1, -1, 5, 12), true) == QStringList{QStringLiteral("Square")});
  CHECK(mitcad::cloudsInWindow({square}, above, QRectF(20, 20, 5, 5), true).isEmpty());
  // A scan's stray point outside a window to the right is let off: 99 of
  // 100 points in take it, 94 do not.
  mitcad::PointCloudDrawn scan;
  scan.name = QStringLiteral("Scan");
  for (int i = 0; i < 100; ++i) {
    scan.points.insert(scan.points.end(), {static_cast<float>(i % 10), static_cast<float>(i / 10), 0.0F});
  }
  scan.points[0] = 500.0F;
  CHECK(mitcad::cloudsInWindow({scan}, above, QRectF(-1, -1, 12, 12), false) == QStringList{QStringLiteral("Scan")});
  CHECK(mitcad::cloudsInWindow({scan}, above, QRectF(-1, 0.5, 12, 12), false).isEmpty());
}

} // namespace

int pointCloudWindowTests() {
  failures = 0;
  slicedAnswerTests();
  windowTests();
  return failures;
}

MITCAD_UNIT_TEST(pointCloudWindowTests);
