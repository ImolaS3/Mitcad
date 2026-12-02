// SPDX-License-Identifier: MIT
// The scan tools' own MainWindow members (FORK.md): Insert Points handing a
// scan's file to Insert > Point Cloud, a window selection in the view
// selecting the point clouds it takes, and Slice Point Cloud's slabs
// (commands/PointCloudSlice.cpp) drawn over their clouds. Kept apart from
// MainWindowPointClouds.cpp so that MitCad's own file changes little.
#include "MainWindow.hpp"

#include <array>
#include <exception>
#include <optional>
#include <utility>
#include <vector>

#include <QDir>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QStringList>
#include <QtLogging>

#include <gp_Pnt.hxx>

#include "browser/BrowserController.hpp"
#include "framework/CommandRegistry.hpp"
#include "framework/Dialogs.hpp"
#include "framework/Json.hpp"
#include "view/PointCloudWindow.hpp"
#include "view/PointClouds.hpp"

namespace mitcad {

bool MainWindow::insertPointCloudFile(const QString& path) {
  if (m_mode != Mode::Idle || !canChangeModel()) {
    return false;
  }
  const CommandDef* def = m_registry->find(QStringLiteral("insert.point_cloud"));
  if (def == nullptr) {
    return false;
  }
  startFeatureCommand(*def);
  qDebug().noquote() << QStringLiteral("Insert Points: %1 handed to Point Cloud").arg(QFileInfo(path).fileName());
  return chooseInCommand(QStringLiteral("insert.point_cloud"), QStringLiteral("file"), QDir::toNativeSeparators(path));
}

bool MainWindow::insertScanPoints(const QString& path) {
  // A scan's file is a point cloud, not a sketch's points: Insert > Point
  // Cloud takes it.
  static const QStringList scans{QStringLiteral("ply"), QStringLiteral("asc"), QStringLiteral("xyz"),
                                 QStringLiteral("pts")};
  if (!scans.contains(QFileInfo(path).suffix().toLower())) {
    return false;
  }
  if (!insertPointCloudFile(path)) {
    sheetWarning(this, tr("Insert Points"),
                 tr("%1 is a point cloud. Finish the sketch or command that is open, then use "
                    "Insert › Point Cloud.")
                     .arg(QFileInfo(path).fileName()));
  }
  return true;
}

void MainWindow::selectPointCloudsInWindow(const QStringList& kept) {
  std::vector<PointCloudDrawn> shown;
  for (const QString& name : shownPointClouds(m_snapshot.pointClouds)) {
    if (m_pointCloudPoints.contains(name)) {
      shown.push_back(m_pointCloudPoints.value(name));
    }
  }
  const QStringList taken =
      shown.empty() ? QStringList()
                    : cloudsInWindow(
                          shown,
                          [this](const std::array<double, 3>& p) -> std::optional<QPointF> {
                            return m_viewer->toWidgetF(gp_Pnt(p[0], p[1], p[2]));
                          },
                          m_viewer->lastWindow(), m_viewer->lastWindowCrossing());
  QStringList next = kept;
  for (const QString& name : taken) {
    if (!next.contains(name)) {
      next << name;
    }
  }
  setSelectedPointClouds(next);
  if (!taken.isEmpty()) {
    m_controller->browser()->selectPointClouds(taken);
  }
}

void MainWindow::setSelectedPointClouds(const QStringList& names) {
  if (names == m_selectedPointClouds) {
    return;
  }
  m_selectedPointClouds = names;
  qDebug().noquote() << QStringLiteral("Selected point clouds: %1")
                            .arg(names.isEmpty() ? QStringLiteral("none") : names.join(QStringLiteral(", ")));
  drawPointClouds();
}

void MainWindow::followSlabs() {
  // The slice of each shown cloud whose points are read: the panel's
  // preview for the cloud it slices, else the cloud's own.
  QStringList sliced;
  for (const QJsonValue& value : m_snapshot.pointClouds) {
    const QJsonObject entry = value.toObject();
    if (!entry.value(QStringLiteral("visible")).toBool(true)) {
      continue;
    }
    const QString name = entry.value(QStringLiteral("name")).toString();
    if (!m_pointCloudPoints.contains(name)) {
      continue;
    }
    const QJsonObject slice = name == m_slicePreviewCloud ? m_slicePreview
                                                          : entry.value(QStringLiteral("slice")).toObject();
    if (!slice.isEmpty()) {
      followSlab(name, slice);
      sliced << name;
    }
  }
  for (const QString& name : m_pointCloudSlabs.keys()) {
    if (!sliced.contains(name)) {
      m_pointCloudSlabs.remove(name);
      m_pointCloudSlabKeys.remove(name);
    }
  }
}

bool MainWindow::drawSlab(const QString& name, std::vector<PointCloudDrawn>& drawn) const {
  if (!m_pointCloudSlabs.contains(name)) {
    return false;
  }
  // A slice: the whole cloud dimmed, its slab's points over it.
  PointCloudDrawn rest = m_pointCloudPoints.value(name);
  rest.unmeasured = true;
  rest.sliced = true;
  drawn.push_back(std::move(rest));
  drawn.push_back(m_pointCloudSlabs.value(name));
  return true;
}

void MainWindow::followSlab(const QString& name, const QJsonObject& slice) {
  // Asked again when the slice changes or the cloud's points were (it moved).
  const QByteArray key = compactJson(slice) + m_pointCloudKeys.value(name);
  if (m_pointCloudSlabKeys.value(name) == key && m_pointCloudSlabs.contains(name)) {
    return;
  }
  try {
    PointCloudDrawn slab = pointCloudDrawnOf(queryObject({{QStringLiteral("query"), QStringLiteral("point_cloud_points")},
                                                          {QStringLiteral("name"), name},
                                                          {QStringLiteral("slice"), slice}}));
    slab.highlighted = true;
    m_pointCloudSlabs.insert(name, slab);
    m_pointCloudSlabKeys.insert(name, key);
  } catch (const std::exception& e) {
    // A slice the model refuses (a panel's value being typed): none drawn.
    m_pointCloudSlabs.remove(name);
    m_pointCloudSlabKeys.remove(name);
    qDebug().noquote() << QStringLiteral("Point cloud %1 slice not read: %2").arg(name, errorText(e));
  }
}

int MainWindow::previewPointCloudSlice(const QString& cloud, const QJsonObject& slice) {
  if (cloud != m_slicePreviewCloud || slice != m_slicePreview) {
    m_slicePreviewCloud = slice.isEmpty() ? QString() : cloud;
    m_slicePreview = slice;
    followPointClouds();
  }
  if (cloud.isEmpty() || slice.isEmpty() || !m_pointCloudSlabs.contains(cloud)) {
    return -1;
  }
  return static_cast<int>(m_pointCloudSlabs.value(cloud).count());
}

} // namespace mitcad
