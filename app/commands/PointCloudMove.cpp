// SPDX-License-Identifier: MIT
// Move Point Cloud with handles (FORK.md; app/COMMANDS.md "Move Point Cloud
// with handles"). MitCad's Move Point Cloud takes typed distances and a
// turn about Z; this one keeps its id, name and texts and gives it Free
// Move's handles: an arrow along each design axis and a ring about each,
// all meeting at the middle of the cloud's box where it goes. The cloud
// turns about that middle. While the panel is open the window draws the
// cloud where the motion puts it (DocumentHost::previewPointCloudMotion);
// OK runs one `move_point_cloud`, one undo step.
#include "PointCloudMove.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

#include <QJsonArray>
#include <QJsonValue>
#include <QObject>
#include <QStringList>
#include <QtMath>

#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <gp_Mat.hxx>
#include <gp_Pnt.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include "../browser/DocumentHost.hpp"
#include "CommandSupport.hpp"

namespace mitcad {
namespace {

using Vec = std::array<double, 3>;

const QString kCloud = QStringLiteral("cloud");
const QString kClouds = QStringLiteral("clouds");
const std::array<QString, 3> kDistances{QStringLiteral("dx"), QStringLiteral("dy"), QStringLiteral("dz")};
const std::array<QString, 3> kAngles{QStringLiteral("rx"), QStringLiteral("ry"), QStringLiteral("rz")};

QJsonArray cloudNames(const CommandState& state) {
  return state.object(kClouds).value(QStringLiteral("names")).toArray();
}

QVector<QPair<QString, QString>> cloudChoices(const CommandState& state) {
  QVector<QPair<QString, QString>> choices;
  for (const QJsonValue& name : cloudNames(state)) {
    choices.append({name.toString(), name.toString()});
  }
  return choices;
}

// The design's clouds and their boxes, kept in the state.
void keepClouds(CommandState& state, const CommandContext& context) {
  QJsonArray names;
  QJsonObject boxes;
  try {
    for (const QJsonValue& value : context.queryArray(QStringLiteral("point_clouds"))) {
      const QJsonObject cloud = value.toObject();
      names.append(cloud.value(QStringLiteral("name")).toString());
      boxes.insert(cloud.value(QStringLiteral("name")).toString(), cloud.value(QStringLiteral("bounds")));
    }
  } catch (const std::exception&) {
  }
  state.setObject(kClouds, {{QStringLiteral("names"), names}, {QStringLiteral("bounds"), boxes}});
}

std::optional<Vec> vecOf(const QJsonValue& value) {
  const QJsonArray a = value.toArray();
  if (a.size() != 3) {
    return std::nullopt;
  }
  const Vec v{a.at(0).toDouble(NAN), a.at(1).toDouble(NAN), a.at(2).toDouble(NAN)};
  if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
    return std::nullopt;
  }
  return v;
}

// The chosen cloud's box in the design, as it stands before the motion.
std::optional<std::pair<Vec, Vec>> boxOf(const CommandState& state) {
  const QJsonArray bounds =
      state.object(kClouds).value(QStringLiteral("bounds")).toObject().value(state.choice(kCloud)).toArray();
  const std::optional<Vec> low = bounds.size() == 2 ? vecOf(bounds.at(0)) : std::nullopt;
  const std::optional<Vec> high = bounds.size() == 2 ? vecOf(bounds.at(1)) : std::nullopt;
  if (!low || !high) {
    return std::nullopt;
  }
  return std::make_pair(*low, *high);
}

std::optional<Vec> middleOf(const CommandState& state) {
  const auto box = boxOf(state);
  if (!box) {
    return std::nullopt;
  }
  return Vec{(box->first[0] + box->second[0]) / 2.0, (box->first[1] + box->second[1]) / 2.0,
             (box->first[2] + box->second[2]) / 2.0};
}

// The box's longest side, mm: how far a drag steps.
double boxSize(const CommandState& state) {
  const auto box = boxOf(state);
  if (!box) {
    return 0.0;
  }
  return std::max({box->second[0] - box->first[0], box->second[1] - box->first[1], box->second[2] - box->first[2]});
}

std::optional<Vec> valuesOf(const CommandState& state, const std::array<QString, 3>& names) {
  const Vec v{state.value(names[0]), state.value(names[1]), state.value(names[2])};
  if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
    return std::nullopt;
  }
  return v;
}

gp_Trsf motionTrsf(const Vec& middle, const Vec& distances, const Vec& angles) {
  const gp_Pnt c(middle[0], middle[1], middle[2]);
  gp_Trsf motion;
  motion.SetTranslation(gp_Vec(distances[0], distances[1], distances[2]));
  // Applied right to left: X first, then Y, then Z, then the distances.
  const std::array<gp_Dir, 3> axes{gp::DX(), gp::DY(), gp::DZ()};
  for (int k = 2; k >= 0; --k) {
    if (angles[k] != 0.0) {
      gp_Trsf turn;
      turn.SetRotation(gp_Ax1(c, axes[k]), angles[k]);
      motion.Multiply(turn);
    }
  }
  return motion;
}

// Free Move's handle for axis `axis`: an arrow whose knob is at the moved
// middle, or a ring about it; in the axis' color, large.
std::function<std::optional<Manipulator>(const CommandState&, const CommandContext&)> handle(int axis, bool turn) {
  return [axis, turn](const CommandState& state, const CommandContext&) -> std::optional<Manipulator> {
    const std::optional<Vec> middle = middleOf(state);
    const std::optional<Vec> distances = valuesOf(state, kDistances);
    if (!middle || !distances) {
      return std::nullopt;
    }
    const gp_Dir direction = axis == 0 ? gp::DX() : axis == 1 ? gp::DY() : gp::DZ();
    gp_Pnt at((*middle)[0] + (*distances)[0], (*middle)[1] + (*distances)[1], (*middle)[2] + (*distances)[2]);
    Manipulator m;
    if (turn) {
      m = cmd::ring(at, direction);
    } else {
      // The arrow starts its own distance back, so its knob is at the middle.
      at.Translate(gp_Vec(direction) * -(*distances)[axis]);
      m = cmd::arrow(at, direction);
      m.scale = boxSize(state);
    }
    m.color = axis == 0 ? ColorRole::AxisX : axis == 1 ? ColorRole::AxisY : ColorRole::AxisZ;
    m.large = true;
    return m;
  };
}

// The motion of the panel now; empty while a value is no number.
QJsonObject motionOf(const CommandState& state) {
  const std::optional<Vec> middle = middleOf(state);
  const std::optional<Vec> distances = valuesOf(state, kDistances);
  const std::optional<Vec> angles = valuesOf(state, kAngles);
  if (!middle || !distances || !angles) {
    return {};
  }
  return pointCloudMotion(*middle, *distances, *angles);
}

} // namespace

QJsonObject pointCloudMotion(const Vec& middle, const Vec& distances, const Vec& angles) {
  const gp_Trsf motion = motionTrsf(middle, distances, angles);
  QJsonArray linear;
  for (int row = 1; row <= 3; ++row) {
    linear.append(QJsonArray{motion.Value(row, 1), motion.Value(row, 2), motion.Value(row, 3)});
  }
  return {{QStringLiteral("linear"), linear},
          {QStringLiteral("translation"), QJsonArray{motion.Value(1, 4), motion.Value(2, 4), motion.Value(3, 4)}}};
}

CommandDef pointCloudMoveCommand(DocumentHost& host, const CommandDef& base, ChosenCloud chosen) {
  CommandDef def;
  def.id = base.id;
  def.name = base.name;
  def.icon = base.icon;
  def.keywords = base.keywords;
  def.keywords << QStringLiteral("rotate") << QStringLiteral("turn") << QStringLiteral("drag");
  def.tooltip = QObject::tr("Moves and turns a point cloud: drag its arrows and rings, or type the values");
  def.modelCommand = true;
  def.editedKind = base.editedKind;
  const auto axisName = [](int k) { return k == 0 ? QStringLiteral("X") : k == 1 ? QStringLiteral("Y") : QStringLiteral("Z"); };
  def.inputs = {choiceInput(kCloud, QObject::tr("Point Cloud"), {}, QString())
                    .withChoices(cloudChoices)
                    .withTooltip(QObject::tr("The scanned points to move"))};
  for (int k = 0; k < 3; ++k) {
    def.inputs << valueInput(kDistances[k], QObject::tr("%1 Distance").arg(axisName(k)), ValueKind::Length,
                             QStringLiteral("0 mm"))
                      .withManipulator(handle(k, false))
                      .withTooltip(QObject::tr("How far the cloud moves along the design's %1 axis").arg(axisName(k)));
  }
  for (int k = 0; k < 3; ++k) {
    def.inputs << valueInput(kAngles[k], QObject::tr("%1 Angle").arg(axisName(k)), ValueKind::Angle,
                             QStringLiteral("0 deg"))
                      .withManipulator(handle(k, true))
                      .withTooltip(
                          QObject::tr("How far the cloud turns about the %1 axis through its middle").arg(axisName(k)));
  }
  def.preselect = [chosen](const Selection&, CommandState& state, const CommandContext& context) {
    keepClouds(state, context);
    const QJsonArray names = cloudNames(state);
    const QString given = chosen ? chosen() : QString();
    if (!given.isEmpty() && names.contains(given)) {
      state.setChoice(kCloud, given);
    } else if (state.choice(kCloud).isEmpty() && !names.isEmpty()) {
      state.setChoice(kCloud, names.first().toString());
    }
  };
  def.load = [](const QJsonObject& cloud, CommandState& state, const CommandContext& context) {
    keepClouds(state, context);
    state.setChoice(kCloud, cloud.value(QStringLiteral("name")).toString());
  };
  def.build = [](const CommandState& state, const CommandContext&) -> Built {
    const QString cloud = state.choice(kCloud);
    if (cloud.isEmpty()) {
      return Built::failure(QObject::tr("Insert a point cloud first (Insert › Point Cloud)."), kCloud);
    }
    const std::optional<Vec> middle = middleOf(state);
    const std::optional<Vec> distances = valuesOf(state, kDistances);
    const std::optional<Vec> angles = valuesOf(state, kAngles);
    if (!middle || !distances || !angles) {
      return Built::failure(QObject::tr("Check the values."), kDistances[0]);
    }
    QJsonObject command{{QStringLiteral("cmd"), QStringLiteral("move_point_cloud")},
                        {QStringLiteral("name"), cloud},
                        {QStringLiteral("translate"), QJsonArray{(*distances)[0], (*distances)[1], (*distances)[2]}}};
    // The turns as one: about an axis through the middle, then the move.
    const gp_Trsf motion = motionTrsf(*middle, {0.0, 0.0, 0.0}, *angles);
    gp_Vec axis;
    double angle = 0.0;
    motion.GetRotation().GetVectorAndAngle(axis, angle);
    if (std::abs(angle) > 1e-12 && axis.Magnitude() > 1e-12) {
      axis.Normalize();
      command.insert(QStringLiteral("rotate"),
                     QJsonObject{{QStringLiteral("origin"), QJsonArray{(*middle)[0], (*middle)[1], (*middle)[2]}},
                                 {QStringLiteral("axis"), QJsonArray{axis.X(), axis.Y(), axis.Z()}},
                                 {QStringLiteral("angle"), qRadiansToDegrees(angle)}});
    }
    return Built::of({{QStringLiteral("commands"), QJsonArray{command}}});
  };
  // The cloud drawn where the motion puts it while the panel is open.
  def.viewLines = [&host](const CommandState& state, const CommandContext&) {
    host.previewPointCloudMotion(state.choice(kCloud), motionOf(state));
    return std::vector<std::vector<gp_Pnt>>();
  };
  def.note = [](const CommandState&, const CommandContext&) -> QString {
    return QObject::tr("Drag an arrow to move the cloud, or a ring to turn it about its middle.");
  };
  def.ended = [&host](bool) { host.previewPointCloudMotion(QString(), QJsonObject()); };
  def.describe = base.describe;
  return def;
}

} // namespace mitcad
