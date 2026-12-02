// SPDX-License-Identifier: MIT
// Slice Point Cloud (app/COMMANDS.md "Slice Point Cloud"; commands.md
// "Point cloud slices"): the panel sets a cloud's slice with the model's
// `set_point_cloud_slice`, and the view then draws only the points within
// its slabs (MainWindow::followPointClouds asks `point_cloud_points` with
// `sliced`). The plane is an origin plane or a picked plane or planar face,
// moved by Distance; Parallel adds slabs along its normal, Radial turns
// them about an axis. Add Construction Plane also makes a construction
// plane at the first slab's middle, to sketch the section's outline on.
#include "PointCloudSlice.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <optional>

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QObject>
#include <QStringList>

#include "CommandSupport.hpp"

// The labels of this file's fixed choices for the catalogues: the panel
// looks them up in the context Choice (mitcad#2737).
[[maybe_unused]] static const char* const kPointCloudSliceChoiceNames[] = {
    QT_TRANSLATE_NOOP("Choice", "Off"),         QT_TRANSLATE_NOOP("Choice", "Single"),
    QT_TRANSLATE_NOOP("Choice", "Parallel"),    QT_TRANSLATE_NOOP("Choice", "Radial"),
    QT_TRANSLATE_NOOP("Choice", "XY Plane"),    QT_TRANSLATE_NOOP("Choice", "XZ Plane"),
    QT_TRANSLATE_NOOP("Choice", "YZ Plane"),    QT_TRANSLATE_NOOP("Choice", "Picked Plane or Face"),
    QT_TRANSLATE_NOOP("Choice", "X Axis"),      QT_TRANSLATE_NOOP("Choice", "Y Axis"),
    QT_TRANSLATE_NOOP("Choice", "Z Axis"),      QT_TRANSLATE_NOOP("Choice", "Picked Axis"),
};

namespace mitcad {
namespace {

const QString kCloud = QStringLiteral("cloud");
const QString kClouds = QStringLiteral("clouds");
const QString kSections = QStringLiteral("sections");
const QString kPlane = QStringLiteral("plane");
const QString kPickedPlane = QStringLiteral("picked_plane");
const QString kOffset = QStringLiteral("offset");
const QString kThickness = QStringLiteral("thickness");
const QString kCount = QStringLiteral("count");
const QString kSpacing = QStringLiteral("spacing");
const QString kAxis = QStringLiteral("axis");
const QString kPickedAxis = QStringLiteral("picked_axis");
const QString kConstructionPlane = QStringLiteral("construction_plane");
const QString kPicked = QStringLiteral("picked");

using Vec = std::array<double, 3>;

double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

std::optional<Vec> unit(const Vec& v) {
  const double length = std::sqrt(dot(v, v));
  if (!std::isfinite(length) || length < 1e-12) {
    return std::nullopt;
  }
  return Vec{v[0] / length, v[1] / length, v[2] / length};
}

std::optional<Vec> vecOf(const QJsonValue& value) {
  const QJsonArray xyz = value.toArray();
  if (xyz.size() != 3) {
    return std::nullopt;
  }
  const Vec v{xyz.at(0).toDouble(), xyz.at(1).toDouble(), xyz.at(2).toDouble()};
  if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
    return std::nullopt;
  }
  return v;
}

QJsonArray json(const Vec& v) { return QJsonArray{v[0], v[1], v[2]}; }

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

bool sliced(const CommandState& state) { return state.choice(kSections) != QStringLiteral("off"); }
bool parallel(const CommandState& state) { return state.choice(kSections) == QStringLiteral("parallel"); }
bool radial(const CommandState& state) { return state.choice(kSections) == QStringLiteral("radial"); }

// The first slab's middle plane in the design (the model's `section_plane`
// of the chosen plane moved by Distance), or why there is none.
struct Plane {
  Vec origin{};
  Vec normal{};
  QString error;
};

Plane planeOf(const CommandState& state, const CommandContext& context) {
  QJsonObject request{{QStringLiteral("query"), QStringLiteral("section_plane")},
                      {QStringLiteral("offset"), radial(state) ? 0.0 : state.value(kOffset)}};
  if (state.choice(kPlane) == kPicked) {
    const Selection& picked = state.items(kPickedPlane);
    if (picked.isEmpty()) {
      return {{}, {}, QObject::tr("Pick a plane or a planar face.")};
    }
    request.insert(QStringLiteral("plane"), picked.first().reference());
    request.insert(QStringLiteral("occurrence"), picked.first().occurrence);
  } else {
    request.insert(QStringLiteral("plane"), state.choice(kPlane));
  }
  if (!std::isfinite(request.value(QStringLiteral("offset")).toDouble())) {
    return {{}, {}, QObject::tr("Check Distance.")};
  }
  try {
    const QJsonObject answer = context.queryObject(request);
    const std::optional<Vec> origin = vecOf(answer.value(QStringLiteral("origin")));
    const std::optional<Vec> normal = vecOf(answer.value(QStringLiteral("normal")));
    const std::optional<Vec> n = normal ? unit(*normal) : std::nullopt;
    if (origin && n) {
      return {*origin, *n, QString()};
    }
  } catch (const std::exception&) {
  }
  return {{}, {}, QObject::tr("The picked plane or face is no plane.")};
}

// The axis Radial turns the slabs about, in the design: an origin axis, or
// a picked one resolved by the model's `section_plane` (asked with an
// origin plane the axis does not lie along).
struct Axis {
  Vec origin{};
  Vec direction{};
  QString error;
};

Axis axisOf(const CommandState& state, const CommandContext& context) {
  const QString choice = state.choice(kAxis);
  if (choice != kPicked) {
    const Vec direction = choice == QStringLiteral("x")   ? Vec{1, 0, 0}
                          : choice == QStringLiteral("y") ? Vec{0, 1, 0}
                                                          : Vec{0, 0, 1};
    return {{0, 0, 0}, direction, QString()};
  }
  const Selection& picked = state.items(kPickedAxis);
  if (picked.isEmpty()) {
    return {{}, {}, QObject::tr("Pick the axis to turn the sections about.")};
  }
  for (const QString& plane : {QStringLiteral("xy"), QStringLiteral("yz")}) {
    try {
      const QJsonObject answer = context.queryObject({{QStringLiteral("query"), QStringLiteral("section_plane")},
                                                      {QStringLiteral("plane"), plane},
                                                      {QStringLiteral("axis"), picked.first().reference()},
                                                      {QStringLiteral("axis_occurrence"), picked.first().occurrence},
                                                      {QStringLiteral("angle"), 0.0}});
      const QJsonObject axis = answer.value(QStringLiteral("axis")).toObject();
      const std::optional<Vec> origin = vecOf(axis.value(QStringLiteral("origin")));
      const std::optional<Vec> direction = vecOf(axis.value(QStringLiteral("direction")));
      const std::optional<Vec> d = direction ? unit(*direction) : std::nullopt;
      if (origin && d) {
        return {*origin, *d, QString()};
      }
    } catch (const std::exception&) {
    }
  }
  return {{}, {}, QObject::tr("The picked item gives no axis: pick an axis, a straight edge or a round face.")};
}

Built sliceCommand(const CommandState& state, const CommandContext& context) {
  const QString cloud = state.choice(kCloud);
  if (cloud.isEmpty()) {
    return Built::failure(QObject::tr("Insert a point cloud first (Insert › Point Cloud)."), kCloud);
  }
  QJsonObject command{{QStringLiteral("cmd"), QStringLiteral("set_point_cloud_slice")},
                      {QStringLiteral("name"), cloud}};
  if (!sliced(state)) {
    return Built::of({{QStringLiteral("commands"), QJsonArray{command}}});
  }
  const double thickness = state.value(kThickness);
  if (!(thickness >= 0.001 && thickness <= 10000.0)) {
    return Built::failure(QObject::tr("Thickness: from 0.001 mm."), kThickness);
  }
  const Plane plane = planeOf(state, context);
  if (!plane.error.isEmpty()) {
    return Built::failure(plane.error, state.choice(kPlane) == kPicked ? kPickedPlane : kPlane);
  }
  QJsonObject slice{{QStringLiteral("thickness"), thickness}};
  Vec origin = plane.origin;
  Vec normal = plane.normal;
  if (parallel(state) || radial(state)) {
    const double count = state.value(kCount);
    if (!(count >= 1.0 && count <= 1000.0) || std::floor(count) != count) {
      return Built::failure(QObject::tr("Sections: a whole number from 1 to 1000."), kCount);
    }
    slice.insert(QStringLiteral("count"), static_cast<int>(count));
  }
  if (parallel(state)) {
    const double spacing = state.value(kSpacing);
    if (!(spacing > 0.0) || !std::isfinite(spacing)) {
      return Built::failure(QObject::tr("Spacing: greater than zero."), kSpacing);
    }
    slice.insert(QStringLiteral("spacing"), spacing);
  }
  if (radial(state)) {
    const Axis axis = axisOf(state, context);
    if (!axis.error.isEmpty()) {
      return Built::failure(axis.error, state.choice(kAxis) == kPicked ? kPickedAxis : kAxis);
    }
    // The first slab is the plane through the axis that faces the chosen
    // plane's normal most; any plane through it when the axis is along
    // that normal.
    const Vec& a = axis.direction;
    const double along = dot(normal, a);
    std::optional<Vec> n = unit({normal[0] - along * a[0], normal[1] - along * a[1], normal[2] - along * a[2]});
    if (!n) {
      const Vec other = std::abs(a[0]) < 0.9 ? Vec{1, 0, 0} : Vec{0, 1, 0};
      n = unit({a[1] * other[2] - a[2] * other[1], a[2] * other[0] - a[0] * other[2],
                a[0] * other[1] - a[1] * other[0]});
    }
    origin = axis.origin;
    normal = *n;
    slice.insert(QStringLiteral("axis"), json(a));
  }
  slice.insert(QStringLiteral("origin"), json(origin));
  slice.insert(QStringLiteral("normal"), json(normal));
  command.insert(QStringLiteral("slice"), slice);
  QJsonArray commands{command};
  if (state.checked(kConstructionPlane)) {
    // At the first slab's middle: an offset of the origin plane while it
    // is one (it follows Distance's meaning), else a fixed plane there.
    const bool fromOrigin = state.choice(kPlane) != kPicked && !radial(state);
    const QJsonValue base = fromOrigin ? QJsonValue(state.choice(kPlane))
                                       : QJsonValue(QJsonObject{{QStringLiteral("origin"), json(origin)},
                                                                {QStringLiteral("normal"), json(normal)}});
    const QJsonObject definition{{QStringLiteral("type"), QStringLiteral("offset")},
                                 {QStringLiteral("plane"), base},
                                 {QStringLiteral("distance"), fromOrigin ? state.value(kOffset) : 0.0}};
    commands.append(QJsonObject{
        {QStringLiteral("cmd"), QStringLiteral("add_feature")},
        {QStringLiteral("def"),
         QJsonObject{{QStringLiteral("type"), QStringLiteral("construction_plane")},
                     {QStringLiteral("definition"), definition}}}});
  }
  return Built::of({{QStringLiteral("commands"), commands}});
}

void startCloud(CommandState& state, const CommandContext& context, const ChosenCloud& chosen) {
  QJsonArray names;
  try {
    for (const QJsonValue& value : context.queryArray(QStringLiteral("point_clouds"))) {
      names.append(value.toObject().value(QStringLiteral("name")).toString());
    }
  } catch (const std::exception&) {
  }
  state.setObject(kClouds, {{QStringLiteral("names"), names}});
  const QString given = chosen ? chosen() : QString();
  if (!given.isEmpty() && names.contains(given)) {
    state.setChoice(kCloud, given);
  } else if (state.choice(kCloud).isEmpty() && !names.isEmpty()) {
    state.setChoice(kCloud, names.first().toString());
  }
}

} // namespace

CommandDef pointCloudSliceCommand(ChosenCloud chosen) {
  CommandDef def;
  def.id = QStringLiteral("insert.slice_point_cloud");
  def.name = QObject::tr("Slice Point Cloud");
  def.icon = QStringLiteral("point-cloud");
  def.tooltip = QObject::tr("Shows only a point cloud's points within a thin slab about a plane, to trace a section");
  def.keywords = {QStringLiteral("scan"),    QStringLiteral("slice"), QStringLiteral("section"),
                  QStringLiteral("slab"),    QStringLiteral("crop"),  QStringLiteral("clip"),
                  QStringLiteral("trace"),   QStringLiteral("point cloud")};
  def.modelCommand = true;
  def.editedKind = QStringLiteral("point cloud");
  const QVector<QPair<QString, QString>> sections = {{QStringLiteral("off"), QStringLiteral("Off")},
                                                     {QStringLiteral("single"), QStringLiteral("Single")},
                                                     {QStringLiteral("parallel"), QStringLiteral("Parallel")},
                                                     {QStringLiteral("radial"), QStringLiteral("Radial")}};
  const QVector<QPair<QString, QString>> planes = {{QStringLiteral("xy"), QStringLiteral("XY Plane")},
                                                   {QStringLiteral("xz"), QStringLiteral("XZ Plane")},
                                                   {QStringLiteral("yz"), QStringLiteral("YZ Plane")},
                                                   {kPicked, QStringLiteral("Picked Plane or Face")}};
  const QVector<QPair<QString, QString>> axes = {{QStringLiteral("x"), QStringLiteral("X Axis")},
                                                 {QStringLiteral("y"), QStringLiteral("Y Axis")},
                                                 {QStringLiteral("z"), QStringLiteral("Z Axis")},
                                                 {kPicked, QStringLiteral("Picked Axis")}};
  def.inputs = {
      choiceInput(kCloud, QObject::tr("Point Cloud"), {}, QString())
          .withChoices(cloudChoices)
          .withTooltip(QObject::tr("The scanned points to show a slice of; none is taken away")),
      choiceInput(kSections, QObject::tr("Sections"), sections, QStringLiteral("single"))
          .withTooltip(QObject::tr("One slab, several parallel ones, several turned about an axis, or Off to show "
                                   "the whole cloud again")),
      choiceInput(kPlane, QObject::tr("Plane"), planes, QStringLiteral("xy"))
          .withTooltip(QObject::tr("The plane the slab lies along"))
          .withVisible(sliced),
      selectionInput(kPickedPlane, QObject::tr("Picked Plane"), SelectKind::Plane | SelectKind::Face, 1, 1)
          .withTooltip(QObject::tr("A construction plane or a planar face"))
          .withVisible([](const CommandState& state) { return sliced(state) && state.choice(kPlane) == kPicked; })
          .withActiveWhenShown(),
      valueInput(kOffset, QObject::tr("Distance"), ValueKind::Length, QStringLiteral("0 mm"))
          .withTooltip(QObject::tr("How far the first slab's middle is from the plane, along its normal"))
          .withVisible([](const CommandState& state) { return sliced(state) && !radial(state); }),
      valueInput(kThickness, QObject::tr("Thickness"), ValueKind::Length, QStringLiteral("0.5 mm"))
          .withTooltip(QObject::tr("The points within half of this either side of the plane are shown"))
          .withVisible(sliced),
      valueInput(kCount, QObject::tr("Count"), ValueKind::Unitless, QStringLiteral("5"))
          .withTooltip(QObject::tr("How many slabs"))
          .withVisible([](const CommandState& state) { return parallel(state) || radial(state); }),
      valueInput(kSpacing, QObject::tr("Spacing"), ValueKind::Length, QStringLiteral("1 mm"))
          .withTooltip(QObject::tr("The distance from one slab to the next"))
          .withVisible(parallel),
      choiceInput(kAxis, QObject::tr("Axis"), axes, QStringLiteral("z"))
          .withTooltip(QObject::tr("The slabs turn about it, spread over a half turn"))
          .withVisible(radial),
      selectionInput(kPickedAxis, QObject::tr("Picked Axis"),
                     SelectKind::Axis | SelectKind::Edge | SelectKind::Face, 1, 1)
          .withTooltip(QObject::tr("A construction axis, a straight edge or a round face"))
          .withVisible([](const CommandState& state) { return radial(state) && state.choice(kAxis) == kPicked; })
          .withActiveWhenShown(),
      checkInput(kConstructionPlane, QObject::tr("Add Construction Plane"), false)
          .withTooltip(QObject::tr("Also makes a construction plane at the first slab, to sketch the section on"))
          .withVisible(sliced),
  };
  def.preselect = [chosen](const Selection&, CommandState& state, const CommandContext& context) {
    startCloud(state, context, chosen);
  };
  def.build = [](const CommandState& state, const CommandContext& context) { return sliceCommand(state, context); };
  def.describe = [](const CommandState& state, const CommandContext&) {
    if (!sliced(state)) {
      return QStringLiteral("Slice of point cloud %1 off").arg(state.choice(kCloud));
    }
    return QStringLiteral("Sliced point cloud %1: %2, plane %3, %4 mm thick%5")
        .arg(state.choice(kCloud), state.choice(kSections), state.choice(kPlane))
        .arg(state.value(kThickness), 0, 'f', 3)
        .arg(state.checked(kConstructionPlane) ? QStringLiteral(", construction plane added") : QString());
  };
  return def;
}

} // namespace mitcad
