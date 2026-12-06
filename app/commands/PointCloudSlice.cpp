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

#include <algorithm>
#include <array>
#include <limits>
#include <cmath>
#include <exception>
#include <optional>
#include <utility>
#include <vector>

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QObject>
#include <QStringList>

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include "../browser/DocumentHost.hpp"
#include "../framework/LengthUnits.hpp"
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
const QString kRange = QStringLiteral("range");
constexpr double kPi = 3.14159265358979323846;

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

Plane planeOf(const CommandState& state, const CommandContext& context, double offset) {
  QJsonObject request{{QStringLiteral("query"), QStringLiteral("section_plane")},
                      {QStringLiteral("offset"), offset}};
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

Plane planeOf(const CommandState& state, const CommandContext& context) {
  return planeOf(state, context, radial(state) ? 0.0 : state.value(kOffset));
}

// The chosen cloud's box in the design (the `point_clouds` query's bounds).
std::optional<std::pair<Vec, Vec>> boundsOf(const CommandState& state) {
  const QJsonArray bounds =
      state.object(kClouds).value(QStringLiteral("bounds")).toObject().value(state.choice(kCloud)).toArray();
  if (bounds.size() != 2) {
    return std::nullopt;
  }
  const std::optional<Vec> low = vecOf(bounds.at(0));
  const std::optional<Vec> high = vecOf(bounds.at(1));
  if (!low || !high) {
    return std::nullopt;
  }
  return std::make_pair(*low, *high);
}

// The box's corners.
std::vector<Vec> corners(const std::pair<Vec, Vec>& box) {
  std::vector<Vec> all;
  for (int corner = 0; corner < 8; ++corner) {
    all.push_back({(corner & 1) != 0 ? box.second[0] : box.first[0], (corner & 2) != 0 ? box.second[1] : box.first[1],
                   (corner & 4) != 0 ? box.second[2] : box.first[2]});
  }
  return all;
}

// Where the cloud lies along the chosen plane's normal, from the plane
// (Distance 0): kept in the state with the plane it is of, for the note,
// the miss warning and Distance's start in the middle.
void keepRange(CommandState& state, const CommandContext& context, bool centre) {
  state.setObject(kRange, QJsonObject());
  const std::optional<std::pair<Vec, Vec>> box = boundsOf(state);
  if (!box || !sliced(state) || radial(state)) {
    return;
  }
  const Plane plane = planeOf(state, context, 0.0);
  if (!plane.error.isEmpty()) {
    return;
  }
  double low = std::numeric_limits<double>::infinity();
  double high = -low;
  for (const Vec& corner : corners(*box)) {
    const double d = dot({corner[0] - plane.origin[0], corner[1] - plane.origin[1], corner[2] - plane.origin[2]},
                         plane.normal);
    low = std::min(low, d);
    high = std::max(high, d);
  }
  state.setObject(kRange, {{QStringLiteral("low"), low}, {QStringLiteral("high"), high}});
  if (centre) {
    // Into Distance as if typed, evaluated again from the text.
    state.setText(kOffset, lengthInUnit(0.5 * (low + high), context.lengthUnit()));
    state.setValue(kOffset, std::numeric_limits<double>::quiet_NaN());
  }
}

std::optional<std::pair<double, double>> rangeOf(const CommandState& state) {
  const QJsonObject range = state.object(kRange);
  if (!range.contains(QStringLiteral("low"))) {
    return std::nullopt;
  }
  return std::make_pair(range.value(QStringLiteral("low")).toDouble(), range.value(QStringLiteral("high")).toDouble());
}

Built sliceCommand(const CommandState& state, const CommandContext& context, bool checkMiss) {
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
  // A slab that misses the cloud's box shows nothing (tony's first try: a
  // scan saved far from the origin).
  const std::optional<std::pair<double, double>> range = rangeOf(state);
  if (checkMiss && range && !radial(state)) {
    const double offset = state.value(kOffset);
    const int slabs = parallel(state) ? static_cast<int>(state.value(kCount)) : 1;
    const double step = parallel(state) ? state.value(kSpacing) : 0.0;
    bool meets = false;
    for (int k = 0; k < slabs && !meets; ++k) {
      const double at = offset + step * k;
      meets = at + 0.5 * thickness >= range->first && at - 0.5 * thickness <= range->second;
    }
    if (!meets) {
      return Built::failure(QObject::tr("No points there: %1 lies from %2 to %3 along the plane's normal. Set "
                                        "Distance between them.")
                                .arg(state.choice(kCloud), lengthInUnit(range->first, context.lengthUnit()),
                                     lengthInUnit(range->second, context.lengthUnit())),
                            kOffset);
    }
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
  const QString given = chosen ? chosen() : QString();
  if (!given.isEmpty() && names.contains(given)) {
    state.setChoice(kCloud, given);
  } else if (state.choice(kCloud).isEmpty() && !names.isEmpty()) {
    state.setChoice(kCloud, names.first().toString());
  }
}


// The slice the panel describes now, as `set_point_cloud_slice` takes it
// (none while an input is incomplete or Sections is Off).
QJsonObject sliceOf(const CommandState& state, const CommandContext& context) {
  if (!sliced(state)) {
    return {};
  }
  const Built built = sliceCommand(state, context, false);
  if (!built.error.isEmpty()) {
    return {};
  }
  return built.def.value(QStringLiteral("commands")).toArray().at(0).toObject().value(QStringLiteral("slice")).toObject();
}

Vec turned(const Vec& v, const Vec& axis, double angle) {
  // Rodrigues' rotation of v about the unit axis.
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  const Vec cross{axis[1] * v[2] - axis[2] * v[1], axis[2] * v[0] - axis[0] * v[2], axis[0] * v[1] - axis[1] * v[0]};
  const double along = dot(axis, v) * (1.0 - c);
  return {v[0] * c + cross[0] * s + axis[0] * along, v[1] * c + cross[1] * s + axis[1] * along,
          v[2] * c + cross[2] * s + axis[2] * along};
}

// Each slab's middle plane of a slice (as the model's CloudSlice::planes).
std::vector<std::pair<Vec, Vec>> planesOf(const QJsonObject& slice) {
  std::vector<std::pair<Vec, Vec>> planes;
  const std::optional<Vec> origin = vecOf(slice.value(QStringLiteral("origin")));
  const std::optional<Vec> normal = vecOf(slice.value(QStringLiteral("normal")));
  if (!origin || !normal) {
    return planes;
  }
  const int count = std::clamp(slice.value(QStringLiteral("count")).toInt(1), 1, 1000);
  const double spacing = slice.value(QStringLiteral("spacing")).toDouble();
  const std::optional<Vec> axis = vecOf(slice.value(QStringLiteral("axis")));
  for (int k = 0; k < count; ++k) {
    if (axis) {
      planes.emplace_back(*origin, turned(*normal, *axis, kPi * k / count));
    } else {
      const double at = spacing * k;
      planes.emplace_back(Vec{(*origin)[0] + at * (*normal)[0], (*origin)[1] + at * (*normal)[1],
                              (*origin)[2] + at * (*normal)[2]},
                          *normal);
    }
  }
  return planes;
}

// The middle of the chosen cloud's box moved onto the chosen plane (at
// Distance 0): where Distance's arrow starts, with the plane's normal.
std::optional<std::pair<gp_Pnt, gp_Dir>> arrowBase(const CommandState& state, const CommandContext& context) {
  const std::optional<std::pair<Vec, Vec>> box = boundsOf(state);
  if (!box || !sliced(state) || radial(state)) {
    return std::nullopt;
  }
  const Plane plane = planeOf(state, context, 0.0);
  if (!plane.error.isEmpty()) {
    return std::nullopt;
  }
  const Vec middle{0.5 * (box->first[0] + box->second[0]), 0.5 * (box->first[1] + box->second[1]),
                   0.5 * (box->first[2] + box->second[2])};
  const double d = dot({middle[0] - plane.origin[0], middle[1] - plane.origin[1], middle[2] - plane.origin[2]},
                       plane.normal);
  const Vec& n = plane.normal;
  return std::make_pair(gp_Pnt(middle[0] - d * n[0], middle[1] - d * n[1], middle[2] - d * n[2]),
                        gp_Dir(n[0], n[1], n[2]));
}

double boxSize(const CommandState& state) {
  const std::optional<std::pair<Vec, Vec>> box = boundsOf(state);
  if (!box) {
    return 0.0;
  }
  const Vec d{box->second[0] - box->first[0], box->second[1] - box->first[1], box->second[2] - box->first[2]};
  return std::sqrt(dot(d, d));
}

// The rectangle of a plane across the cloud's box: its corners projected
// onto the plane, the box they span there.
std::vector<gp_Pnt> planeRectangle(const std::pair<Vec, Vec>& plane, const std::pair<Vec, Vec>& box) {
  const Vec& o = plane.first;
  const Vec& n = plane.second;
  const Vec other = std::abs(n[0]) < 0.9 ? Vec{1, 0, 0} : Vec{0, 1, 0};
  const std::optional<Vec> u = unit({n[1] * other[2] - n[2] * other[1], n[2] * other[0] - n[0] * other[2],
                                     n[0] * other[1] - n[1] * other[0]});
  if (!u) {
    return {};
  }
  const Vec v{n[1] * (*u)[2] - n[2] * (*u)[1], n[2] * (*u)[0] - n[0] * (*u)[2], n[0] * (*u)[1] - n[1] * (*u)[0]};
  double lowU = std::numeric_limits<double>::infinity();
  double highU = -lowU;
  double lowV = lowU;
  double highV = -lowU;
  for (const Vec& c : corners(box)) {
    const Vec r{c[0] - o[0], c[1] - o[1], c[2] - o[2]};
    lowU = std::min(lowU, dot(r, *u));
    highU = std::max(highU, dot(r, *u));
    lowV = std::min(lowV, dot(r, v));
    highV = std::max(highV, dot(r, v));
  }
  // A margin round the cloud, as Fusion's planes show beyond the model.
  const double margin = 0.05 * std::max(highU - lowU, highV - lowV);
  lowU -= margin;
  highU += margin;
  lowV -= margin;
  highV += margin;
  const auto at = [&](double a, double b) {
    return gp_Pnt(o[0] + a * (*u)[0] + b * v[0], o[1] + a * (*u)[1] + b * v[1], o[2] + a * (*u)[2] + b * v[2]);
  };
  return {at(lowU, lowV), at(highU, lowV), at(highU, highV), at(lowU, highV), at(lowU, lowV)};
}

} // namespace

CommandDef pointCloudSliceCommand(DocumentHost& host, ChosenCloud chosen) {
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
          .withOnChange([](CommandState& state, const CommandContext& context) { keepRange(state, context, true); })
          .withTooltip(QObject::tr("The scanned points to show a slice of; none is taken away")),
      choiceInput(kSections, QObject::tr("Sections"), sections, QStringLiteral("single"))
          .withOnChange([](CommandState& state, const CommandContext& context) { keepRange(state, context, true); })
          .withTooltip(QObject::tr("One slab, several parallel ones, several turned about an axis, or Off to show "
                                   "the whole cloud again")),
      choiceInput(kPlane, QObject::tr("Plane"), planes, QStringLiteral("xy"))
          .withOnChange([](CommandState& state, const CommandContext& context) { keepRange(state, context, true); })
          .withTooltip(QObject::tr("The plane the slab lies along"))
          .withVisible(sliced),
      selectionInput(kPickedPlane, QObject::tr("Picked Plane"), SelectKind::Plane | SelectKind::Face, 1, 1)
          .withOnPick([](const SelectionItem&, CommandState& state, const CommandContext& context) {
            keepRange(state, context, true);
          })
          .withTooltip(QObject::tr("A construction plane or a planar face"))
          .withVisible([](const CommandState& state) { return sliced(state) && state.choice(kPlane) == kPicked; })
          .withActiveWhenShown(),
      valueInput(kOffset, QObject::tr("Distance"), ValueKind::Length, QStringLiteral("0 mm"))
          // The arrow on the plane, as Offset Plane's: drag it through the
          // scan.
          .withManipulator([](const CommandState& state, const CommandContext& context) -> std::optional<Manipulator> {
            const auto base = arrowBase(state, context);
            if (!base) {
              return std::nullopt;
            }
            Manipulator arrow;
            arrow.origin = base->first;
            arrow.direction = base->second;
            arrow.scale = boxSize(state);
            return arrow;
          })
          .withTooltip(QObject::tr("How far the first slab's middle is from the plane, along its normal"))
          .withVisible([](const CommandState& state) { return sliced(state) && !radial(state); }),
      valueInput(kThickness, QObject::tr("Thickness"), ValueKind::Length, QStringLiteral("0.5 mm"))
          // A second arrow at the slab, its handle at half the thickness.
          .withManipulator([](const CommandState& state, const CommandContext& context) -> std::optional<Manipulator> {
            const auto base = arrowBase(state, context);
            const double offset = state.value(kOffset);
            if (!base || !std::isfinite(offset)) {
              return std::nullopt;
            }
            Manipulator arrow;
            arrow.origin = base->first.Translated(gp_Vec(base->second) * offset);
            arrow.direction = base->second;
            arrow.factor = 0.5;
            arrow.minimum = 0.001;
            return arrow;
          })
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
  // Distance starts in the middle of the scan, after the inputs' defaults.
  def.init = [](CommandState& state, const CommandContext& context) { keepRange(state, context, true); };
  def.build = [](const CommandState& state, const CommandContext& context) {
    return sliceCommand(state, context, true);
  };
  // The slab while the panel is open: the cloud dimmed, the slice's points
  // over it in the preview colour, asked of the window (followSlab) as the
  // inputs change, and each slab's plane drawn across the cloud.
  def.viewLines = [&host](const CommandState& state, const CommandContext& context) {
    std::vector<std::vector<gp_Pnt>> lines;
    const QJsonObject slice = sliceOf(state, context);
    host.previewPointCloudSlice(state.choice(kCloud), slice);
    const std::optional<std::pair<Vec, Vec>> box = boundsOf(state);
    if (slice.isEmpty() || !box) {
      return lines;
    }
    const std::vector<std::pair<Vec, Vec>> planes = planesOf(slice);
    // At most 40 planes drawn: a long run of slabs is seen by its points.
    const std::size_t step = std::max<std::size_t>(1, planes.size() / 40);
    for (std::size_t k = 0; k < planes.size(); k += step) {
      std::vector<gp_Pnt> rectangle = planeRectangle(planes[k], *box);
      if (!rectangle.empty()) {
        lines.push_back(std::move(rectangle));
      }
    }
    return lines;
  };
  // How many points the slice holds, and where the cloud lies.
  def.note = [&host](const CommandState& state, const CommandContext& context) -> QString {
    if (!sliced(state)) {
      return QObject::tr("OK shows the whole cloud again.");
    }
    const QJsonObject slice = sliceOf(state, context);
    const int count = slice.isEmpty() ? -1 : host.previewPointCloudSlice(state.choice(kCloud), slice);
    QString text;
    if (count == 0) {
      text = QObject::tr("No points in the slice: drag the arrow into the scan.");
    } else if (count > 0) {
      text = QObject::tr("%n point(s) in the slice.", nullptr, count);
    }
    const std::optional<std::pair<double, double>> range = rangeOf(state);
    if (range && !radial(state)) {
      text += (text.isEmpty() ? QString() : QStringLiteral(" ")) +
              QObject::tr("The scan lies from %1 to %2 from the plane.")
                  .arg(lengthInUnit(range->first, context.lengthUnit()),
                       lengthInUnit(range->second, context.lengthUnit()));
    }
    return text;
  };
  def.ended = [&host](bool) { host.previewPointCloudSlice(QString(), QJsonObject()); };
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
