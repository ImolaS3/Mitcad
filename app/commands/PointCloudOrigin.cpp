// SPDX-License-Identifier: MIT
// Align Point Cloud to Origin (FORK.md; app/COMMANDS.md "Align Point Cloud
// to Origin"). A scan comes in wherever the scanner put it, at a slant and
// far from the origin. This command squares it up as Fusion's Align does
// for a body, by clicks on its points:
// - Base: three points clicked give a plane (scans without a clean flat
//   face), or a flat area clicked is fitted with a plane (the model's
//   `point_cloud_patch_fit`), which becomes the XY plane, the scan standing
//   on it (the outside of the face clicked faces down). "As Scanned" keeps
//   the scan's tilt.
// - X Axis: a side face clicked (the edge it makes with the base lies
//   along X), a round face such as a spindle (its axis lies along X), two
//   points (X runs from the first to the second), or as scanned.
// - Origin: the middle of the scan's box, or a point clicked; the base
//   stays on XY.
// Flip Base turns the scan over, Flip X turns it half round about Z. The
// cloud is drawn where it goes while the panel is open
// (DocumentHost::previewPointCloudMotion, as Move Point Cloud's); OK runs
// one `move_point_cloud`, one undo step. Backspace takes the last click
// back.
#include "PointCloudOrigin.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <QByteArray>
#include <QHash>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QObject>
#include <QStringList>
#include <QtMath>

#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <gp_XYZ.hxx>

#include "../browser/DocumentHost.hpp"
#include "../framework/Json.hpp"
#include "../framework/NoticeLevel.hpp"
#include "../view/PointClouds.hpp"
#include "CommandSupport.hpp"

// The labels of this file's fixed choices for the catalogues.
[[maybe_unused]] static const char* const kPointCloudOriginChoiceNames[] = {
    QT_TRANSLATE_NOOP("Choice", "Flat Face"),    QT_TRANSLATE_NOOP("Choice", "As Scanned"),
    QT_TRANSLATE_NOOP("Choice", "Side Face"),    QT_TRANSLATE_NOOP("Choice", "Round Face"),
    QT_TRANSLATE_NOOP("Choice", "Two Points"),   QT_TRANSLATE_NOOP("Choice", "Middle of Scan"),
    QT_TRANSLATE_NOOP("Choice", "Picked Point"), QT_TRANSLATE_NOOP("Choice", "First Base Edge"),
};

namespace mitcad {
namespace {

const QString kCloud = QStringLiteral("cloud");
const QString kClouds = QStringLiteral("clouds");
const QString kBase = QStringLiteral("base");
const QString kXBy = QStringLiteral("x_by");
const QString kOrigin = QStringLiteral("origin");
const QString kFlipBase = QStringLiteral("flip_base");
const QString kFlipX = QStringLiteral("flip_x");
// The clicks' results: "base" and "x" (the model's fits, with the click's
// "radius"), "x_points" (two points) and "origin" (a point), in the
// design's coordinates where the cloud lies now.
const QString kPicks = QStringLiteral("picks");
const QString kView = QStringLiteral("view");
const QString kXPoints = QStringLiteral("x_points");
// Three points clicked for the base's plane, or for a side's (X by Side 3
// Points); with the third, the plane is kept as "base" or "x".
const QString kBasePoints = QStringLiteral("base_points");
const QString kSidePoints = QStringLiteral("x_side_points");

// A click fits the points within this many pixels of it: zoom in for a
// smaller area.
constexpr double kPickPixels = 25.0;

QJsonArray pointJson(const gp_XYZ& p) { return QJsonArray{p.X(), p.Y(), p.Z()}; }

std::optional<gp_XYZ> xyzOf(const QJsonValue& value) {
  const QJsonArray a = value.toArray();
  if (a.size() != 3) {
    return std::nullopt;
  }
  const gp_XYZ p(a.at(0).toDouble(NAN), a.at(1).toDouble(NAN), a.at(2).toDouble(NAN));
  if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(p.Z())) {
    return std::nullopt;
  }
  return p;
}

std::optional<gp_XYZ> unitOf(const QJsonValue& value) {
  const std::optional<gp_XYZ> v = xyzOf(value);
  if (!v || v->Modulus() < 1e-12) {
    return std::nullopt;
  }
  return *v / v->Modulus();
}

// The design's point clouds' names and boxes, kept in the panel's state.
void keepClouds(CommandState& state, const CommandContext& context) {
  QJsonArray names;
  QJsonObject boxes;
  try {
    for (const QJsonValue& value : context.queryArray(QStringLiteral("point_clouds"))) {
      const QJsonObject cloud = value.toObject();
      const QString name = cloud.value(QStringLiteral("name")).toString();
      names.append(name);
      boxes.insert(name, cloud.value(QStringLiteral("bounds")));
    }
  } catch (const std::exception&) {
  }
  state.setObject(kClouds, {{QStringLiteral("names"), names}, {QStringLiteral("bounds"), boxes}});
}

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

// The chosen cloud's box in the design: its eight corners.
std::vector<gp_XYZ> boxCorners(const CommandState& state) {
  const QJsonArray bounds =
      state.object(kClouds).value(QStringLiteral("bounds")).toObject().value(state.choice(kCloud)).toArray();
  const std::optional<gp_XYZ> low = bounds.size() == 2 ? xyzOf(bounds.at(0)) : std::nullopt;
  const std::optional<gp_XYZ> high = bounds.size() == 2 ? xyzOf(bounds.at(1)) : std::nullopt;
  if (!low || !high) {
    return {};
  }
  std::vector<gp_XYZ> corners;
  for (int k = 0; k < 8; ++k) {
    corners.emplace_back((k & 1) ? high->X() : low->X(), (k & 2) ? high->Y() : low->Y(),
                         (k & 4) ? high->Z() : low->Z());
  }
  return corners;
}

std::optional<gp_XYZ> boxMiddle(const CommandState& state) {
  const std::vector<gp_XYZ> corners = boxCorners(state);
  if (corners.empty()) {
    return std::nullopt;
  }
  return (corners.front() + corners.back()) * 0.5;
}

// The way towards the viewer at the cloud's middle, kept for the plane
// the clicks are taken on.
void keepView(CommandState& state, const CommandContext& context) {
  const std::optional<gp_XYZ> middle = boxMiddle(state);
  const std::optional<gp_Dir> toward = middle ? context.towardViewer(gp_Pnt(*middle)) : std::nullopt;
  if (!toward) {
    return;
  }
  const QJsonArray normal{toward->X(), toward->Y(), toward->Z()};
  if (state.object(kView).value(QStringLiteral("normal")).toArray() != normal) {
    state.setObject(kView, QJsonObject{{QStringLiteral("normal"), normal}});
  }
}

// The points of a cloud as the view draws them, read again when its entry
// of `point_clouds` changes. A hidden cloud has none.
class ShownCloud {
public:
  const PointCloudDrawn* of(const QString& name, const CommandContext& context) {
    QJsonObject entry;
    try {
      for (const QJsonValue& value : context.queryArray(QStringLiteral("point_clouds"))) {
        if (value.toObject().value(QStringLiteral("name")).toString() == name) {
          entry = value.toObject();
          break;
        }
      }
    } catch (const std::exception&) {
      return nullptr;
    }
    if (entry.isEmpty() || !entry.value(QStringLiteral("visible")).toBool(true)) {
      return nullptr;
    }
    entry.remove(QStringLiteral("slice"));
    const QByteArray key = compactJson(entry);
    if (m_name == name && m_key == key) {
      return &m_drawn;
    }
    try {
      m_drawn = pointCloudDrawnOf(context.queryObject(
          {{QStringLiteral("query"), QStringLiteral("point_cloud_points")}, {QStringLiteral("name"), name}}));
    } catch (const std::exception&) {
      m_name.clear();
      return nullptr;
    }
    m_name = name;
    m_key = key;
    return &m_drawn;
  }

private:
  QString m_name;
  QByteArray m_key;
  PointCloudDrawn m_drawn;
};

// The cloud's point that the view shows under the pointer: of its points
// within a few pixels of the pointer's ray (through `onRay`, towards the
// viewer), the one nearest the ray, or of those about as near the one
// nearest the viewer. As Align Point Cloud's (PointCloudTools.cpp).
std::optional<gp_XYZ> pointUnderPointer(const PointCloudDrawn& cloud, const gp_Pnt& onRay,
                                        const CommandContext& context) {
  const std::optional<gp_Dir> toward = context.towardViewer(onRay);
  const double pixel = context.pixelSize(onRay);
  if (!toward || !std::isfinite(pixel) || pixel <= 0.0) {
    return std::nullopt;
  }
  constexpr double kReach = 8.0;  // pixels from the pointer
  constexpr double kAsNear = 1.5; // pixels: about as near the ray
  const gp_XYZ way = toward->XYZ();
  const double wide = 4.0 * kReach * pixel;
  struct Near {
    gp_XYZ at;
    double pixels;
    double along;
  };
  std::vector<Near> candidates;
  const auto& m = cloud.linear;
  const auto& t = cloud.translation;
  for (std::size_t i = 0; i < cloud.count(); ++i) {
    const double x = cloud.points[3 * i];
    const double y = cloud.points[3 * i + 1];
    const double z = cloud.points[3 * i + 2];
    const gp_XYZ q(m[0][0] * x + m[0][1] * y + m[0][2] * z + t[0], m[1][0] * x + m[1][1] * y + m[1][2] * z + t[1],
                   m[2][0] * x + m[2][1] * y + m[2][2] * z + t[2]);
    const gp_XYZ from = q - onRay.XYZ();
    const double along = from.Dot(way);
    const double off = (from - way * along).Modulus();
    if (off > wide) {
      continue;
    }
    const double size = context.pixelSize(gp_Pnt(q));
    const double pixels = off / (std::isfinite(size) && size > 0.0 ? size : pixel);
    if (pixels <= kReach) {
      candidates.push_back({q, pixels, along});
    }
  }
  if (candidates.empty()) {
    return std::nullopt;
  }
  double nearest = candidates.front().pixels;
  for (const Near& each : candidates) {
    nearest = std::min(nearest, each.pixels);
  }
  const Near* front = nullptr;
  for (const Near& each : candidates) {
    if (each.pixels <= nearest + kAsNear && (front == nullptr || each.along > front->along)) {
      front = &each;
    }
  }
  return front->at;
}

// What the next click in the view is for.
enum class Step { None, Base, Base3, XFace, XSide3, XRound, XPoint, Origin };

Step nextStep(const CommandState& state) {
  const QJsonObject picks = state.object(kPicks);
  if (state.choice(kBase) == QStringLiteral("face") && !picks.contains(kBase)) {
    return Step::Base;
  }
  if (state.choice(kBase) == QStringLiteral("points") && !picks.contains(kBase)) {
    return Step::Base3;
  }
  const QString x = state.choice(kXBy);
  if (x == QStringLiteral("side3") && !picks.contains(QStringLiteral("x"))) {
    return Step::XSide3;
  }
  if (x == QStringLiteral("edge") && !picks.contains(QStringLiteral("x"))) {
    return Step::XFace;
  }
  if (x == QStringLiteral("round") && !picks.contains(QStringLiteral("x"))) {
    return Step::XRound;
  }
  if (x == QStringLiteral("points") && picks.value(kXPoints).toArray().size() < 2) {
    return Step::XPoint;
  }
  if (state.choice(kOrigin) == QStringLiteral("point") && !picks.contains(kOrigin)) {
    return Step::Origin;
  }
  return Step::None;
}

QString stepHint(Step step, const CommandState& state) {
  switch (step) {
  case Step::Base:
    return QObject::tr("XY Plane: click a flat face of the scan: it lies on the XY plane.");
  case Step::Base3:
    return QObject::tr("XY Plane: click point %1 of 3 on a flat face: the plane through them lies on the XY plane.")
        .arg(state.object(kPicks).value(kBasePoints).toArray().size() + 1);
  case Step::XSide3:
    return QObject::tr("Click point %1 of 3 on a side: the edge its plane makes with the base lies along X.")
        .arg(state.object(kPicks).value(kSidePoints).toArray().size() + 1);
  case Step::XFace:
    return QObject::tr("Click a side face: the edge it makes with the base lies along X.");
  case Step::XRound:
    return QObject::tr("Click a round face, such as a spindle or a shaft: its "
                       "axis lies along X.");
  case Step::XPoint:
    return state.object(kPicks).value(kXPoints).toArray().isEmpty()
               ? QObject::tr("X Axis: click one end of a straight edge.")
               : QObject::tr("X Axis: click the other end of the edge. X runs from the first click to this one.");
  case Step::Origin:
    return QObject::tr("Origin: click the point that goes to 0, 0, 0.");
  case Step::None:
    break;
  }
  return QString();
}

void dropPick(CommandState& state, const QString& key) {
  QJsonObject picks = state.object(kPicks);
  picks.remove(key);
  state.setObject(kPicks, picks);
}

// A point clicked for a plane through three: added to `list`; with the
// third, the plane through them is kept as `plane`, its normal facing the
// viewer (the outside of the face), as a face's fit is. False, with why,
// for a point on the line of the first two.
bool addPlanePoint(QJsonObject& picks, const QString& list, const QString& plane, const gp_XYZ& hit,
                   const std::optional<gp_Dir>& toward, QString* why) {
  QJsonArray points = picks.value(list).toArray();
  if (points.size() >= 3) {
    return false;
  }
  points.append(pointJson(hit));
  if (points.size() == 3) {
    const std::optional<gp_XYZ> a = xyzOf(points.at(0));
    const std::optional<gp_XYZ> b = xyzOf(points.at(1));
    if (!a || !b) {
      return false;
    }
    gp_XYZ normal = (*b - *a).Crossed(hit - *a);
    const double size = std::max({(*b - *a).Modulus(), (hit - *a).Modulus(), (hit - *b).Modulus()});
    if (normal.Modulus() < 1e-3 * size * size) {
      *why = QObject::tr("The three points lie on a line: click a third point away from the line of the first two.");
      return false;
    }
    normal /= normal.Modulus();
    if (toward && normal.Dot(toward->XYZ()) < 0.0) {
      normal.Reverse();
    }
    const gp_XYZ middle = (*a + *b + hit) / 3.0;
    const double reach = std::max({(*a - middle).Modulus(), (*b - middle).Modulus(), (hit - middle).Modulus()});
    picks.insert(plane, QJsonObject{{QStringLiteral("shape"), QStringLiteral("plane")},
                                    {QStringLiteral("origin"), pointJson(middle)},
                                    {QStringLiteral("normal"), pointJson(normal)},
                                    {QStringLiteral("points"), 3},
                                    {QStringLiteral("three"), true},
                                    {QStringLiteral("pick_radius"), reach}});
  }
  picks.insert(list, points);
  return true;
}

// Where the scan goes: the design point `at` goes to the origin, `x`, `y`
// and `z` (unit, right-handed) along the design's X, Y and Z.
struct Frame {
  gp_XYZ x;
  gp_XYZ y;
  gp_XYZ z;
  gp_XYZ at;
};

// The frame of the clicks and choices, or why there is none.
std::optional<Frame> frameOf(const CommandState& state, QString* why) {
  const QJsonObject picks = state.object(kPicks);
  gp_XYZ z(0.0, 0.0, 1.0);
  std::optional<gp_XYZ> ground;
  if (state.choice(kBase) == QStringLiteral("face") || state.choice(kBase) == QStringLiteral("points")) {
    const QJsonObject base = picks.value(kBase).toObject();
    const std::optional<gp_XYZ> origin = xyzOf(base.value(QStringLiteral("origin")));
    const std::optional<gp_XYZ> normal = unitOf(base.value(QStringLiteral("normal")));
    if (!origin || !normal) {
      *why = stepHint(Step::Base, state);
      return std::nullopt;
    }
    // The outside of the face clicked faces down: the scan stands on XY.
    z = normal->Reversed();
    ground = *origin;
  }
  if (state.checked(kFlipBase)) {
    z.Reverse();
  }
  const QString xBy = state.choice(kXBy);
  gp_XYZ along(1.0, 0.0, 0.0);
  if (xBy == QStringLiteral("edge") || xBy == QStringLiteral("side3")) {
    const std::optional<gp_XYZ> side =
        unitOf(picks.value(QStringLiteral("x")).toObject().value(QStringLiteral("normal")));
    if (!side) {
      *why = stepHint(Step::XFace, state);
      return std::nullopt;
    }
    along = z.Crossed(*side);
  } else if (xBy == QStringLiteral("round")) {
    const std::optional<gp_XYZ> axis =
        unitOf(picks.value(QStringLiteral("x")).toObject().value(QStringLiteral("axis")));
    if (!axis) {
      *why = stepHint(Step::XRound, state);
      return std::nullopt;
    }
    along = *axis;
  } else if (xBy == QStringLiteral("base_edge")) {
    // From the base's first point to its second: click those two along a
    // straight edge of the scan.
    const QJsonArray points = picks.value(kBasePoints).toArray();
    const std::optional<gp_XYZ> from = points.size() == 3 ? xyzOf(points.at(0)) : std::nullopt;
    const std::optional<gp_XYZ> to = points.size() == 3 ? xyzOf(points.at(1)) : std::nullopt;
    if (!from || !to) {
      *why = state.choice(kBase) == QStringLiteral("points")
                 ? stepHint(Step::Base3, state)
                 : QObject::tr("First Base Edge needs the base by 3 Points: choose another X Axis.");
      return std::nullopt;
    }
    along = *to - *from;
  } else if (xBy == QStringLiteral("points")) {
    const QJsonArray points = picks.value(kXPoints).toArray();
    const std::optional<gp_XYZ> from = points.size() == 2 ? xyzOf(points.at(0)) : std::nullopt;
    const std::optional<gp_XYZ> to = points.size() == 2 ? xyzOf(points.at(1)) : std::nullopt;
    if (!from || !to) {
      *why = stepHint(Step::XPoint, state);
      return std::nullopt;
    }
    along = *to - *from;
  } else if ((along - z * along.Dot(z)).Modulus() < 0.1) {
    // As scanned: the design's X laid onto the base, or its Y when X
    // stands nearly upright.
    along = gp_XYZ(0.0, 1.0, 0.0);
  }
  gp_XYZ x = along - z * along.Dot(z);
  if (x.Modulus() < 1e-6 * std::max(1.0, along.Modulus())) {
    *why = QObject::tr("The X direction stands upright on the base: pick "
                       "another face or other points.");
    return std::nullopt;
  }
  x /= x.Modulus();
  if (state.checked(kFlipX)) {
    x.Reverse();
  }
  Frame frame{x, z.Crossed(x), z, gp_XYZ()};
  const std::vector<gp_XYZ> corners = boxCorners(state);
  if (corners.empty()) {
    *why = QObject::tr("The point cloud has no points.");
    return std::nullopt;
  }
  std::optional<gp_XYZ> to = (corners.front() + corners.back()) * 0.5;
  if (state.choice(kOrigin) == QStringLiteral("point")) {
    to = xyzOf(picks.value(kOrigin));
    if (!to) {
      *why = stepHint(Step::Origin, state);
      return std::nullopt;
    }
  }
  double level = 0.0;
  if (ground) {
    level = ground->Dot(z); // the base on XY
  } else if (state.choice(kOrigin) == QStringLiteral("point")) {
    level = to->Dot(z);
  } else {
    // As scanned, at the middle: the bottom of the box on XY.
    level = corners.front().Dot(z);
    for (const gp_XYZ& corner : corners) {
      level = std::min(level, corner.Dot(z));
    }
  }
  frame.at = x * to->Dot(x) + frame.y * to->Dot(frame.y) + z * level;
  return frame;
}

// The motion that takes the frame onto the design's axes: a point's
// coordinates in the frame.
gp_Trsf motionOf(const Frame& frame) {
  gp_Trsf motion;
  motion.SetTransformation(gp_Ax3(gp_Pnt(frame.at), gp_Dir(frame.z), gp_Dir(frame.x)));
  return motion;
}

QJsonObject motionJson(const gp_Trsf& motion) {
  QJsonArray linear;
  for (int row = 1; row <= 3; ++row) {
    linear.append(QJsonArray{motion.Value(row, 1), motion.Value(row, 2), motion.Value(row, 3)});
  }
  return {{QStringLiteral("linear"), linear},
          {QStringLiteral("translation"), QJsonArray{motion.Value(1, 4), motion.Value(2, 4), motion.Value(3, 4)}}};
}

void addCircle(std::vector<std::vector<gp_Pnt>>& lines, const gp_XYZ& middle, const gp_XYZ& normal, double radius) {
  if (normal.Modulus() < 1e-12 || !(radius > 0.0)) {
    return;
  }
  const gp_Ax2 frame{gp_Pnt(middle), gp_Dir(normal)};
  const gp_XYZ u = frame.XDirection().XYZ();
  const gp_XYZ v = frame.YDirection().XYZ();
  std::vector<gp_Pnt> ring;
  for (int k = 0; k <= 48; ++k) {
    const double a = 6.283185307179586 * k / 48.0; // a whole turn in 48 steps
    ring.emplace_back(middle + u * (radius * std::cos(a)) + v * (radius * std::sin(a)));
  }
  lines.push_back(std::move(ring));
}

void addCross(std::vector<std::vector<gp_Pnt>>& lines, const gp_XYZ& at, double arm) {
  for (int axis = 1; axis <= 3; ++axis) {
    gp_XYZ step(0.0, 0.0, 0.0);
    step.SetCoord(axis, arm);
    lines.push_back({gp_Pnt(at - step), gp_Pnt(at + step)});
  }
}

// What the clicks found, for the panel.
QString fitsText(const CommandState& state) {
  const QJsonObject picks = state.object(kPicks);
  QStringList parts;
  const auto mm = [](double value) { return QStringLiteral("%1 mm").arg(value, 0, 'f', 3); };
  const QJsonObject base = picks.value(kBase).toObject();
  if (base.value(QStringLiteral("three")).toBool()) {
    parts << QObject::tr("Base: the plane through 3 points");
  } else if (!base.isEmpty()) {
    parts << QObject::tr("Base: %1 points, flat within %2")
                 .arg(base.value(QStringLiteral("points")).toInt())
                 .arg(mm(base.value(QStringLiteral("rms_mm")).toDouble()));
  }
  const QJsonObject x = picks.value(QStringLiteral("x")).toObject();
  if (x.value(QStringLiteral("shape")).toString() == QStringLiteral("cylinder")) {
    parts << QObject::tr("Round face: diameter %1").arg(mm(2.0 * x.value(QStringLiteral("radius")).toDouble()));
  } else if (x.value(QStringLiteral("three")).toBool()) {
    parts << QObject::tr("Side: the plane through 3 points");
  } else if (!x.isEmpty()) {
    parts << QObject::tr("Side face: %1 points, flat within %2")
                 .arg(x.value(QStringLiteral("points")).toInt())
                 .arg(mm(x.value(QStringLiteral("rms_mm")).toDouble()));
  }
  return parts.join(QStringLiteral("; "));
}

} // namespace

CommandDef pointCloudOriginCommand(DocumentHost& host, ChosenCloud chosen) {
  CommandDef def;
  def.id = QStringLiteral("insert.align_point_cloud_origin");
  def.name = QObject::tr("Align Point Cloud to Origin");
  def.icon = QStringLiteral("point-cloud-align");
  def.tooltip = QObject::tr("Squares a scan to the origin: click three points or a flat face for the ground, "
                            "then a side or a round face for the X axis");
  def.keywords = {QStringLiteral("scan"),   QStringLiteral("align"),  QStringLiteral("origin"),
                  QStringLiteral("level"),  QStringLiteral("square"), QStringLiteral("center"),
                  QStringLiteral("centre"), QStringLiteral("ground"), QStringLiteral("point cloud")};
  def.modelCommand = true;
  def.editedKind = QStringLiteral("point cloud");
  const QVector<QPair<QString, QString>> bases = {{QStringLiteral("points"), QStringLiteral("3 Points")},
                                                  {QStringLiteral("face"), QStringLiteral("Flat Face")},
                                                  {QStringLiteral("keep"), QStringLiteral("As Scanned")}};
  const QVector<QPair<QString, QString>> xBys = {{QStringLiteral("points"), QStringLiteral("Two Points")},
                                                 {QStringLiteral("base_edge"), QStringLiteral("First Base Edge")},
                                                 {QStringLiteral("edge"), QStringLiteral("Side Face")},
                                                 {QStringLiteral("side3"), QStringLiteral("Side 3 Points")},
                                                 {QStringLiteral("round"), QStringLiteral("Round Face")},
                                                 {QStringLiteral("keep"), QStringLiteral("As Scanned")}};
  const QVector<QPair<QString, QString>> origins = {{QStringLiteral("point"), QStringLiteral("Picked Point")},
                                                    {QStringLiteral("middle"), QStringLiteral("Middle of Scan")}};
  const auto shown = std::make_shared<ShownCloud>();
  def.inputs = {
      choiceInput(kCloud, QObject::tr("Point Cloud"), {}, QString())
          .withChoices(cloudChoices)
          .withTooltip(QObject::tr("The scanned points to square up"))
          .withOnChange([](CommandState& state, const CommandContext& context) {
            state.setObject(kPicks, QJsonObject());
            keepView(state, context);
          }),
      choiceInput(kBase, QObject::tr("XY Plane"), bases, QStringLiteral("points"))
          .withTooltip(QObject::tr("The ground the scan stands on: the plane through three points clicked, or a flat "
                                   "face clicked, becomes the XY plane; or the scan keeps its tilt"))
          .withOnChange([](CommandState& state, const CommandContext&) {
            dropPick(state, kBase);
            dropPick(state, kBasePoints);
          }),
      flipInput(kFlipBase, QObject::tr("Flip Base"))
          .withTooltip(QObject::tr("Turn the scan upside down: it hangs below the XY plane")),
      choiceInput(kXBy, QObject::tr("X Axis"), xBys, QStringLiteral("points"))
          .withTooltip(QObject::tr("What lies along X: the line from the base's first point to its second, the edge a "
                                   "side face (or the plane through three points "
                                   "on a side) makes with the base, the axis of a round face, the line through "
                                   "two points, or as scanned"))
          .withOnChange([](CommandState& state, const CommandContext&) {
            dropPick(state, QStringLiteral("x"));
            dropPick(state, kXPoints);
            dropPick(state, kSidePoints);
          }),
      flipInput(kFlipX, QObject::tr("Flip X")).withTooltip(QObject::tr("Turn the scan half round about Z")),
      choiceInput(kOrigin, QObject::tr("Origin"), origins, QStringLiteral("point"))
          .withTooltip(QObject::tr("What goes to the origin: the middle of the "
                                   "scan, or a point clicked; the base "
                                   "stays on the XY plane"))
          .withOnChange([](CommandState& state, const CommandContext&) { dropPick(state, kOrigin); }),
  };
  def.preselect = [chosen](const Selection&, CommandState& state, const CommandContext& context) {
    keepClouds(state, context);
    const QJsonArray names = cloudNames(state);
    const QString given = chosen ? chosen() : QString();
    if (!given.isEmpty() && names.contains(given)) {
      state.setChoice(kCloud, given);
    } else if (state.choice(kCloud).isEmpty() && !names.isEmpty()) {
      state.setChoice(kCloud, names.first().toString());
    }
    keepView(state, context);
  };
  // The clicks on the scan: on a plane through its middle facing the view,
  // the click's point there standing for the pointer's ray; the cloud's
  // point the view shows under it is taken. Only while a click is wanted:
  // the scan is drawn where it lies until then.
  def.cursorPlane = [](const CommandState& state) -> std::optional<gp_Ax3> {
    if (nextStep(state) == Step::None) {
      return std::nullopt;
    }
    const std::optional<gp_XYZ> middle = boxMiddle(state);
    if (!middle) {
      return std::nullopt;
    }
    const std::optional<gp_XYZ> normal = unitOf(state.object(kView).value(QStringLiteral("normal")));
    return gp_Ax3(gp_Pnt(*middle), normal ? gp_Dir(*normal) : gp_Dir(0.0, 0.0, 1.0));
  };
  def.cursorPlaneMoved = [](const std::optional<gp_Pnt>&, CommandState& state, const CommandContext& context) {
    keepView(state, context); // the view may have turned
    return false;
  };
  def.cursorPlaneClicked = [&host, shown](const gp_Pnt& point, CommandState& state, const CommandContext& context) {
    const Step step = nextStep(state);
    const QString cloud = state.choice(kCloud);
    if (step == Step::None || cloud.isEmpty()) {
      return false;
    }
    const PointCloudDrawn* drawn = shown->of(cloud, context);
    const std::optional<gp_XYZ> hit = drawn != nullptr ? pointUnderPointer(*drawn, point, context) : std::nullopt;
    if (!hit) {
      host.showStatus(QObject::tr("Click on the points of %1.").arg(cloud), NoticeLevel::Hint);
      return false;
    }
    QJsonObject picks = state.object(kPicks);
    // A click on (nearly) the point just clicked for the same pick is taken
    // once: a double click, or a click the view gives twice, would otherwise
    // be the second end of the X axis, a line of no length whose direction
    // is the scan's noise.
    const QString list = step == Step::Base3    ? kBasePoints
                         : step == Step::XSide3 ? kSidePoints
                         : step == Step::XPoint ? kXPoints
                                                : QString();
    if (!list.isEmpty()) {
      const double pixel = context.pixelSize(gp_Pnt(*hit));
      const double apart = std::isfinite(pixel) && pixel > 0.0 ? 10.0 * pixel : 0.5;
      for (const QJsonValue& value : picks.value(list).toArray()) {
        const std::optional<gp_XYZ> before = xyzOf(value);
        if (before && (*before - *hit).Modulus() < apart) {
          host.showStatus(QObject::tr("That point is already clicked: click a point farther away."), NoticeLevel::Hint);
          return false;
        }
      }
    }
    if (step == Step::Base3 || step == Step::XSide3) {
      QString why;
      const bool base = step == Step::Base3;
      if (!addPlanePoint(picks, base ? kBasePoints : kSidePoints, base ? kBase : QStringLiteral("x"), *hit,
                         context.towardViewer(gp_Pnt(*hit)), &why)) {
        if (!why.isEmpty()) {
          host.showStatus(why, NoticeLevel::Warning);
        }
        return false;
      }
    } else if (step == Step::XPoint) {
      QJsonArray points = picks.value(kXPoints).toArray();
      points.append(pointJson(*hit));
      picks.insert(kXPoints, points);
    } else if (step == Step::Origin) {
      picks.insert(kOrigin, pointJson(*hit));
    } else {
      const double pixel = context.pixelSize(gp_Pnt(*hit));
      if (!std::isfinite(pixel) || pixel <= 0.0) {
        return false;
      }
      const double radius = kPickPixels * pixel;
      QJsonObject request{
          {QStringLiteral("query"), QStringLiteral("point_cloud_patch_fit")},
          {QStringLiteral("name"), cloud},
          {QStringLiteral("center"), pointJson(*hit)},
          {QStringLiteral("radius"), radius},
          {QStringLiteral("shape"), step == Step::XRound ? QStringLiteral("cylinder") : QStringLiteral("plane")}};
      if (const std::optional<gp_Dir> toward = context.towardViewer(gp_Pnt(*hit))) {
        request.insert(QStringLiteral("toward"), QJsonArray{toward->X(), toward->Y(), toward->Z()});
      }
      QJsonObject fit;
      try {
        fit = context.queryObject(request);
      } catch (const std::exception& error) {
        host.showStatus(errorText(error), NoticeLevel::Warning);
        return false;
      }
      fit.insert(QStringLiteral("pick_radius"), radius);
      picks.insert(step == Step::Base ? kBase : QStringLiteral("x"), fit);
    }
    state.setObject(kPicks, picks);
    keepView(state, context);
    return true;
  };
  // Backspace takes the last click back.
  def.backspace = [](CommandState& state, const CommandContext&) {
    QJsonObject picks = state.object(kPicks);
    // A plane of three points goes with its third point.
    const auto takeLast = [&picks](const QString& list, const QString& plane) {
      QJsonArray points = picks.value(list).toArray();
      if (points.isEmpty()) {
        return false;
      }
      points.removeLast();
      picks.insert(list, points);
      picks.remove(plane);
      return true;
    };
    if (picks.contains(kOrigin)) {
      picks.remove(kOrigin);
    } else if (!picks.value(kXPoints).toArray().isEmpty()) {
      QJsonArray points = picks.value(kXPoints).toArray();
      points.removeLast();
      picks.insert(kXPoints, points);
    } else if (takeLast(kSidePoints, QStringLiteral("x"))) {
      // the side's last point and its plane
    } else if (picks.contains(QStringLiteral("x"))) {
      picks.remove(QStringLiteral("x"));
    } else if (takeLast(kBasePoints, kBase)) {
      // the base's last point and its plane
    } else if (picks.contains(kBase)) {
      picks.remove(kBase);
    } else {
      return false;
    }
    state.setObject(kPicks, picks);
    return true;
  };
  def.build = [](const CommandState& state, const CommandContext&) -> Built {
    const QString cloud = state.choice(kCloud);
    if (cloud.isEmpty()) {
      return Built::failure(QObject::tr("Insert a point cloud first (Insert › Point Cloud)."), kCloud);
    }
    const Step step = nextStep(state);
    if (step != Step::None) {
      return Built::asking(stepHint(step, state));
    }
    QString why;
    const std::optional<Frame> frame = frameOf(state, &why);
    if (!frame) {
      return Built::failure(why, kXBy);
    }
    // Turned about the point that goes to the origin, then moved by it
    // back to the origin: a point's coordinates in the frame.
    const gp_Trsf motion = motionOf(*frame);
    QJsonObject command{{QStringLiteral("cmd"), QStringLiteral("move_point_cloud")},
                        {QStringLiteral("name"), cloud},
                        {QStringLiteral("translate"), QJsonArray{-frame->at.X(), -frame->at.Y(), -frame->at.Z()}}};
    gp_Vec axis;
    double angle = 0.0;
    motion.GetRotation().GetVectorAndAngle(axis, angle);
    if (std::abs(angle) > 1e-12 && axis.Magnitude() > 1e-12) {
      axis.Normalize();
      command.insert(QStringLiteral("rotate"),
                     QJsonObject{{QStringLiteral("origin"), pointJson(frame->at)},
                                 {QStringLiteral("axis"), QJsonArray{axis.X(), axis.Y(), axis.Z()}},
                                 {QStringLiteral("angle"), qRadiansToDegrees(angle)}});
    }
    return Built::of({{QStringLiteral("commands"), QJsonArray{command}}});
  };
  // The clicked areas (a ring each, an axis' line, crosses at points) and
  // the scan drawn where it goes once every click is in.
  def.viewLines = [&host](const CommandState& state, const CommandContext& context) {
    std::vector<std::vector<gp_Pnt>> lines;
    const QJsonObject picks = state.object(kPicks);
    for (const QString& key : {kBase, QStringLiteral("x")}) {
      const QJsonObject fit = picks.value(key).toObject();
      const double radius = fit.value(QStringLiteral("pick_radius")).toDouble();
      if (fit.value(QStringLiteral("shape")).toString() == QStringLiteral("cylinder")) {
        const std::optional<gp_XYZ> at = xyzOf(fit.value(QStringLiteral("axis_point")));
        const std::optional<gp_XYZ> axis = unitOf(fit.value(QStringLiteral("axis")));
        if (at && axis) {
          lines.push_back({gp_Pnt(*at - *axis * (3.0 * radius)), gp_Pnt(*at + *axis * (3.0 * radius))});
          addCircle(lines, *at, *axis, fit.value(QStringLiteral("radius")).toDouble());
        }
      } else if (const std::optional<gp_XYZ> origin = xyzOf(fit.value(QStringLiteral("origin")))) {
        if (const std::optional<gp_XYZ> normal = unitOf(fit.value(QStringLiteral("normal")))) {
          addCircle(lines, *origin, *normal, radius);
          lines.push_back({gp_Pnt(*origin), gp_Pnt(*origin + *normal * radius)});
        }
      }
    }
    std::vector<gp_XYZ> points;
    for (const QString& list : {kBasePoints, kSidePoints}) {
      std::vector<gp_XYZ> corners;
      for (const QJsonValue& value : picks.value(list).toArray()) {
        if (const std::optional<gp_XYZ> p = xyzOf(value)) {
          corners.push_back(*p);
          points.push_back(*p);
        }
      }
      // The triangle of the points clicked so far.
      for (std::size_t k = 1; k < corners.size(); ++k) {
        lines.push_back({gp_Pnt(corners[k - 1]), gp_Pnt(corners[k])});
      }
      if (corners.size() == 3) {
        lines.push_back({gp_Pnt(corners[2]), gp_Pnt(corners[0])});
      }
    }
    std::vector<gp_XYZ> line;
    for (const QJsonValue& value : picks.value(kXPoints).toArray()) {
      if (const std::optional<gp_XYZ> p = xyzOf(value)) {
        line.push_back(*p);
        points.push_back(*p);
      }
    }
    if (line.size() == 2) {
      lines.push_back({gp_Pnt(line[0]), gp_Pnt(line[1])});
    }
    if (const std::optional<gp_XYZ> p = xyzOf(picks.value(kOrigin))) {
      points.push_back(*p);
    }
    for (const gp_XYZ& p : points) {
      const double pixel = context.pixelSize(gp_Pnt(p));
      addCross(lines, p, std::isfinite(pixel) && pixel > 0.0 ? 6.0 * pixel : 0.5);
    }
    QString why;
    const std::optional<Frame> frame = nextStep(state) == Step::None ? frameOf(state, &why) : std::nullopt;
    if (!frame) {
      host.previewPointCloudMotion(QString(), QJsonObject());
      // While clicks remain: where the design's axes will lie on the scan
      // as it is now, from the clicks so far (an X not yet clicked as
      // scanned, an origin not yet clicked at the middle): X long with an
      // arrowhead, Y shorter, Z shortest.
      CommandState sofar = state;
      const QJsonObject picks = state.object(kPicks);
      if (!picks.contains(QStringLiteral("x")) && picks.value(kXPoints).toArray().size() < 2 &&
          state.choice(kXBy) != QStringLiteral("base_edge")) {
        sofar.setChoice(kXBy, QStringLiteral("keep"));
      }
      if (!picks.contains(kOrigin)) {
        sofar.setChoice(kOrigin, QStringLiteral("middle"));
      }
      const std::optional<Frame> partial = nextStep(sofar) == Step::None ? frameOf(sofar, &why) : std::nullopt;
      const std::vector<gp_XYZ> corners = boxCorners(state);
      if (partial && !corners.empty()) {
        const double size = 0.4 * (corners.back() - corners.front()).Modulus();
        const gp_XYZ o = partial->at;
        const gp_XYZ tip = o + partial->x * size;
        lines.push_back({gp_Pnt(o), gp_Pnt(tip)});
        lines.push_back({gp_Pnt(tip - partial->x * (0.08 * size) + partial->y * (0.04 * size)), gp_Pnt(tip),
                         gp_Pnt(tip - partial->x * (0.08 * size) - partial->y * (0.04 * size))});
        lines.push_back({gp_Pnt(o), gp_Pnt(o + partial->y * (0.6 * size))});
        lines.push_back({gp_Pnt(o), gp_Pnt(o + partial->z * (0.3 * size))});
      }
      return lines;
    }
    const gp_Trsf motion = motionOf(*frame);
    host.previewPointCloudMotion(state.choice(kCloud), motionJson(motion));
    // The marks go with the scan.
    for (std::vector<gp_Pnt>& line : lines) {
      for (gp_Pnt& p : line) {
        p.Transform(motion);
      }
    }
    return lines;
  };
  def.note = [](const CommandState& state, const CommandContext&) -> QString {
    const QString fits = fitsText(state);
    const QString done = QObject::tr("OK moves the scan here. Backspace takes the last click back.");
    return fits.isEmpty() ? done : fits + QStringLiteral(". ") + done;
  };
  def.ended = [&host](bool) { host.previewPointCloudMotion(QString(), QJsonObject()); };
  def.describe = [](const CommandState& state, const CommandContext&) {
    return QStringLiteral("Aligned point cloud %1 to the origin").arg(state.choice(kCloud));
  };
  return def;
}

} // namespace mitcad
