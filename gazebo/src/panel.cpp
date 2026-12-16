// See panel.hpp.
#include "panel.hpp"

#include <QFontMetrics>
#include <QGuiApplication>
#include <QImage>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

namespace hover
{
namespace
{
const QColor kSurface("#191919"), kInk("#efefef"), kInk2("#9c9c9c"), kGrid("#303030"), kAxis("#474747"),
  kLeft("#338ced"), kRight("#e76624"), kGood("#0aac23"), kWarning("#fbb315"), kCritical("#dc3c3d");

QFont font(int px, bool bold = false)
{
  QFont f("DejaVu Sans");
  f.setPixelSize(px);
  f.setBold(bold);
  return f;
}
QString q(const std::string & s) {return QString::fromStdString(s);}
}  // namespace

void panel_init(int & argc, char ** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");             // draws into memory only
  static QGuiApplication app(argc, argv);
}

std::string fault_text(int fault, int wheel)
{
  const std::string side = wheel == 1 ? "sol təkər" : (wheel == 2 ? "sağ təkər" : "");
  switch (fault) {
    case 1: return side + " fırlanmır";
    case 7: return "hoverbord lövhəsi cavab vermir";
    case 8: return side + "in holl datçikləri işləmir";
    case 9: return "lövhə qızıb";
    case 10: return "batareya zəifdir";
    case 12: return "dönmə giroskopla uyğun gəlmir";
    default: return "xəta " + std::to_string(fault);
  }
}

std::vector<uint8_t> panel_draw(const PanelData & d, int width, int height)
{
  QImage img(width, height, QImage::Format_RGB888);
  img.fill(kSurface);
  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing);
  const int m = 24;

  // ---- which test, what is being done, how it stands
  p.setFont(font(16));
  p.setPen(kInk2);
  p.drawText(m, 28, d.number ? QString("Sınaq %1 / %2").arg(d.number).arg(d.count) : QString("Hazırlıq"));
  p.setFont(font(26, true));
  p.setPen(kInk);
  p.drawText(m, 58, q(d.title));
  p.setFont(font(16));
  p.setPen(kInk2);
  p.drawText(QRect(m, 66, width - 2 * m, 24), Qt::AlignLeft | Qt::AlignVCenter, q(d.action));

  const QColor lamp = d.lamp == 1 ? kGood : (d.lamp == 2 ? kCritical : kWarning);
  p.setPen(Qt::NoPen);
  p.setBrush(lamp);
  p.drawEllipse(QPoint(m + 9, 108), 9, 9);
  p.setFont(font(18, true));
  p.setPen(kInk);
  p.drawText(m + 28, 115, q(d.status));
  p.setFont(font(15));
  p.setPen(kInk2);
  p.drawText(QRect(width - m - 200, 96, 200, 24), Qt::AlignRight | Qt::AlignVCenter,
    QString("batareya %1 V").arg(d.battery, 0, 'f', 1));

  // ---- wheel speeds, the last 12 s
  const int result_w = 290;
  const QRect plot(m + 44, 170, width - 2 * m - 44 - result_w - 44, height - 252);
  const double span = 12.0, t1 = std::max(d.now, span), t0 = t1 - span, lo = -1.5, hi = 1.5;
  auto X = [&](double t) {return plot.left() + (t - t0) / span * plot.width();};
  auto Y = [&](double v) {return plot.bottom() - (std::clamp(v, lo, hi) - lo) / (hi - lo) * plot.height();};
  p.setFont(font(16, true));
  p.setPen(kInk);
  p.drawText(m, 152, "Sürət, m/s");
  // legend
  int x = m + 116;
  p.setFont(font(15));
  const struct {const char * name; QColor c; bool dash;} key[] = {
    {"ESP32 əmri", kInk2, true}, {"sol təkər", kLeft, false}, {"sağ təkər", kRight, false}};
  for (const auto & k : key) {
    p.setPen(QPen(k.c, k.dash ? 2 : 3, k.dash ? Qt::DashLine : Qt::SolidLine));
    p.drawLine(x, 147, x + 24, 147);
    p.setPen(kInk2);
    p.drawText(x + 30, 152, k.name);
    x += 44 + QFontMetrics(p.font()).horizontalAdvance(k.name);
  }
  p.setFont(font(14));
  for (double v = lo; v <= hi + 1e-6; v += 0.5) {
    p.setPen(QPen(std::fabs(v) < 1e-6 ? kAxis : kGrid, 1));
    p.drawLine(QPointF(plot.left(), Y(v)), QPointF(plot.right(), Y(v)));
    p.setPen(kInk2);
    p.drawText(QRectF(m - 10, Y(v) - 10, 48, 20), Qt::AlignRight | Qt::AlignVCenter, QString::number(v, 'f', 1));
  }
  for (double t = std::ceil(t0 / 2) * 2; t <= t1; t += 2) {
    p.setPen(kInk2);
    p.drawText(QRectF(X(t) - 30, plot.bottom() + 6, 60, 20), Qt::AlignCenter, QString::number(t, 'f', 0) + " s");
  }
  p.save();
  p.setClipRect(plot.adjusted(0, -2, 0, 2));
  auto curve = [&](double Sample::* f, const QColor & c, bool dash) {
      QPainterPath path;
      bool first = true;
      for (const Sample & s : d.samples) {
        if (s.t < t0 - 0.1) {continue;}
        const QPointF at(X(s.t), Y(s.*f));
        if (first) {path.moveTo(at); first = false;} else {path.lineTo(at);}
      }
      p.setBrush(Qt::NoBrush);
      p.setPen(QPen(c, dash ? 2 : 2.5, dash ? Qt::DashLine : Qt::SolidLine));
      p.drawPath(path);
    };
  curve(&Sample::set, kInk2, true);
  curve(&Sample::left, kLeft, false);
  curve(&Sample::right, kRight, false);
  p.restore();
  p.setFont(font(14, true));
  int row = 0;
  for (const Event & e : d.events) {
    if (e.t < t0 || e.t > t1) {continue;}
    p.setPen(QPen(kInk, 1.5));
    p.drawLine(QPointF(X(e.t), plot.top()), QPointF(X(e.t), plot.bottom()));
    const int w = QFontMetrics(p.font()).horizontalAdvance(q(e.label)) + 12;
    const double left = std::clamp(X(e.t) + 5, double(plot.left()), double(plot.right() - w));
    const QRectF box(left, plot.top() + 4 + 26 * (row++ % 3), w, 22);
    p.fillRect(box, QColor(25, 25, 25, 225));
    p.drawText(box, Qt::AlignCenter, q(e.label));
  }

  // ---- results
  const int rx = width - m - result_w, rw = result_w;
  const int row_h = std::clamp((height - 206) / std::max(1, int(d.results.size())), 20, 31);
  p.setFont(font(16, true));
  p.setPen(kInk);
  p.drawText(rx, 152, "Nəticələr");
  for (size_t i = 0; i < d.results.size(); i++) {
    const Result & r = d.results[i];
    const int y = 160 + int(i) * row_h;
    if (r.state == 1) {p.fillRect(QRect(rx - 8, y, rw + 16, row_h - 1), QColor("#2a2a2a"));}
    p.setPen(QPen(kGrid, 1));
    p.drawLine(rx - 8, y + row_h - 1, rx + rw + 8, y + row_h - 1);
    p.setFont(font(19, true));
    p.setPen(r.state == 2 ? QColor("#53c556") : (r.state == 3 ? kCritical : kInk2));
    p.drawText(QRect(rx, y, 24, row_h - 1), Qt::AlignCenter,
      r.state == 2 ? "✓" : (r.state == 3 ? "✗" : (r.state == 1 ? "▶" : "·")));
    p.setFont(font(15));
    p.setPen(r.state == 0 ? kInk2 : kInk);
    p.drawText(QRect(rx + 32, y, rw - 32, row_h - 1), Qt::AlignLeft | Qt::AlignVCenter, q(r.name));
    p.setFont(font(15, true));
    p.drawText(QRect(rx + 32, y, rw - 32, row_h - 1), Qt::AlignRight | Qt::AlignVCenter, q(r.value));
  }

  // ---- what came out
  p.setFont(font(16, true));
  p.setPen(kInk);
  p.drawText(QRect(m, height - 42, width - 2 * m, 32), Qt::AlignLeft | Qt::AlignVCenter, q(d.outcome));
  p.end();

  std::vector<uint8_t> out(size_t(width) * height * 3);
  for (int y = 0; y < height; y++) {
    std::copy_n(img.constScanLine(y), width * 3, out.begin() + long(y) * width * 3);
  }
  return out;
}
}  // namespace hover
