#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <cmath>

#include "extras/vslam_keyframe_localization/runtime_views.h"
namespace keyframe {
MetricBar::MetricBar(QString name, QString unit, QColor color, QWidget* parent)
    : QWidget(parent),
      name_(std::move(name)),
      unit_(std::move(unit)),
      color_(std::move(color)) {
  setFixedHeight(18);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  setToolTip(QString("%1：数值与满量程比例条；灰色为剩余量程。").arg(name_));
}
void MetricBar::SetValue(double value, double maximum, bool valid) {
  value_ = std::isfinite(value) ? value : 0;
  maximum_ = maximum > 0 ? maximum : 1;
  valid_ = valid && std::isfinite(value);
  update();
}
void MetricBar::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(rect(), QColor("#111c2d"));
  p.setPen(QColor("#8fa6c0"));
  p.drawText(QRect(1, 0, 30, height()), Qt::AlignVCenter, name_);
  const QString value =
      valid_ ? QString::number(value_, 'f', 3) + " " + unit_ : "N/A";
  QFont mono("DejaVu Sans Mono");
  mono.setPixelSize(11);
  p.setFont(mono);
  const auto number_width =
      std::max(76, p.fontMetrics().horizontalAdvance(value) + 2);
  const int number_left = width() - number_width - 1;
  p.setPen(valid_ ? QColor("#eef6ff") : QColor("#8fa6c0"));
  p.drawText(QRect(number_left, 0, number_width, height()),
             Qt::AlignRight | Qt::AlignVCenter, value);
  const QRectF track(33, (height() - 5) / 2.0, number_left - 39, 5);
  if (track.width() <= 0) return;
  QPainterPath background;
  background.addRoundedRect(track, 3, 3);
  p.fillPath(background, QColor("#263b55"));
  if (valid_ && value_ > 0) {
    const double ratio = std::clamp(value_ / maximum_, 0.0, 1.0);
    QRectF filled = track;
    filled.setWidth(track.width() * ratio);
    QPainterPath bar;
    bar.addRoundedRect(filled, 3, 3);
    p.fillPath(bar, color_);
  }
}
}  // namespace keyframe
