#include <QFontMetrics>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <utility>

#include "extras/vslam_keyframe_localization/runtime_views.h"
namespace keyframe {
namespace {
double UpperBound(const std::vector<PlotSample>& samples,
                  const std::vector<PlotSample>& rmse, double threshold) {
  double peak = 0;
  for (const auto& sample : samples) peak = std::max(peak, sample.value);
  for (const auto& sample : rmse) peak = std::max(peak, sample.value);
  if (threshold > 0 && peak >= threshold / 2) peak = std::max(peak, threshold);
  return std::max(threshold > 0 ? .05 : .1, peak * 1.18);
}
}  // namespace

MetricPlot::MetricPlot(QString title, QString unit, double threshold,
                       QWidget* parent)
    : QWidget(parent),
      title_(std::move(title)),
      unit_(std::move(unit)),
      threshold_(threshold) {
  setMinimumHeight(100);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}
void MetricPlot::SetSamples(const std::vector<PlotSample>& samples) {
  samples_ = samples;
  update();
}
void MetricPlot::SetRmseSamples(const std::vector<PlotSample>& samples) {
  rmse_ = samples;
  update();
}
void MetricPlot::SetSecondarySeries(const std::vector<PlotSample>& samples,
                                    const std::vector<PlotSample>& rmse,
                                    QString unit, QColor color,
                                    double threshold) {
  secondary_ = true;
  secondary_samples_ = samples;
  secondary_rmse_ = rmse;
  secondary_unit_ = std::move(unit);
  secondary_color_ = std::move(color);
  secondary_threshold_ = threshold;
  update();
}
void MetricPlot::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  QPainterPath frame;
  frame.addRoundedRect(QRectF(rect()).adjusted(.5, .5, -.5, -.5), 8, 8);
  p.fillPath(frame, QColor("#111c2d"));
  p.setPen(QPen(QColor("#1e3148"), 1));
  p.drawPath(frame);
  const bool has_primary = !samples_.empty() || !rmse_.empty();
  const bool has_secondary =
      secondary_ && (!secondary_samples_.empty() || !secondary_rmse_.empty());
  const int right_margin = has_secondary ? 34 : 9;
  const QRectF area(37, 31, width() - 37 - right_margin, height() - 55);
  const QString title =
      has_secondary ? title_ + " · " + unit_ + " / " + secondary_unit_ : title_;
  const QRect title_rect(8, 3, width() - 16, 19);
  const QColor primary_color("#4da3ff");
  p.setPen(QColor("#eef6ff"));
  if (!has_primary && !has_secondary) {
    p.drawText(title_rect, Qt::AlignVCenter, title_ + " · " + unit_);
    p.setPen(QColor("#8fa6c0"));
    p.drawText(area, Qt::AlignCenter, "N/A");
    return;
  }
  if (area.width() <= 0 || area.height() <= 0) return;
  const double high1 = UpperBound(samples_, rmse_, threshold_);
  const double high2 =
      UpperBound(secondary_samples_, secondary_rmse_, secondary_threshold_);
  double end = .1;
  if (!samples_.empty()) end = std::max(end, samples_.back().seconds);
  if (!rmse_.empty()) end = std::max(end, rmse_.back().seconds);
  if (has_secondary) {
    if (!secondary_samples_.empty())
      end = std::max(end, secondary_samples_.back().seconds);
    if (!secondary_rmse_.empty())
      end = std::max(end, secondary_rmse_.back().seconds);
  }
  const auto x_at = [&](double t) {
    return area.left() + t / end * area.width();
  };
  const auto y_primary = [&](double value) {
    return area.bottom() - value / high1 * area.height();
  };
  const auto y_secondary = [&](double value) {
    return area.bottom() - value / high2 * area.height();
  };
  QFont numeric("DejaVu Sans Mono");
  numeric.setPixelSize(10);
  p.setFont(numeric);
  p.setPen(QPen(QColor("#1e3148"), 1));
  for (int i = 0; i < 5; ++i)
    p.drawLine(QPointF(area.left() + area.width() * i / 4, area.top()),
               QPointF(area.left() + area.width() * i / 4, area.bottom()));
  p.setPen(QPen(QColor("#263b55"), 1));
  for (int i = 0; i < 3; ++i) {
    const double y = area.bottom() - area.height() * i / 2.0;
    p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
    p.setPen(QColor("#8fa6c0"));
    p.drawText(QRectF(0, y - 9, 35, 18), Qt::AlignRight | Qt::AlignVCenter,
               QString::number(high1 * i / 2.0, 'g', 3));
    if (has_secondary) {
      p.setPen(secondary_color_);
      p.drawText(QRectF(area.right() + 3, y - 9, right_margin - 5, 18),
                 Qt::AlignLeft | Qt::AlignVCenter,
                 QString::number(high2 * i / 2.0, 'g', 3));
    }
    p.setPen(QPen(QColor("#263b55"), 1));
  }
  if (threshold_ > 0 && threshold_ <= high1) {
    p.setPen(QPen(primary_color, 1, Qt::DashLine));
    p.drawLine(QPointF(area.left(), y_primary(threshold_)),
               QPointF(area.right(), y_primary(threshold_)));
  }
  if (has_secondary && secondary_threshold_ > 0 &&
      secondary_threshold_ <= high2) {
    p.setPen(QPen(secondary_color_, 1, Qt::DashLine));
    p.drawLine(QPointF(area.left(), y_secondary(secondary_threshold_)),
               QPointF(area.right(), y_secondary(secondary_threshold_)));
  }
  p.save();
  p.setClipRect(area.adjusted(-1, -1, 1, 1));
  const auto draw_series = [&](const std::vector<PlotSample>& samples,
                               const std::vector<PlotSample>& rmse,
                               const QColor& color, bool primary) {
    if (samples.empty() && rmse.empty()) return;
    const auto y_at = [&](double value) {
      return primary ? y_primary(value) : y_secondary(value);
    };
    if (!samples.empty()) {
      QPainterPath path;
      path.moveTo(x_at(samples.front().seconds), y_at(samples.front().value));
      const size_t bucket =
          std::max<size_t>(1, samples.size() / std::max(1, int(area.width())));
      for (size_t i = 0; i < samples.size(); i += bucket) {
        auto first = samples.begin() + i,
             last = samples.begin() + std::min(i + bucket, samples.size());
        const auto extrema = std::minmax_element(
            first, last, [](const PlotSample& a, const PlotSample& b) {
              return a.value < b.value;
            });
        const auto a = std::min(extrema.first, extrema.second),
                   b = std::max(extrema.first, extrema.second);
        path.lineTo(x_at(a->seconds), y_at(a->value));
        path.lineTo(x_at(b->seconds), y_at(b->value));
      }
      QColor faint = color;
      faint.setAlpha(70);
      p.setPen(QPen(rmse.empty() ? color : faint, 1.0));
      p.drawPath(path);
      if (samples.size() == 1)
        p.drawPoint(QPointF(x_at(samples.front().seconds),
                            y_at(samples.front().value)));
    }
    if (rmse.empty()) return;
    QPainterPath cumulative;
    cumulative.moveTo(x_at(rmse.front().seconds), y_at(rmse.front().value));
    for (const auto& sample : rmse)
      cumulative.lineTo(x_at(sample.seconds), y_at(sample.value));
    QPainterPath fill = cumulative;
    fill.lineTo(x_at(rmse.back().seconds), area.bottom());
    fill.lineTo(x_at(rmse.front().seconds), area.bottom());
    fill.closeSubpath();
    QLinearGradient gradient(area.topLeft(), area.bottomLeft());
    QColor start = color, stop = color;
    start.setAlpha(primary ? 52 : 30);
    stop.setAlpha(4);
    gradient.setColorAt(0, start);
    gradient.setColorAt(1, stop);
    p.fillPath(fill, gradient);
    p.setPen(QPen(color, 2));
    p.drawPath(cumulative);
  };
  draw_series(samples_, rmse_, primary_color, true);
  if (has_secondary)
    draw_series(secondary_samples_, secondary_rmse_, secondary_color_, false);
  p.restore();
  const QFontMetrics metrics(numeric);
  QString primary_text, secondary_text;
  if (has_primary) {
    const double value =
        rmse_.empty() ? samples_.back().value : rmse_.back().value;
    primary_text = QString::number(value, 'f', 2) + " " + unit_;
  }
  if (has_secondary) {
    const double value = secondary_rmse_.empty()
                             ? secondary_samples_.back().value
                             : secondary_rmse_.back().value;
    secondary_text = QString::number(value, 'f', 2) + " " + secondary_unit_;
  }
  int right = title_rect.right();
  for (const auto& value : {std::make_pair(secondary_text, secondary_color_),
                            std::make_pair(primary_text, primary_color)}) {
    if (value.first.isEmpty()) continue;
    const int text_width = metrics.horizontalAdvance(value.first);
    right -= text_width;
    p.setPen(value.second);
    p.drawText(QRect(right, 3, text_width + 1, 19), Qt::AlignVCenter,
               value.first);
    right -= 8;
  }
  p.setFont(font());
  p.setPen(QColor("#eef6ff"));
  const int title_width = std::max(0, right - title_rect.left());
  p.drawText(QRect(title_rect.left(), 3, title_width, 19), Qt::AlignVCenter,
             p.fontMetrics().elidedText(title, Qt::ElideRight, title_width));
  p.setPen(QColor("#8fa6c0"));
  const QRect time_rect(8, height() - 15, width() - 16, 13);
  const QString range = QString("0–%1 s").arg(end, 0, 'f', 1);
  p.setFont(numeric);
  p.drawText(time_rect, Qt::AlignLeft | Qt::AlignVCenter, range);
  if (threshold_ > 0) {
    p.setFont(font());
    const QString reference =
        has_secondary ? QString("参考 %1 cm / %2°")
                            .arg(threshold_)
                            .arg(secondary_threshold_)
                      : QString("参考 %1 %2").arg(threshold_).arg(unit_);
    const int left = time_rect.left() + metrics.horizontalAdvance(range) + 8;
    const int available = std::max(0, time_rect.right() - left);
    p.drawText(
        QRect(left, time_rect.y(), available, time_rect.height()),
        Qt::AlignRight | Qt::AlignVCenter,
        p.fontMetrics().elidedText(reference, Qt::ElideRight, available));
  }
}
}  // namespace keyframe
