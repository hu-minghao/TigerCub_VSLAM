#include <QPainter>
#include <algorithm>
#include <cmath>
#include <utility>

#include "extras/vslam_keyframe_localization/runtime_views.h"
namespace keyframe {
namespace {
QImage Convert(const cv::Mat& image) {
  return image.empty()
             ? QImage{}
             : QImage(image.data, image.cols, image.rows,
                      static_cast<int>(image.step), QImage::Format_Grayscale8)
                   .copy();
}
}  // namespace

LoopMatchView::LoopMatchView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(180, 138);
  setObjectName("loopMatchView");
  setToolTip(
      "回环匹配：左侧为回环关键帧图像，右侧为当前图像；连线为通过几何验证的"
      "内点像素对应。最多显示120对，仅用于显示。");
}
void LoopMatchView::SetSnapshot(
    std::shared_ptr<const RuntimeSnapshot> snapshot) {
  reference_ = QImage{};
  current_ = QImage{};
  matches_.clear();
  valid_ = false;
  if (snapshot && snapshot->loop_match.valid) {
    valid_ = true;
    reference_frame_ = snapshot->loop_match.reference;
    current_frame_ = snapshot->loop_match.current;
    reference_ = Convert(snapshot->loop_match.reference_image);
    current_ = Convert(snapshot->loop_match.current_image);
    matches_ = snapshot->loop_match.matches;
  }
  update();
}
void LoopMatchView::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(rect(), QColor("#111c2d"));
  p.setPen(QColor("#eef6ff"));
  QFont title = font();
  title.setBold(true);
  p.setFont(title);
  p.drawText(QRect(8, 5, width() - 16, 22), Qt::AlignVCenter, "回环图像匹配");
  p.setFont(font());
  if (!valid_ || reference_.isNull() || current_.isNull()) {
    p.setPen(QColor("#8fa6c0"));
    p.drawText(rect(), Qt::AlignCenter, "等待通过几何验证的回环匹配");
    return;
  }
  const double gap = 8;
  const QRectF area(8, 44, width() - 16, height() - 66);
  const double half = (area.width() - gap) / 2;
  const auto fit = [&](const QImage& image, double left) {
    const double scale =
        std::min(half / image.width(), area.height() / image.height());
    const QPointF origin(
        left + (half - image.width() * scale) / 2,
        area.top() + (area.height() - image.height() * scale) / 2);
    return std::make_pair(origin, scale);
  };
  const auto left_fit = fit(reference_, area.left());
  const auto right_fit = fit(current_, area.left() + half + gap);
  p.save();
  p.translate(left_fit.first);
  p.scale(left_fit.second, left_fit.second);
  p.drawImage(QPointF(0, 0), reference_);
  p.restore();
  p.save();
  p.translate(right_fit.first);
  p.scale(right_fit.second, right_fit.second);
  p.drawImage(QPointF(0, 0), current_);
  p.restore();
  for (const auto& match : matches_) {
    const QPointF from =
        left_fit.first +
        QPointF(match.reference_x, match.reference_y) * left_fit.second;
    const QPointF to =
        right_fit.first +
        QPointF(match.current_x, match.current_y) * right_fit.second;
    p.setPen(QPen(QColor(240, 128, 208, 160), 1.0));
    p.drawLine(from, to);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#f080d0"));
    p.drawEllipse(from, 1.8, 1.8);
    p.drawEllipse(to, 1.8, 1.8);
  }
  p.setPen(QColor("#c0cfdf"));
  p.drawText(QRectF(area.left(), area.top() - 18, half, 18), Qt::AlignLeft,
             QString("回环帧 #%1").arg(reference_frame_));
  p.drawText(QRectF(area.left() + half + gap, area.top() - 18, half, 18),
             Qt::AlignLeft, QString("当前帧 #%1").arg(current_frame_));
  p.drawText(QRectF(area.left(), height() - 20, area.width(), 18),
             Qt::AlignRight, QString("%1 对几何内点匹配").arg(matches_.size()));
}
}  // namespace keyframe
