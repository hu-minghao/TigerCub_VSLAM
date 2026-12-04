#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <cmath>
#include <string>

#include "extras/vslam_keyframe_localization/runtime_views.h"
namespace keyframe {
namespace {
QString StageName(const std::string& stage) {
  if (stage.empty()) return "—";
  if (stage == "query") return "检索";
  if (stage == "verified") return "已验证";
  if (stage == "committed") return "已提交";
  if (stage == "final_loop_committed") return "收尾提交";
  if (stage == "async-graph-proposal") return "图优化提案";
  if (stage == "fusion-drained") return "融合完成";
  if (stage == "rejected") return "已拒绝";
  return QString::fromStdString(stage);
}
QString FusionName(LoopFusionStatus status) {
  switch (status) {
    case LoopFusionStatus::kNotRequested:
      return "未融合";
    case LoopFusionStatus::kUnchanged:
      return "无变化";
    case LoopFusionStatus::kCommitted:
      return "已融合";
    case LoopFusionStatus::kFailed:
      return "融合失败";
    case LoopFusionStatus::kDeferred:
      return "延迟";
  }
  return "—";
}
void Bar(QPainter& p, const QRectF& area, double ratio, const QColor& color) {
  QPainterPath background;
  background.addRoundedRect(area, 2.5, 2.5);
  p.fillPath(background, QColor("#22344b"));
  if (ratio <= 0) return;
  QRectF filled = area;
  filled.setWidth(std::max(2.0, area.width() * std::clamp(ratio, 0.0, 1.0)));
  QPainterPath bar;
  bar.addRoundedRect(filled, 2.5, 2.5);
  p.fillPath(bar, color);
}
}  // namespace

LoopView::LoopView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(210, 138);
  setObjectName("loopView");
  setToolTip(
      "回环闭合窗口：左侧为最近回环事件的匹配内点时间线，品红接受、红色拒绝、"
      "灰色候选；右侧显示最新事件及匹配/内点/纠正量比例条。仅用于显示。");
}
void LoopView::SetSnapshot(std::shared_ptr<const RuntimeSnapshot> snapshot) {
  snapshot_ = std::move(snapshot);
  update();
}
void LoopView::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(rect(), QColor("#111c2d"));
  p.setPen(QColor("#eef6ff"));
  QFont title = font();
  title.setBold(true);
  p.setFont(title);
  const int accepted = snapshot_ ? snapshot_->accepted_loops : 0;
  const int candidates =
      snapshot_ ? static_cast<int>(snapshot_->loop_history.size()) : 0;
  p.drawText(
      QRect(8, 5, width() - 16, 22),
      QString("回环闭合 · 接受 %1 / 近期 %2").arg(accepted).arg(candidates));
  if (!snapshot_ || snapshot_->loop_history.empty()) {
    p.setFont(font());
    p.setPen(QColor("#8fa6c0"));
    p.drawText(rect(), Qt::AlignCenter, "等待回环候选或闭合");
    return;
  }
  p.setFont(font());
  const auto& history = snapshot_->loop_history;
  int max_inliers = 1;
  int max_matches = 1;
  double max_correction = 1;
  for (const auto& event : history) {
    max_inliers = std::max(max_inliers, event.inliers);
    max_matches = std::max(max_matches, event.matches);
    max_correction = std::max(max_correction, event.correction_m * 100);
  }
  const QRectF plot(29, 32, width() * .52 - 29, height() - 56);
  p.setPen(QColor("#1e3148"));
  p.drawLine(QPointF(width() * .54, 29), QPointF(width() * .54, height() - 8));
  QFont numeric("DejaVu Sans Mono");
  numeric.setPixelSize(10);
  p.setFont(numeric);
  p.setPen(QPen(QColor("#263b54"), 1));
  for (int i = 0; i < 3; ++i) {
    const double value = max_inliers * i / 2.0;
    const double y = plot.bottom() - plot.height() * i / 2.0;
    p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
    p.setPen(QColor("#8fa6c0"));
    p.drawText(QRectF(0, y - 8, plot.left() - 6, 16),
               Qt::AlignRight | Qt::AlignVCenter,
               QString::number(value, 'g', 2));
    p.setPen(QPen(QColor("#263b54"), 1));
  }
  p.save();
  p.setClipRect(plot.adjusted(-4, -4, 4, 4));
  const auto x_at = [&](size_t index) {
    if (history.size() <= 1) return plot.center().x();
    return plot.left() + plot.width() * index / (history.size() - 1);
  };
  const auto y_at = [&](int inliers) {
    return plot.bottom() - plot.height() * inliers / double(max_inliers);
  };
  QPainterPath line;
  for (size_t i = 0; i < history.size(); ++i) {
    const QPointF point(x_at(i), y_at(history[i].inliers));
    if (i == 0)
      line.moveTo(point);
    else
      line.lineTo(point);
  }
  p.setPen(QPen(QColor(124, 156, 255, 70), 1));
  p.drawPath(line);
  for (size_t i = 0; i < history.size(); ++i) {
    const auto& event = history[i];
    const QPointF point(x_at(i), y_at(event.inliers));
    if (event.accepted) {
      p.setPen(QPen(QColor("#f080d0"), 1.5));
      p.setBrush(QColor("#f080d0"));
      p.drawEllipse(point, 3.5, 3.5);
      p.setBrush(Qt::NoBrush);
    } else if (event.stage == "rejected") {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor("#ff6b6b"));
      p.drawEllipse(point, 2.5, 2.5);
      p.setBrush(Qt::NoBrush);
    } else {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor("#94a9c2"));
      p.drawEllipse(point, 2.0, 2.0);
      p.setBrush(Qt::NoBrush);
    }
  }
  p.setPen(QPen(QColor("#f0c665"), 1, Qt::DashLine));
  p.drawLine(QPointF(x_at(history.size() - 1), plot.top()),
             QPointF(x_at(history.size() - 1), plot.bottom()));

  p.restore();
  p.setFont(font());
  const auto& latest = snapshot_->latest_loop;
  const double summary_left = width() * .56;
  const QRectF summary(summary_left, 28, width() - summary_left - 7, 0);
  const auto detail = [&](double y, const QString& text, const QColor& color) {
    p.setPen(color);
    p.drawText(
        QRectF(summary.left(), y, summary.width(), 15), Qt::AlignVCenter,
        p.fontMetrics().elidedText(text, Qt::ElideRight, summary.width()));
  };
  detail(summary.top(), "最新事件", QColor("#8fa6c0"));
  detail(summary.top() + 15,
         latest.reference >= 0
             ? QString("%1 → %2").arg(latest.reference).arg(latest.current)
             : QString("帧 %1 · 无参考").arg(latest.current),
         QColor("#eef6ff"));
  detail(summary.top() + 30,
         QString("%1 · %2").arg(StageName(latest.stage),
                                FusionName(latest.fusion_status)),
         latest.stage == "rejected" ? QColor("#ff6b6b") : QColor("#8fa6c0"));
  struct Row {
    QString name;
    double ratio;
    QColor color;
    QString value;
  };
  const std::vector<Row> rows = {
      {"匹配", latest.matches / double(max_matches), QColor("#4da3ff"),
       QString::number(latest.matches)},
      {"内点", latest.inliers / double(max_inliers), QColor("#f080d0"),
       QString::number(latest.inliers)},
      {"纠正", latest.correction_m * 100 / max_correction, QColor("#ff9f43"),
       QString::number(latest.correction_m * 100, 'f', 1) + " cm"}};
  double y = summary.top() + 45;
  for (const auto& row : rows) {
    p.setFont(font());
    p.setPen(QColor("#8fa6c0"));
    p.drawText(QRectF(summary.left(), y, 28, 15), Qt::AlignVCenter, row.name);
    p.setFont(numeric);
    const double value_width = p.fontMetrics().horizontalAdvance(row.value) + 2;
    const double value_left = summary.right() - value_width;
    const double track_width = value_left - summary.left() - 33;
    if (track_width > 3)
      Bar(p, QRectF(summary.left() + 29, y + 5, track_width, 5), row.ratio,
          row.color);
    p.setPen(QColor("#eef6ff"));
    p.drawText(QRectF(value_left, y, value_width, 15),
               Qt::AlignRight | Qt::AlignVCenter, row.value);
    y += 15;
  }
  p.setFont(font());
  p.setPen(QColor("#8fa6c0"));
  p.drawText(QRectF(8, height() - 18, width() * .52 - 8, 15), Qt::AlignVCenter,
             "内点数 · 事件");
}
}  // namespace keyframe
