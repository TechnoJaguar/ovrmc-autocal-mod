#include "widgets.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

#include "style.h"

namespace ovrmc::screen::ui {

// ---------- BarWidget ----------

BarWidget::BarWidget(const QString& caption, const QString& unit, double range, QWidget* parent)
	: QWidget(parent), caption_(caption), unit_(unit), range_(range) {
	setMinimumHeight(24);
	setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
}

void BarWidget::setValue(double v) {
	if (!std::isfinite(v)) v = 0;
	if (std::fabs(v - value_) < 1e-9) return;
	value_ = v;
	update();
}

void BarWidget::setRange(double range) {
	range_ = range > 0 ? range : 1;
	update();
}

void BarWidget::setActive(bool active) {
	if (active_ == active) return;
	active_ = active;
	update();
}

void BarWidget::paintEvent(QPaintEvent*) {
	QPainter p(this);
	p.setRenderHint(QPainter::Antialiasing);
	const int captionW = 58, valueW = 92;
	const QRectF bar(captionW, height() / 2.0 - 5, width() - captionW - valueW, 10);
	p.setFont(uiFont(13));
	p.setPen(active_ ? kMuted : QColor(0x5c, 0x66, 0x73));
	p.drawText(QRectF(0, 0, captionW - 6, height()), Qt::AlignVCenter | Qt::AlignLeft, caption_);
	p.setPen(Qt::NoPen);
	p.setBrush(QColor(0x26, 0x2e, 0x3a));
	p.drawRoundedRect(bar, 5, 5);
	const double f = std::clamp(value_ / range_, -1.0, 1.0);
	const double mid = bar.center().x();
	if (std::fabs(f) > 1e-4 && active_) {
		const double w = f * bar.width() / 2.0;
		const QRectF fill(w > 0 ? mid : mid + w, bar.top(), std::fabs(w), bar.height());
		p.setBrush(std::fabs(value_) > range_ ? kWarn : kAccent);
		p.drawRoundedRect(fill, 3, 3);
	}
	p.setBrush(kMuted);
	p.drawRect(QRectF(mid - 0.5, bar.top() - 3, 1, bar.height() + 6));
	p.setFont(uiFont(13, true));
	p.setPen(active_ ? kText : QColor(0x5c, 0x66, 0x73));
	p.drawText(QRectF(width() - valueW, 0, valueW, height()), Qt::AlignVCenter | Qt::AlignRight,
	           QStringLiteral("%1 %2").arg(value_, 0, 'f', 2).arg(unit_));
}

// ---------- Light ----------

Light::Light(QWidget* parent) : QWidget(parent) { setFixedSize(16, 16); }

void Light::setState(State s) {
	if (state_ == s) return;
	state_ = s;
	update();
}

void Light::paintEvent(QPaintEvent*) {
	QPainter p(this);
	p.setRenderHint(QPainter::Antialiasing);
	QColor c = QColor(0x4a, 0x53, 0x60);
	if (state_ == Ok) c = kOk;
	else if (state_ == Warn) c = kWarn;
	else if (state_ == Bad) c = kBad;
	if (state_ != Off) {
		QColor glow = c;
		glow.setAlpha(60);
		p.setPen(Qt::NoPen);
		p.setBrush(glow);
		p.drawEllipse(QRectF(0, 0, 16, 16));
	}
	p.setPen(Qt::NoPen);
	p.setBrush(c);
	p.drawEllipse(QRectF(3, 3, 10, 10));
}

// ---------- CurveWidget ----------

CurveWidget::CurveWidget(QWidget* parent) : QWidget(parent) {
	setMouseTracking(true);
	setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
	setCursor(Qt::CrossCursor);
	setToolTip(QStringLiteral("Click to add a point, drag to move it, right-click (or double-click) a point to remove it.\n"
	                          "No points = straight line from 0 to (max input, max output)."));
	rebuild();
}

void CurveWidget::setCurve(const std::vector<SplinePoint>& points, int maxInput, int maxOutput, const QString& unit) {
	points_ = points;
	maxInput_ = maxInput;
	maxOutput_ = maxOutput;
	unit_ = unit;
	drag_ = -1;
	rebuild();
}

void CurveWidget::setLive(double input, double output) {
	if (std::fabs(input - liveIn_) < 1e-6 && std::fabs(output - liveOut_) < 1e-6) return;
	liveIn_ = input;
	liveOut_ = output;
	update();
}

void CurveWidget::rebuild() {
	std::stable_sort(points_.begin(), points_.end(), [](const SplinePoint& a, const SplinePoint& b) { return a.x < b.x; });
	spline_.set(points_, maxInput_, maxOutput_);
	update();
}

QRectF CurveWidget::plotRect() const { return QRectF(48, 14, width() - 48 - 16, height() - 14 - 34); }

QPointF CurveWidget::toPixel(double x, double y) const {
	const QRectF r = plotRect();
	return {r.left() + x / spline_.maxInput() * r.width(), r.bottom() - y / spline_.maxOutput() * r.height()};
}

SplinePoint CurveWidget::fromPixel(const QPointF& p) const {
	const QRectF r = plotRect();
	SplinePoint s;
	s.x = std::clamp((p.x() - r.left()) / r.width(), 0.0, 1.0) * spline_.maxInput();
	s.y = std::clamp((r.bottom() - p.y()) / r.height(), 0.0, 1.0) * spline_.maxOutput();
	return s;
}

int CurveWidget::hitTest(const QPointF& p) const {
	for (size_t i = 0; i < points_.size(); ++i) {
		const QPointF q = toPixel(points_[i].x, points_[i].y);
		if (std::hypot(q.x() - p.x(), q.y() - p.y()) <= 9.0) return static_cast<int>(i);
	}
	return -1;
}

void CurveWidget::paintEvent(QPaintEvent*) {
	QPainter p(this);
	p.setRenderHint(QPainter::Antialiasing);
	p.fillRect(rect(), QColor(0x15, 0x19, 0x1f));
	const QRectF r = plotRect();
	const double maxIn = spline_.maxInput(), maxOut = spline_.maxOutput();

	// grid with "nice" steps
	auto niceStep = [](double range) {
		const double raw = range / 6.0;
		const double mag = std::pow(10.0, std::floor(std::log10(raw)));
		const double n = raw / mag;
		return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * mag;
	};
	p.setFont(uiFont(11));
	const double sx = niceStep(maxIn), sy = niceStep(maxOut);
	for (double x = 0; x <= maxIn + 1e-9; x += sx) {
		const double px = toPixel(x, 0).x();
		p.setPen(QPen(QColor(0x26, 0x2e, 0x3a), 1));
		p.drawLine(QPointF(px, r.top()), QPointF(px, r.bottom()));
		p.setPen(kMuted);
		p.drawText(QRectF(px - 30, r.bottom() + 4, 60, 14), Qt::AlignHCenter | Qt::AlignTop, QString::number(x));
	}
	for (double y = 0; y <= maxOut + 1e-9; y += sy) {
		const double py = toPixel(0, y).y();
		p.setPen(QPen(QColor(0x26, 0x2e, 0x3a), 1));
		p.drawLine(QPointF(r.left(), py), QPointF(r.right(), py));
		p.setPen(kMuted);
		p.drawText(QRectF(0, py - 8, 42, 16), Qt::AlignRight | Qt::AlignVCenter, QString::number(y));
	}
	p.setPen(QPen(kBorder, 1));
	p.setBrush(Qt::NoBrush);
	p.drawRect(r);
	p.setPen(kMuted);
	p.drawText(QRectF(r.left(), height() - 16, r.width(), 14), Qt::AlignRight | Qt::AlignVCenter,
	           QStringLiteral("input (%1)  →").arg(unit_));
	p.drawText(QRectF(r.left() + 6, r.top() + 2, 200, 14), Qt::AlignLeft | Qt::AlignVCenter,
	           QStringLiteral("↑  output (%1)").arg(unit_));

	// 1:1 reference
	p.setPen(QPen(QColor(0x3c, 0x46, 0x54), 1, Qt::DashLine));
	const double diag = std::min(maxIn, maxOut);
	p.drawLine(toPixel(0, 0), toPixel(diag, diag));

	// the curve as the engine evaluates it
	QPainterPath path;
	const int n = std::max(2, static_cast<int>(r.width()));
	for (int i = 0; i <= n; ++i) {
		const double x = maxIn * i / n;
		const QPointF q = toPixel(x, spline_.value(x));
		if (i == 0) path.moveTo(q);
		else path.lineTo(q);
	}
	p.setPen(QPen(kAccent, 2.2));
	p.drawPath(path);

	// control points
	for (size_t i = 0; i < points_.size(); ++i) {
		if (points_[i].x > maxIn + 1e-6) continue;
		const QPointF q = toPixel(points_[i].x, std::min(points_[i].y, maxOut));
		p.setPen(QPen(kText, 1.5));
		p.setBrush(static_cast<int>(i) == drag_ ? kAccent : kPanel);
		p.drawEllipse(q, 6, 6);
	}

	// live marker
	if (liveIn_ >= 0) {
		const QPointF q = toPixel(std::min(liveIn_, maxIn), std::min(liveOut_, maxOut));
		p.setPen(QPen(kOk, 1, Qt::DotLine));
		p.drawLine(QPointF(q.x(), r.bottom()), q);
		p.drawLine(QPointF(r.left(), q.y()), q);
		p.setPen(Qt::NoPen);
		p.setBrush(kOk);
		p.drawEllipse(q, 5, 5);
	}
}

void CurveWidget::mousePressEvent(QMouseEvent* e) {
	const QPointF pos = e->position();
	const int hit = hitTest(pos);
	if (e->button() == Qt::RightButton) {
		if (hit >= 0) {
			points_.erase(points_.begin() + hit);
			rebuild();
			if (onChanged) onChanged();
		}
		return;
	}
	if (e->button() != Qt::LeftButton) return;
	if (hit >= 0) {
		drag_ = hit;
	} else if (plotRect().adjusted(-6, -6, 6, 6).contains(pos)) {
		const SplinePoint s = fromPixel(pos);
		points_.push_back(s);
		rebuild();
		drag_ = -1;
		for (size_t i = 0; i < points_.size(); ++i)
			if (points_[i] == s) drag_ = static_cast<int>(i);
		if (onChanged) onChanged();
	}
	update();
}

void CurveWidget::mouseMoveEvent(QMouseEvent* e) {
	if (drag_ < 0 || drag_ >= static_cast<int>(points_.size())) return;
	SplinePoint s = fromPixel(e->position());
	// keep the order: a point cannot be dragged past its neighbours
	const double lo = drag_ > 0 ? points_[static_cast<size_t>(drag_ - 1)].x + 0.02 : 0.0;
	const double hi = drag_ + 1 < static_cast<int>(points_.size()) ? points_[static_cast<size_t>(drag_ + 1)].x - 0.02
	                                                                : spline_.maxInput();
	s.x = std::clamp(s.x, std::min(lo, hi), std::max(lo, hi));
	points_[static_cast<size_t>(drag_)] = s;
	spline_.set(points_, maxInput_, maxOutput_);
	update();
	if (onChanged) onChanged();
}

void CurveWidget::mouseReleaseEvent(QMouseEvent*) {
	if (drag_ >= 0) {
		drag_ = -1;
		update();
	}
}

void CurveWidget::mouseDoubleClickEvent(QMouseEvent* e) {
	const int hit = hitTest(e->position());
	if (hit >= 0) {
		points_.erase(points_.begin() + hit);
		drag_ = -1;
		rebuild();
		if (onChanged) onChanged();
	}
}

} // namespace ovrmc::screen::ui
