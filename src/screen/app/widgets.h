// Custom-painted widgets of ovrmc-screen: bipolar value bar, status light and the mapping-curve
// editor. The curve editor follows the behaviour of opentrack's spline widget (drag / add / remove
// points in the positive quadrant, live dot); the code was written for this project.
#pragma once
#include <QWidget>

#include <functional>
#include <vector>

#include "../spline.h"

namespace ovrmc::screen::ui {

// Horizontal bar centred on zero with a caption and the numeric value.
class BarWidget : public QWidget {
public:
	BarWidget(const QString& caption, const QString& unit, double range, QWidget* parent = nullptr);
	void setValue(double v);
	void setRange(double range);
	void setActive(bool active);
	QSize sizeHint() const override { return {260, 26}; }

protected:
	void paintEvent(QPaintEvent*) override;

private:
	QString caption_, unit_;
	double range_, value_ = 0;
	bool active_ = true;
};

// Small coloured dot: off / ok / warning / error.
class Light : public QWidget {
public:
	enum State { Off, Ok, Warn, Bad };
	explicit Light(QWidget* parent = nullptr);
	void setState(State s);
	QSize sizeHint() const override { return {16, 16}; }

protected:
	void paintEvent(QPaintEvent*) override;

private:
	State state_ = Off;
};

// Mapping-curve editor. Left click on empty space adds a point, dragging moves one, right click
// (or double click) on a point removes it.
class CurveWidget : public QWidget {
public:
	explicit CurveWidget(QWidget* parent = nullptr);
	void setCurve(const std::vector<SplinePoint>& points, int maxInput, int maxOutput, const QString& unit);
	const std::vector<SplinePoint>& points() const { return points_; }
	// Live marker: |input| -> |output| of the running pipeline; negative x hides it.
	void setLive(double input, double output);
	std::function<void()> onChanged;
	QSize sizeHint() const override { return {520, 360}; }
	QSize minimumSizeHint() const override { return {320, 240}; }

protected:
	void paintEvent(QPaintEvent*) override;
	void mousePressEvent(QMouseEvent*) override;
	void mouseMoveEvent(QMouseEvent*) override;
	void mouseReleaseEvent(QMouseEvent*) override;
	void mouseDoubleClickEvent(QMouseEvent*) override;

private:
	QRectF plotRect() const;
	QPointF toPixel(double x, double y) const;
	SplinePoint fromPixel(const QPointF& p) const;
	int hitTest(const QPointF& p) const;
	void rebuild();

	std::vector<SplinePoint> points_;
	Spline spline_;
	int maxInput_ = 180, maxOutput_ = 180;
	QString unit_;
	int drag_ = -1;
	double liveIn_ = -1, liveOut_ = 0;
};

} // namespace ovrmc::screen::ui
