/* Mapping curve ("spline"), ported from opentrack's spline/spline.{hpp,cpp} and spline/axis-opts.*.
 *
 * Copyright (c) 2012-2019, Stanislaw Halik <sthalik@misaki.pl>
 *
 * Permission to use, copy, modify, and/or distribute this
 * software for any purpose with or without fee is hereby granted,
 * provided that the above copyright notice and this permission
 * notice appear in all copies.
 *
 * Port notes (OpenVR-MotionCompensation): Qt containers, the settings bundle, signals and the mutex
 * were removed; the numerical behaviour (control points in the positive quadrant, odd symmetry,
 * uniform Catmull-Rom baked into a 16384-entry table, max input / max output, dead zone, flat tail)
 * is unchanged.
 */
#pragma once
#include <vector>

namespace ovrmc::screen {

struct SplinePoint {
	double x = 0, y = 0;
	bool operator==(const SplinePoint&) const = default;
};

// opentrack's axis_opts::max_clamp. Positive values are used for max input, the (negative-coded in
// opentrack, plain here) ones for max output; kClampAuto follows the last control point.
constexpr int kClampAuto = 1000;
// Choices offered by opentrack's mapping dialog.
inline constexpr int kRotationMaxInput[] = {180, 90, 60, 45, 30, 25, 20, 15, 10};
inline constexpr int kRotationMaxOutput[] = {180, 90};
inline constexpr int kTranslationMaxInput[] = {30, 20, 15, 10, 75, 100, 150, 300, 600};
inline constexpr int kTranslationMaxOutput[] = {75, 100, 150, 300, 600};

class Spline {
public:
	static constexpr unsigned kValueCount = 16384;

	Spline();
	Spline(std::vector<SplinePoint> points, int clampX, int clampY);

	// Replaces everything and rebuilds the table.
	void set(std::vector<SplinePoint> points, int clampX, int clampY);
	void setClamp(int clampX, int clampY);

	// Odd-symmetric lookup: value(-x) == -value(x).
	double value(double x) const;

	double maxInput() const;
	double maxOutput() const;
	int clampX() const { return clampX_; }
	int clampY() const { return clampY_; }

	const std::vector<SplinePoint>& points() const { return points_; }
	// Number of points inside the max-input limit (the ones an editor may touch).
	int pointCount() const;
	void addPoint(SplinePoint pt);
	void movePoint(int idx, SplinePoint pt);
	void removePoint(int idx);
	void clear();

private:
	double bucketSizeCoefficient(const std::vector<SplinePoint>& points) const;
	void updateInterpData();
	double valueInternal(int x) const;
	void ensureValid(std::vector<SplinePoint>& list);
	static void ensureInBounds(const std::vector<SplinePoint>& points, int i, double& x, double& y);
	static int elementCount(const std::vector<SplinePoint>& points, double maxInput);

	std::vector<double> data_;
	std::vector<SplinePoint> points_;
	int clampX_ = kClampAuto, clampY_ = kClampAuto;
};

} // namespace ovrmc::screen
