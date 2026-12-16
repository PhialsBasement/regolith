// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Double precision sin, cos, tan, exp, log, pow, atan and friends that give
// the same bits on every platform. They use only + - * / sqrt floor ldexp
// frexp, which IEEE 754 rounds exactly; the system maths library does not
// promise that for the rest, so glibc, MSVC and Apple can differ in the last
// bit. Needs -ffp-contract=off (or /fp:precise) so no multiply-add is fused.
//
// Accurate to about one unit in the last place for sin, cos, exp, log and
// atan (pow to a few) over the ranges terrain uses; sin and cos lose
// accuracy, but never sameness, past |x| of about 1e6.
//
// The kernels and constants are from fdlibm:
// Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
// Developed at SunPro, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
#pragma once

#include <cmath>
#include <limits>

namespace regolith::exact {

inline constexpr double PI = 3.14159265358979311600e+00;
inline constexpr double PI_LO = 1.22464679914735317720e-16;
inline constexpr double HALF_PI = 1.57079632679489655800e+00;

namespace detail {

// sin and cos on |x| <= pi/4.
inline double sin_kernel(double x) {
	constexpr double S1 = -1.66666666666666324348e-01, S2 = 8.33333333332248946124e-03, S3 = -1.98412698298579493134e-04,
					 S4 = 2.75573137070700676789e-06, S5 = -2.50507602534068634195e-08, S6 = 1.58969099521155010221e-10;
	const double z = x * x, v = z * x;
	const double r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
	return x + v * (S1 + z * r);
}

inline double cos_kernel(double x) {
	constexpr double C1 = 4.16666666666666019037e-02, C2 = -1.38888888888741095749e-03, C3 = 2.48015872894767294178e-05,
					 C4 = -2.75573143513906633035e-07, C5 = 2.08757232129817482790e-09, C6 = -1.13596475577881948265e-11;
	const double z = x * x;
	const double r = z * (C1 + z * (C2 + z * (C3 + z * (C4 + z * (C5 + z * C6)))));
	const double hz = 0.5 * z, w = 1.0 - hz;
	return w + (((1.0 - w) - hz) + z * r);
}

// x = n * pi/2 + r with |r| <= pi/4: pi/2 in three 33-bit pieces, so each
// n * piece is exact for |n| < 2^20.
struct Quadrant {
	double r;
	int n; // 0..3
};

inline Quadrant reduce(double x) {
	constexpr double TWO_OVER_PI = 6.36619772367581382433e-01;
	constexpr double PIO2_1 = 1.57079632673412561417e+00, PIO2_2 = 6.07710050630396597660e-11, PIO2_3 = 2.02226624871116645580e-21;
	const double n = std::floor(x * TWO_OVER_PI + 0.5);
	const double r = ((x - n * PIO2_1) - n * PIO2_2) - n * PIO2_3;
	const double quadrant = n - 4.0 * std::floor(n * 0.25);
	return { r, int(quadrant) };
}

} // namespace detail

inline double sin(double x) {
	if (!std::isfinite(x)) {
		return std::numeric_limits<double>::quiet_NaN();
	}
	const detail::Quadrant q = detail::reduce(x);
	switch (q.n) {
		case 0:
			return detail::sin_kernel(q.r);
		case 1:
			return detail::cos_kernel(q.r);
		case 2:
			return -detail::sin_kernel(q.r);
		default:
			return -detail::cos_kernel(q.r);
	}
}

inline double cos(double x) {
	if (!std::isfinite(x)) {
		return std::numeric_limits<double>::quiet_NaN();
	}
	const detail::Quadrant q = detail::reduce(x);
	switch (q.n) {
		case 0:
			return detail::cos_kernel(q.r);
		case 1:
			return -detail::sin_kernel(q.r);
		case 2:
			return -detail::cos_kernel(q.r);
		default:
			return detail::sin_kernel(q.r);
	}
}

// sin(x) and cos(x) from one reduction: the same bits as sin() and cos().
inline void sincos(double x, double &r_sin, double &r_cos) {
	if (!std::isfinite(x)) {
		r_sin = r_cos = std::numeric_limits<double>::quiet_NaN();
		return;
	}
	const detail::Quadrant q = detail::reduce(x);
	const double s = detail::sin_kernel(q.r), c = detail::cos_kernel(q.r);
	const double sines[4] = { s, c, -s, -c }, cosines[4] = { c, -s, -c, s };
	r_sin = sines[q.n];
	r_cos = cosines[q.n];
}

inline double tan(double x) { return sin(x) / cos(x); }

inline double exp(double x) {
	constexpr double LN2_HI = 6.93147180369123816490e-01, LN2_LO = 1.90821492927058770002e-10, INV_LN2 = 1.44269504088896338700e+00;
	constexpr double P1 = 1.66666666666666019037e-01, P2 = -2.77777777770155933842e-03, P3 = 6.61375632143793436117e-05,
					 P4 = -1.65339022054652515390e-06, P5 = 4.13813679705723846039e-08;
	constexpr double OVERFLOW = 7.09782712893383973096e+02, UNDERFLOW = -7.45133219101941108420e+02;
	if (std::isnan(x)) {
		return x;
	}
	if (x > OVERFLOW) {
		return std::numeric_limits<double>::infinity();
	}
	if (x < UNDERFLOW) {
		return 0.0;
	}
	// x = k ln2 + r; k * LN2_HI is exact (LN2_HI has 32 bits, |k| < 2^11)
	const double k = std::floor(x * INV_LN2 + 0.5);
	const double hi = x - k * LN2_HI, lo = k * LN2_LO;
	const double r = hi - lo;
	const double t = r * r;
	const double c = r - t * (P1 + t * (P2 + t * (P3 + t * (P4 + t * P5))));
	const double y = 1.0 - ((lo - (r * c) / (2.0 - c)) - hi);
	return std::ldexp(y, int(k));
}

inline double log(double x) {
	constexpr double LN2_HI = 6.93147180369123816490e-01, LN2_LO = 1.90821492927058770002e-10;
	constexpr double LG1 = 6.666666666666735130e-01, LG2 = 3.999999999940941908e-01, LG3 = 2.857142874366239149e-01,
					 LG4 = 2.222219843214978396e-01, LG5 = 1.818357216161805012e-01, LG6 = 1.531383769920937332e-01,
					 LG7 = 1.479819860511658591e-01;
	constexpr double SQRT_HALF = 7.07106781186547524401e-01;
	if (std::isnan(x) || x < 0.0) {
		return std::numeric_limits<double>::quiet_NaN();
	}
	if (x == 0.0) {
		return -std::numeric_limits<double>::infinity();
	}
	if (std::isinf(x)) {
		return x;
	}
	// x = 2^e * m, m in [sqrt(1/2), sqrt(2))
	int e = 0;
	double m = std::frexp(x, &e);
	if (m < SQRT_HALF) {
		m *= 2.0;
		--e;
	}
	const double f = m - 1.0;
	const double s = f / (2.0 + f);
	const double z = s * s, w = z * z;
	const double t1 = w * (LG2 + w * (LG4 + w * LG6));
	const double t2 = z * (LG1 + w * (LG3 + w * (LG5 + w * LG7)));
	const double hfsq = 0.5 * f * f;
	const double k = double(e);
	return k * LN2_HI - ((hfsq - (s * (hfsq + t1 + t2) + k * LN2_LO)) - f);
}

inline double log10(double x) {
	constexpr double INV_LN10 = 4.34294481903251816668e-01;
	return log(x) * INV_LN10;
}

// x^y. Whole y up to WHOLE_POWER_LIMIT by repeated squaring (exact where
// the product is); for x < 0 only whole y is defined (NaN otherwise).
inline double pow(double x, double y) {
	constexpr double WHOLE_POWER_LIMIT = 64.0;
	if (y == 0.0) {
		return 1.0;
	}
	if (std::floor(y) == y && std::fabs(y) <= WHOLE_POWER_LIMIT) {
		double result = 1.0, base = x;
		for (int n = int(std::fabs(y)); n > 0; n >>= 1) {
			if (n & 1) {
				result *= base;
			}
			base *= base;
		}
		return y < 0.0 ? 1.0 / result : result;
	}
	if (x == 0.0) {
		return y > 0.0 ? 0.0 : std::numeric_limits<double>::infinity();
	}
	if (x > 0.0) {
		return exp(y * log(x));
	}
	if (std::floor(y) != y) {
		return std::numeric_limits<double>::quiet_NaN();
	}
	const double magnitude = exp(y * log(-x));
	const bool odd = std::floor(y * 0.5) * 2.0 != y;
	return odd ? -magnitude : magnitude;
}

inline double atan(double x) {
	constexpr double ATAN_HI[4] = { 4.63647609000806093515e-01, 7.85398163397448278999e-01, 9.82793723247329054082e-01, 1.57079632679489655800e+00 };
	constexpr double ATAN_LO[4] = { 2.26987774529616870924e-17, 3.06161699786838301793e-17, 1.39033110312309984516e-17, 6.12323399573676603587e-17 };
	constexpr double AT[11] = { 3.33333333333329318027e-01, -1.99999999998764832476e-01, 1.42857142725034663711e-01,
		-1.11111104054623557880e-01, 9.09088713343650656196e-02, -7.69187620504482999495e-02, 6.66107313738753120669e-02,
		-5.83357013379057348645e-02, 4.97687799461593236017e-02, -3.65315727442169155270e-02, 1.62858201153657823623e-02 };
	if (std::isnan(x)) {
		return x;
	}
	const bool negative = x < 0.0;
	double a = negative ? -x : x;
	if (a >= 7.3786976294838206464e19) { // 2^66: atan is pi/2 to the last bit
		return negative ? -(ATAN_HI[3] + ATAN_LO[3]) : ATAN_HI[3] + ATAN_LO[3];
	}
	int id = -1;
	if (a >= 0.4375) {
		if (a < 0.6875) {
			id = 0;
			a = (2.0 * a - 1.0) / (2.0 + a);
		} else if (a < 1.1875) {
			id = 1;
			a = (a - 1.0) / (a + 1.0);
		} else if (a < 2.4375) {
			id = 2;
			a = (a - 1.5) / (1.0 + 1.5 * a);
		} else {
			id = 3;
			a = -1.0 / a;
		}
	}
	const double z = a * a, w = z * z;
	const double s1 = z * (AT[0] + w * (AT[2] + w * (AT[4] + w * (AT[6] + w * (AT[8] + w * AT[10])))));
	const double s2 = w * (AT[1] + w * (AT[3] + w * (AT[5] + w * (AT[7] + w * AT[9]))));
	const double result = id < 0 ? a - a * (s1 + s2) : ATAN_HI[id] - ((a * (s1 + s2) - ATAN_LO[id]) - a);
	return negative ? -result : result;
}

inline double atan2(double y, double x) {
	if (std::isnan(x) || std::isnan(y)) {
		return std::numeric_limits<double>::quiet_NaN();
	}
	if (x == 0.0) {
		if (y == 0.0) {
			return std::signbit(x) ? (std::signbit(y) ? -PI : PI) : y;
		}
		return y > 0.0 ? HALF_PI : -HALF_PI;
	}
	const double a = atan(std::fabs(y / x));
	if (x > 0.0) {
		return std::signbit(y) ? -a : a;
	}
	const double towards_pi = PI - (a - PI_LO);
	return std::signbit(y) ? -towards_pi : towards_pi;
}

inline double asin(double x) { return atan2(x, std::sqrt((1.0 - x) * (1.0 + x))); }

inline double acos(double x) { return atan2(std::sqrt((1.0 - x) * (1.0 + x)), x); }

inline double hypot(double x, double y) { return std::sqrt(x * x + y * y); }

} // namespace regolith::exact
