#if !defined(BBFLOATFORMAT_H)
#define BBFLOATFORMAT_H

// Number formatting and parsing in float, for boards without an FPU (SAMD21).
//
// newlib formats floats for printf("%f") and parses them in strtod() / atof() / String::toFloat() with double
// precision, in software on a Cortex-M0+: about 12 KB of flash for the double arithmetic, digit generation and
// parsing. All our values are floats anyway. On SAMD boards LibBB replaces the two places where newlib does the
// work, _dtoa_r() (the digit generator behind printf's %f, %e, %g) and strtod() / strtof(), with the float
// versions below, so the double code isn't linked. printf()'s own handling of width, precision and flags stays
// newlib's.
//
// What changes: values are formatted and parsed as floats, about 7 significant digits. A double printed with %f
// shows its float value (1/3 with "%.10f" prints 0.3333333433). Parsed numbers are within one float step of the
// exact value. Values above about 1e19 or below about 1e-18 are scaled in float on the way, which can cost another
// step in their last digit.
//
// Define BB_DOUBLE_FORMATTING to keep newlib's double versions.

#include <stddef.h>

namespace bb {

//! Decimal digits of a float, as David Gay's dtoa() gives them (the contract newlib's printf relies on).
//! mode 0/1: shortest digits that read back as the same float; 2: max(1, ndigits) significant digits; 3: ndigits
//! digits after the decimal point (negative: before it). The digits have no trailing zeros; *decpt is the position
//! of the decimal point (value = 0.DIGITS * 10^decpt); 9999 for infinity ("Infinity") and NaN ("NaN"). Zero gives
//! "0" with *decpt 1. In mode 3, a value that rounds to zero gives "" with *decpt = -ndigits.
//! Returns the number of digits; buf gets them and a 0, and needs room for ndigits + 50.
int floatToDigits(float x, int mode, int ndigits, int* decpt, int* sign, char* buf, size_t bufSize);

//! Like strtof(): skips leading white space, reads [+-]digits[.digits][e[+-]digits], "inf", "infinity" or "nan"
//! (any case). *end (if not null) points behind the number, or to str if there was none (result 0).
float parseFloat(const char* str, char** end = nullptr);

//! Makes sure the SAMD replacements are linked (the linker would otherwise take newlib's). Called by the console;
//! does nothing.
void useFloatFormatting();

//! e^x in float arithmetic only, within ~1 ulp. On SAMD it also serves as expf(): newlib's expf computes in double,
//! which the SAMD21 can only do in software (~4.5 KB of code, slow).
float expFloat(float x);

}; // namespace bb

#endif // BBFLOATFORMAT_H
