/* SPDX-License-Identifier: MIT */
/* The board's strtoul() and strtol() (board_strtol.h): newlib's
 * _strtoul_l() and _strtol_l() with a 32-bit long, a copy of
 * embassy/tools/zperf-ref/c/shell_harness.c's.
 */

#include <ctype.h>
#include <errno.h>

#include "board_strtol.h"

#undef strtoul
#undef strtol

#define B_ULONG_MAX 0xffffffffUL
#define B_LONG_MAX  0x7fffffffL
#define B_LONG_MIN  (-0x7fffffffL - 1)

/* newlib's _strtoul_l() with a 32-bit unsigned long. */
unsigned long
board_strtoul(const char *nptr, char **endptr, int base)
{
  const char *s = nptr;
  unsigned long acc;
  int c;
  unsigned long cutoff;
  int neg = 0, any, cutlim;

  do {
    c = (unsigned char)*s++;
  } while(isspace(c));
  if(c == '-') {
    neg = 1;
    c = (unsigned char)*s++;
  } else if(c == '+') {
    c = (unsigned char)*s++;
  }
  if((base == 0 || base == 16) && c == '0' && (*s == 'x' || *s == 'X')) {
    c = (unsigned char)s[1];
    s += 2;
    base = 16;
  }
  if(base == 0) {
    base = c == '0' ? 8 : 10;
  }
  cutoff = B_ULONG_MAX / (unsigned long)base;
  cutlim = (int)(B_ULONG_MAX % (unsigned long)base);
  for(acc = 0, any = 0;; c = (unsigned char)*s++) {
    if(isdigit(c)) {
      c -= '0';
    } else if(isalpha(c)) {
      c -= isupper(c) ? 'A' - 10 : 'a' - 10;
    } else {
      break;
    }
    if(c >= base) {
      break;
    }
    if(any < 0 || acc > cutoff || (acc == cutoff && c > cutlim)) {
      any = -1;
    } else {
      any = 1;
      acc *= (unsigned long)base;
      acc += (unsigned long)c;
    }
  }
  if(any < 0) {
    acc = B_ULONG_MAX;
    errno = ERANGE;
  } else if(neg) {
    acc = (0 - acc) & B_ULONG_MAX;
  }
  if(endptr != NULL) {
    *endptr = (char *)(any ? s - 1 : nptr);
  }
  return acc;
}
/*---------------------------------------------------------------------------*/
/* newlib's _strtol_l() with a 32-bit long. */
long
board_strtol(const char *nptr, char **endptr, int base)
{
  const char *s = nptr;
  unsigned long acc;
  int c;
  unsigned long cutoff;
  int neg = 0, any, cutlim;

  do {
    c = (unsigned char)*s++;
  } while(isspace(c));
  if(c == '-') {
    neg = 1;
    c = (unsigned char)*s++;
  } else if(c == '+') {
    c = (unsigned char)*s++;
  }
  if((base == 0 || base == 16) && c == '0' && (*s == 'x' || *s == 'X')) {
    c = (unsigned char)s[1];
    s += 2;
    base = 16;
  }
  if(base == 0) {
    base = c == '0' ? 8 : 10;
  }
  cutoff = neg ? (unsigned long)B_LONG_MAX + 1 : (unsigned long)B_LONG_MAX;
  cutlim = (int)(cutoff % (unsigned long)base);
  cutoff /= (unsigned long)base;
  for(acc = 0, any = 0;; c = (unsigned char)*s++) {
    if(isdigit(c)) {
      c -= '0';
    } else if(isalpha(c)) {
      c -= isupper(c) ? 'A' - 10 : 'a' - 10;
    } else {
      break;
    }
    if(c >= base) {
      break;
    }
    if(any < 0 || acc > cutoff || (acc == cutoff && c > cutlim)) {
      any = -1;
    } else {
      any = 1;
      acc *= (unsigned long)base;
      acc += (unsigned long)c;
    }
  }
  if(endptr != NULL) {
    *endptr = (char *)(any ? s - 1 : nptr);
  }
  if(any < 0) {
    errno = ERANGE;
    return neg ? B_LONG_MIN : B_LONG_MAX;
  }
  return neg ? -(long)acc : (long)acc;
}
/*---------------------------------------------------------------------------*/
