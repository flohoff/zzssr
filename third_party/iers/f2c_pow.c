/* The two libf2c power functions used by gmf.c. */
#include "f2c.h"

integer pow_ii(integer *base, integer *exponent) {
  integer result = 1;
  for (integer i = 0; i < *exponent; i++)
    result *= *base;
  return result;
}

double pow_di(doublereal *base, integer *exponent) {
  double result = 1;
  for (integer i = 0; i < *exponent; i++)
    result *= *base;
  return result;
}
