#ifndef LOGGING
#define LOGGING 

#include "BasicLinearAlgebra.h"
#include "shared_types.hpp"


namespace logging {
void log(const Vec3 &value, const char *label = "Vect");
void log(const VectInt16 &value, const char *label = "VectInt16");
void log(const EulerAngle &value, const char *label = "EulerAngle");
void log(const Quaternion &value, const char *label = "Quaternion");
void log(const ImuData &value, const char *label = "ImuData");
void log(const PPMCommand &value, const char *label = "PPMCommand");
void log(const MTF02Data &value, const char *label = "MTF02");
void log(float value, const char *label = "float");
void log(const BLA::Matrix<3, 3> &value, const char *label = "mat3");

void plot(const Vec3 &value, const char *label = "vec");
void plot(const EulerAngle &value, const char *label = "euler");
void plot(float value, const char *label = "float");
}

#endif