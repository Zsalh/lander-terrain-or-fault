// vec3.h
// 3-vectors and unit quaternions for the 6-DOF model.
// Frames: inertial x is downrange, y crossrange, z up. Body z is the thrust axis and body x points forward.
// A quaternion takes body-frame vectors into the inertial frame: v_inertial = Rotate(q, v_body).

#pragma once

const double Pi = 3.14159265358979323846;
const double DegToRad = Pi / 180.0;

struct Vec3
{
    double X = 0.0;
    double Y = 0.0;
    double Z = 0.0;
};

Vec3 operator+(const Vec3& a, const Vec3& b);
Vec3 operator-(const Vec3& a, const Vec3& b);
Vec3 operator*(double k, const Vec3& a);
double Dot(const Vec3& a, const Vec3& b);
Vec3 Cross(const Vec3& a, const Vec3& b);
double Norm(const Vec3& a);
Vec3 Unit(const Vec3& a); // a zero vector stays zero

struct Quat
{
    double W = 1.0;
    double X = 0.0;
    double Y = 0.0;
    double Z = 0.0;
};

Quat operator*(const Quat& a, const Quat& b); // Hamilton product: apply b, then a
Quat Conjugate(const Quat& q);
Quat Normalize(const Quat& q);
Vec3 Rotate(const Quat& q, const Vec3& v); // body to inertial
Vec3 RotateBack(const Quat& q, const Vec3& v); // inertial to body
Quat AxisAngle(const Vec3& axis, double angle);

// the attitude whose body x, y, z axes point along these inertial directions (they must be orthonormal)
Quat FromAxes(const Vec3& xBody, const Vec3& yBody, const Vec3& zBody);
