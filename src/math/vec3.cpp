// vec3.cpp

#include "vec3.h"
#include <cmath>
using namespace std;

Vec3 operator+(const Vec3& a, const Vec3& b)
{
    return {a.X + b.X, a.Y + b.Y, a.Z + b.Z};
}

Vec3 operator-(const Vec3& a, const Vec3& b)
{
    return {a.X - b.X, a.Y - b.Y, a.Z - b.Z};
}

Vec3 operator*(double k, const Vec3& a)
{
    return {k * a.X, k * a.Y, k * a.Z};
}

double Dot(const Vec3& a, const Vec3& b)
{
    return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}

Vec3 Cross(const Vec3& a, const Vec3& b)
{
    return {a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X};
}

double Norm(const Vec3& a)
{
    return sqrt(Dot(a, a));
}

Vec3 Unit(const Vec3& a)
{
    double n = Norm(a);
    if (n < 1e-12)
    {
        return {0.0, 0.0, 0.0};
    }
    return (1.0 / n) * a;
}

Quat operator*(const Quat& a, const Quat& b)
{
    Quat q;
    q.W = a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z;
    q.X = a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y;
    q.Y = a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X;
    q.Z = a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W;
    return q;
}

Quat Conjugate(const Quat& q)
{
    return {q.W, -q.X, -q.Y, -q.Z};
}

Quat Normalize(const Quat& q)
{
    double n = sqrt(q.W * q.W + q.X * q.X + q.Y * q.Y + q.Z * q.Z);
    return {q.W / n, q.X / n, q.Y / n, q.Z / n};
}

Vec3 Rotate(const Quat& q, const Vec3& v)
{
    // q v q*, written out: t = 2 (q_vec x v), v' = v + w t + q_vec x t
    Vec3 qv = {q.X, q.Y, q.Z};
    Vec3 t = 2.0 * Cross(qv, v);
    return v + q.W * t + Cross(qv, t);
}

Vec3 RotateBack(const Quat& q, const Vec3& v)
{
    return Rotate(Conjugate(q), v);
}

Quat AxisAngle(const Vec3& axis, double angle)
{
    Vec3 u = Unit(axis);
    double s = sin(0.5 * angle);
    return {cos(0.5 * angle), s * u.X, s * u.Y, s * u.Z};
}

Quat FromAxes(const Vec3& xBody, const Vec3& yBody, const Vec3& zBody)
{
    // rotation matrix with the body axes as its columns, then the standard matrix-to-quaternion branches
    double m00 = xBody.X;
    double m10 = xBody.Y;
    double m20 = xBody.Z;
    double m01 = yBody.X;
    double m11 = yBody.Y;
    double m21 = yBody.Z;
    double m02 = zBody.X;
    double m12 = zBody.Y;
    double m22 = zBody.Z;

    Quat q;
    double trace = m00 + m11 + m22;
    if (trace > 0.0)
    {
        double s = 2.0 * sqrt(trace + 1.0);
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22)
    {
        double s = 2.0 * sqrt(1.0 + m00 - m11 - m22);
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22)
    {
        double s = 2.0 * sqrt(1.0 + m11 - m00 - m22);
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else
    {
        double s = 2.0 * sqrt(1.0 + m22 - m00 - m11);
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return Normalize(q);
}
