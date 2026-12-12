#ifndef MATH_VECTOR_TYPES_H
#define MATH_VECTOR_TYPES_H

namespace Common {
struct Vector3D {
    float x;
    float y;
    float z;
};

// Body to Earth rotation, scalar first. Earth z is up.
struct Quaternion {
    float w;
    float x;
    float y;
    float z;
};

// Rotate a body-frame vector into the Earth frame.
inline Vector3D rotate(const Quaternion& q, const Vector3D& v) {
    const float w = q.w, x = q.x, y = q.y, z = q.z;
    return {
        (1.0f - 2.0f * (y * y + z * z)) * v.x + 2.0f * (x * y - w * z) * v.y +
            2.0f * (x * z + w * y) * v.z,
        2.0f * (x * y + w * z) * v.x + (1.0f - 2.0f * (x * x + z * z)) * v.y +
            2.0f * (y * z - w * x) * v.z,
        2.0f * (x * z - w * y) * v.x + 2.0f * (y * z + w * x) * v.y +
            (1.0f - 2.0f * (x * x + y * y)) * v.z,
    };
}
} // namespace Common

#endif
