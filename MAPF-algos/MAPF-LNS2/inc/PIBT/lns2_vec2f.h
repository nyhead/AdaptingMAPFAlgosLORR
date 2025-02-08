/*
 * This class was coded referring to ofVec2f class in openFrameworks.
 * https://github.com/openframeworks/openFrameworks/blob/master/libs/openFrameworks/math/ofVec2f.h
 */

#pragma once
#include <iostream>
#include <math.h>

class LNS2_PREFIX_Vec2f {
public:
  float x;
  float y;

  LNS2_PREFIX_Vec2f();
  LNS2_PREFIX_Vec2f(float x, float y);

  void set(float x, float y);
  void set(const LNS2_PREFIX_Vec2f vec);

  bool operator==(const LNS2_PREFIX_Vec2f& vec) const;
  bool operator!=(const LNS2_PREFIX_Vec2f& vec) const;
  LNS2_PREFIX_Vec2f operator+(const LNS2_PREFIX_Vec2f& vec) const;
  LNS2_PREFIX_Vec2f& operator+=(const LNS2_PREFIX_Vec2f& vec);
  LNS2_PREFIX_Vec2f operator-(const LNS2_PREFIX_Vec2f& vec) const;
  LNS2_PREFIX_Vec2f& operator-=(const LNS2_PREFIX_Vec2f& vec);
  LNS2_PREFIX_Vec2f operator*(const LNS2_PREFIX_Vec2f& vec) const;
  LNS2_PREFIX_Vec2f operator*(const float f) const;
  LNS2_PREFIX_Vec2f& operator*=(const LNS2_PREFIX_Vec2f& vec);
  LNS2_PREFIX_Vec2f& operator*=(const float f);
  LNS2_PREFIX_Vec2f operator/(const LNS2_PREFIX_Vec2f& vec) const;
  LNS2_PREFIX_Vec2f operator/(const float f) const;
  LNS2_PREFIX_Vec2f& operator/=(const LNS2_PREFIX_Vec2f& vec);
  LNS2_PREFIX_Vec2f& operator/=(const float f);

  float distance(const LNS2_PREFIX_Vec2f& vec) const;
  float length() const;

  friend std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Vec2f& vec);
};


inline LNS2_PREFIX_Vec2f::LNS2_PREFIX_Vec2f(): x(0), y(0) {}
inline LNS2_PREFIX_Vec2f::LNS2_PREFIX_Vec2f(float _x, float _y): x(_x), y(_y) {}

inline void LNS2_PREFIX_Vec2f::set(float _x, float _y) {
  x = _x;
  y = _y;
}
inline void LNS2_PREFIX_Vec2f::set(LNS2_PREFIX_Vec2f vec) {
  x = vec.x;
  y = vec.y;
}

inline bool LNS2_PREFIX_Vec2f::operator==(const LNS2_PREFIX_Vec2f& vec) const {
  return (x == vec.x) && (y == vec.y);
}
inline bool LNS2_PREFIX_Vec2f::operator!=(const LNS2_PREFIX_Vec2f& vec) const {
  return (x != vec.x) || (y != vec.y);
}

inline LNS2_PREFIX_Vec2f LNS2_PREFIX_Vec2f::operator+(const LNS2_PREFIX_Vec2f& vec) const {
  return LNS2_PREFIX_Vec2f(x + vec.x, y + vec.y);
}
inline LNS2_PREFIX_Vec2f& LNS2_PREFIX_Vec2f::operator+=(const LNS2_PREFIX_Vec2f& vec) {
  x += vec.x;
  y += vec.y;
  return *this;
}

inline LNS2_PREFIX_Vec2f LNS2_PREFIX_Vec2f::operator-(const LNS2_PREFIX_Vec2f& vec) const {
  return LNS2_PREFIX_Vec2f(x - vec.x, y - vec.y);
}
inline LNS2_PREFIX_Vec2f& LNS2_PREFIX_Vec2f::operator-=(const LNS2_PREFIX_Vec2f& vec) {
  x -= vec.x;
  y -= vec.y;
  return *this;
}

inline LNS2_PREFIX_Vec2f LNS2_PREFIX_Vec2f::operator*(const LNS2_PREFIX_Vec2f& vec) const {
  return LNS2_PREFIX_Vec2f(x * vec.x, y * vec.y);
}
inline LNS2_PREFIX_Vec2f LNS2_PREFIX_Vec2f::operator*(const float f) const {
  return LNS2_PREFIX_Vec2f(x * f, y * f);
}
inline LNS2_PREFIX_Vec2f& LNS2_PREFIX_Vec2f::operator*=(const LNS2_PREFIX_Vec2f& vec) {
  x *= vec.x;
  y *= vec.y;
  return *this;
}
inline LNS2_PREFIX_Vec2f& LNS2_PREFIX_Vec2f::operator*=(const float f) {
  x *= f;
  y *= f;
  return *this;
}

inline LNS2_PREFIX_Vec2f LNS2_PREFIX_Vec2f::operator/(const LNS2_PREFIX_Vec2f& vec) const {
  return LNS2_PREFIX_Vec2f(x / vec.x, y / vec.y);
}
inline LNS2_PREFIX_Vec2f LNS2_PREFIX_Vec2f::operator/(const float f) const {
  return LNS2_PREFIX_Vec2f(x / f, y / f);
}
inline LNS2_PREFIX_Vec2f& LNS2_PREFIX_Vec2f::operator/=(const LNS2_PREFIX_Vec2f& vec) {
  x /= vec.x;
  y /= vec.y;
  return *this;
}
inline LNS2_PREFIX_Vec2f& LNS2_PREFIX_Vec2f::operator/=(const float f) {
  x /= f;
  y /= f;
  return *this;
}

inline float LNS2_PREFIX_Vec2f::distance(const LNS2_PREFIX_Vec2f& vec) const {
  float vx = x - vec.x;
  float vy = y - vec.y;
  return (float)sqrt(vx * vx + vy * vy);
}

inline float LNS2_PREFIX_Vec2f::length() const {
  return (float)sqrt(x * x + y * y);
}

inline std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Vec2f& vec) {
  os << "(" << vec.x << ", " << vec.y << ")";
  return os;
}
