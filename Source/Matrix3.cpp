#include "Lucid/Matrix3.h"

#include <cmath>
#include <limits>

namespace Lucid
{
	Matrix3 Matrix3::Diagonal(const Vector3& _diagonal)
	{
		Matrix3 result;
		result.m[0][0] = _diagonal.x;
		result.m[1][1] = _diagonal.y;
		result.m[2][2] = _diagonal.z;
		return result;
	}

	Matrix3 Matrix3::Rotation(const Quaternion& _q)
	{
		const Float32 xx = _q.x * _q.x, yy = _q.y * _q.y, zz = _q.z * _q.z;
		const Float32 xy = _q.x * _q.y, xz = _q.x * _q.z, yz = _q.y * _q.z;
		const Float32 wx = _q.w * _q.x, wy = _q.w * _q.y, wz = _q.w * _q.z;

		return Matrix3{ {
			{ 1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz),        2.0f * (xz - wy) },
			{ 2.0f * (xy - wz),        1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx) },
			{ 2.0f * (xz + wy),        2.0f * (yz - wx),        1.0f - 2.0f * (xx + yy) },
		} };
	}

	Matrix3 Matrix3::Skew(const Vector3& _v)
	{
		return Matrix3{ {
			{ 0.0f,  _v.z,  -_v.y },
			{ -_v.z, 0.0f,  _v.x },
			{ _v.y,  -_v.x, 0.0f },
		} };
	}

	Matrix3 Matrix3::Transposed() const
	{
		Matrix3 result;
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				result.m[row][column] = m[column][row];
		return result;
	}

	Matrix3 Matrix3::Inversed() const
	{
		const Float32 c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
		const Float32 c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
		const Float32 c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];

		// 작은 물체는 관성도 행렬식도 아주 작다. 고정된 값이 아니라 더한 항들의 크기에 견주어 0인지 본다
		const Float32 t0 = m[0][0] * c00, t1 = m[0][1] * c01, t2 = m[0][2] * c02;
		const Float32 determinant = t0 + t1 + t2;
		const Float32 size = std::abs(t0) + std::abs(t1) + std::abs(t2);
		if (std::abs(determinant) <= size * std::numeric_limits<Float32>::epsilon())
		{
			return Matrix3{};
		}

		const Float32 s = 1.0f / determinant;
		return Matrix3{ {
			{ c00 * s, (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * s, (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * s },
			{ c01 * s, (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * s, (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * s },
			{ c02 * s, (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * s, (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * s },
		} };
	}

	Matrix3 Matrix3::operator+(const Matrix3& _other) const
	{
		Matrix3 result;
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				result.m[row][column] = m[row][column] + _other.m[row][column];
		return result;
	}

	Matrix3 Matrix3::operator-(const Matrix3& _other) const
	{
		return *this + _other * -1.0f;
	}

	Matrix3 Matrix3::operator*(const Matrix3& _other) const
	{
		Matrix3 result;
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				result.m[row][column] = m[row][0] * _other.m[0][column]
					+ m[row][1] * _other.m[1][column]
					+ m[row][2] * _other.m[2][column];
		return result;
	}

	Matrix3 Matrix3::operator*(Float32 _scalar) const
	{
		Matrix3 result;
		for (int row = 0; row < 3; ++row)
			for (int column = 0; column < 3; ++column)
				result.m[row][column] = m[row][column] * _scalar;
		return result;
	}

	Vector3 operator*(const Vector3& _v, const Matrix3& _matrix)
	{
		const auto& m = _matrix.m;
		return Vector3(
			_v.x * m[0][0] + _v.y * m[1][0] + _v.z * m[2][0],
			_v.x * m[0][1] + _v.y * m[1][1] + _v.z * m[2][1],
			_v.x * m[0][2] + _v.y * m[1][2] + _v.z * m[2][2]);
	}
}
