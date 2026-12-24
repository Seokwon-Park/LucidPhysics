#pragma once
#include "Types.h"

namespace Lucid
{
	// 관성 텐서와 유효 질량에 쓰는 3x3 행렬
	//
	// DaydreamMath와 같은 규약이다. 벡터는 행 벡터이고 왼쪽에 온다
	//   v * A * B   → A를 먼저, B를 나중에 적용
	//   회전 행렬의 행이 로컬 축이다
	// 논문의 열 벡터 식 y = M x는 여기서 y = x * Mᵀ이다
	struct Matrix3
	{
		Float32 m[3][3] = {};       // [행][열]. 기본값은 영행렬

		[[nodiscard]] static Matrix3 Identity() { return Diagonal(Vector3(1.0f, 1.0f, 1.0f)); }
		[[nodiscard]] static Matrix3 Diagonal(const Vector3& _diagonal);
		[[nodiscard]] static Matrix3 Rotation(const Quaternion& _unitQuaternion);

		// x * Skew(v) == Cross(v, x)
		[[nodiscard]] static Matrix3 Skew(const Vector3& _v);

		[[nodiscard]] Matrix3 Transposed() const;

		// 역행렬이 없으면 영행렬. 질량이 무한대인 바디처럼 "움직이지 않는다"로 이어진다
		[[nodiscard]] Matrix3 Inversed() const;

		[[nodiscard]] Matrix3 operator+(const Matrix3& _other) const;
		[[nodiscard]] Matrix3 operator-(const Matrix3& _other) const;
		[[nodiscard]] Matrix3 operator*(const Matrix3& _other) const;
		[[nodiscard]] Matrix3 operator*(Float32 _scalar) const;
	};

	[[nodiscard]] Vector3 operator*(const Vector3& _v, const Matrix3& _matrix);
}
