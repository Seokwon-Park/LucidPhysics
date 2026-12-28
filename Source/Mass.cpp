#include "Lucid/Mass.h"

namespace Lucid
{
	namespace
	{
		// 평행축 정리. 질량중심에서 _offset만큼 떨어진 점을 기준으로 돌릴 때 늘어나는 관성
		Matrix3x3 GetOffsetInertia(Float32 _mass, const Vector3& _offset)
		{
			// -Skew(d)² == |d|² E - d dᵀ
			const Matrix3x3 skew = Matrix3x3::CreateSkew(_offset);
			return skew * skew * -_mass;
		}
	}

	MassData TransformMass(const MassData& _massData, const Pose& _pose)
	{
		const Matrix3x3 rotation = Matrix3x3::CreateRotation(_pose.orientation);

		MassData result;
		result.mass = _massData.mass;
		result.localCenter = _pose.TransformPoint(_massData.localCenter);
		result.inertia = rotation.Transposed() * _massData.inertia * rotation;
		return result;
	}

	MassData CombineMass(const MassData& _a, const MassData& _b)
	{
		const Float32 mass = _a.mass + _b.mass;
		if (mass <= 0.0f)
		{
			return MassData{};
		}

		// 관성은 같은 점을 기준으로 할 때만 더할 수 있다. 둘 다 새 질량중심 기준으로 옮긴다
		MassData result;
		result.mass = mass;
		result.localCenter = (_a.localCenter * _a.mass + _b.localCenter * _b.mass) / mass;
		result.inertia = _a.inertia + GetOffsetInertia(_a.mass, _a.localCenter - result.localCenter)
			+ _b.inertia + GetOffsetInertia(_b.mass, _b.localCenter - result.localCenter);
		return result;
	}
}
