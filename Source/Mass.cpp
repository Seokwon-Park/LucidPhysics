#include "Lucid/Mass.h"

namespace Lucid
{
	MassData ComputeSphereMass(Float32 _radius, Float32 _density)
	{
		LUCID_ASSERT(_radius > 0.0f && _density > 0.0f);

		MassData result;
		result.mass = 4.0f / 3.0f * Daydream::Math::PI * _radius * _radius * _radius * _density;
		const Float32 inertia = 0.4f * result.mass * _radius * _radius;
		result.inertia = Matrix3::Diagonal(Vector3(inertia, inertia, inertia));
		return result;
	}

	MassData ComputeBoxMass(const Vector3& _halfExtents, Float32 _density)
	{
		LUCID_ASSERT(_halfExtents.x > 0.0f && _halfExtents.y > 0.0f && _halfExtents.z > 0.0f && _density > 0.0f);

		MassData result;
		result.mass = 8.0f * _halfExtents.x * _halfExtents.y * _halfExtents.z * _density;
		const Vector3 squared = _halfExtents * _halfExtents;
		result.inertia = Matrix3::Diagonal(
			Vector3(squared.y + squared.z, squared.x + squared.z, squared.x + squared.y) * (result.mass / 3.0f));
		return result;
	}
}
