#include "Collide.h"

#include <cmath>
#include <limits>

#include "ClipFace.h"

// 박스 두 개의 접촉점
//
// 1. 분리축: 어느 방향에서 봐도 겹쳐 보이면 닿은 것이다. 볼 방향은 15개면 된다 (면 3 + 3, 모서리끼리 9)
//    가장 얕게 겹친 방향이 법선이다
// 2. 면이 뽑히면 그 면(기준면)의 테두리로 상대 박스의 마주 보는 면을 잘라 남은 꼭짓점을 접촉점으로 쓴다
//    모서리끼리면 두 모서리가 가장 가까운 자리 하나다
//
// 회전 행렬의 행이 박스의 축이다 (DaydreamMath)
namespace Lucid
{
	namespace
	{
		// 사각형을 평면 네 개로 자르면 꼭짓점은 많아야 8개다
		constexpr int MaxClipPoints = 8;

		struct Box
		{
			Vector3 center;
			Vector3 axes[3];
			Vector3 half;
		};

		struct Axis
		{
			Float32 separation = -std::numeric_limits<Float32>::max();
			Vector3 normal;         // A에서 B로
			int indexA = -1;        // 면이면 한쪽만, 모서리면 둘 다 0 이상
			int indexB = -1;
		};

		Box MakeBox(const Shape& _shape, const Pose& _pose)
		{
			const Matrix3x3 rotation = Matrix3x3::CreateRotation(_pose.orientation);
			Box box;
			box.center = _pose.position;
			box.half = _shape.halfExtents;
			for (int i = 0; i < 3; ++i)
			{
				box.axes[i] = Vector3(rotation[i][0], rotation[i][1], rotation[i][2]);
			}
			return box;
		}

		// 박스를 _direction에 비춘 그림자 길이의 절반
		Float32 GetProjectedHalf(const Box& _box, const Vector3& _direction)
		{
			return _box.half.x * std::abs(Vector3::Dot(_box.axes[0], _direction))
				+ _box.half.y * std::abs(Vector3::Dot(_box.axes[1], _direction))
				+ _box.half.z * std::abs(Vector3::Dot(_box.axes[2], _direction));
		}

		Axis MeasureAxis(const Box& _a, const Box& _b, const Vector3& _direction, int _indexA, int _indexB)
		{
			const Float32 distance = Vector3::Dot(_b.center - _a.center, _direction);
			Axis axis;
			axis.separation = std::abs(distance) - GetProjectedHalf(_a, _direction) - GetProjectedHalf(_b, _direction);
			axis.normal = distance < 0.0f ? _direction * -1.0f : _direction;
			axis.indexA = _indexA;
			axis.indexB = _indexB;
			return axis;
		}

		void KeepBetter(Axis& _best, const Axis& _candidate)
		{
			if (_candidate.separation > _best.separation)
			{
				_best = _candidate;
			}
		}

		// 축 번호와 앞뒤를 0~5로
		UInt32 GetFaceNumber(int _axis, Float32 _sign)
		{
			return static_cast<UInt32>(_axis * 2 + (_sign > 0.0f ? 1 : 0));
		}

		Manifold MakeFaceContact(const Box& _a, const Box& _b, const Axis& _axis)
		{
			// 뽑힌 면을 가진 박스가 기준이다. normal은 기준 박스에서 상대 박스로
			const bool isReferenceA = _axis.indexA >= 0;
			const Box& reference = isReferenceA ? _a : _b;
			const Box& incident = isReferenceA ? _b : _a;
			const int referenceAxis = isReferenceA ? _axis.indexA : _axis.indexB;
			const Vector3 normal = isReferenceA ? _axis.normal : _axis.normal * -1.0f;

			// 상대 박스에서 기준면을 가장 똑바로 마주 보는 면
			int incidentAxis = 0;
			for (int i = 1; i < 3; ++i)
			{
				if (std::abs(Vector3::Dot(incident.axes[i], normal)) > std::abs(Vector3::Dot(incident.axes[incidentAxis], normal)))
				{
					incidentAxis = i;
				}
			}
			const Float32 incidentSign = Vector3::Dot(incident.axes[incidentAxis], normal) > 0.0f ? -1.0f : 1.0f;

			const int u = (incidentAxis + 1) % 3;
			const int v = (incidentAxis + 2) % 3;
			const Vector3 faceCenter = incident.center + incident.axes[incidentAxis] * (incidentSign * incident.half[incidentAxis]);
			const Vector3 halfU = incident.axes[u] * incident.half[u];
			const Vector3 halfV = incident.axes[v] * incident.half[v];
			const Vector3 corners[4] = {
				faceCenter - halfU - halfV, faceCenter + halfU - halfV, faceCenter + halfU + halfV, faceCenter - halfU + halfV };

			ClipPoint buffers[2][MaxClipPoints];
			int clippedCount = 4;
			for (UInt32 i = 0; i < 4; ++i)
			{
				buffers[0][i] = MakeClipPoint(corners[i], i);
			}

			for (UInt32 i = 0; i < 4; ++i)
			{
				const int side = (referenceAxis + 1 + static_cast<int>(i / 2)) % 3;
				const Vector3 sideNormal = (i % 2 == 0) ? reference.axes[side] : reference.axes[side] * -1.0f;
				clippedCount = Clip(buffers[i % 2], clippedCount, sideNormal,
					Vector3::Dot(reference.center, sideNormal) + reference.half[side] + ClipTolerance, i, buffers[(i + 1) % 2]);
			}

			const Float32 referenceSign = Vector3::Dot(reference.axes[referenceAxis], normal) > 0.0f ? 1.0f : -1.0f;
			const UInt32 faceId = PackFaceId(isReferenceA ? FeatureKind::FaceA : FeatureKind::FaceB,
				GetFaceNumber(referenceAxis, referenceSign), GetFaceNumber(incidentAxis, incidentSign));

			ContactPoint points[MaxClipPoints];
			int count = 0;
			for (int i = 0; i < clippedCount; ++i)
			{
				const ClipPoint& clipped = buffers[0][i];       // 네 번 잘랐으므로 처음 자리에 있다
				const Float32 separation = Vector3::Dot(clipped.position - reference.center, normal) - reference.half[referenceAxis];
				if (separation <= ContactMargin)
				{
					points[count++] = ContactPoint{ clipped.position - normal * (separation * 0.5f), separation, faceId | clipped.id };
				}
			}

			Manifold result;
			result.normal = _axis.normal;
			AddReduced(result, points, count);
			return result;
		}

		// _direction 쪽으로 가장 멀리 있는, axes[_axis]와 나란한 모서리의 가운데
		Vector3 GetEdgeCenter(const Box& _box, int _axis, const Vector3& _direction, UInt32& _outNumber)
		{
			Vector3 center = _box.center;
			_outNumber = static_cast<UInt32>(_axis);
			for (int i = 1; i < 3; ++i)
			{
				const int other = (_axis + i) % 3;
				const bool isPositive = Vector3::Dot(_box.axes[other], _direction) > 0.0f;
				center += _box.axes[other] * (isPositive ? _box.half[other] : -_box.half[other]);
				_outNumber = _outNumber * 2 + (isPositive ? 1 : 0);
			}
			return center;
		}

		Manifold MakeEdgeContact(const Box& _a, const Box& _b, const Axis& _axis)
		{
			UInt32 edgeA = 0;
			UInt32 edgeB = 0;
			const Vector3 centerA = GetEdgeCenter(_a, _axis.indexA, _axis.normal, edgeA);
			const Vector3 centerB = GetEdgeCenter(_b, _axis.indexB, _axis.normal * -1.0f, edgeB);
			const Vector3& directionA = _a.axes[_axis.indexA];
			const Vector3& directionB = _b.axes[_axis.indexB];

			// 두 직선에서 서로 가장 가까운 자리. 나란하지 않은 모서리만 오므로 0으로 나누지 않는다
			const Vector3 offset = centerB - centerA;
			const Float32 cosine = Vector3::Dot(directionA, directionB);
			const Float32 alongA = Vector3::Dot(offset, directionA);
			const Float32 alongB = Vector3::Dot(offset, directionB);
			const Float32 inverse = 1.0f / (1.0f - cosine * cosine);
			const Vector3 pointA = centerA + directionA * ((alongA - cosine * alongB) * inverse);
			const Vector3 pointB = centerB + directionB * ((cosine * alongA - alongB) * inverse);

			Manifold result;
			result.normal = _axis.normal;
			result.points[0] = ContactPoint{ (pointA + pointB) * 0.5f, _axis.separation, PackEdgeId(edgeA, edgeB) };
			result.pointCount = 1;
			return result;
		}
	}

	Manifold CollideBoxes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		const Box a = MakeBox(_a, _poseA);
		const Box b = MakeBox(_b, _poseB);

		Axis faceA;
		Axis faceB;
		for (int i = 0; i < 3; ++i)
		{
			KeepBetter(faceA, MeasureAxis(a, b, a.axes[i], i, -1));
			KeepBetter(faceB, MeasureAxis(a, b, b.axes[i], -1, i));
		}
		if (faceA.separation > ContactMargin || faceB.separation > ContactMargin)
		{
			return Manifold{};
		}

		Axis edge;
		for (int i = 0; i < 3; ++i)
		{
			for (int j = 0; j < 3; ++j)
			{
				// 거의 나란한 모서리는 방향이 부정확하고, 면의 축이 이미 같은 방향을 봤다
				const Vector3 direction = Vector3::Cross(a.axes[i], b.axes[j]);
				const Float32 length = direction.Length();
				if (length > 0.01f)
				{
					KeepBetter(edge, MeasureAxis(a, b, direction / length, i, j));
				}
			}
		}
		if (edge.separation > ContactMargin)
		{
			return Manifold{};
		}

		const Axis& face = faceB.separation > faceA.separation + AxisTolerance ? faceB : faceA;
		if (edge.separation > face.separation + AxisTolerance)
		{
			return MakeEdgeContact(a, b, edge);
		}
		return MakeFaceContact(a, b, face);
	}
}
