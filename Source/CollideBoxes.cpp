#include "Collide.h"

#include <cmath>
#include <limits>

// 박스 두 개의 접촉점
//
// 1. 분리축: 어느 방향에서 봐도 겹쳐 보이면 닿은 것이다. 볼 방향은 15개면 된다 (면 3 + 3, 모서리끼리 9)
//    가장 얕게 겹친 방향이 법선이다
// 2. 면이 뽑히면 그 면(기준면)의 테두리로 상대 박스의 마주 보는 면을 잘라 남은 꼭짓점을 접촉점으로 쓴다
//    모서리끼리면 두 모서리가 가장 가까운 자리 하나다
//
// 회전 행렬의 행이 박스의 축이다 (Matrix3.h)
namespace Lucid
{
	namespace
	{
		// 더 좋은 축으로 바꾸려면 이만큼은 나아야 한다
		// 거의 같은 두 축이 번갈아 뽑히면 접촉점이 통째로 바뀌어 쌓인 박스가 떤다
		constexpr Float32 AxisTolerance = 0.005f;

		// 기준면보다 조금 넓게 자른다. 같은 크기의 박스를 쌓으면 꼭짓점이 경계에 정확히 놓이는데,
		// 오차 때문에 잘렸다 안 잘렸다 하면 같은 점의 번호가 계속 바뀐다
		constexpr Float32 ClipTolerance = 0.001f;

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

		struct ClipPoint
		{
			Vector3 position;
			UInt32 id = 0;
			UInt32 edge = 0;        // 다음 점으로 가는 변. 0~3은 원래 면의 변, 4~7은 자른 평면을 따라 생긴 변
		};

		struct ClipPolygon
		{
			ClipPoint points[MaxClipPoints];
			int count = 0;

			void Add(const ClipPoint& _point)
			{
				LUCID_ASSERT(count < MaxClipPoints);
				if (count < MaxClipPoints)
				{
					points[count++] = _point;
				}
			}
		};

		Box MakeBox(const Shape& _shape, const Pose& _pose)
		{
			const Matrix3 rotation = Matrix3::Rotation(_pose.orientation);
			Box box;
			box.center = _pose.position;
			box.half = _shape.halfExtents;
			for (int i = 0; i < 3; ++i)
			{
				box.axes[i] = Vector3(rotation.m[i][0], rotation.m[i][1], rotation.m[i][2]);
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

		UInt32 PackId(UInt32 _reference, UInt32 _incident, UInt32 _from, UInt32 _cut)
		{
			return _reference << 24 | _incident << 16 | _from << 8 | _cut;
		}

		// 축 번호와 앞뒤를 0~5로
		UInt32 GetFaceNumber(int _axis, Float32 _sign)
		{
			return static_cast<UInt32>(_axis * 2 + (_sign > 0.0f ? 1 : 0));
		}

		// Dot(p, _normal) <= _offset인 쪽만 남긴다
		ClipPolygon Clip(const ClipPolygon& _polygon, const Vector3& _normal, Float32 _offset, UInt32 _plane)
		{
			ClipPolygon result;
			for (int i = 0; i < _polygon.count; ++i)
			{
				const ClipPoint& current = _polygon.points[i];
				const ClipPoint& next = _polygon.points[(i + 1) % _polygon.count];
				const Float32 currentDistance = Vector3::Dot(current.position, _normal) - _offset;
				const Float32 nextDistance = Vector3::Dot(next.position, _normal) - _offset;
				const bool isCurrentInside = currentDistance <= 0.0f;
				const bool isNextInside = nextDistance <= 0.0f;

				if (isCurrentInside)
				{
					result.Add(current);
				}
				if (isCurrentInside != isNextInside)
				{
					const Float32 t = currentDistance / (currentDistance - nextDistance);
					ClipPoint cut;
					cut.position = current.position + (next.position - current.position) * t;
					cut.id = PackId(0, 0, current.edge, 4 + _plane);
					cut.edge = isCurrentInside ? 4 + _plane : current.edge;
					result.Add(cut);
				}
			}
			return result;
		}

		// 넓이가 가장 큰 네 점을 고른다. 많아야 8개 중 4개라 모두 비교해도 70번이다
		// _required가 0 이상이면 그 점은 꼭 넣는다
		void ChooseWidest(const ContactPoint* _points, int _count, int _required, int (&_outChosen)[4])
		{
			Float32 largest = 0.0f;
			for (int a = 0; a < _count; ++a)
			for (int b = a + 1; b < _count; ++b)
			for (int c = b + 1; c < _count; ++c)
			for (int d = c + 1; d < _count; ++d)
			{
				if (_required >= 0 && a != _required && b != _required && c != _required && d != _required)
				{
					continue;
				}

				// 점은 다각형을 따라 순서대로 있으므로 넓이는 두 대각선의 외적에 비례한다
				const Float32 area = Vector3::Cross(
					_points[c].position - _points[a].position, _points[d].position - _points[b].position).Length();

				// 비슷하면 먼저 찾은 것을 쓴다. 작은 오차로 매번 다른 점이 뽑히지 않게 한다
				if (area > largest * 1.02f)
				{
					largest = area;
					_outChosen[0] = a;
					_outChosen[1] = b;
					_outChosen[2] = c;
					_outChosen[3] = d;
				}
			}
		}

		int FindDeepest(const ContactPoint* _points, int _count)
		{
			int deepest = 0;
			for (int i = 1; i < _count; ++i)
			{
				if (_points[i].separation < _points[deepest].separation)
				{
					deepest = i;
				}
			}
			return deepest;
		}

		// 네 점만 남긴다. 넓게 퍼진 네 점이어야 박스가 기울지 않는다
		void AddReduced(Manifold& _manifold, const ContactPoint* _points, int _count)
		{
			// 빠진 점이 남은 점들보다 이만큼 더 깊으면 버리지 않는다
			constexpr Float32 DepthTolerance = 0.005f;

			int chosen[4] = { 0, 1, 2, 3 };
			if (_count > 4)
			{
				ChooseWidest(_points, _count, -1, chosen);

				Float32 chosenDepth = 0.0f;
				for (const int i : chosen)
				{
					chosenDepth = std::fmin(chosenDepth, _points[i].separation);
				}
				const int deepest = FindDeepest(_points, _count);
				if (_points[deepest].separation < chosenDepth - DepthTolerance)
				{
					ChooseWidest(_points, _count, deepest, chosen);
				}
			}

			_manifold.pointCount = static_cast<UInt32>(_count < 4 ? _count : 4);
			for (UInt32 i = 0; i < _manifold.pointCount; ++i)
			{
				_manifold.points[i] = _points[chosen[i]];
			}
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

			ClipPolygon polygon;
			for (UInt32 i = 0; i < 4; ++i)
			{
				polygon.Add(ClipPoint{ corners[i], PackId(0, 0, i, 0), i });        // 자른 점은 마지막 칸이 4 이상이라 겹치지 않는다
			}

			for (UInt32 i = 0; i < 4; ++i)
			{
				const int side = (referenceAxis + 1 + static_cast<int>(i / 2)) % 3;
				const Vector3 sideNormal = (i % 2 == 0) ? reference.axes[side] : reference.axes[side] * -1.0f;
				polygon = Clip(polygon, sideNormal,
					Vector3::Dot(reference.center, sideNormal) + reference.half[side] + ClipTolerance, i);
			}

			const Float32 referenceSign = Vector3::Dot(reference.axes[referenceAxis], normal) > 0.0f ? 1.0f : -1.0f;
			const UInt32 faceId = PackId(GetFaceNumber(referenceAxis, referenceSign) + (isReferenceA ? 0 : 8),
				GetFaceNumber(incidentAxis, incidentSign), 0, 0);

			ContactPoint points[MaxClipPoints];
			int count = 0;
			for (int i = 0; i < polygon.count; ++i)
			{
				const ClipPoint& clipped = polygon.points[i];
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
			result.points[0] = ContactPoint{ (pointA + pointB) * 0.5f, _axis.separation, PackId(16, 0, edgeA, edgeB) };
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
