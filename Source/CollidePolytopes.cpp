#include "Collide.h"

#include <cmath>
#include <limits>

#include "ClipFace.h"
#include "Polytope.h"

// 박스와 다면체, 다면체끼리의 접촉점. 방법은 CollideBoxes.cpp와 같고 면과 모서리의 수만 다르다
// 볼 방향은 A의 면, B의 면, 모서리끼리의 외적이다. 계산은 모두 A의 좌표에서 한다
namespace Lucid
{
	namespace
	{
		constexpr int MaxClipPoints = ConvexHull::MaxFaceVertices * 2;

		struct Axis
		{
			Float32 separation = -std::numeric_limits<Float32>::max();
			Vector3 normal;         // 모서리만 채운다
			UInt32 indexA = 0;      // 면이나 모서리의 번호
			UInt32 indexB = 0;
		};

		// _polytope의 면마다 _other가 얼마나 떨어져 있는지 재서 가장 먼 것을 고른다
		Axis FindFaceAxis(const Polytope& _polytope, const Polytope& _other, const Pose& _otherPose)
		{
			const Quaternion toOther = _otherPose.orientation.Conjugate();
			Axis best;
			for (UInt32 i = 0; i < _polytope.faceCount; ++i)
			{
				const ConvexHull::Face& face = _polytope.faces[i];
				const Vector3& support = _other.vertices[_other.FindSupport(Quaternion::RotateVector(toOther, face.normal * -1.0f))];
				const Float32 separation = Vector3::Dot(face.normal, _otherPose.TransformPoint(support)) - face.offset;
				if (separation > best.separation)
				{
					best.separation = separation;
					best.indexA = i;
				}
				if (separation > ContactMargin)
				{
					break;
				}
			}
			return best;
		}

		Axis FindEdgeAxis(const Polytope& _a, const Polytope& _b, const Pose& _bInA)
		{
			Axis best;
			for (UInt32 j = 0; j < _b.edgeCount; ++j)
			{
				const auto& edgeB = _b.edges[j];
				if (edgeB.twin < j)
				{
					continue;       // 반대 방향 모서리로 이미 봤다
				}
				const Vector3 startB = _bInA.TransformPoint(_b.GetStart(j));
				const Vector3 directionB = _bInA.TransformPoint(_b.GetEnd(j)) - startB;
				const Vector3 normalB1 = Quaternion::RotateVector(_bInA.orientation, _b.faces[edgeB.face].normal);
				const Vector3 normalB2 = Quaternion::RotateVector(_bInA.orientation, _b.faces[_b.edges[edgeB.twin].face].normal);

				for (UInt32 i = 0; i < _a.edgeCount; ++i)
				{
					const auto& edgeA = _a.edges[i];
					if (edgeA.twin < i)
					{
						continue;
					}

					// 모서리의 양쪽 면의 법선을 구 위에 찍고 이으면 호가 된다. A의 호와 뒤집은 B의 호가 만나야
					// 두 모서리가 바깥쪽에서 마주 본다. 만나지 않는 쌍은 방향만 맞을 뿐 모양 안쪽에 있다
					const Vector3 directionA = _a.GetEnd(i) - _a.GetStart(i);
					const Vector3& normalA1 = _a.faces[edgeA.face].normal;
					const Vector3& normalA2 = _a.faces[_a.edges[edgeA.twin].face].normal;
					const Float32 b1 = Vector3::Dot(normalB1, directionA);
					const Float32 b2 = Vector3::Dot(normalB2, directionA);
					const Float32 a1 = Vector3::Dot(normalA1, directionB);
					const Float32 a2 = Vector3::Dot(normalA2, directionB);
					if (b1 * b2 >= 0.0f || a1 * a2 >= 0.0f || b1 * a2 >= 0.0f)
					{
						continue;
					}

					// 거의 나란한 모서리는 방향이 부정확하고, 면의 축이 이미 같은 방향을 봤다
					Vector3 normal = Vector3::Cross(directionA, directionB);
					const Float32 length = normal.Length();
					if (length <= 0.01f * directionA.Length() * directionB.Length())
					{
						continue;
					}
					normal = normal / (Vector3::Dot(normal, normalA1 + normalA2) < 0.0f ? -length : length);

					const Float32 separation = Vector3::Dot(startB - _a.GetStart(i), normal);
					if (separation > best.separation)
					{
						best.separation = separation;
						best.normal = normal;
						best.indexA = i;
						best.indexB = j;
					}
				}
			}
			return best;
		}

		// 모서리끼리의 외적을 가려내지 않고 모두 본다. 가장 얕은 것의 거리. 느리므로 의심스러울 때만 부른다
		Float32 FindShallowestCross(const Polytope& _a, const Polytope& _b, const Pose& _bInA)
		{
			Float32 best = -std::numeric_limits<Float32>::max();
			for (UInt32 j = 0; j < _b.edgeCount; ++j)
			{
				if (_b.edges[j].twin < j)
				{
					continue;
				}
				const Vector3 directionB = Quaternion::RotateVector(_bInA.orientation, _b.GetEnd(j) - _b.GetStart(j));
				for (UInt32 i = 0; i < _a.edgeCount; ++i)
				{
					const Vector3 directionA = _a.GetEnd(i) - _a.GetStart(i);
					const Vector3 cross = Vector3::Cross(directionA, directionB);
					const Float32 length = cross.Length();
					if (_a.edges[i].twin < i || length <= 0.01f * directionA.Length() * directionB.Length())
					{
						continue;
					}
					for (const Float32 side : { 1.0f, -1.0f })
					{
						const Vector3 normal = cross * (side / length);
						const Vector3& supportA = _a.vertices[_a.FindSupport(normal)];
						const Vector3 directionInB = Quaternion::RotateVector(_bInA.orientation.Conjugate(), normal * -1.0f);
						const Vector3 supportB = _bInA.TransformPoint(_b.vertices[_b.FindSupport(directionInB)]);
						best = std::fmax(best, Vector3::Dot(supportB - supportA, normal));
					}
				}
			}
			return best;
		}

		// 기준면의 테두리로 상대 면을 잘라 남은 꼭짓점을 쓴다. 결과는 기준 쪽의 좌표고 법선은 상대를 향한다
		Manifold MakeFaceContact(const Polytope& _reference, const Polytope& _incident, const Pose& _incidentPose,
			UInt32 _faceIndex, FeatureKind _kind)
		{
			// 상대에서 가장 깊은 꼭짓점을 가진 면 중에 고른다. 그래야 가장 깊은 점이 빠지지 않는다
			const ConvexHull::Face& face = _reference.faces[_faceIndex];
			const Vector3 direction = Quaternion::RotateVector(_incidentPose.orientation.Conjugate(), face.normal * -1.0f);
			const UInt32 incidentIndex = _incident.FindFaceAt(_incident.FindSupport(direction), direction);

			ClipPoint buffers[2][MaxClipPoints];
			ClipPoint* points = buffers[0];
			ClipPoint* clipped = buffers[1];
			int count = 0;
			const UInt32 firstIncident = _incident.faces[incidentIndex].firstEdge;
			UInt32 edge = firstIncident;
			do
			{
				points[count] = MakeClipPoint(_incidentPose.TransformPoint(_incident.GetStart(edge)), static_cast<UInt32>(count));
				++count;
				edge = _incident.edges[edge].next;
			} while (edge != firstIncident);

			UInt32 plane = 0;
			edge = face.firstEdge;
			do
			{
				const Vector3& start = _reference.GetStart(edge);
				const Vector3 outward = Vector3::Cross(_reference.GetEnd(edge) - start, face.normal).Normalized();
				count = Clip(points, count, outward, Vector3::Dot(outward, start) + ClipTolerance, plane++, clipped);
				ClipPoint* const swap = points;
				points = clipped;
				clipped = swap;
				edge = _reference.edges[edge].next;
			} while (edge != face.firstEdge && count > 0);

			const UInt32 faceId = PackFaceId(_kind, _faceIndex, incidentIndex);
			ContactPoint contacts[MaxClipPoints];
			int contactCount = 0;
			for (int i = 0; i < count; ++i)
			{
				const Float32 separation = Vector3::Dot(points[i].position, face.normal) - face.offset;
				if (separation <= ContactMargin)
				{
					contacts[contactCount++] = ContactPoint{
						points[i].position - face.normal * (separation * 0.5f), separation, faceId | points[i].id };
				}
			}

			Manifold result;
			result.normal = face.normal;
			AddReduced(result, contacts, contactCount);
			return result;
		}

		Manifold MakeEdgeContact(const Polytope& _a, const Polytope& _b, const Pose& _bInA, const Axis& _axis)
		{
			const SegmentPair closest = FindClosestOnSegments(_a.GetStart(_axis.indexA), _a.GetEnd(_axis.indexA),
				_bInA.TransformPoint(_b.GetStart(_axis.indexB)), _bInA.TransformPoint(_b.GetEnd(_axis.indexB)));
			Manifold result;
			result.normal = _axis.normal;
			result.points[0] = ContactPoint{
				(closest.pointA + closest.pointB) * 0.5f, _axis.separation, PackEdgeId(_axis.indexA, _axis.indexB) };
			result.pointCount = 1;
			return result;
		}
	}

	Manifold CollidePolytopes(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		const Polytope a(_a);
		const Polytope b(_b);
		const Pose bInA = _poseA.InverseTransformPose(_poseB);
		const Pose aInB = _poseB.InverseTransformPose(_poseA);

		const Axis faceA = FindFaceAxis(a, b, bInA);
		if (faceA.separation > ContactMargin)
		{
			return Manifold{};
		}
		const Axis faceB = FindFaceAxis(b, a, aInB);
		if (faceB.separation > ContactMargin)
		{
			return Manifold{};
		}
		const Axis edge = FindEdgeAxis(a, b, bInA);
		if (edge.separation > ContactMargin)
		{
			return Manifold{};
		}

		const bool isFaceB = faceB.separation > faceA.separation + AxisTolerance;
		if (edge.separation > (isFaceB ? faceB : faceA).separation + AxisTolerance)
		{
			return TransformManifold(MakeEdgeContact(a, b, bInA, edge), _poseA);
		}
		if (isFaceB)
		{
			return FlipManifold(TransformManifold(MakeFaceContact(b, a, aInB, faceB.indexA, FeatureKind::FaceB), _poseB));
		}
		return TransformManifold(MakeFaceContact(a, b, bInA, faceA.indexA, FeatureKind::FaceA), _poseA);
	}

	// 위와 같은 방법이다. 떨어져 있는지는 모든 방향으로 보지만, 밀어내는 방향은 메시의 바깥쪽에서만 고른다
	Manifold CollideTrianglePolytope(const MeshTriangle& _triangle, const Polytope& _other, const Pose& _pose, bool& _outIsBeside)
	{
		_outIsBeside = false;
		const Polytope triangle(_triangle);
		const Pose meshInOther = _pose.InverseTransformPose(Pose());

		const Axis front = FindFaceAxis(triangle, _other, _pose);
		if (front.separation > ContactMargin)
		{
			return Manifold{};
		}

		Axis face;
		Float32 shallowest = front.separation;
		for (UInt32 i = 0; i < _other.faceCount; ++i)
		{
			const Vector3 normal = Quaternion::RotateVector(_pose.orientation, _other.faces[i].normal);
			const Vector3& support = triangle.vertices[triangle.FindSupport(normal * -1.0f)];
			const Float32 separation = Vector3::Dot(normal, support - _pose.position) - _other.faces[i].offset;
			if (separation > ContactMargin)
			{
				return Manifold{};
			}
			shallowest = std::fmax(shallowest, separation);
			if (separation > face.separation && _triangle.IsExposedAlong(normal * -1.0f))
			{
				face.separation = separation;
				face.indexA = i;
			}
		}

		const Axis edge = FindEdgeAxis(_other, triangle, meshInOther);
		if (edge.separation > ContactMargin)
		{
			return Manifold{};
		}

		const bool isOtherFace = face.separation > front.separation + AxisTolerance;
		const Float32 faceSeparation = isOtherFace ? face.separation : front.separation;
		const bool isEdge = edge.separation > faceSeparation + AxisTolerance;
		const Float32 separation = isEdge ? edge.separation : faceSeparation;
		_outIsBeside = IsBesideTriangle(separation, shallowest)
			|| (IsBesideTriangle(separation, 0.0f) && IsBesideTriangle(separation, FindShallowestCross(_other, triangle, meshInOther)));

		Manifold result;
		if (isEdge)
		{
			result = FlipManifold(TransformManifold(MakeEdgeContact(_other, triangle, meshInOther, edge), _pose));
		}
		else if (isOtherFace)
		{
			result = FlipManifold(TransformManifold(MakeFaceContact(_other, triangle, meshInOther, face.indexA, FeatureKind::FaceB), _pose));
		}
		else
		{
			result = MakeFaceContact(triangle, _other, _pose, 0, FeatureKind::FaceA);
		}

		// 상대의 꼭짓점이 면에 닿은 것은 어느 삼각형에서든 같은 번호로 둔다. 미끄러져 이음매를 넘어도 같은 점으로 이어진다
		for (UInt32 i = 0; i < result.pointCount; ++i)
		{
			UInt32& id = result.points[i].featureId;
			const bool isCorner = id >> 30 == static_cast<UInt32>(FeatureKind::FaceA) && (id & 63) == 0;
			id = isCorner ? id : MixTriangle(id, _triangle.index);
		}
		return result;
	}
}
