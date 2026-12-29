#include "Collide.h"

#include <cmath>
#include <optional>

#include "Bounds.h"
#include "ClipFace.h"
#include "Polytope.h"

// 메시와의 접촉점. 트리에서 가까운 삼각형만 고르고, 하나하나와 부딪힌 결과를 방향이 같은 것끼리 묶는다
// 평평한 바닥이 잘게 나뉘어 있어도 네 점짜리 하나가 되어, 넓은 면 하나에 놓인 것과 같아진다
namespace Lucid
{
	namespace
	{
		// 법선이 이만큼 나란하면 같은 면으로 본다. cos 값, 약 2.5도
		constexpr Float32 SameNormal = 0.999f;

		// 이보다 많은 방향으로 닿으면 가장 비슷한 묶음에 넣는다
		constexpr UInt32 MaxGroups = 16;

		// 이웃한 두 삼각형이 이음매에서 같은 점을 따로 찾는다
		constexpr Float32 SamePoint = 0.001f;

		struct GroupedPoint
		{
			ContactPoint point;
			UInt32 group = 0;
		};

		// 1mm 떨어진 점은 이만큼(mm) 안쪽에 있는 것으로 친다
		// 울퉁불퉁한 땅에서 떠 있는 점이 네 자리를 차지하면, 실제로 받치던 점이 빠졌다 들어왔다 하면서 떤다
		constexpr Float32 GapWeight = 30.0f;

		// 흩어진 점들에서 둘레를 따라 순서대로 고른다. 안쪽에 있는 점은 받치는 데 보탬이 되지 않는다
		class Outline
		{
		public:
			void Build(const DreamTL::Array<GroupedPoint>& _points, UInt32 _group, const Vector3& _normal)
			{
				count = 0;
				const Vector3 helper = std::abs(_normal.x) < 0.57f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
				const Vector3 u = Vector3::Cross(_normal, helper).Normalized();
				const Vector3 v = Vector3::Cross(_normal, u);
				for (int i = 0; i < DirectionCount; ++i)
				{
					// 조금 비껴서 시작한다. 박스의 변과 나란하면 변 위의 모든 점이 똑같이 멀다
					const Float32 angle = 2.0f * Daydream::Math::PI * (static_cast<Float32>(i) + 0.3f) / DirectionCount;
					const Vector3 direction = u * std::cos(angle) + v * std::sin(angle);
					const ContactPoint* best = nullptr;
					Float32 bestScore = 0.0f;
					for (const GroupedPoint& candidate : _points)
					{
						const Float32 score = Vector3::Dot(candidate.point.position, direction) - candidate.point.separation * GapWeight;
						if (candidate.group == _group && (best == nullptr || score > bestScore))
						{
							best = &candidate.point;
							bestScore = score;
						}
					}
					Add(*best);
				}
			}

			[[nodiscard]] const ContactPoint* GetPoints() const { return points; }
			[[nodiscard]] int GetCount() const { return count; }

		private:
			void Add(const ContactPoint& _point)
			{
				for (int i = 0; i < count; ++i)
				{
					if ((points[i].position - _point.position).Length() < SamePoint)
					{
						return;
					}
				}
				points[count++] = _point;
			}

		private:
			static constexpr int DirectionCount = 16;
			ContactPoint points[DirectionCount];
			int count = 0;
		};

		class Grouper
		{
		public:
			void Add(const Manifold& _manifold)
			{
				UInt32 group = 0;
				Float32 bestAlignment = -2.0f;
				for (UInt32 i = 0; i < groupCount; ++i)
				{
					const Float32 alignment = Vector3::Dot(normals[i], _manifold.normal);
					if (alignment > bestAlignment)
					{
						group = i;
						bestAlignment = alignment;
					}
				}
				if (bestAlignment < SameNormal && groupCount < MaxGroups)
				{
					group = groupCount++;
					normals[group] = _manifold.normal;
				}
				for (UInt32 i = 0; i < _manifold.pointCount; ++i)
				{
					points.Add(GroupedPoint{ _manifold.points[i], group });
				}
			}

			// 이미 닿은 면과 같은 평면에 있으면 넣는다. 높이가 다른 면이면 넣지 않는다
			void AddIfSamePlane(const Manifold& _manifold)
			{
				const auto getHeight = [&](const ContactPoint& _point)
				{
					return Vector3::Dot(_point.position, _manifold.normal) - _point.separation * 0.5f;
				};
				for (const GroupedPoint& candidate : points)
				{
					if (Vector3::Dot(normals[candidate.group], _manifold.normal) >= SameNormal
						&& std::abs(getHeight(candidate.point) - getHeight(_manifold.points[0])) < AxisTolerance)
					{
						Add(_manifold);
						return;
					}
				}
			}

			[[nodiscard]] UInt32 GetGroupCount() const { return groupCount; }

			[[nodiscard]] Manifold MakeManifold(UInt32 _group) const
			{
				Outline outline;
				outline.Build(points, _group, normals[_group]);
				Manifold result;
				result.normal = normals[_group];
				AddReduced(result, outline.GetPoints(), outline.GetCount());

				// 울퉁불퉁한 곳에서는 둘레 안쪽의 점이 가장 깊을 수 있다. 가장 가까운 점과 바꾼다
				const ContactPoint* deepest = nullptr;
				for (const GroupedPoint& candidate : points)
				{
					if (candidate.group == _group && (deepest == nullptr || candidate.point.separation < deepest->separation))
					{
						deepest = &candidate.point;
					}
				}
				UInt32 nearest = 0;
				Float32 chosenDepth = result.points[0].separation;
				for (UInt32 i = 1; i < result.pointCount; ++i)
				{
					chosenDepth = std::fmin(chosenDepth, result.points[i].separation);
					if ((result.points[i].position - deepest->position).Length() < (result.points[nearest].position - deepest->position).Length())
					{
						nearest = i;
					}
				}
				if (deepest->separation < chosenDepth - AxisTolerance)
				{
					result.points[nearest] = *deepest;
				}
				return result;
			}

		private:
			Vector3 normals[MaxGroups];
			UInt32 groupCount = 0;
			DreamTL::Array<GroupedPoint> points;
		};
	}

	namespace
	{
		[[nodiscard]] Float32 GetDeepest(const Manifold& _manifold)
		{
			Float32 result = _manifold.points[0].separation;
			for (UInt32 i = 1; i < _manifold.pointCount; ++i)
			{
				result = std::fmin(result, _manifold.points[i].separation);
			}
			return result;
		}
	}

	Vector3 GetMiddle(const Shape& _shape)
	{
		Vector3 result;
		if (_shape.type == ShapeType::Hull)
		{
			for (const Vector3& vertex : _shape.hull->vertices)
			{
				result += vertex / static_cast<Float32>(_shape.hull->vertices.Size());
			}
		}
		return result;
	}

	void CollideMesh(const Shape& _mesh, const Pose& _meshPose, const Shape& _shape, const Pose& _pose,
		Float32 _sunkDepth, DreamTL::Array<Manifold>& _outManifolds)
	{
		const TriangleMesh& mesh = *_mesh.mesh;
		const Pose pose = _meshPose.InverseTransformPose(_pose);
		const Vector3 middle = pose.TransformPoint(GetMiddle(_shape));
		const bool isRound = _shape.type == ShapeType::Sphere || _shape.type == ShapeType::Capsule;
		const Quaternion toShape = pose.orientation.Conjugate();
		std::optional<Polytope> polytope;
		if (!isRound)
		{
			polytope.emplace(_shape);
		}
		Grouper grouper;
		DreamTL::Array<Manifold> besides;       // 옆에 맡긴 것들
		mesh.tree.Query(Expand(ComputeAABB(_shape, pose), ContactMargin), [&](UInt32 _index)
		{
			// 상자만 겹치고 닿지 않는 것이 대부분이다. 이웃까지 살피기 전에 면에서 떠 있는 것을 거른다
			const TriangleMesh::Triangle& face = mesh.triangles[_index];
			const Vector3& corner = mesh.vertices[face.vertices[0]];
			const Vector3 lowest = pose.TransformPoint(GetSupport(_shape, Quaternion::RotateVector(toShape, face.normal * -1.0f)));
			if (Vector3::Dot(face.normal, middle - corner) <= -_sunkDepth
				|| Vector3::Dot(face.normal, lowest - corner) > ContactMargin + ClipTolerance)
			{
				return;
			}
			const MeshTriangle triangle(mesh, _index);
			bool isBeside = false;
			const Manifold manifold = isRound ? CollideTriangleRound(triangle, _shape, pose, isBeside)
				: CollideTrianglePolytope(triangle, *polytope, pose, isBeside);
			if (manifold.pointCount == 0)
			{
				return;
			}
			if (isBeside)
			{
				besides.Add(manifold);
			}
			else
			{
				grouper.Add(manifold);
			}
		});

		// 이음매를 정확히 누르면 양쪽이 서로 맡길 수 있다. 가장 얕은 것을 쓴다
		if (grouper.GetGroupCount() == 0 && !besides.IsEmpty())
		{
			const Manifold* shallowest = &besides[0];
			for (const Manifold& manifold : besides)
			{
				shallowest = GetDeepest(manifold) > GetDeepest(*shallowest) ? &manifold : shallowest;
			}
			grouper.Add(*shallowest);
		}
		for (const Manifold& manifold : besides)
		{
			grouper.AddIfSamePlane(manifold);
		}
		for (UInt32 i = 0; i < grouper.GetGroupCount(); ++i)
		{
			_outManifolds.Add(TransformManifold(grouper.MakeManifold(i), _meshPose));
		}
	}
}
