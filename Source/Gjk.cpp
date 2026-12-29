#include "Gjk.h"

#include <cmath>
#include <limits>

#include "TriangleMesh.h"

// A의 점에서 B의 점을 뺀 벡터를 모두 모으면 볼록한 모양이 되고, 원점에서 그 모양까지의 거리가 A와 B의 거리다
// 이 모양을 만들지 않고, 한 방향으로 가장 먼 점만 물어보면서 원점에 가까워진다
//
// 점을 네 개까지만 들고 있는다(심플렉스). 원점에 가장 가까운 자리를 찾고, 거기에 쓰이지 않은 점은 버린다
namespace Lucid
{
	namespace
	{
		// 보통 몇 번이면 끝난다. 오차 때문에 끝나지 않는 경우를 막는다
		constexpr int MaxIterations = 32;

		// 넓은 바닥과 작은 물체를 빼면 아주 가늘고 긴 삼각형이 나온다
		// 큰 수끼리 빼서 작은 넓이를 구하므로, float로는 방향이 10도씩 틀리기도 한다
		using PreciseVector = Daydream::Vector<3, double>;

		struct Vertex
		{
			PreciseVector difference;       // a - b
			Vector3 a;
			Vector3 b;
			double weight = 1.0;           // 가장 가까운 자리는 꼭짓점들을 이 비율로 섞은 것이다
		};

		struct Simplex
		{
			Vertex vertices[4];
			int count = 0;

			[[nodiscard]] PreciseVector GetClosest() const
			{
				PreciseVector result;
				for (int i = 0; i < count; ++i)
				{
					result += vertices[i].difference * vertices[i].weight;
				}
				return result;
			}
		};

		Simplex MakePoint(const Vertex& _a)
		{
			Simplex result;
			result.vertices[0] = _a;
			result.vertices[0].weight = 1.0;
			result.count = 1;
			return result;
		}

		// _t는 a에서 b로 간 비율
		Simplex MakeSegment(const Vertex& _a, const Vertex& _b, double _t)
		{
			Simplex result;
			result.vertices[0] = _a;
			result.vertices[1] = _b;
			result.vertices[0].weight = 1.0 - _t;
			result.vertices[1].weight = _t;
			result.count = 2;
			return result;
		}

		Simplex SolveSegment(const Vertex& _a, const Vertex& _b)
		{
			const PreciseVector ab = _b.difference - _a.difference;
			const double along = -PreciseVector::Dot(_a.difference, ab);
			const double squaredLength = PreciseVector::Dot(ab, ab);
			if (along <= 0.0)
			{
				return MakePoint(_a);
			}
			if (along >= squaredLength)
			{
				return MakePoint(_b);
			}
			return MakeSegment(_a, _b, along / squaredLength);
		}

		// 원점이 꼭짓점, 변, 면 중 어디에 가장 가까운지 나눈다 (Ericson, Real-Time Collision Detection 5.1.5)
		Simplex SolveTriangle(const Vertex& _a, const Vertex& _b, const Vertex& _c)
		{
			const PreciseVector ab = _b.difference - _a.difference;
			const PreciseVector ac = _c.difference - _a.difference;

			const double d1 = -PreciseVector::Dot(ab, _a.difference);
			const double d2 = -PreciseVector::Dot(ac, _a.difference);
			if (d1 <= 0.0 && d2 <= 0.0)
			{
				return MakePoint(_a);
			}
			const double d3 = -PreciseVector::Dot(ab, _b.difference);
			const double d4 = -PreciseVector::Dot(ac, _b.difference);
			if (d3 >= 0.0 && d4 <= d3)
			{
				return MakePoint(_b);
			}
			const double d5 = -PreciseVector::Dot(ab, _c.difference);
			const double d6 = -PreciseVector::Dot(ac, _c.difference);
			if (d6 >= 0.0 && d5 <= d6)
			{
				return MakePoint(_c);
			}

			const double weightC = d1 * d4 - d3 * d2;
			if (weightC <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
			{
				return SolveSegment(_a, _b);
			}
			const double weightB = d5 * d2 - d1 * d6;
			if (weightB <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
			{
				return SolveSegment(_a, _c);
			}
			const double weightA = d3 * d6 - d5 * d4;
			if (weightA <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0)
			{
				return SolveSegment(_b, _c);
			}

			const double sum = weightA + weightB + weightC;
			Simplex result;
			result.vertices[0] = _a;
			result.vertices[1] = _b;
			result.vertices[2] = _c;
			result.vertices[0].weight = weightA / sum;
			result.vertices[1].weight = weightB / sum;
			result.vertices[2].weight = weightC / sum;
			result.count = 3;
			return result;
		}

		// 원점이 바깥에 있는 면들 중 가장 가까운 것. 모든 면의 안쪽이면 겹친 것이고 네 점을 그대로 돌려준다
		Simplex SolveTetrahedron(const Simplex& _simplex)
		{
			constexpr int Faces[4][4] = { { 0, 1, 2, 3 }, { 0, 1, 3, 2 }, { 0, 2, 3, 1 }, { 1, 2, 3, 0 } };     // 면 셋과 맞은편 꼭짓점

			Simplex best = _simplex;
			double bestDistance = std::numeric_limits<double>::max();
			for (const auto& face : Faces)
			{
				const Vertex& a = _simplex.vertices[face[0]];
				const Vertex& b = _simplex.vertices[face[1]];
				const Vertex& c = _simplex.vertices[face[2]];
				const PreciseVector toOpposite = _simplex.vertices[face[3]].difference - a.difference;
				const PreciseVector normal = PreciseVector::Cross(b.difference - a.difference, c.difference - a.difference);
				const double oppositeSide = PreciseVector::Dot(normal, toOpposite);
				const double originSide = -PreciseVector::Dot(normal, a.difference);

				// 맞은편 꼭짓점과 같은 쪽이면 이 면의 안쪽이다. 납작해서 0이면 바깥으로 본다
				if (originSide * oppositeSide > 0.0)
				{
					continue;
				}

				const Simplex candidate = SolveTriangle(a, b, c);
				const PreciseVector closest = candidate.GetClosest();
				const double distance = PreciseVector::Dot(closest, closest);
				if (distance < bestDistance)
				{
					best = candidate;
					bestDistance = distance;
				}
			}
			return best;
		}

		Vector3 ToVector3(const PreciseVector& _v)
		{
			return Vector3(static_cast<Float32>(_v.x), static_cast<Float32>(_v.y), static_cast<Float32>(_v.z));
		}

		Simplex Solve(const Simplex& _simplex)
		{
			const auto& v = _simplex.vertices;
			switch (_simplex.count)
			{
			case 2:  return SolveSegment(v[0], v[1]);
			case 3:  return SolveTriangle(v[0], v[1], v[2]);
			case 4:  return SolveTetrahedron(_simplex);
			default: return _simplex;
			}
		}
	}

	GjkResult GjkDistance(const Shape& _a, const Shape& _b, const Pose& _bInA)
	{
		const Quaternion toB = _bInA.orientation.Conjugate();

		// a - b가 _direction 쪽으로 가장 먼 자리. b는 빼는 쪽이라 반대로 가장 먼 점을 쓴다
		const auto getSupport = [&](const Vector3& _direction)
		{
			Vertex vertex;
			vertex.a = GetCoreSupport(_a, _direction);
			vertex.b = _bInA.TransformPoint(GetCoreSupport(_b, Quaternion::RotateVector(toB, _direction * -1.0f)));
			vertex.difference = PreciseVector(vertex.a.x, vertex.a.y, vertex.a.z) - PreciseVector(vertex.b.x, vertex.b.y, vertex.b.z);
			return vertex;
		};

		Simplex simplex = MakePoint(getSupport(_bInA.position));
		PreciseVector closest = simplex.GetClosest();
		double squaredDistance = PreciseVector::Dot(closest, closest);
		double largest = squaredDistance;

		for (int i = 0; i < MaxIterations; ++i)
		{
			// 모양의 크기에 비해 계산 오차만큼 가까우면 닿은 것이다
			if (squaredDistance <= largest * 1e-12)
			{
				return GjkResult{};
			}

			// 원점 쪽으로 더 갈 수 없으면 지금 자리가 가장 가깝다
			const Vertex next = getSupport(ToVector3(closest * -1.0));
			if (squaredDistance - PreciseVector::Dot(closest, next.difference) <= squaredDistance * 1e-6)
			{
				break;
			}

			Simplex candidate = simplex;
			candidate.vertices[candidate.count++] = next;
			candidate = Solve(candidate);
			if (candidate.count == 4)
			{
				return GjkResult{};
			}

			const PreciseVector candidateClosest = candidate.GetClosest();
			const double candidateDistance = PreciseVector::Dot(candidateClosest, candidateClosest);
			if (candidateDistance >= squaredDistance)
			{
				break;      // 남은 차이는 계산 오차다
			}
			simplex = candidate;
			closest = candidateClosest;
			squaredDistance = candidateDistance;
			largest = std::fmax(largest, PreciseVector::Dot(next.difference, next.difference));
		}

		GjkResult result;
		result.distance = static_cast<Float32>(std::sqrt(squaredDistance));
		for (int i = 0; i < simplex.count; ++i)
		{
			result.pointA += simplex.vertices[i].a * static_cast<Float32>(simplex.vertices[i].weight);
			result.pointB += simplex.vertices[i].b * static_cast<Float32>(simplex.vertices[i].weight);
		}
		return result;
	}

	bool AreOverlapping(const Shape& _a, const Pose& _poseA, const Shape& _b, const Pose& _poseB)
	{
		if (_b.type == ShapeType::Mesh)
		{
			return _a.type != ShapeType::Mesh && AreOverlapping(_b, _poseB, _a, _poseA);
		}
		const Pose bInA = _poseA.InverseTransformPose(_poseB);
		if (_a.type == ShapeType::Mesh)
		{
			TriangleShape shape;
			bool isOverlapping = false;
			_a.mesh->tree.Query(ComputeAABB(_b, bInA), [&](UInt32 _index)
			{
				isOverlapping = isOverlapping
					|| GjkDistance(shape.Set(MeshTriangle(*_a.mesh, _index)), _b, bInA).distance <= _b.radius;
			});
			return isOverlapping;
		}
		return GjkDistance(_a, _b, bInA).distance <= _a.radius + _b.radius;
	}
}
