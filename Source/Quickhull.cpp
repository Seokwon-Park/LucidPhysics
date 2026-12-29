#include "Lucid/ConvexHull.h"

#include <cmath>
#include <limits>

// 점들을 감싸는 다면체 찾기. Quickhull (Barber 외, 1996)
//
// 사면체에서 시작해, 가장 멀리 튀어나온 점까지 부풀리기를 되풀이한다
// 점에서 보이는 삼각형을 모두 떼어 내고, 그 구멍의 테두리와 점을 잇는 삼각형으로 메운다
//
// 끝으로 한 평면에 놓인 삼각형들을 합친다. 메시에는 상자의 옆면처럼 평평한 곳이 많아 이것이 없으면 면이 잘게 쪼개진다
namespace Lucid
{
	namespace
	{
		using Daydream::Float64;
		using Daydream::Vector3D;
		using Loop = DreamTL::Array<UInt32>;        // 면의 꼭짓점 번호. 바깥에서 볼 때 시계 반대 방향

		constexpr UInt32 None = std::numeric_limits<UInt32>::max();

		// 허용 오차의 이 비율보다 뒤에 있지 않으면 점과 삼각형이 한 평면에 있다고 본다
		// 그런 삼각형을 남겨 두면 변의 연장선에 있는 점을 이을 때 넓이가 0인 삼각형이 생긴다
		// 크게 잡으면 멀쩡한 삼각형을 떼고 기울어진 삼각형으로 바꾸게 되므로, Float64의 반올림 오차보다만 크게 둔다
		constexpr Float64 PlaneRatio = 1e-7;

		struct Plane
		{
			Vector3D normal;
			Float64 offset = 0.0;

			[[nodiscard]] Float64 GetDistance(const Vector3D& _point) const { return Vector3D::Dot(normal, _point) - offset; }
		};

		struct Edge
		{
			UInt32 start = 0;
			UInt32 end = 0;
		};

		struct Triangle
		{
			UInt32 vertices[3] = {};
			Plane plane;
			DreamTL::Array<UInt32> outside;         // 이 삼각형 밖으로 나온 점. 여러 삼각형 밖이면 가장 먼 쪽에 넣는다
		};

		Plane ComputePlane(const DreamTL::Array<Vector3D>& _points, const UInt32* _vertices, UInt32 _count)
		{
			const Vector3D& first = _points[_vertices[0]];
			Vector3D area;
			Vector3D center;
			for (UInt32 i = 0; i < _count; ++i)
			{
				center += (_points[_vertices[i]] - first) / static_cast<Float64>(_count);
			}
			for (UInt32 i = 1; i + 1 < _count; ++i)
			{
				area += Vector3D::Cross(_points[_vertices[i]] - first, _points[_vertices[i + 1]] - first);
			}
			Plane plane;
			plane.normal = area.Normalized();
			plane.offset = Vector3D::Dot(plane.normal, first + center);
			return plane;
		}

		class Quickhull
		{
		public:
			Quickhull(const DreamTL::Array<Vector3D>& _points, Float64 _tolerance, UInt32 _maxVertices)
				: points(_points), tolerance(_tolerance), maxVertices(_maxVertices), isIgnored(_points.Size(), false)
			{
			}

			// 납작하면 false
			[[nodiscard]] bool Run()
			{
				if (!MakeTetrahedron())
				{
					return false;
				}

				// 반올림 때문에 같은 점을 넣었다 뺐다 할 수도 있으니 끝을 정해 둔다
				const UInt32 maxSteps = maxVertices * 8;
				for (UInt32 step = 0; step < maxSteps && triangles.Size() / 2 + 2 < maxVertices; ++step)
				{
					UInt32 triangle = 0;
					UInt32 farthest = FindFarthest(triangle);
					if (farthest == None)
					{
						// 삼각형을 떼어 낼 때 새 삼각형하고만 견주었다. 빠뜨린 점이 없는지 마지막으로 모두 본다
						for (UInt32 i = 0; i < points.Size(); ++i)
						{
							AddOutside(i, 0);
						}
						farthest = FindFarthest(triangle);
					}
					if (farthest == None)
					{
						break;
					}
					AddVertex(farthest, triangle);
				}
				return true;
			}

			[[nodiscard]] const DreamTL::Array<Triangle>& GetTriangles() const { return triangles; }

		private:
			bool MakeTetrahedron()
			{
				// 축마다 양 끝에 있는 점들 중 가장 먼 둘
				UInt32 extremes[6] = {};
				for (UInt32 i = 0; i < points.Size(); ++i)
				{
					for (int axis = 0; axis < 3; ++axis)
					{
						if (points[i][axis] < points[extremes[axis * 2]][axis]) { extremes[axis * 2] = i; }
						if (points[i][axis] > points[extremes[axis * 2 + 1]][axis]) { extremes[axis * 2 + 1] = i; }
					}
				}
				UInt32 a = 0;
				UInt32 b = 0;
				for (const UInt32 i : extremes)
				{
					for (const UInt32 j : extremes)
					{
						if ((points[i] - points[j]).Length() > (points[a] - points[b]).Length())
						{
							a = i;
							b = j;
						}
					}
				}
				if (!((points[a] - points[b]).Length() > tolerance))
				{
					return false;
				}

				// 그 둘을 잇는 직선에서 가장 먼 점, 셋을 지나는 평면에서 가장 먼 점
				const Vector3D direction = (points[b] - points[a]).Normalized();
				const UInt32 c = FindLargest([&](const Vector3D& _point) { return Vector3D::Cross(_point - points[a], direction).Length(); });
				if (c == None)
				{
					return false;
				}
				const UInt32 base[3] = { a, b, c };
				const Plane plane = ComputePlane(points, base, 3);
				const UInt32 d = FindLargest([&](const Vector3D& _point) { return std::abs(plane.GetDistance(_point)); });
				if (d == None)
				{
					return false;
				}

				const bool isAbove = plane.GetDistance(points[d]) > 0.0;
				const UInt32 p = isAbove ? b : a;
				const UInt32 q = isAbove ? a : b;
				AddTriangle(p, q, c);
				AddTriangle(q, p, d);
				AddTriangle(p, c, d);
				AddTriangle(c, q, d);
				for (UInt32 i = 0; i < points.Size(); ++i)
				{
					AddOutside(i, 0);
				}
				return true;
			}

			// _measure가 가장 큰 점. 허용 오차보다 크지 않으면 None
			template<typename Measure>
			[[nodiscard]] UInt32 FindLargest(const Measure& _measure) const
			{
				UInt32 best = None;
				Float64 largest = tolerance;
				for (UInt32 i = 0; i < points.Size(); ++i)
				{
					const Float64 value = _measure(points[i]);
					if (value > largest)
					{
						best = i;
						largest = value;
					}
				}
				return best;
			}

			void AddTriangle(UInt32 _a, UInt32 _b, UInt32 _c)
			{
				Triangle triangle;
				triangle.vertices[0] = _a;
				triangle.vertices[1] = _b;
				triangle.vertices[2] = _c;
				triangle.plane = ComputePlane(points, triangle.vertices, 3);
				triangles.Add(std::move(triangle));
			}

			// _first번째부터의 삼각형 중 점이 가장 멀리 나와 있는 것에 넣는다. 모두의 안쪽이면 넣지 않는다
			void AddOutside(UInt32 _point, UInt32 _first)
			{
				if (isIgnored[_point])
				{
					return;
				}
				UInt32 best = None;
				Float64 largest = tolerance;
				for (UInt32 i = _first; i < triangles.Size(); ++i)
				{
					const Float64 distance = triangles[i].plane.GetDistance(points[_point]);
					if (distance > largest)
					{
						best = i;
						largest = distance;
					}
				}
				// 이미 꼭짓점인 점이 다른 삼각형보다 조금 앞에 있을 수 있다. 두 번 넣으면 모양이 꼬인다
				if (best != None && !IsVertex(_point))
				{
					triangles[best].outside.Add(_point);
				}
			}

			[[nodiscard]] bool IsVertex(UInt32 _point) const
			{
				for (const Triangle& triangle : triangles)
				{
					if (triangle.vertices[0] == _point || triangle.vertices[1] == _point || triangle.vertices[2] == _point)
					{
						return true;
					}
				}
				return false;
			}

			// 남은 점이 없으면 None. _outTriangle은 그 점이 들어 있는 삼각형
			[[nodiscard]] UInt32 FindFarthest(UInt32& _outTriangle) const
			{
				UInt32 best = None;
				Float64 largest = 0.0;
				for (UInt32 i = 0; i < triangles.Size(); ++i)
				{
					for (const UInt32 point : triangles[i].outside)
					{
						const Float64 distance = triangles[i].plane.GetDistance(points[point]);
						if (distance > largest)
						{
							best = point;
							largest = distance;
							_outTriangle = i;
						}
					}
				}
				return best;
			}

			// 변을 가진 삼각형의 번호
			[[nodiscard]] UInt32 FindTriangle(UInt32 _start, UInt32 _end) const
			{
				for (UInt32 i = 0; i < triangles.Size(); ++i)
				{
					const UInt32* v = triangles[i].vertices;
					if ((v[0] == _start && v[1] == _end) || (v[1] == _start && v[2] == _end) || (v[2] == _start && v[0] == _end))
					{
						return i;
					}
				}
				return None;
			}

			// _first에서 이웃을 따라 번져 가며 점에서 보이는 삼각형을 모두 찾는다
			// 구멍의 테두리가 고리 하나가 아니면 false
			bool FindHole(UInt32 _point, UInt32 _first, DreamTL::Array<UInt32>& _outHole, DreamTL::Array<Edge>& _outRim) const
			{
				_outHole.Clear();
				_outRim.Clear();
				_outHole.Add(_first);
				for (UInt32 i = 0; i < _outHole.Size(); ++i)
				{
					for (int k = 0; k < 3; ++k)
					{
						const Triangle& triangle = triangles[_outHole[i]];
						const UInt32 neighbor = FindTriangle(triangle.vertices[(k + 1) % 3], triangle.vertices[k]);
						if (triangles[neighbor].plane.GetDistance(points[_point]) > -tolerance * PlaneRatio)
						{
							if (!_outHole.Contains(neighbor))
							{
								_outHole.Add(neighbor);
							}
						}
						else
						{
							_outRim.Add({ triangle.vertices[k], triangle.vertices[(k + 1) % 3] });
						}
					}
				}

				// 끝점에서 시작하는 변을 따라가면 모든 변을 한 번씩 지나 처음으로 돌아와야 한다
				if (_outRim.IsEmpty())
				{
					return false;
				}
				UInt32 count = 0;
				UInt32 vertex = _outRim[0].start;
				do
				{
					const Edge* next = nullptr;
					for (const Edge& edge : _outRim)
					{
						if (edge.start == vertex)
						{
							if (next != nullptr)
							{
								return false;
							}
							next = &edge;
						}
					}
					if (next == nullptr)
					{
						return false;
					}
					vertex = next->end;
					++count;
				} while (vertex != _outRim[0].start && count <= _outRim.Size());
				return count == _outRim.Size();
			}

			void AddVertex(UInt32 _point, UInt32 _triangle)
			{
				DreamTL::Array<UInt32> hole;
				DreamTL::Array<Edge> rim;
				if (!FindHole(_point, _triangle, hole, rim))
				{
					isIgnored[_point] = true;
					triangles[_triangle].outside.RemoveAtSwap(triangles[_triangle].outside.Find(_point));
					return;
				}

				DreamTL::Array<Triangle> kept;
				DreamTL::Array<Triangle> removed;
				for (UInt32 i = 0; i < triangles.Size(); ++i)
				{
					(hole.Contains(i) ? removed : kept).Add(std::move(triangles[i]));
				}
				triangles = std::move(kept);

				const UInt32 first = static_cast<UInt32>(triangles.Size());
				for (const Edge& edge : rim)
				{
					AddTriangle(edge.start, edge.end, _point);
				}

				for (const Triangle& triangle : removed)
				{
					for (const UInt32 point : triangle.outside)
					{
						AddOutside(point, first);
					}
				}
			}

		private:
			const DreamTL::Array<Vector3D>& points;
			Float64 tolerance = 0.0;
			UInt32 maxVertices = 0;
			DreamTL::Array<Triangle> triangles;
			DreamTL::Array<bool> isIgnored;         // 넣으면 모양이 망가지는 점
		};

		// 한 평면에 놓인 이웃 면들을 합친다. 삼각형인 채로 두면 바닥에 닿은 면을 찾을 때마다 그중 하나만 골라 접촉점이 모자란다
		class FaceMerger
		{
		public:
			FaceMerger(const DreamTL::Array<Vector3D>& _points, Float64 _tolerance, const DreamTL::Array<Triangle>& _triangles)
				: points(_points), tolerance(_tolerance)
			{
				for (const Triangle& triangle : _triangles)
				{
					faces.Add({ { triangle.vertices[0], triangle.vertices[1], triangle.vertices[2] }, triangle.plane });
				}
			}

			// 닫힌 모양이 남지 않으면 false
			[[nodiscard]] bool Run()
			{
				// 면이 커지면 이미 지나친 면과도 이웃이 되고, 평면도 조금 바뀐다. 더 바뀌지 않을 때까지 한다
				for (bool hasChanged = true; hasChanged;)
				{
					hasChanged = false;
					for (UInt32 i = 0; i < faces.Size(); ++i)
					{
						for (UInt32 k = i + 1; k < faces.Size();)
						{
							const Change change = Join(faces[i], faces[k]);
							if (change == Change::Broken)
							{
								return false;
							}
							hasChanged |= change != Change::None;
							if (change == Change::Merged)
							{
								faces.RemoveAtSwap(k);
							}
							else
							{
								++k;
							}
						}
					}
				}
				return faces.Size() >= 4;
			}

			// 이웃한 두 꼭짓점을 잇는 직선에서 거의 나오지 않은 꼭짓점. 빼도 모양이 달라지지 않는다. 없으면 None
			[[nodiscard]] UInt32 FindNeedless() const
			{
				for (const Face& face : faces)
				{
					const auto count = face.loop.Size();
					for (UInt32 i = 0; i < count; ++i)
					{
						const Vector3D& before = points[face.loop[i]];
						const Vector3D& vertex = points[face.loop[(i + 1) % count]];
						const Vector3D& after = points[face.loop[(i + 2) % count]];
						const Float64 area = Vector3D::Dot(Vector3D::Cross(vertex - before, after - vertex), face.plane.normal);
						if (area <= (after - before).Length() * tolerance * 0.1)
						{
							return face.loop[(i + 1) % count];
						}
					}
				}
				return None;
			}

			[[nodiscard]] UInt32 GetFaceCount() const { return static_cast<UInt32>(faces.Size()); }
			[[nodiscard]] const Loop& GetLoop(UInt32 _face) const { return faces[_face].loop; }

		private:
			struct Face
			{
				Loop loop;
				Plane plane;
			};

			enum class Change
			{
				None,
				Merged,         // _a가 _b까지 덮는다. _b는 버린다
				Straightened,   // 둘 사이에만 있던 꼭짓점을 지웠다
				Broken,
			};

			Change Join(Face& _a, Face& _b) const
			{
				// 함께 쓰는 변들은 한 줄로 이어져 있어야 한다. 그 줄이 끝난 다음 변부터 세면 나머지 변도 한 줄이 된다
				UInt32 startA = 0;
				UInt32 startB = 0;
				const UInt32 shared = CountShared(_a.loop, _b.loop, startA);
				if (shared == 0)
				{
					return Change::None;
				}
				if (shared == None || CountShared(_b.loop, _a.loop, startB) != shared)
				{
					return Change::Broken;
				}
				const UInt32 restA = static_cast<UInt32>(_a.loop.Size()) - shared;
				const UInt32 restB = static_cast<UInt32>(_b.loop.Size()) - shared;

				// 뚜렷하게 꺾여 있지 않으면 합친다. 변을 둘 넘게 함께 쓰면 그 사이의 꼭짓점은 두 면의 교선 위에 있으므로 필요 없다
				// 그 꼭짓점을 지웠을 때 다각형이 남지 않을 만큼 가는 면도 합친다
				const Float64 bend = std::fmax(_a.plane.GetDistance(GetCenter(_b.loop)), _b.plane.GetDistance(GetCenter(_a.loop)));
				const bool mustMerge = restA < 2 || restB < 2;
				if (mustMerge || bend > -tolerance)
				{
					Loop merged = Take(_a.loop, startA, restA);
					for (const UInt32 vertex : Take(_b.loop, startB, restB))
					{
						merged.Add(vertex);
					}
					if (merged.Size() < 3)
					{
						return Change::Broken;
					}

					// 완만하게 휜 곳은 이웃끼리만 보면 다 평평하다. 끝없이 합치지 않도록 합친 면이 얼마나 휘었는지도 본다
					const Plane plane = ComputePlane(points, merged.Data(), static_cast<UInt32>(merged.Size()));
					if (mustMerge || IsOnPlane(merged, plane))
					{
						_a.loop = std::move(merged);
						_a.plane = plane;
						return Change::Merged;
					}
				}
				if (shared > 1)
				{
					// 나머지 변들의 시작점에, 마지막 변이 끝나는 점까지 더하면 사이의 꼭짓점만 빠진다
					SetLoop(_a, Take(_a.loop, startA, restA + 1));
					SetLoop(_b, Take(_b.loop, startB, restB + 1));
					return Change::Straightened;
				}
				return Change::None;
			}

			[[nodiscard]] bool IsOnPlane(const Loop& _loop, const Plane& _plane) const
			{
				for (const UInt32 vertex : _loop)
				{
					if (std::abs(_plane.GetDistance(points[vertex])) > tolerance * 3.0)
					{
						return false;
					}
				}
				return true;
			}

			// _loop의 변 중 _other도 쓰는 것의 수. _outStart는 그다음 변의 번호. 한 줄로 이어져 있지 않으면 None
			[[nodiscard]] static UInt32 CountShared(const Loop& _loop, const Loop& _other, UInt32& _outStart)
			{
				const UInt32 count = static_cast<UInt32>(_loop.Size());
				const auto isShared = [&](UInt32 _edge)
				{
					const auto found = _other.Find(_loop[(_edge + 1) % count]);
					return found != Loop::InvalidIndex && _other[(found + 1) % _other.Size()] == _loop[_edge % count];
				};
				UInt32 shared = 0;
				UInt32 ends = 0;
				for (UInt32 i = 0; i < count; ++i)
				{
					if (isShared(i))
					{
						++shared;
						if (!isShared(i + 1))
						{
							_outStart = (i + 1) % count;
							++ends;
						}
					}
				}
				return shared == 0 ? 0 : ends == 1 ? shared : None;
			}

			[[nodiscard]] static Loop Take(const Loop& _loop, UInt32 _start, UInt32 _count)
			{
				Loop result;
				for (UInt32 i = 0; i < _count; ++i)
				{
					result.Add(_loop[(_start + i) % _loop.Size()]);
				}
				return result;
			}

			void SetLoop(Face& _face, Loop&& _loop) const
			{
				_face.loop = std::move(_loop);
				_face.plane = ComputePlane(points, _face.loop.Data(), static_cast<UInt32>(_face.loop.Size()));
			}

			[[nodiscard]] Vector3D GetCenter(const Loop& _loop) const
			{
				Vector3D center;
				for (const UInt32 vertex : _loop)
				{
					center += points[vertex] / static_cast<Float64>(_loop.Size());
				}
				return center;
			}

		private:
			const DreamTL::Array<Vector3D>& points;
			Float64 tolerance = 0.0;
			DreamTL::Array<Face> faces;
		};
	}

	DreamTL::SharedPtr<const ConvexHull> BuildConvexHullFromPoints(const DreamTL::Array<Vector3>& _points, UInt32 _maxVertices)
	{
		LUCID_ASSERT(_maxVertices >= 4);
		if (_points.Size() < 4)
		{
			return nullptr;
		}

		Vector3 min = _points[0];
		Vector3 max = _points[0];
		for (const Vector3& point : _points)
		{
			if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
			{
				return nullptr;
			}
			min = Vector3::Min(min, point);
			max = Vector3::Max(max, point);
		}

		// 원점에서 멀리 있어도 정확하도록 가운데로 옮기고 Float64로 계산한다
		const auto toDouble = [](const Vector3& _v) { return Vector3D(_v.x, _v.y, _v.z); };
		const Vector3D center = (toDouble(min) + toDouble(max)) * 0.5;
		DreamTL::Array<Vector3D> points;
		DreamTL::Array<Vector3> sources = _points;      // points를 옮기기 전의 값
		points.Reserve(_points.Size());
		for (const Vector3& point : _points)
		{
			points.Add(toDouble(point) - center);
		}

		// 이보다 덜 나온 점은 버린다. 입력이 Float32라 원점에서 멀면 점 자체가 그만큼 틀어져 있다
		const Float64 size = (toDouble(max) - toDouble(min)).Length();
		const Float64 farthest = std::fmax(toDouble(min).Length(), toDouble(max).Length());
		Float64 tolerance = size * 1e-5 + farthest * std::numeric_limits<Float32>::epsilon();
		UInt32 maxVertices = _maxVertices < ConvexHull::MaxVertices ? _maxVertices : ConvexHull::MaxVertices;

		// 처음에는 넉넉히 만들어, 면을 합쳐도 남는 진짜 꼭짓점만 골라낸다
		// 바로 줄이면 원기둥의 옆면 가운데처럼 합칠 때 사라질 점이 자리를 차지해 정작 필요한 점을 못 쓴다
		UInt32 limit = ConvexHull::MaxVertices * 2;

		// 만든 것이 검사에 걸리면 까닭이 된 점을 빼거나, 허용 오차를 늘려 더 단순한 모양으로 다시 만든다
		constexpr int MaxTries = 32;
		const Float64 maxTolerance = size * 2e-4;       // 이보다 뭉개느니 만들지 않는다
		for (int i = 0; i < MaxTries && tolerance <= maxTolerance; ++i)
		{
			Quickhull quickhull(points, tolerance, limit);
			if (!quickhull.Run())
			{
				return nullptr;
			}
			FaceMerger merger(points, tolerance, quickhull.GetTriangles());
			if (!merger.Run())
			{
				tolerance *= 2.0;
				continue;
			}

			const UInt32 needless = merger.FindNeedless();
			DreamTL::Array<UInt32> used;            // 남은 꼭짓점이 points에서 몇 번째인지
			DreamTL::Array<DreamTL::Array<UInt16>> faces;
			bool isTooRound = false;
			for (UInt32 face = 0; face < merger.GetFaceCount(); ++face)
			{
				DreamTL::Array<UInt16> indices;
				for (const UInt32 vertex : merger.GetLoop(face))
				{
					auto index = used.Find(vertex);
					if (index == DreamTL::Array<UInt32>::InvalidIndex)
					{
						index = used.Size();
						used.Add(vertex);
					}
					indices.Add(static_cast<UInt16>(index));
				}
				isTooRound |= indices.Size() > ConvexHull::MaxFaceVertices;
				faces.Add(std::move(indices));
			}

			// 다시 만들 때는 남은 꼭짓점만 본다
			const bool hasTooMany = used.Size() > maxVertices;
			DreamTL::Array<Vector3D> corners;
			DreamTL::Array<Vector3> vertices;
			for (const UInt32 vertex : used)
			{
				if (vertex != needless)
				{
					corners.Add(points[vertex]);
					vertices.Add(sources[vertex]);
				}
			}
			if (needless == None && !hasTooMany && !isTooRound)
			{
				if (auto hull = BuildConvexHull(vertices, faces))
				{
					return hull;
				}
				tolerance *= 2.0;
			}
			else if (hasTooMany)
			{
				limit = maxVertices;
			}
			else if (isTooRound)
			{
				maxVertices = maxVertices * 3 / 4;      // 원기둥의 밑면처럼 변이 너무 많다
				limit = maxVertices;
			}
			points = std::move(corners);
			sources = std::move(vertices);
		}
		return nullptr;
	}
}
