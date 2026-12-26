#include "ClipFace.h"

#include <cmath>

namespace Lucid
{
	namespace
	{
		// 비슷하면 먼저 찾은 것을 쓴다. 작은 오차로 매번 다른 점이 뽑히지 않게 한다
		constexpr Float32 AreaAdvantage = 1.02f;

		// _a와 _c를 잇는 선에서 가장 먼 점. _first부터 _count개를 돌아가며 본다
		int FindFarthest(const ContactPoint* _points, int _total, int _a, int _c, int _first, int _count, Float32& _outArea)
		{
			const Vector3 diagonal = _points[_c].position - _points[_a].position;
			int best = _first % _total;
			_outArea = 0.0f;
			for (int i = 0; i < _count; ++i)
			{
				const int index = (_first + i) % _total;
				const Float32 area = Vector3::Cross(diagonal, _points[index].position - _points[_a].position).Length();
				if (area > _outArea * AreaAdvantage)
				{
					best = index;
					_outArea = area;
				}
			}
			return best;
		}

		// 넓이가 가장 큰 네 점을 고른다. 대각선을 하나씩 정하고 양쪽에서 가장 먼 점을 찾는다
		// _required가 0 이상이면 그 점은 꼭 넣는다. 네 점 중 어느 것이든 대각선 하나의 끝이다
		void ChooseWidest(const ContactPoint* _points, int _count, int _required, int (&_outChosen)[4])
		{
			const int firstA = _required >= 0 ? _required : 0;
			const int lastA = _required >= 0 ? _required : _count - 1;
			Float32 largest = 0.0f;
			for (int a = firstA; a <= lastA; ++a)
			{
				for (int step = 2; step <= _count - 2; ++step)
				{
					if (_required < 0 && a + step >= _count)
					{
						break;      // 반대쪽 끝에서 이미 본 대각선
					}
					const int c = (a + step) % _count;
					Float32 areaB = 0.0f;
					Float32 areaD = 0.0f;
					const int b = FindFarthest(_points, _count, a, c, a + 1, step - 1, areaB);
					const int d = FindFarthest(_points, _count, a, c, a + step + 1, _count - step - 1, areaD);
					if (areaB + areaD > largest * AreaAdvantage)
					{
						largest = areaB + areaD;
						_outChosen[0] = a;
						_outChosen[1] = b;
						_outChosen[2] = c;
						_outChosen[3] = d;
					}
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
	}

	int Clip(const ClipPoint* _points, int _count, const Vector3& _normal, Float32 _offset, UInt32 _plane, ClipPoint* _out)
	{
		int outCount = 0;
		for (int i = 0; i < _count; ++i)
		{
			const ClipPoint& current = _points[i];
			const ClipPoint& next = _points[(i + 1) % _count];
			const Float32 currentDistance = Vector3::Dot(current.position, _normal) - _offset;
			const Float32 nextDistance = Vector3::Dot(next.position, _normal) - _offset;
			const bool isCurrentInside = currentDistance <= 0.0f;
			const bool isNextInside = nextDistance <= 0.0f;

			// 볼록하면 경계를 두 번만 넘는다. 오차로 더 넘더라도 자리를 벗어나 쓰지는 않는다
			if (isCurrentInside && outCount <= _count)
			{
				_out[outCount++] = current;
			}
			if (isCurrentInside != isNextInside && outCount <= _count)
			{
				const UInt32 cutEdge = static_cast<UInt32>(ConvexHull::MaxFaceVertices) + _plane;
				const Float32 t = currentDistance / (currentDistance - nextDistance);
				ClipPoint& cut = _out[outCount++];
				cut.position = current.position + (next.position - current.position) * t;
				cut.id = current.edge << 6 | (_plane + 1);
				cut.edge = isCurrentInside ? cutEdge : current.edge;
			}
		}
		return outCount;
	}

	// 넓게 퍼진 네 점이어야 물체가 기울지 않는다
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
}
