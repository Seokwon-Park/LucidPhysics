#include "BroadPhaseBenchmark.h"

#include <chrono>

#include "PairFinders.h"
#include "RandomShapes.h"

namespace Lucid::Test
{
	namespace
	{
		constexpr Float32 Reach = 0.02f;
		constexpr Float32 DeltaTime = 1.0f / 60.0f;

		struct Body
		{
			Vector3 center;
			Vector3 velocity;
		};

		// 한 변이 1m인 상자들. 처음 자리 근처를 velocity로 오간다
		struct Scene
		{
			const char* name;
			DreamTL::Array<Body> bodies;

			void GetBoxes(int _step, DreamTL::Array<AABB>& _outBoxes) const
			{
				_outBoxes.Clear();
				const int phase = _step % 120;
				const Float32 time = (phase <= 60 ? phase : 120 - phase) * DeltaTime;
				for (const Body& body : bodies)
				{
					const Vector3 center = body.center + body.velocity * time;
					_outBoxes.Add(Expand(AABB{ center, center }, 0.5f));
				}
			}
		};

		template<typename Function>
		double MeasureMicroseconds(Function&& _function)
		{
			const auto start = std::chrono::steady_clock::now();
			_function();
			return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
		}

		void Measure(const Scene& _scene)
		{
			const int stepCount = _scene.bodies.Size() > 5000 ? 40 : 240;
			BroadPhase broadPhase(Reach);
			SweepAndPrune sweeps[] = { SweepAndPrune(0), SweepAndPrune(1), SweepAndPrune(2) };
			DreamTL::Array<AABB> boxes;
			DreamTL::Array<UInt64> pairs;
			const UInt32 count = static_cast<UInt32>(_scene.bodies.Size());

			_scene.GetBoxes(0, boxes);
			for (UInt32 i = 0; i < count; ++i)
				broadPhase.Add(ShapeId{ i, 1 }, BodyId{ i, 1 }, BodyType::Dynamic, boxes[i]);
			(void)broadPhase.UpdatePairs();
			for (SweepAndPrune& sweep : sweeps)
				sweep.FindPairs(boxes, Reach, pairs);

			double tree = 0.0, all = 0.0, sweep[3] = {};
			UInt64 moveCount = 0, treePairs = 0, closePairs = 0;
			int allSteps = 0;
			for (int step = 1; step <= stepCount; ++step)
			{
				_scene.GetBoxes(step, boxes);
				const Float32 deltaTime = step % 120 < 60 ? DeltaTime : -DeltaTime;
				tree += MeasureMicroseconds([&]
				{
					for (UInt32 i = 0; i < count; ++i)
						moveCount += broadPhase.Move(ShapeId{ i, 1 }, boxes[i], _scene.bodies[i].velocity * deltaTime) ? 1 : 0;
					treePairs += broadPhase.UpdatePairs().Size();
				}) / stepCount;
				for (int axis = 0; axis < 3; ++axis)
					sweep[axis] += MeasureMicroseconds([&] { sweeps[axis].FindPairs(boxes, Reach, pairs); }) / stepCount;
				if (step % 20 == 0)
				{
					all += MeasureMicroseconds([&] { FindPairsByAll(boxes, Reach, pairs); });
					closePairs += pairs.Size();
					++allSteps;
				}
			}
			all /= allSteps;
			std::printf("%-34s all %8.0f us | sweep x %7.0f  y %7.0f  z %7.0f | tree %6.0f us (%.0fx)\n",
				_scene.name, all, sweep[0], sweep[1], sweep[2], tree, all / tree);
			std::printf("%-34s %.0f of %u moved in the tree, %.0f pairs (%.0f really close), height %u, area ratio %.1f\n", "",
				static_cast<double>(moveCount) / stepCount, count, static_cast<double>(treePairs) / stepCount,
				static_cast<double>(closePairs) / allSteps, broadPhase.GetMovingTree().GetHeight(), broadPhase.GetMovingTree().GetAreaRatio());
		}

		// 가로 _columns, 세로 _rows로 놓고 나머지는 위로 쌓는다
		Scene MakeGrid(const char* _name, int _columns, int _rows, int _count, Float32 _gap, Float32 _speed)
		{
			std::mt19937 random(1);
			Scene scene{ _name, {} };
			for (int i = 0; i < _count; ++i)
			{
				Body body;
				body.center = Vector3(i % _columns * _gap, i / (_columns * _rows) * 1.0f, i / _columns % _rows * _gap);
				body.velocity = RandomVector(random, -_speed, _speed);
				scene.bodies.Add(body);
			}
			return scene;
		}
	}

	void RunBroadPhaseBenchmark()
	{
		Measure(MakeGrid("floor, resting", 50, 40, 2000, 1.5f, 0.0f));
		Measure(MakeGrid("floor, slow (0.5 m/s)", 50, 40, 2000, 1.5f, 0.5f));
		Measure(MakeGrid("floor, fast (10 m/s)", 50, 40, 2000, 1.5f, 10.0f));
		Measure(MakeGrid("20 columns of 100, resting", 5, 4, 2000, 3.0f, 0.0f));
		Measure(MakeGrid("20 columns of 100, slow", 5, 4, 2000, 3.0f, 0.5f));
		Measure(MakeGrid("one line along z, slow", 1, 2000, 2000, 1.5f, 0.5f));
		Measure(MakeGrid("floor, 10000 boxes, slow", 100, 100, 10000, 1.5f, 0.5f));
	}
}
