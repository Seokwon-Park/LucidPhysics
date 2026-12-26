#include "RandomShapes.h"
#include "TestFramework.h"
#include "TestHelpers.h"

using namespace Lucid;
using namespace Lucid::Test;

TEST(ConvexHull, EdgesLinkNeighbors)
{
	const auto hull = BuildConvexHull(BoxVertices(Vector3(1.0f, 2.0f, 3.0f)), BoxFaces());
	REQUIRE(hull != nullptr);
	CHECK(hull->vertices.Size() == 8);
	CHECK(hull->edges.Size() == 24);
	CHECK(hull->faces.Size() == 6);

	for (const auto& edge : hull->edges)
	{
		const auto& twin = hull->edges[edge.twin];
		CHECK(&hull->edges[twin.twin] == &edge);
		CHECK(twin.face != edge.face);
		CHECK(twin.origin == hull->edges[edge.next].origin);
		CHECK(hull->edges[edge.next].face == edge.face);
	}
	CHECK(IsNear(hull->faces[0].normal, Vector3(1.0f, 0.0f, 0.0f)));
	CHECK(IsNear(hull->faces[0].offset, 1.0f));
	CHECK(IsNear(hull->faces[5].normal, Vector3(0.0f, 0.0f, -1.0f)));
	CHECK(IsNear(hull->faces[5].offset, 3.0f));
}

TEST(ConvexHull, SizeDoesNotMatter)
{
	CHECK(MakeTetrahedron() != nullptr);
	CHECK(BuildConvexHull(BoxVertices(Vector3(0.001f, 0.002f, 0.001f)), BoxFaces()) != nullptr);
	CHECK(BuildConvexHull(BoxVertices(Vector3(500.0f, 1.0f, 500.0f)), BoxFaces()) != nullptr);
}

TEST(ConvexHull, RejectsBadInput)
{
	const auto vertices = BoxVertices(Vector3(1.0f, 1.0f, 1.0f));
	CHECK(BuildConvexHull({}, {}) == nullptr);

	auto missingFace = BoxFaces();
	missingFace.Pop();
	CHECK(BuildConvexHull(vertices, missingFace) == nullptr);

	auto badIndex = BoxFaces();
	badIndex[2][1] = 8;
	CHECK(BuildConvexHull(vertices, badIndex) == nullptr);

	DreamTL::Array<DreamTL::Array<UInt16>> insideOut;
	for (const auto& face : BoxFaces())
		insideOut.Add({ face[3], face[2], face[1], face[0] });
	CHECK(BuildConvexHull(vertices, insideOut) == nullptr);

	auto oneFlipped = BoxFaces();
	oneFlipped[0] = { 5, 7, 3, 1 };
	CHECK(BuildConvexHull(vertices, oneFlipped) == nullptr);

	auto unusedVertex = vertices;
	unusedVertex.Add(Vector3());
	CHECK(BuildConvexHull(unusedVertex, BoxFaces()) == nullptr);

	auto bentFaces = vertices;
	bentFaces[7] = Vector3(1.5f, 1.5f, 1.5f);
	CHECK(BuildConvexHull(bentFaces, BoxFaces()) == nullptr);
}

// 삼각형 면은 늘 평평하므로 볼록한지만 걸러 낸다. 정팔면체의 꼭짓점 하나를 안으로 밀어 넣는다
TEST(ConvexHull, RejectsDent)
{
	DreamTL::Array<Vector3> vertices = {
		Vector3(1.0f, 0.0f, 0.0f), Vector3(-1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f),
		Vector3(0.0f, -1.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f), Vector3(0.0f, 0.0f, -1.0f) };
	const DreamTL::Array<DreamTL::Array<UInt16>> faces = {
		{ 0, 2, 4 }, { 2, 1, 4 }, { 1, 3, 4 }, { 3, 0, 4 }, { 2, 0, 5 }, { 1, 2, 5 }, { 3, 1, 5 }, { 0, 3, 5 } };
	CHECK(BuildConvexHull(vertices, faces) != nullptr);

	vertices[4] = Vector3(0.0f, 0.0f, -0.5f);
	CHECK(BuildConvexHull(vertices, faces) == nullptr);
}

TEST(ConvexHull, RejectsFlat)
{
	const DreamTL::Array<Vector3> square = {
		Vector3(0.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f), Vector3(1.0f, 1.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f) };
	CHECK(BuildConvexHull(square, { { 0, 1, 2 }, { 0, 2, 3 }, { 0, 3, 1 }, { 1, 3, 2 } }) == nullptr);
}

TEST(ConvexHull, RejectsTooManyFaceVertices)
{
	CHECK(MakePrism(ConvexHull::MaxFaceVertices, 1.0f, 1.0f) != nullptr);
	CHECK(MakePrism(ConvexHull::MaxFaceVertices + 1, 1.0f, 1.0f) == nullptr);
}
