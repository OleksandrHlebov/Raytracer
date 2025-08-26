//define to use my implementation of plucker ray intersection test
//which turned out to be extremely underwhelming(close to no difference if not worse in times) 
//for the amount of time spent trying to get it to work
//everything was made following the document: 
// https://www.researchgate.net/profile/Nikos-Platis/publication/241758122_Fast_Ray-Tetrahedron_Intersection_Using_Plucker_Coordinates/links/550ad0320cf290bdc1105ae8/Fast-Ray-Tetrahedron-Intersection-Using-Plucker-Coordinates.pdf
#define USE_PLUCKER

#pragma once
#include <stdexcept>
#include <vector>
#include "Maths.h"

namespace dae
{
#pragma region BVH
	struct BVHNode
	{
		Vector3 aabbMin, aabbMax;
		uint32_t leftNode, firstTriIndex, triCount;
		bool IsLeaf() const { return triCount > 0; }
	};
	struct SimpleTriangle
	{
		SimpleTriangle() = default;
		SimpleTriangle(Vector3 p0, Vector3 p1, Vector3 p2) :
			v0{ p0 }, v1{ p1 }, v2{ p2 }, centroid{ (v0 + v1 + v2) / 3.f }
		{}

		Vector3 v0, v1, v2;
		Vector3 centroid;
	};
#pragma endregion
#pragma region PLUCKER
	struct PluckerLine
	{
		Vector3 U{};
		Vector3 V{};
	
		static float PermutedInner(const PluckerLine& pl1, const PluckerLine& pl2)
		{
			return Vector3::Dot(pl1.U, pl2.V) + Vector3::Dot(pl1.V, pl2.U);
		}
	};

	inline PluckerLine CreatePluckerLineFromRay(Vector3 origin, Vector3 direction)
	{
		return PluckerLine{ direction, Vector3::Cross(direction, origin) };
	}

	inline PluckerLine CreatePluckerLine(Vector3 from, Vector3 to)
	{
		return PluckerLine{ to - from, Vector3::Cross(to, from) };
	}
#pragma endregion
#pragma region GEOMETRY
	struct Sphere
	{
		Vector3 origin{};
		float radius{};

		unsigned char materialIndex{ 0 };
	};

	struct Plane
	{
		Vector3 origin{};
		Vector3 normal{};

		unsigned char materialIndex{ 0 };
	};

	enum class TriangleCullMode
	{
		FrontFaceCulling,
		BackFaceCulling,
		NoCulling
	};

	struct Triangle
	{
		Triangle() = default;
		Triangle(const Vector3& _v0, const Vector3& _v1, const Vector3& _v2, const Vector3& _normal) :
			v0{ _v0 }, v1{ _v1 }, v2{ _v2 }, normal{ _normal.Normalized() } {}

		Triangle(const Vector3& _v0, const Vector3& _v1, const Vector3& _v2) :
			v0{ _v0 }, v1{ _v1 }, v2{ _v2 }
		{
			const Vector3 edgeV0V1 = v1 - v0;
			const Vector3 edgeV0V2 = v2 - v0;
			normal = Vector3::Cross(edgeV0V1, edgeV0V2).Normalized();
		}
		
		Vector3 v0{};
		Vector3 v1{};
		Vector3 v2{};

		Vector3 normal{};

		// Plucker part
		PluckerLine e0{ };
		PluckerLine e1{ };
		PluckerLine e2{ };

		TriangleCullMode cullMode{};
		unsigned char materialIndex{};
	};

	struct TriangleMesh
	{
		TriangleMesh() = default;
		TriangleMesh(const std::vector<Vector3>& _positions, const std::vector<int>& _indices, TriangleCullMode _cullMode) :
			positions(_positions), indices(_indices), cullMode(_cullMode)
		{
			//Calculate Normals
			CalculateNormals();

#ifdef USE_PLUCKER
			CalculatePluckerLines();
#endif

			//Update Transforms
			UpdateTransforms();
		}

		TriangleMesh(const std::vector<Vector3>& _positions, const std::vector<int>& _indices, const std::vector<Vector3>& _normals, TriangleCullMode _cullMode) :
			positions(_positions), indices(_indices), normals(_normals), cullMode(_cullMode)
		{
			UpdateTransforms();
		}

		std::vector<Vector3> positions{};
		std::vector<Vector3> normals{};
		std::vector<int> indices{};
		unsigned char materialIndex{};

		TriangleCullMode cullMode{ TriangleCullMode::BackFaceCulling };

		Matrix rotationTransform{};
		Matrix translationTransform{};
		Matrix scaleTransform{};

		Vector3 minAABB;
		Vector3 maxAABB;

		Vector3 transformedMinAABB;
		Vector3 transformedMaxAABB;

		std::vector<Vector3> transformedPositions{};
		std::vector<Vector3> transformedNormals{};

		std::vector<SimpleTriangle> m_Triangles;
		std::vector<uint32_t> m_TriIndices;
		std::vector<BVHNode>  m_BVHNode;
		int m_BVHNodesUsed{ 1 };

		std::vector<PluckerLine> pluckerLines{};
		std::vector<PluckerLine> transformedPluckerLines{};

		void BuildBVH()
		{
			m_BVHNodesUsed = 1;
			int amountOfTriangles{ (int)normals.size() };
			if (m_Triangles.size() < amountOfTriangles)
			{
				m_Triangles.resize(amountOfTriangles);
			}
			for (int index{}; index < normals.size(); ++index)
			{
				const int firstVertexIndex{ index * 3 };
				auto triangle{ SimpleTriangle{  transformedPositions[indices[index]]
											  , transformedPositions[indices[index + 1]]
											  , transformedPositions[indices[index + 2]] } };
				m_Triangles[index] = triangle;
			}
			if (m_Triangles.capacity() < indices.size())
			{
				m_TriIndices.clear();
				m_TriIndices.reserve(amountOfTriangles);
			}

			for (int index{}; index < amountOfTriangles; ++index) m_TriIndices.emplace_back(index);

			if (m_BVHNode.size() < amountOfTriangles * 2 - 1)
				m_BVHNode.resize(amountOfTriangles * 2 - 1);

			BVHNode& root = m_BVHNode[0];
			root.leftNode = root.leftNode = 0;
			root.firstTriIndex = 0;
			root.triCount = amountOfTriangles;
			UpdateNodeBounds(0);
			Subdivide(0);
		}

		void UpdateNodeBounds(uint32_t nodeIndex)
		{
			BVHNode& node = m_BVHNode[nodeIndex];
			node.aabbMin = m_Triangles[node.firstTriIndex].v0;
			node.aabbMax = m_Triangles[node.firstTriIndex].v0;
			for (int first = node.firstTriIndex, index{ 0 }; index < node.triCount; ++index)
			{
				SimpleTriangle& leafTriangle = m_Triangles[m_TriIndices[first + index]];
				node.aabbMin = Vector3::Min(node.aabbMin, leafTriangle.v0);
				node.aabbMin = Vector3::Min(node.aabbMin, leafTriangle.v1);
				node.aabbMin = Vector3::Min(node.aabbMin, leafTriangle.v2);
				node.aabbMax = Vector3::Max(node.aabbMax, leafTriangle.v0);
				node.aabbMax = Vector3::Max(node.aabbMax, leafTriangle.v1);
				node.aabbMax = Vector3::Max(node.aabbMax, leafTriangle.v2);
			}
		}

		void Subdivide(uint32_t nodeIndex)
		{
			BVHNode& node = m_BVHNode[nodeIndex];
			if (node.triCount < 3) return;

			Vector3 extent = node.aabbMax - node.aabbMin;
			int axis = 0;
			if (extent.y > extent.x) axis = 1;
			if (extent.z > extent[axis]) axis = 2;

			float splitPos = node.aabbMin[axis] + extent[axis] * 0.5f;
			float index = node.firstTriIndex;
			float j = index + node.triCount - 1;

			while (index <= j)
			{
				if (m_Triangles[m_TriIndices[index]].centroid[axis] < splitPos)
					++index;
				else
					std::swap(m_TriIndices[index], m_TriIndices[j--]);
			}

			int leftCount = index - node.firstTriIndex;
			if (leftCount == 0 || leftCount == node.triCount) return;
			int leftChildIndex = m_BVHNodesUsed++;
			int rightChildIndex = m_BVHNodesUsed++;
			node.leftNode = leftChildIndex;
			m_BVHNode[leftChildIndex].firstTriIndex = node.firstTriIndex;
			m_BVHNode[leftChildIndex].triCount = leftCount;
			m_BVHNode[rightChildIndex].firstTriIndex = index;
			m_BVHNode[rightChildIndex].triCount = node.triCount - leftCount;
			node.triCount = 0;
			UpdateNodeBounds(leftChildIndex);
			UpdateNodeBounds(rightChildIndex);

			Subdivide(leftChildIndex);
			Subdivide(rightChildIndex);
		}

		void UpdateAABB()
		{
			if (positions.size() > 0)
			{
				minAABB = positions[0];
				maxAABB = positions[0];
				for (auto& p : positions)
				{
					minAABB = Vector3::Min(p, minAABB);
					maxAABB = Vector3::Max(p, maxAABB);
				}
			}
		}

		void UpdateTransformedAABB(const Matrix& finalTransform)
		{
			Vector3 tMinAABB = finalTransform.TransformPoint(minAABB);
			Vector3 tMaxAABB = tMinAABB;
			// (xmax,ymin,zmin)
			Vector3 tAABB = finalTransform.TransformPoint(maxAABB.x, minAABB.y, minAABB.z);
			tMinAABB = Vector3::Min(tAABB, tMinAABB);
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB);
			// (xmax, ymin, zmax)
			tAABB = finalTransform.TransformPoint(maxAABB.x, minAABB.y, maxAABB.z);
			tMinAABB = Vector3::Min(tAABB, tMinAABB);
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB);
			// (xmin,ymin, zmax)
			tAABB = finalTransform.TransformPoint(minAABB.x, minAABB.y, maxAABB.z);
			tMinAABB = Vector3::Min(tAABB, minAABB);
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB); 
			// (xmin,ymax,zmin)
			tAABB = finalTransform.TransformPoint(minAABB.x, maxAABB.y, minAABB.z);
			tMinAABB = Vector3::Min(tAABB, tMinAABB);
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB);
			// (xmax, ymax,zmin)
			tAABB = finalTransform.TransformPoint(maxAABB.x, maxAABB.y, minAABB.z);
			tMinAABB = Vector3::Min(tAABB, tMinAABB);
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB);
			// (xmax, ymax, zmax)
			tAABB = finalTransform.TransformPoint(maxAABB);
			tMinAABB = Vector3::Min(tAABB, tMinAABB);
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB);
			// (xmin, ymax, zmax)
			tAABB = finalTransform.TransformPoint(minAABB.x, maxAABB.y, maxAABB.z);
			tMinAABB = Vector3::Min(tAABB, tMinAABB); 
			tMaxAABB = Vector3::Max(tAABB, tMaxAABB);

			transformedMinAABB = tMinAABB; 
			transformedMaxAABB = tMaxAABB;
		}

		void Translate(const Vector3& translation)
		{
			translationTransform = Matrix::CreateTranslation(translation);
		}

		void RotateY(float yaw)
		{
			rotationTransform = Matrix::CreateRotationY(yaw);
		}

		void Scale(const Vector3& scale)
		{
			scaleTransform = Matrix::CreateScale(scale);
		}

		void AppendTriangle(const Triangle& triangle, bool ignoreTransformUpdate = false)
		{
			int startIndex = static_cast<int>(positions.size());

			positions.push_back(triangle.v0);
			positions.push_back(triangle.v1);
			positions.push_back(triangle.v2);

			indices.push_back(startIndex);
			indices.push_back(++startIndex);
			indices.push_back(++startIndex);

			normals.push_back(triangle.normal);

#ifdef USE_PLUCKER
			pluckerLines.emplace_back(CreatePluckerLine(triangle.v1, triangle.v2));
			pluckerLines.emplace_back(CreatePluckerLine(triangle.v2, triangle.v0));
			pluckerLines.emplace_back(CreatePluckerLine(triangle.v0, triangle.v1));
#endif

			//Not ideal, but making sure all vertices are updated
			if (!ignoreTransformUpdate)
				UpdateTransforms();
		}

		void CalculateNormals()
		{
			normals.clear();
			normals.reserve(indices.size() / 3);

			for (int index{}; index < indices.size(); index += 3)
			{
				const auto a{ positions[indices[index + 2]] - positions[indices[index]] };
				const auto b{ positions[indices[index + 1]] - positions[indices[index]] };
				normals.emplace_back(Vector3::Cross(a, b).Normalized());
			}
		}

		void CalculatePluckerLines()
		{
			pluckerLines.clear();
			pluckerLines.reserve(indices.size());

			for (int index{}; index < indices.size(); index += 3)
			{
				pluckerLines.emplace_back(CreatePluckerLine(positions[indices[index + 1]], positions[indices[index + 2]]));
				pluckerLines.emplace_back(CreatePluckerLine(positions[indices[index + 2]], positions[indices[index + 0]]));
				pluckerLines.emplace_back(CreatePluckerLine(positions[indices[index + 0]], positions[indices[index + 1]]));
			}
		}

		void UpdateTransforms()
		{
			transformedPositions.clear();
			transformedPositions.reserve(positions.size());

			transformedNormals.clear();
			transformedNormals.reserve(normals.size());

			const auto finalTransform{ rotationTransform * translationTransform * scaleTransform };
			for (int index{}; index < positions.size(); ++index)
			{
				transformedPositions.emplace_back(finalTransform.TransformPoint(positions[index]));
			}
			for (int index{}; index < normals.size(); ++index)
			{
				transformedNormals.emplace_back(finalTransform.TransformVector(normals[index]).Normalized());
			}

			//using bvh instead
			//UpdateTransformedAABB(finalTransform);
			BuildBVH();

#ifdef USE_PLUCKER
			UpdateTransformedPlucker();
#endif
		}

		void UpdateTransformedPlucker()
		{
			if (transformedPluckerLines.empty() || transformedPluckerLines.size() < indices.size()) 
			{
				transformedPluckerLines.resize(indices.size());
			}

			for (int index{}; index < indices.size(); index += 3)
			{
				// I have not found a better way to transform plucker lines, but to recreate them,
				// as regular matrices cannot transform them properly even if applied to each part of the plucker line
				transformedPluckerLines[index + 0] = (CreatePluckerLine(transformedPositions[indices[index + 2]], transformedPositions[indices[index + 1]]));
				transformedPluckerLines[index + 1] = (CreatePluckerLine(transformedPositions[indices[index + 0]], transformedPositions[indices[index + 2]]));
				transformedPluckerLines[index + 2] = (CreatePluckerLine(transformedPositions[indices[index + 1]], transformedPositions[indices[index + 0]]));
			}
		}
	};

#pragma endregion
#pragma region LIGHT
	enum class LightType
	{
		Point,
		Directional
	};

	struct Light
	{
		Vector3 origin{};
		Vector3 direction{};
		ColorRGB color{};
		float intensity{};

		LightType type{};
	};
#pragma endregion
#pragma region MISC
	struct Ray
	{
		Vector3	origin{};
		Vector3	direction{};

		float min{ 0.0001f };
		float max{ FLT_MAX };

		PluckerLine pluckerLine{};
	};

	struct HitRecord
	{
		Vector3 origin{};
		Vector3 normal{};
		float t = FLT_MAX;

		bool didHit{ false };
		unsigned char materialIndex{ 0 };
	};
#pragma endregion
}