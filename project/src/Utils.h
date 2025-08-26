#pragma once
#include <fstream>
#include "Maths.h"
#include "DataTypes.h"
#include "array"

namespace dae
{
	namespace GeometryUtils
	{
#pragma region Sphere HitTest
		//SPHERE HIT-TESTS
		inline bool HitTest_Sphere(const Sphere& sphere, const Ray& ray, HitRecord& hitRecord, bool ignoreHitRecord = false)
		{
			const float A{ ray.direction.SqrMagnitude() };
			const float B{ Vector3::Dot(2 * ray.direction, ray.origin - sphere.origin) };
			const float C{ (ray.origin - sphere.origin).SqrMagnitude() - sphere.radius * sphere.radius };

			const float discriminant{ B * B - 4 * A * C };

			if (discriminant < .0f) return false;

			const float discriminantSqrt{ sqrt(discriminant) };

			float t{ (-B - discriminantSqrt) / (2 * A) };		// t1
			if (t < 0) t = (-B + discriminantSqrt) / (2 * A);	// t2

			if (t < ray.min || t > ray.max) return false;

			if (!ignoreHitRecord)
			{
				hitRecord.t = t;
				hitRecord.origin = ray.origin + hitRecord.t * ray.direction;
				hitRecord.normal = (hitRecord.origin - sphere.origin) / sphere.radius;
				hitRecord.materialIndex = sphere.materialIndex;
				hitRecord.didHit = true;
			}

			return true;
		}

		inline bool HitTest_Sphere(const Sphere& sphere, const Ray& ray)
		{
			HitRecord temp{};
			return HitTest_Sphere(sphere, ray, temp, true);
		}
#pragma endregion
#pragma region Plane HitTest
		//PLANE HIT-TESTS
		inline bool HitTest_Plane(const Plane& plane, const Ray& ray, HitRecord& hitRecord, bool ignoreHitRecord = false)
		{
			const float denominator{ Vector3::Dot(ray.direction, plane.normal) };		// dot is 0 if ray is parallel to the plane
			if (abs(denominator) < FLT_EPSILON) return false;							// if ray is parallel to the plane don't render

			const float t{ Vector3::Dot(plane.origin - ray.origin, plane.normal) / denominator };

			if (t < ray.min || t > ray.max) return false;

			if (!ignoreHitRecord)
			{
				hitRecord.t = t;
				hitRecord.didHit = true;
				hitRecord.normal = plane.normal;
				hitRecord.origin = ray.origin + hitRecord.t * ray.direction;
				hitRecord.materialIndex = plane.materialIndex;
			}

			return true;
		}

		inline bool HitTest_Plane(const Plane& plane, const Ray& ray)
		{
			HitRecord temp{};
			return HitTest_Plane(plane, ray, temp, true);
		}
#pragma endregion
#pragma region Triangle HitTest
		//TRIANGLE HIT-TESTS

		inline bool HitTest_Triangle_Plucker(const Triangle& triangle, const Ray& ray, HitRecord& hitRecord, bool ignoreHitRecord = false)
		{
			const float w0 = PluckerLine::PermutedInner(ray.pluckerLine, triangle.e0);
			const float w1 = PluckerLine::PermutedInner(ray.pluckerLine, triangle.e1);
			const float w2 = PluckerLine::PermutedInner(ray.pluckerLine, triangle.e2);

			if (!(w0 < 0 && w1 < 0 && w2 < 0 || w0 > 0 && w1 > 0 && w2 > 0)) return false;

			switch (triangle.cullMode)
			{
			case TriangleCullMode::FrontFaceCulling:
				if ((ignoreHitRecord) ? w0 > 0 : w0 < 0) return false;
				break;
			case TriangleCullMode::BackFaceCulling:
				if ((ignoreHitRecord) ? w0 < 0 : w0 > 0) return false;
				break;
			case TriangleCullMode::NoCulling:
				break;
			default:
				break;
			}

			const float sumDots = w0 + w1 + w2;
			const float u0 = w0 / sumDots;
			const float u1 = w1 / sumDots;
			const float u2 = w2 / sumDots;

			const Vector3 P = u0 * triangle.v0 + u1 * triangle.v1 + u2 * triangle.v2;

			float t{ -1 };
			if (ray.direction.x != 0) t = (P - ray.origin).x / ray.direction.x;
			else
				if (ray.direction.y != 0) t = (P - ray.origin).y / ray.direction.y;
				else
					if (ray.direction.z != 0) t = (P - ray.origin).z / ray.direction.z;

			if (t < ray.min || t > ray.max) return false;

			if (!ignoreHitRecord)
			{
				hitRecord.didHit = true;
				hitRecord.materialIndex = triangle.materialIndex;
				hitRecord.normal = triangle.normal;
				hitRecord.origin = P;
				hitRecord.t = t;
			}

			return true;
		}

		inline bool HitTest_Triangle(const Triangle& triangle, const Ray& ray, HitRecord& hitRecord, bool ignoreHitRecord = false)
		{
#ifdef USE_PLUCKER
			return HitTest_Triangle_Plucker(triangle, ray, hitRecord, ignoreHitRecord);
#else
			const auto  n{ triangle.normal };
			const float dot{ Vector3::Dot(n, ray.direction) };

			if (abs(dot) < FLT_EPSILON) return false;

			switch (triangle.cullMode)
			{
			case TriangleCullMode::FrontFaceCulling:
				if ((ignoreHitRecord) ? dot > 0 : dot < 0) return false;
				break;
			case TriangleCullMode::BackFaceCulling:
				if ((ignoreHitRecord) ? dot < 0 : dot > 0) return false;
				break;
			case TriangleCullMode::NoCulling:
				break;
			default:
				break;
			}

			const auto  L{ triangle.v0 - ray.origin };
			const float t{ Vector3::Dot(L, n) / Vector3::Dot(ray.direction, n) };

			if (t < ray.min || t > ray.max) return false;

			const auto P{ ray.origin + ray.direction * t };

			{
				const auto e{ triangle.v1 - triangle.v0 };
				const auto p{ P - triangle.v0 };

				if (Vector3::Dot(Vector3::Cross(e, p), n) < 0) return false;
			}
			{
				const auto e{ triangle.v2 - triangle.v1 };
				const auto p{ P - triangle.v1 };

				if (Vector3::Dot(Vector3::Cross(e, p), n) < 0) return false;
			}
			{
				const auto e{ triangle.v0 - triangle.v2 };
				const auto p{ P - triangle.v2 };

				if (Vector3::Dot(Vector3::Cross(e, p), n) < 0) return false;
			}

			if (!ignoreHitRecord)
			{
				hitRecord.didHit = true;
				hitRecord.materialIndex = triangle.materialIndex;
				hitRecord.normal = n;
				hitRecord.origin = P;
				hitRecord.t = t;
			}

			return true;
#endif
		}

		inline bool HitTest_Triangle(const Triangle& triangle, const Ray& ray)
		{
			HitRecord temp{};
			return HitTest_Triangle(triangle, ray, temp, true);
		}

#pragma endregion
#pragma region TriangeMesh HitTest
		inline bool SlabTest(const Vector3& bmin, const Vector3& bmax, const Ray& ray)
		{
			float tx1 = (bmin.x - ray.origin.x) / ray.direction.x;
			float tx2 = (bmax.x - ray.origin.x) / ray.direction.x;

			float tmin = std::min(tx1, tx2);
			float tmax = std::max(tx1, tx2);

			float ty1 = (bmin.y - ray.origin.y) / ray.direction.y;
			float ty2 = (bmax.y - ray.origin.y) / ray.direction.y;

			tmin = std::max(tmin, std::min(ty1, ty2));
			tmax = std::min(tmax, std::max(ty1, ty2));

			float tz1 = (bmin.z - ray.origin.z) / ray.direction.z;
			float tz2 = (bmax.z - ray.origin.z) / ray.direction.z;

			tmin = std::max(tmin, std::min(tz1, tz2));
			tmax = std::min(tmax, std::max(tz1, tz2));

			return (tmax > 0 && tmax >= tmin);
		}

		inline bool IntersectBVH(const Ray& ray, const std::vector<BVHNode>& nodes, int nodeIndex)
		{
			const BVHNode& node = nodes[nodeIndex];
			// check if there is a triangle in bounds
			if (!SlabTest(node.aabbMin, node.aabbMax, ray)) return false;

			HitRecord temp{};
			if (node.IsLeaf())
			{
				return true;
			}
			else
			{
				return IntersectBVH(ray, nodes, node.leftNode) ||
					   IntersectBVH(ray, nodes, node.leftNode + 1);
			}
		}

		inline bool SlabTest_TriangleMesh(const TriangleMesh& mesh, const Ray& ray)
		{
			float tx1 = (mesh.transformedMinAABB.x - ray.origin.x) / ray.direction.x;
			float tx2 = (mesh.transformedMaxAABB.x - ray.origin.x) / ray.direction.x;

			float tmin = std::min(tx1, tx2);
			float tmax = std::max(tx1, tx2);

			float ty1 = (mesh.transformedMinAABB.y - ray.origin.y) / ray.direction.y;
			float ty2 = (mesh.transformedMaxAABB.y - ray.origin.y) / ray.direction.y;

			tmin = std::max(tmin, std::min(ty1, ty2));
			tmax = std::min(tmax, std::max(ty1, ty2));

			float tz1 = (mesh.transformedMinAABB.z - ray.origin.z) / ray.direction.z;
			float tz2 = (mesh.transformedMaxAABB.z - ray.origin.z) / ray.direction.z;

			tmin = std::max(tmin, std::min(tz1, tz2));
			tmax = std::min(tmax, std::max(tz1, tz2));

			return (tmax > 0 && tmax >= tmin);
		}

		inline bool HitTest_TriangleMesh(const TriangleMesh& mesh, const Ray& ray, HitRecord& hitRecord, bool ignoreHitRecord = false)
		{
			//if (!SlabTest_TriangleMesh(mesh, ray)) return false;
			if (!IntersectBVH(ray, mesh.m_BVHNode, 0)) return false;

			HitRecord tempHitRecord{};

			for (int index{}; index < mesh.indices.size(); index += 3)
			{
				auto triangle{ Triangle{ mesh.transformedPositions[mesh.indices[index]], mesh.transformedPositions[mesh.indices[index + 1]], mesh.transformedPositions[mesh.indices[index + 2]] } };

				triangle.cullMode = mesh.cullMode;
				triangle.materialIndex = mesh.materialIndex;
				triangle.normal = mesh.transformedNormals[index / 3];
#ifdef USE_PLUCKER
				triangle.e0 = mesh.transformedPluckerLines[index];
				triangle.e1 = mesh.transformedPluckerLines[index + 1];
				triangle.e2 = mesh.transformedPluckerLines[index + 2];
#endif
				if (ignoreHitRecord)
				{
					if (HitTest_Triangle(triangle, ray))
					{
						return true;
					}
				}
				else
				{
					if (HitTest_Triangle(triangle, ray, tempHitRecord) && hitRecord.t > tempHitRecord.t)
					{
						hitRecord = tempHitRecord;
					}
				}

			}

			return hitRecord.didHit;
		}

		inline bool HitTest_TriangleMesh(const TriangleMesh& mesh, const Ray& ray)
		{
			HitRecord temp{};
			return HitTest_TriangleMesh(mesh, ray, temp, true);
		}
#pragma endregion
	}

	namespace LightUtils
	{
		//Direction from target to light
		inline Vector3 GetDirectionToLight(const Light& light, const Vector3 origin)
		{
			Vector3 direction{ };
			if (light.type == LightType::Point)
			{
				direction = light.origin - origin;
			}
			else
			{
				direction = light.direction;
			}
			return direction;
		}

		inline ColorRGB GetRadiance(const Light& light, const Vector3& target)
		{
			ColorRGB Ergb{};
			if (light.type == LightType::Point)
			{
				const float sqrDistance = (target).SqrMagnitude();
				Ergb = light.color * light.intensity / sqrDistance;
			}
			else if (light.type == LightType::Directional)
			{
				Ergb = light.color * light.intensity;
			}
			return Ergb;
		}
	}

	namespace Utils
	{
		//Just parses vertices and indices
#pragma warning(push)
#pragma warning(disable : 4505) //Warning unreferenced local function
		static bool ParseOBJ(const std::string& filename, std::vector<Vector3>& positions, std::vector<Vector3>& normals, std::vector<int>& indices)
		{
			std::ifstream file(filename);
			if (!file)
				return false;

			std::string sCommand;
			// start a while iteration ending when the end of file is reached (ios::eof)
			while (!file.eof())
			{
				//read the first word of the string, use the >> operator (istream::operator>>) 
				file >> sCommand;
				//use conditional statements to process the different commands	
				if (sCommand == "#")
				{
					// Ignore Comment
				}
				else if (sCommand == "v")
				{
					//Vertex
					float x, y, z;
					file >> x >> y >> z;
					positions.push_back({ x, y, z });
				}
				else if (sCommand == "f")
				{
					float i0, i1, i2;
					file >> i0 >> i1 >> i2;

					indices.push_back((int)i0 - 1);
					indices.push_back((int)i1 - 1);
					indices.push_back((int)i2 - 1);
				}
				//read till end of line and ignore all remaining chars
				file.ignore(1000, '\n');

				if (file.eof())
					break;
			}

			//Precompute normals
			for (uint64_t index = 0; index < indices.size(); index += 3)
			{
				uint32_t i0 = indices[index];
				uint32_t i1 = indices[index + 1];
				uint32_t i2 = indices[index + 2];

				Vector3 edgeV0V1 = positions[i1] - positions[i0];
				Vector3 edgeV0V2 = positions[i2] - positions[i0];
				Vector3 normal = Vector3::Cross(edgeV0V1, edgeV0V2);

				if (std::isnan(normal.x))
				{
					int k = 0;
				}

				normal.Normalize();
				if (std::isnan(normal.x))
				{
					int k = 0;
				}

				normals.push_back(normal);
			}

			return true;
		}
#pragma warning(pop)
	}
}