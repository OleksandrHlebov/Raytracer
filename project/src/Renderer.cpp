//External includes
#include "SDL.h"
#include "SDL_surface.h"

//Project includes
#include "Renderer.h"
#include "Maths.h"
#include "Matrix.h"
#include "Material.h"
#include "Scene.h"
#include "Utils.h"
#include "DataTypes.h"
#include <execution>

// turn on parallel execution
#define PARALLEL_EXECUTION

using namespace dae;

Renderer::Renderer(SDL_Window * pWindow) :
	m_pWindow(pWindow),
	m_pBuffer(SDL_GetWindowSurface(pWindow))
{
	//Initialize
	SDL_GetWindowSize(pWindow, &m_Width, &m_Height);
	m_pBufferPixels = static_cast<uint32_t*>(m_pBuffer->pixels);

	m_AspectRatio = static_cast<float>(m_Width) / m_Height;

	uint32_t amountOfPixels{ uint32_t(m_Width * m_Height) };

	m_PixelIndices.reserve(amountOfPixels);
	for (uint32_t index{}; index < amountOfPixels; ++index) m_PixelIndices.emplace_back(index);
}

void Renderer::Render(Scene* pScene) const
{
		  Camera&camera = pScene->GetCamera();
	const Matrix cameraToWorld	{ camera.CalculateCameraToWorld() };

	const float fov	{ tanf((camera.fovAngle * TO_RADIANS) / 2) };

#if defined(PARALLEL_EXECUTION)
	std::for_each(std::execution::par, m_PixelIndices.begin(), m_PixelIndices.end(), [&](int i)
		{ RenderPixel(pScene, i, fov, m_AspectRatio, cameraToWorld, camera.origin); });
#else
	for (uint32_t pixelIndex{}; pixelIndex < m_Width * m_Height; ++pixelIndex)
	{
		RenderPixel(pScene, pixelIndex, fov, m_AspectRatio, cameraToWorld, camera.origin);
	}
#endif
	//@END
	//Update SDL Surface
	SDL_UpdateWindowSurface(m_pWindow);
}

void dae::Renderer::RenderPixel(Scene* pScene, uint32_t pixelIndex, float fov, float aspectRatio, const Matrix cameraToWorld, const Vector3 cameraOrigin) const
{
	auto materials{ pScene->GetMaterials() };

	const uint32_t px{ pixelIndex % m_Width }, py{ pixelIndex / m_Width };

	const float x = (2 * (px + 0.5f) / m_Width - 1) * fov * aspectRatio;
	const float y = (1 - 2 * (py + 0.5f) / m_Height) * fov;

	Vector3 rayDirection{ x, y, 1 };

	Ray viewRay{ cameraOrigin, cameraToWorld.TransformVector(rayDirection) };

#ifdef USE_PLUCKER
	viewRay.pluckerLine = CreatePluckerLineFromRay(viewRay.origin, viewRay.direction);
#endif

	ColorRGB finalColor{};

	HitRecord closestHit{};

	pScene->GetClosestHit(viewRay, closestHit);

	if (closestHit.didHit)
	{
		for (const Light& light : pScene->GetLights())
		{
			Vector3		directionToLight{ LightUtils::GetDirectionToLight(light, closestHit.origin) };
			const float distanceToLight { directionToLight.Normalize() };
			Ray	lightRay{ closestHit.origin + closestHit.normal * .0005f, directionToLight, .0001f, distanceToLight };

#ifdef USE_PLUCKER
			lightRay.pluckerLine = CreatePluckerLineFromRay(lightRay.origin, lightRay.direction);
#endif

			float	 observedArea{ 1 };
			ColorRGB E	 { 1.f, 1.f, 1.f };
			ColorRGB BRDF{ 1.f, 1.f, 1.f };

			if (m_CurrentLightingMode == LightingMode::Combined || m_CurrentLightingMode == LightingMode::Radiance)
			{
				E = LightUtils::GetRadiance(light, directionToLight * distanceToLight);
			}
			if (m_CurrentLightingMode == LightingMode::Combined || m_CurrentLightingMode == LightingMode::BRDF)
			{
				BRDF = materials[closestHit.materialIndex]->Shade(closestHit, directionToLight, -viewRay.direction);
			}
			if (m_CurrentLightingMode == LightingMode::Combined || m_CurrentLightingMode == LightingMode::ObservedArea)
			{
				observedArea = Vector3::Dot(closestHit.normal, directionToLight);
			}

			if (observedArea > 0.f)
			{
				if (!pScene->DoesHit(lightRay) || !m_ShadowsEnabled)
				{
					finalColor += E * observedArea * BRDF;
				}
				else finalColor *= m_AmbientValue;
			}
		}
	}

	//Update Color in Buffer
	finalColor.MaxToOne();

	m_pBufferPixels[pixelIndex] = SDL_MapRGB(m_pBuffer->format,
		static_cast<uint8_t>(finalColor.r * 255),
		static_cast<uint8_t>(finalColor.g * 255),
		static_cast<uint8_t>(finalColor.b * 255));
}

bool Renderer::SaveBufferToImage() const
{
	return SDL_SaveBMP(m_pBuffer, "RayTracing_Buffer.bmp");
}

void dae::Renderer::CycleLightingMode()
{
	switch (m_CurrentLightingMode)
	{
	case dae::Renderer::LightingMode::ObservedArea:
		m_CurrentLightingMode = LightingMode::Radiance;
		break;
	case dae::Renderer::LightingMode::Radiance:
		m_CurrentLightingMode = LightingMode::BRDF;
		break;
	case dae::Renderer::LightingMode::BRDF:
		m_CurrentLightingMode = LightingMode::Combined;
		break;
	case dae::Renderer::LightingMode::Combined:
		m_CurrentLightingMode = LightingMode::ObservedArea;
		break;
	default:
		break;
	}
}
