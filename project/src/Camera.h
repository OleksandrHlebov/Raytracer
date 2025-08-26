#pragma once
#include <SDL_keyboard.h>
#include <SDL_mouse.h>

#include "Maths.h"
#include "Timer.h"

namespace dae
{
	struct Camera
	{
		Camera() = default;

		Camera(const Vector3& _origin, float _fovAngle) :
			origin{ _origin },
			fovAngle{ _fovAngle }
		{
		}


		Vector3 origin{};
		float fovAngle{ 100.f };

		Vector3 forward{ Vector3::UnitZ };
		Vector3 up{ Vector3::UnitY };
		Vector3 right{ Vector3::UnitX };

		float totalPitch{ 0.f };
		float totalYaw{ 0.f };


		Matrix cameraToWorld{};

		float movementSpeed{ 10.f };
		float rotationSensitivity{ 5.f };

		Matrix CalculateCameraToWorld()
		{
			right = Vector3::Cross(Vector3::UnitY, forward).Normalized();
			up	  = Vector3::Cross(forward, right).Normalized();

			Vector4 xAxis	{ right.x, right.y, right.z, 0 };
			Vector4 yAxis	{ up.x, up.y, up.z, 0 };
			Vector4 zAxis	{ forward.x, forward.y, forward.z, 0 };
			Vector4 t		{ origin.x, origin.y, origin.z, 1 };

			return cameraToWorld = Matrix{ xAxis, yAxis, zAxis, t };
		}

		void Update(Timer* pTimer)
		{
			const float deltaTime = pTimer->GetElapsed();

			//Keyboard Input
			const uint8_t* pKeyboardState = SDL_GetKeyboardState(nullptr);

			//Mouse Input
			int mouseX{}, mouseY{};
			const uint32_t mouseState = SDL_GetRelativeMouseState(&mouseX, &mouseY);

			if (pKeyboardState[SDL_SCANCODE_W])
			{
				origin += forward * movementSpeed * deltaTime;
			}
			if (pKeyboardState[SDL_SCANCODE_S])
			{
				origin += -forward * movementSpeed * deltaTime;
			}
			if (pKeyboardState[SDL_SCANCODE_D])
			{
				origin += right * movementSpeed * deltaTime;
			}
			if (pKeyboardState[SDL_SCANCODE_A])
			{
				origin += -right * movementSpeed * deltaTime;
			}
			if (pKeyboardState[SDL_SCANCODE_Q])
			{
				origin += -up * movementSpeed * deltaTime;
			}
			if (pKeyboardState[SDL_SCANCODE_E])
			{
				origin += up * movementSpeed * deltaTime;
			}

			if (mouseState & SDL_BUTTON_LMASK && mouseState & SDL_BUTTON_RMASK)
			{
				if (mouseY > FLT_EPSILON)
				origin += up * movementSpeed * deltaTime;

				if (mouseY < -FLT_EPSILON)
				origin -= up * movementSpeed * deltaTime;
			}
			else
			if (mouseState & SDL_BUTTON_LMASK)
			{
				if (mouseY > FLT_EPSILON)
					origin += -forward * movementSpeed * deltaTime;

				if (mouseY < -FLT_EPSILON)
					origin += forward * movementSpeed * deltaTime;

				if (mouseX > 1)
					totalYaw -= mouseX * rotationSensitivity * deltaTime;

				if (mouseX < -1)
					totalYaw -= mouseX * rotationSensitivity * deltaTime;

				if (mouseX)
				{
					Matrix rotation{ Matrix::CreateRotation(totalPitch, totalYaw, 0) };
					forward = rotation.TransformVector(Vector3::UnitZ).Normalized();
				}
			}
			else if (mouseState & SDL_BUTTON_RMASK)
			{
				if (mouseY > 1)
					totalPitch -= mouseY * rotationSensitivity * deltaTime;

				if (mouseY < -1)
					totalPitch -= mouseY * rotationSensitivity * deltaTime;

				if (mouseX > 1)
					totalYaw -= mouseX * rotationSensitivity * deltaTime;

				if (mouseX < -1)
					totalYaw -= mouseX * rotationSensitivity * deltaTime;

				if (mouseX || mouseY)
				{
					// clamp the pitch to lock vertical camera rotation not to go overboard
					totalPitch = std::clamp(totalPitch, -89.f, 89.f);
					Matrix rotation{ Matrix::CreateRotation(totalPitch, totalYaw, 0) };
					forward = rotation.TransformVector(Vector3::UnitZ).Normalized();
				}
			}
		}
	};
}
