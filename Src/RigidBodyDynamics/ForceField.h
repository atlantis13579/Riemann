#pragma once

#include "../Maths/Maths.h"
#include "../Maths/Vector3.h"

namespace Riemann
{
	class PhysicsStateRecorder;
	class	RigidBodyDynamic;

	struct ExplosionFieldParam
	{
		enum class AttenuationType
		{
			LINEAR = 0,
			SQUARE,
			CUBIC,
			SQRT,
			ATTENUATION_COUNT
		};

		ExplosionFieldParam()
		{
			Attenuation = AttenuationType::LINEAR;
		}

		Vector3		Center;
		float			Radius;
		Vector3		ExplosionForce0;
		Vector3		ExplosionForce1;
		AttenuationType	Attenuation;
	};

	class ForceField
	{
	public:
		virtual void CaptureState(PhysicsStateRecorder& state);
		virtual ~ForceField() {}
		virtual void		Update(float dt) {}
		virtual bool		ApplyForce(RigidBodyDynamic* Rigid) = 0;

	public:
		static ForceField* CreateGrivityField(const Vector3& Gravity);
		static ForceField* CreateExplosionField(const ExplosionFieldParam& param);
	};
}
