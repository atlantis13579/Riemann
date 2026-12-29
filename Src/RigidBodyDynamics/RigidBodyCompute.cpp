#include "RigidBodyCompute.h"
#include "RigidBatchDevice.h"
#include "RigidConstraintShader.h"
#include "RigidBody.h"
#include <stdexcept>

#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
#include "../Core/GPUCompute.h"
#include "RigidContactShader.h"
#endif

namespace Riemann
{
	namespace
	{
		struct VelocityInput
		{
			Vector3 V;
			float InverseMass;
			Vector3 W;
			float LinearDamping;
			Vector3 Force;
			float AngularDamping;
			Vector3 Torque;
			Quaternion Rotation;
			Matrix3 InverseInertia;
		};
		struct PoseInput
		{
			Vector3 X;
			float MotionFraction;
			Quaternion Rotation;
			Vector3 V;
			uint32_t Continuous;
			Vector3 W;
		};
		struct VelocityOutput { Vector3 V, W; };
		struct PoseOutput { Vector3 X; float Rotation[4]; };
		static_assert(sizeof(VelocityInput) == 112 && sizeof(VelocityOutput) == 24, "Velocity shader layout mismatch");
		static_assert(sizeof(PoseInput) == 60 && sizeof(PoseOutput) == 28, "Pose shader layout mismatch");

#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
		const char* MotionKernels = R"(
			RWByteAddressBuffer Input : register(u0);
			RWByteAddressBuffer Output : register(u1);
			cbuffer Params : register(b0) { uint Count; float Dt; };

			float3x3 RotationMatrix(float4 q)
			{
				float x = q.x, y = q.y, z = q.z, w = q.w;
				return float3x3(
					1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y),
					2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x),
					2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y));
			}

			float3 RotateQuat(float4 q, float3 v)
			{
				float3 t = 2.0f * cross(q.xyz, v);
				return v + q.w * t + cross(q.xyz, t);
			}

			float ComputeDamping(float damping, float dt)
			{
				float clamped = clamp(damping, 0.0f, 1.0f);
				if (dt <= 0.0f || clamped >= 1.0f)
				{
					return 1.0f;
				}
				if (clamped <= 0.0f)
				{
					return 0.0f;
				}
				return pow(clamped, dt);
			}

			float3 ApplyGyroscopicStep(float4 q, float3 invR0, float3 invR1, float3 invR2, float3 worldW, float dt)
			{
				float scale = max(abs(invR0.x), max(abs(invR1.y), abs(invR2.z)));
				if (dt <= 0.0f || dot(worldW, worldW) <= 1.0e-12f || scale <= 1.0e-20f)
				{
					return worldW;
				}
				float invScale = 1.0f / scale;
				float3 r0 = invR0 * invScale;
				float3 r1 = invR1 * invScale;
				float3 r2 = invR2 * invScale;
				if (abs(r0.y) <= 1.0e-6f && abs(r0.z) <= 1.0e-6f
					&& abs(r1.x) <= 1.0e-6f && abs(r1.z) <= 1.0e-6f
					&& abs(r2.x) <= 1.0e-6f && abs(r2.y) <= 1.0e-6f
					&& abs(r0.x - r1.y) <= 1.0e-6f && abs(r1.y - r2.z) <= 1.0e-6f)
				{
					return worldW;
				}
				float detInv = dot(r0, cross(r1, r2));
				if (abs(detInv) <= 1.0e-6f)
				{
					return worldW;
				}
				float invDet = 1.0f / detInv;
				float3 c0 = cross(r1, r2) * invDet;
				float3 c1 = cross(r2, r0) * invDet;
				float3 c2 = cross(r0, r1) * invDet;
				float3 localW = RotateQuat(float4(-q.xyz, q.w), worldW);
				float3 L0 = c0 * localW.x + c1 * localW.y + c2 * localW.z;
				float3 initCross = cross(localW, L0) * dt;
				if (dot(initCross, initCross) <= 1.0e-20f)
				{
					return worldW;
				}
				float halfDt = 0.5f * dt;
				float3 w = localW;
				[unroll]
				for (int iter = 0; iter < 4; ++iter)
				{
					float3 L = c0 * w.x + c1 * w.y + c2 * w.z;
					float3 Lsum = L + L0;
					float3 residual = (L - L0) + cross(w, Lsum) * halfDt;
					float resSq = dot(residual, residual);
					if (resSq <= 1.0e-20f)
					{
						break;
					}
					float3 j0 = c0 + (cross(w, c0) - float3(0.0f, Lsum.z, -Lsum.y)) * halfDt;
					float3 j1 = c1 + (cross(w, c1) - float3(-Lsum.z, 0.0f, Lsum.x)) * halfDt;
					float3 j2 = c2 + (cross(w, c2) - float3(Lsum.y, -Lsum.x, 0.0f)) * halfDt;
					float detJ = dot(j0, cross(j1, j2));
					if (abs(detJ) <= 1.0e-6f)
					{
						break;
					}
					float3 rhs = -residual;
					float invDetJ = 1.0f / detJ;
					float3 deltaW = float3(
						dot(rhs, cross(j1, j2)) * invDetJ,
						dot(j0, cross(rhs, j2)) * invDetJ,
						dot(j0, cross(j1, rhs)) * invDetJ);
					float3 candidateW = w + deltaW;
					float3 candidateL = c0 * candidateW.x + c1 * candidateW.y + c2 * candidateW.z;
					float3 candidateRes = (candidateL - L0) + cross(candidateW, candidateL + L0) * halfDt;
					if (dot(candidateRes, candidateRes) > resSq && iter > 0)
					{
						break;
					}
					w = candidateW;
				}
				return RotateQuat(q, w);
			}

			[numthreads(256, 1, 1)]
			void IntegrateVelocity(uint3 id : SV_DispatchThreadID)
			{
				if (id.x >= Count)
				{
					return;
				}
				uint row = 112 * id.x;
				float4 linearState = asfloat(Input.Load4(row));
				float4 angularState = asfloat(Input.Load4(row + 16));
				float4 appliedForce = asfloat(Input.Load4(row + 32));
				float3 torque = asfloat(Input.Load3(row + 48));
				float4 quat = asfloat(Input.Load4(row + 60));
				float3 invR0 = asfloat(Input.Load3(row + 76));
				float3 invR1 = asfloat(Input.Load3(row + 88));
				float3 invR2 = asfloat(Input.Load3(row + 100));
				float3x3 rotation = RotationMatrix(quat);
				float3x3 inertia = float3x3(invR0, invR1, invR2);
				float3x3 worldInertia = mul(mul(rotation, inertia), transpose(rotation));
				float linScale = ComputeDamping(angularState.w, Dt);
				float angScale = ComputeDamping(appliedForce.w, Dt);
				precise float3 linearVelocity = (linearState.xyz + linearState.w * appliedForce.xyz * Dt) * linScale;
				precise float3 dampedAngular = (angularState.xyz + mul(worldInertia, torque) * Dt) * angScale;
				precise float3 angularVelocity = ApplyGyroscopicStep(quat, invR0, invR1, invR2, dampedAngular, Dt);
				Output.Store3(24 * id.x, asuint(linearVelocity));
				Output.Store3(24 * id.x + 12, asuint(angularVelocity));
			}

			float4 MultiplyRotation(float4 a, float4 b)
			{
				return float4(cross(a.xyz, b.xyz) + a.xyz * b.w + a.w * b.xyz,
					a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z);
			}

			[numthreads(256, 1, 1)]
			void IntegratePose(uint3 id : SV_DispatchThreadID)
			{
				if (id.x >= Count)
				{
					return;
				}
				uint row = 60 * id.x;
				float4 x = asfloat(Input.Load4(row));
				float4 q = asfloat(Input.Load4(row + 16));
				float3 v = asfloat(Input.Load3(row + 32));
				bool continuous = Input.Load(row + 44) != 0;
				float3 w = asfloat(Input.Load3(row + 48));
				float dt = Dt * x.w;
				float speed = length(w);
				if (speed > 1.0e-8 && dt > 0)
				{
					if (continuous)
					{
						float s, c;
						sincos(0.5 * speed * dt, s, c);
						q = MultiplyRotation(float4(normalize(w / speed) * s, c), q);
					}
					else
					{
						q += MultiplyRotation(float4(0.5 * w, 0), q) * dt;
					}
					q /= length(q);
				}
				Output.Store3(28 * id.x, asuint(x.xyz + v * dt));
				Output.Store4(28 * id.x + 12, asuint(q));
			}
		)";

#endif
		class DeviceRigidBodies final : public RigidBodyCompute
		{
		public:
			explicit DeviceRigidBodies(std::unique_ptr<RigidBatchDevice> device) : m_Device(std::move(device)) {}

			void GenerateContacts(const std::vector<RigidPrimitiveShape>& shapes, const std::vector<RigidPrimitivePair>& pairs,
				std::vector<RigidContactPatch>& results) override
			{
				static_assert(sizeof(RigidPrimitiveShape) == 48 && sizeof(RigidPrimitivePair) == 12, "Primitive shader input layout mismatch");
				static_assert(sizeof(RigidContactPatch) == 144, "Primitive shader output layout mismatch");
				if (pairs.empty())
				{
					results.clear();
					return;
				}
				m_Device->UploadShapes(shapes.data(), shapes.size() * sizeof(RigidPrimitiveShape));
				Dispatch(RigidBatchKernel::Contacts, pairs, results, 0.0f);
				m_Statistics.DevicePairTests += pairs.size();
			}

			void SolveConstraintBatches(const std::vector<RigidConstraintBatch>& batches,
				std::vector<RigidConstraintResult>& results) override
			{
				static_assert(sizeof(RigidConstraintVelocityBody) == 64 && sizeof(RigidConstraintRow) == 72,
					"Constraint shader input layout mismatch");
				static_assert(sizeof(RigidConstraintBatch) == 712 && sizeof(RigidConstraintResult) == 80,
					"Constraint shader batch layout mismatch");
				for (const RigidConstraintBatch& batch : batches)
				{
					if (batch.RowCount > RigidConstraintBatch::MaxRows || batch.Iterations == 0 || batch.Iterations > 64)
					{
						throw std::invalid_argument("Invalid rigid constraint batch dimensions");
					}
					for (uint32_t row = 0; row < batch.RowCount; ++row)
					{
						if (batch.Rows[row].MinimumImpulse > batch.Rows[row].MaximumImpulse
							|| batch.Rows[row].FrictionCoefficient < 0)
						{
							throw std::invalid_argument("Invalid rigid constraint impulse bounds");
						}
						if (batch.Rows[row].FrictionReference >= static_cast<int32_t>(row)
							|| batch.Rows[row].FrictionReference < -1)
						{
							throw std::invalid_argument("Friction row must reference an earlier normal row");
						}
					}
				}
				Dispatch(RigidBatchKernel::Constraints, batches, results, 0.0f);
			}

			void IntegrateVelocities(const std::vector<RigidBodyDynamic*>& bodies, float dt) override
			{
				m_VelocityInputs.clear();
				for (const RigidBodyDynamic* body : bodies)
				{
					if (!body->ReducedRagdoll && !body->Sleeping && !body->Freezing)
					{
						m_VelocityInputs.push_back({body->V, body->InvMass, body->W, body->LinearDamping,
							body->ExtForce, body->AngularDamping, body->ExtTorque, body->Q, body->InvInertia});
					}
				}
				Dispatch(RigidBatchKernel::Velocity, m_VelocityInputs, m_VelocityOutputs, dt);
				m_Statistics.VelocityUpdates += m_VelocityInputs.size();
				size_t row = 0;
				for (RigidBodyDynamic* body : bodies)
				{
					if (body->ReducedRagdoll)
					{
						continue;
					}
					if (!body->Sleeping && !body->Freezing)
					{
						const VelocityOutput& output = m_VelocityOutputs[row++];
						body->V = output.V;
						body->W = output.W;
					}
					body->ExtForce.SetZero();
					body->ExtTorque.SetZero();
				}
			}

			void IntegratePoses(const std::vector<RigidBodyDynamic*>& bodies, float dt) override
			{
				m_PoseInputs.clear();
				for (const RigidBodyDynamic* body : bodies)
				{
					if (!body->ReducedRagdoll && !body->Sleeping && !body->Freezing && !body->CCDPoseResolved)
					{
						m_PoseInputs.push_back({body->X, body->CCDMotionFraction, body->Q,
							body->HadCCDContact ? body->CCDPreSolveVelocity : body->V,
							body->mMotionType == MorionType::Continuous ? 1u : 0u,
							body->HadCCDContact ? body->CCDPreSolveAngularVelocity : body->W});
					}
				}
				Dispatch(RigidBatchKernel::Pose, m_PoseInputs, m_PoseOutputs, dt);
				m_Statistics.PoseUpdates += m_PoseInputs.size();
				size_t row = 0;
				for (RigidBodyDynamic* body : bodies)
				{
					if (body->ReducedRagdoll || body->Sleeping || body->Freezing)
					{
						continue;
					}
					if (body->CCDPoseResolved)
					{
						body->X = body->CCDTargetPosition;
						body->Q = body->CCDTargetRotation;
						body->CCDPoseResolved = false;
					}
					else
					{
						const PoseOutput& output = m_PoseOutputs[row++];
						body->X = output.X;
						body->Q = Quaternion(output.Rotation[0], output.Rotation[1], output.Rotation[2], output.Rotation[3]);
					}
					body->UpdateGeometries();
				}
			}

		private:
			template<class Input, class Output>
			void Dispatch(RigidBatchKernel kernel, const std::vector<Input>& inputs, std::vector<Output>& outputs, float dt)
			{
				const size_t batchSize = 65536;
				outputs.resize(inputs.size());
				for (size_t first = 0; first < inputs.size(); first += batchSize)
				{
					const size_t count = std::min(batchSize, inputs.size() - first);
					m_Device->Execute(kernel, static_cast<uint32_t>(count), dt, inputs.data() + first, count * sizeof(Input),
						outputs.data() + first, count * sizeof(Output));
				}
			}
			std::unique_ptr<RigidBatchDevice> m_Device;
			std::vector<VelocityInput> m_VelocityInputs;
			std::vector<VelocityOutput> m_VelocityOutputs;
			std::vector<PoseInput> m_PoseInputs;
			std::vector<PoseOutput> m_PoseOutputs;
		};
	}

	std::unique_ptr<RigidMotionCompute> RigidMotionCompute::Create(DX11Compute::DX11Device* sharedDevice)
	{
		return RigidBodyCompute::Create(SolverBackend::ComputeShader, sharedDevice);
	}

	std::unique_ptr<RigidBodyCompute> RigidBodyCompute::Create(DX11Compute::DX11Device* sharedDevice)
	{
		return Create(SolverBackend::ComputeShader, sharedDevice);
	}

	std::unique_ptr<RigidBodyCompute> RigidBodyCompute::Create(SolverBackend backend, DX11Compute::DX11Device* sharedDevice)
	{
		std::unique_ptr<RigidBatchDevice> device;
		switch (backend)
		{
#if defined(_WIN32) && defined(RIEMANN_ENABLE_COMPUTE_SHADER)
		case SolverBackend::ComputeShader:
			device = std::make_unique<ShaderRigidBatches<DX11Compute::DX11Device, DX11Compute::Constants>>(
				sharedDevice, MotionKernels, RigidContactKernel, RigidConstraintKernel);
			break;
#endif
#if defined(RIEMANN_ENABLE_CUDA)
		case SolverBackend::CUDA:
			device = CreateCUDARigidBatches();
			break;
#endif
#if defined(RIEMANN_ENABLE_METAL)
		case SolverBackend::Metal:
			device = CreateMetalRigidBatches();
			break;
#endif
		default:
			break;
		}
		if (!device)
		{
			throw std::runtime_error("Requested rigid compute backend is unavailable");
		}
		return std::make_unique<DeviceRigidBodies>(std::move(device));
	}
}
