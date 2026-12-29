#if defined(RIEMANN_ENABLE_CUDA)

#include "FluidBackend.h"
#include "FluidFlipGPU.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cuda_runtime.h>
#include <stdexcept>
#include <string>
#include <vector>

namespace Riemann
{
	namespace
	{
		constexpr uint8_t kCellAir = 0;
		constexpr uint8_t kCellFluid = 1;
		constexpr uint8_t kCellSolid = 2;

		struct CudaVec3
		{
			float x;
			float y;
			float z;
		};

		struct CudaQuat
		{
			float x;
			float y;
			float z;
			float w;
		};

		struct CudaParticle
		{
			float px, py, pz, foam;
			float vx, vy, vz, density;
		};

		struct CudaObstacle
		{
			int type;
			float radius;
			float pad0;
			float pad1;
			float px, py, pz, pad2;
			float qx, qy, qz, qw;
			float hx, hy, hz, pad3;
			float vx, vy, vz, pad4;
			float wx, wy, wz, pad5;
		};

		struct CudaImpulse
		{
			float px, py, pz, radius;
			float dvx, dvy, dvz, pad;
		};

		__device__ inline float ClampF(float V, float Lo, float Hi)
		{
			return fminf(Hi, fmaxf(Lo, V));
		}

		__device__ inline int ClampI(int V, int Lo, int Hi)
		{
			return V < Lo ? Lo : (V > Hi ? Hi : V);
		}

		__device__ inline CudaVec3 MakeVec3(float x, float y, float z)
		{
			CudaVec3 R;
			R.x = x;
			R.y = y;
			R.z = z;
			return R;
		}

		__device__ inline CudaVec3 Add3(CudaVec3 A, CudaVec3 B)
		{
			return MakeVec3(A.x + B.x, A.y + B.y, A.z + B.z);
		}

		__device__ inline CudaVec3 Sub3(CudaVec3 A, CudaVec3 B)
		{
			return MakeVec3(A.x - B.x, A.y - B.y, A.z - B.z);
		}

		__device__ inline CudaVec3 Scale3(CudaVec3 A, float S)
		{
			return MakeVec3(A.x * S, A.y * S, A.z * S);
		}

		__device__ inline float Dot3(CudaVec3 A, CudaVec3 B)
		{
			return A.x * B.x + A.y * B.y + A.z * B.z;
		}

		__device__ inline CudaVec3 Cross3(CudaVec3 A, CudaVec3 B)
		{
			return MakeVec3(
				A.y * B.z - A.z * B.y,
				A.z * B.x - A.x * B.z,
				A.x * B.y - A.y * B.x);
		}

		__device__ inline CudaVec3 RotateByQuat(CudaQuat Q, CudaVec3 V)
		{
			CudaVec3 U = MakeVec3(Q.x, Q.y, Q.z);
			CudaVec3 T = Scale3(Cross3(U, V), 2.0f);
			return Add3(V, Add3(Scale3(T, Q.w), Cross3(U, T)));
		}

		__device__ inline CudaVec3 RotateByQuatConj(CudaQuat Q, CudaVec3 V)
		{
			CudaQuat Conj;
			Conj.x = -Q.x;
			Conj.y = -Q.y;
			Conj.z = -Q.z;
			Conj.w = Q.w;
			return RotateByQuat(Conj, V);
		}

		__device__ inline float EvalObstacleSDF(const CudaObstacle& Obs, CudaVec3 P,
			CudaVec3* OutNormal, CudaVec3* OutSurfaceVel)
		{
			CudaVec3 Pos = MakeVec3(Obs.px, Obs.py, Obs.pz);
			CudaVec3 Rel = Sub3(P, Pos);
			if (OutSurfaceVel != nullptr)
			{
				CudaVec3 LV = MakeVec3(Obs.vx, Obs.vy, Obs.vz);
				CudaVec3 AV = MakeVec3(Obs.wx, Obs.wy, Obs.wz);
				*OutSurfaceVel = Add3(LV, Cross3(AV, Rel));
			}
			if (Obs.type == 1)
			{
				float Dist = sqrtf(Dot3(Rel, Rel));
				if (OutNormal != nullptr)
				{
					*OutNormal = Dist > 1.0e-6f ? Scale3(Rel, 1.0f / Dist) : MakeVec3(0.0f, 1.0f, 0.0f);
				}
				return Dist - Obs.radius;
			}
			CudaQuat Q;
			Q.x = Obs.qx;
			Q.y = Obs.qy;
			Q.z = Obs.qz;
			Q.w = Obs.qw;
			CudaVec3 LocalP = RotateByQuatConj(Q, Rel);
			float QX = fabsf(LocalP.x) - Obs.hx;
			float QY = fabsf(LocalP.y) - Obs.hy;
			float QZ = fabsf(LocalP.z) - Obs.hz;
			float OX = fmaxf(QX, 0.0f);
			float OY = fmaxf(QY, 0.0f);
			float OZ = fmaxf(QZ, 0.0f);
			float OutDist = sqrtf(OX * OX + OY * OY + OZ * OZ);
			float InDist = fminf(fmaxf(QX, fmaxf(QY, QZ)), 0.0f);
			if (OutNormal != nullptr)
			{
				CudaVec3 LN = MakeVec3(0.0f, 1.0f, 0.0f);
				if (OutDist > 1.0e-6f)
				{
					LN = MakeVec3(
						LocalP.x >= 0.0f ? OX : -OX,
						LocalP.y >= 0.0f ? OY : -OY,
						LocalP.z >= 0.0f ? OZ : -OZ);
					LN = Scale3(LN, 1.0f / OutDist);
				}
				else
				{
					if (QX >= QY && QX >= QZ)
					{
						LN = MakeVec3(LocalP.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
					}
					else if (QY >= QZ)
					{
						LN = MakeVec3(0.0f, LocalP.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
					}
					else
					{
						LN = MakeVec3(0.0f, 0.0f, LocalP.z >= 0.0f ? 1.0f : -1.0f);
					}
				}
				*OutNormal = RotateByQuat(Q, LN);
			}
			return OutDist + InDist;
		}

		__device__ inline int CellIdx(int X, int Y, int Z, int NX, int NY)
		{
			return X + NX * (Y + NY * Z);
		}

		__device__ inline int UIdx(int X, int Y, int Z, int NX, int NY)
		{
			return X + (NX + 1) * (Y + NY * Z);
		}

		__device__ inline int VIdx(int X, int Y, int Z, int NX, int NY)
		{
			return X + NX * (Y + (NY + 1) * Z);
		}

		__device__ inline int WIdx(int X, int Y, int Z, int NX, int NY)
		{
			return X + NX * (Y + NY * Z);
		}

		__device__ inline float SampleU(const float* U, CudaVec3 P, CudaVec3 BMin, CudaVec3 InvCell, int NX, int NY, int NZ)
		{
			float FX = ClampF((P.x - BMin.x) * InvCell.x, 0.0f, (float)NX - 1.0e-4f);
			float FY = ClampF((P.y - BMin.y) * InvCell.y - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
			float FZ = ClampF((P.z - BMin.z) * InvCell.z - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
			int X0 = (int)floorf(FX);
			int Y0 = (int)floorf(FY);
			int Z0 = (int)floorf(FZ);
			int X1 = X0 + 1 <= NX ? X0 + 1 : NX;
			int Y1 = Y0 + 1 < NY ? Y0 + 1 : NY - 1;
			int Z1 = Z0 + 1 < NZ ? Z0 + 1 : NZ - 1;
			float TX = FX - (float)X0;
			float TY = FY - (float)Y0;
			float TZ = FZ - (float)Z0;
			float C00 = U[UIdx(X0, Y0, Z0, NX, NY)] * (1.0f - TX) + U[UIdx(X1, Y0, Z0, NX, NY)] * TX;
			float C10 = U[UIdx(X0, Y1, Z0, NX, NY)] * (1.0f - TX) + U[UIdx(X1, Y1, Z0, NX, NY)] * TX;
			float C01 = U[UIdx(X0, Y0, Z1, NX, NY)] * (1.0f - TX) + U[UIdx(X1, Y0, Z1, NX, NY)] * TX;
			float C11 = U[UIdx(X0, Y1, Z1, NX, NY)] * (1.0f - TX) + U[UIdx(X1, Y1, Z1, NX, NY)] * TX;
			return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
		}

		__device__ inline float SampleV(const float* V, CudaVec3 P, CudaVec3 BMin, CudaVec3 InvCell, int NX, int NY, int NZ)
		{
			float FX = ClampF((P.x - BMin.x) * InvCell.x - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
			float FY = ClampF((P.y - BMin.y) * InvCell.y, 0.0f, (float)NY - 1.0e-4f);
			float FZ = ClampF((P.z - BMin.z) * InvCell.z - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
			int X0 = (int)floorf(FX);
			int Y0 = (int)floorf(FY);
			int Z0 = (int)floorf(FZ);
			int X1 = X0 + 1 < NX ? X0 + 1 : NX - 1;
			int Y1 = Y0 + 1 <= NY ? Y0 + 1 : NY;
			int Z1 = Z0 + 1 < NZ ? Z0 + 1 : NZ - 1;
			float TX = FX - (float)X0;
			float TY = FY - (float)Y0;
			float TZ = FZ - (float)Z0;
			float C00 = V[VIdx(X0, Y0, Z0, NX, NY)] * (1.0f - TX) + V[VIdx(X1, Y0, Z0, NX, NY)] * TX;
			float C10 = V[VIdx(X0, Y1, Z0, NX, NY)] * (1.0f - TX) + V[VIdx(X1, Y1, Z0, NX, NY)] * TX;
			float C01 = V[VIdx(X0, Y0, Z1, NX, NY)] * (1.0f - TX) + V[VIdx(X1, Y0, Z1, NX, NY)] * TX;
			float C11 = V[VIdx(X0, Y1, Z1, NX, NY)] * (1.0f - TX) + V[VIdx(X1, Y1, Z1, NX, NY)] * TX;
			return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
		}

		__device__ inline float SampleW(const float* W, CudaVec3 P, CudaVec3 BMin, CudaVec3 InvCell, int NX, int NY, int NZ)
		{
			float FX = ClampF((P.x - BMin.x) * InvCell.x - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
			float FY = ClampF((P.y - BMin.y) * InvCell.y - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
			float FZ = ClampF((P.z - BMin.z) * InvCell.z, 0.0f, (float)NZ - 1.0e-4f);
			int X0 = (int)floorf(FX);
			int Y0 = (int)floorf(FY);
			int Z0 = (int)floorf(FZ);
			int X1 = X0 + 1 < NX ? X0 + 1 : NX - 1;
			int Y1 = Y0 + 1 < NY ? Y0 + 1 : NY - 1;
			int Z1 = Z0 + 1 <= NZ ? Z0 + 1 : NZ;
			float TX = FX - (float)X0;
			float TY = FY - (float)Y0;
			float TZ = FZ - (float)Z0;
			float C00 = W[WIdx(X0, Y0, Z0, NX, NY)] * (1.0f - TX) + W[WIdx(X1, Y0, Z0, NX, NY)] * TX;
			float C10 = W[WIdx(X0, Y1, Z0, NX, NY)] * (1.0f - TX) + W[WIdx(X1, Y1, Z0, NX, NY)] * TX;
			float C01 = W[WIdx(X0, Y0, Z1, NX, NY)] * (1.0f - TX) + W[WIdx(X1, Y0, Z1, NX, NY)] * TX;
			float C11 = W[WIdx(X0, Y1, Z1, NX, NY)] * (1.0f - TX) + W[WIdx(X1, Y1, Z1, NX, NY)] * TX;
			return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
		}

		__device__ inline float SampleCell(const float* F, CudaVec3 P, CudaVec3 BMin, CudaVec3 InvCell, int NX, int NY, int NZ)
		{
			float FX = ClampF((P.x - BMin.x) * InvCell.x - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
			float FY = ClampF((P.y - BMin.y) * InvCell.y - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
			float FZ = ClampF((P.z - BMin.z) * InvCell.z - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
			int X0 = (int)floorf(FX);
			int Y0 = (int)floorf(FY);
			int Z0 = (int)floorf(FZ);
			int X1 = X0 + 1 < NX ? X0 + 1 : NX - 1;
			int Y1 = Y0 + 1 < NY ? Y0 + 1 : NY - 1;
			int Z1 = Z0 + 1 < NZ ? Z0 + 1 : NZ - 1;
			float TX = FX - (float)X0;
			float TY = FY - (float)Y0;
			float TZ = FZ - (float)Z0;
			float C00 = F[CellIdx(X0, Y0, Z0, NX, NY)] * (1.0f - TX) + F[CellIdx(X1, Y0, Z0, NX, NY)] * TX;
			float C10 = F[CellIdx(X0, Y1, Z0, NX, NY)] * (1.0f - TX) + F[CellIdx(X1, Y1, Z0, NX, NY)] * TX;
			float C01 = F[CellIdx(X0, Y0, Z1, NX, NY)] * (1.0f - TX) + F[CellIdx(X1, Y0, Z1, NX, NY)] * TX;
			float C11 = F[CellIdx(X0, Y1, Z1, NX, NY)] * (1.0f - TX) + F[CellIdx(X1, Y1, Z1, NX, NY)] * TX;
			return (C00 * (1.0f - TY) + C10 * TY) * (1.0f - TZ) + (C01 * (1.0f - TY) + C11 * TY) * TZ;
		}

		// Legacy velocity-delta kernel kept for AerodynamicsBarotropicSolver
		__global__ void ApplyVelocityDeltaKernel(const Vector3* Velocity,
			const Vector3* Delta, size_t Count, Vector3* Output)
		{
			const size_t Index = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
			if (Index < Count)
			{
				Output[Index].x = Velocity[Index].x + Delta[Index].x;
				Output[Index].y = Velocity[Index].y + Delta[Index].y;
				Output[Index].z = Velocity[Index].z + Delta[Index].z;
			}
		}

		__global__ void ApplyImpulsesAndInertiaKernel(CudaParticle* Particles, int Count,
			CudaVec3 AngularVel, CudaVec3 Pivot, const CudaImpulse* Impulses, int ImpulseCount)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Count)
			{
				return;
			}
			CudaParticle P = Particles[Id];
			CudaVec3 Pos = MakeVec3(P.px, P.py, P.pz);
			CudaVec3 Vel = MakeVec3(P.vx, P.vy, P.vz);
			if (Dot3(AngularVel, AngularVel) > 1.0e-8f)
			{
				CudaVec3 Rel = Sub3(Pos, Pivot);
				CudaVec3 Kick = Scale3(Cross3(AngularVel, Rel), -0.65f);
				Vel = Add3(Vel, Kick);
			}
			for (int I = 0; I < ImpulseCount; ++I)
			{
				CudaImpulse Imp = Impulses[I];
				CudaVec3 Diff = Sub3(Pos, MakeVec3(Imp.px, Imp.py, Imp.pz));
				float DistSq = Dot3(Diff, Diff);
				float RadSq = Imp.radius * Imp.radius;
				if (DistSq < RadSq)
				{
					float W = 1.0f - sqrtf(DistSq) / Imp.radius;
					float SW = W * W * (3.0f - 2.0f * W);
					Vel.x += Imp.dvx * SW;
					Vel.y += Imp.dvy * SW;
					Vel.z += Imp.dvz * SW;
					const float ImpSpeedSq = Imp.dvx * Imp.dvx + Imp.dvy * Imp.dvy + Imp.dvz * Imp.dvz;
					if (SW > 0.25f && ImpSpeedSq > 6.25f)
					{
						const float FoamKick = fminf(0.75f, (sqrtf(ImpSpeedSq) - 2.5f) * 0.20f);
						P.foam = fminf(1.0f, P.foam + SW * FoamKick);
					}
				}
			}
			P.vx = Vel.x;
			P.vy = Vel.y;
			P.vz = Vel.z;
			Particles[Id] = P;
		}

		__global__ void P2GKernel(const CudaParticle* Particles, int Count,
			CudaVec3 BMin, CudaVec3 InvCell, int NX, int NY, int NZ,
			float* U, float* WeightU, float* V, float* WeightV, float* W, float* WeightW,
			float* CellDensity, uint8_t* CellType)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Count)
			{
				return;
			}
			const CudaParticle P = Particles[Id];
			const float GX = (P.px - BMin.x) * InvCell.x;
			const float GY = (P.py - BMin.y) * InvCell.y;
			const float GZ = (P.pz - BMin.z) * InvCell.z;

			const int CX = ClampI((int)floorf(GX), 0, NX - 1);
			const int CY = ClampI((int)floorf(GY), 0, NY - 1);
			const int CZ = ClampI((int)floorf(GZ), 0, NZ - 1);
			CellType[CellIdx(CX, CY, CZ, NX, NY)] = kCellFluid;

			// Cell density
			{
				float FX = ClampF(GX - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
				float FY = ClampF(GY - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
				float FZ = ClampF(GZ - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
				int X0 = (int)floorf(FX);
				int Y0 = (int)floorf(FY);
				int Z0 = (int)floorf(FZ);
				int X1 = X0 + 1 < NX ? X0 + 1 : NX - 1;
				int Y1 = Y0 + 1 < NY ? Y0 + 1 : NY - 1;
				int Z1 = Z0 + 1 < NZ ? Z0 + 1 : NZ - 1;
				float TX = FX - (float)X0;
				float TY = FY - (float)Y0;
				float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					int ZZ = DZ == 0 ? Z0 : Z1;
					float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						int YY = DY == 0 ? Y0 : Y1;
						float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						atomicAdd(&CellDensity[CellIdx(X0, YY, ZZ, NX, NY)], WYZ * (1.0f - TX));
						atomicAdd(&CellDensity[CellIdx(X1, YY, ZZ, NX, NY)], WYZ * TX);
					}
				}
			}

			// U scatter
			{
				float FX = ClampF(GX, 0.0f, (float)NX - 1.0e-4f);
				float FY = ClampF(GY - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
				float FZ = ClampF(GZ - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
				int X0 = (int)floorf(FX);
				int Y0 = (int)floorf(FY);
				int Z0 = (int)floorf(FZ);
				int X1 = X0 + 1 <= NX ? X0 + 1 : NX;
				int Y1 = Y0 + 1 < NY ? Y0 + 1 : NY - 1;
				int Z1 = Z0 + 1 < NZ ? Z0 + 1 : NZ - 1;
				float TX = FX - (float)X0;
				float TY = FY - (float)Y0;
				float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					int ZZ = DZ == 0 ? Z0 : Z1;
					float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						int YY = DY == 0 ? Y0 : Y1;
						float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						float W0 = WYZ * (1.0f - TX);
						float W1 = WYZ * TX;
						int I0 = UIdx(X0, YY, ZZ, NX, NY);
						int I1 = UIdx(X1, YY, ZZ, NX, NY);
						atomicAdd(&U[I0], P.vx * W0);
						atomicAdd(&WeightU[I0], W0);
						atomicAdd(&U[I1], P.vx * W1);
						atomicAdd(&WeightU[I1], W1);
					}
				}
			}

			// V scatter
			{
				float FX = ClampF(GX - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
				float FY = ClampF(GY, 0.0f, (float)NY - 1.0e-4f);
				float FZ = ClampF(GZ - 0.5f, 0.0f, (float)(NZ - 1) - 1.0e-4f);
				int X0 = (int)floorf(FX);
				int Y0 = (int)floorf(FY);
				int Z0 = (int)floorf(FZ);
				int X1 = X0 + 1 < NX ? X0 + 1 : NX - 1;
				int Y1 = Y0 + 1 <= NY ? Y0 + 1 : NY;
				int Z1 = Z0 + 1 < NZ ? Z0 + 1 : NZ - 1;
				float TX = FX - (float)X0;
				float TY = FY - (float)Y0;
				float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					int ZZ = DZ == 0 ? Z0 : Z1;
					float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						int YY = DY == 0 ? Y0 : Y1;
						float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						float W0 = WYZ * (1.0f - TX);
						float W1 = WYZ * TX;
						int I0 = VIdx(X0, YY, ZZ, NX, NY);
						int I1 = VIdx(X1, YY, ZZ, NX, NY);
						atomicAdd(&V[I0], P.vy * W0);
						atomicAdd(&WeightV[I0], W0);
						atomicAdd(&V[I1], P.vy * W1);
						atomicAdd(&WeightV[I1], W1);
					}
				}
			}

			// W scatter
			{
				float FX = ClampF(GX - 0.5f, 0.0f, (float)(NX - 1) - 1.0e-4f);
				float FY = ClampF(GY - 0.5f, 0.0f, (float)(NY - 1) - 1.0e-4f);
				float FZ = ClampF(GZ, 0.0f, (float)NZ - 1.0e-4f);
				int X0 = (int)floorf(FX);
				int Y0 = (int)floorf(FY);
				int Z0 = (int)floorf(FZ);
				int X1 = X0 + 1 < NX ? X0 + 1 : NX - 1;
				int Y1 = Y0 + 1 < NY ? Y0 + 1 : NY - 1;
				int Z1 = Z0 + 1 <= NZ ? Z0 + 1 : NZ;
				float TX = FX - (float)X0;
				float TY = FY - (float)Y0;
				float TZ = FZ - (float)Z0;
				for (int DZ = 0; DZ <= 1; ++DZ)
				{
					int ZZ = DZ == 0 ? Z0 : Z1;
					float WZ = DZ == 0 ? (1.0f - TZ) : TZ;
					for (int DY = 0; DY <= 1; ++DY)
					{
						int YY = DY == 0 ? Y0 : Y1;
						float WYZ = WZ * (DY == 0 ? (1.0f - TY) : TY);
						float W0 = WYZ * (1.0f - TX);
						float W1 = WYZ * TX;
						int I0 = WIdx(X0, YY, ZZ, NX, NY);
						int I1 = WIdx(X1, YY, ZZ, NX, NY);
						atomicAdd(&W[I0], P.vz * W0);
						atomicAdd(&WeightW[I0], W0);
						atomicAdd(&W[I1], P.vz * W1);
						atomicAdd(&WeightW[I1], W1);
					}
				}
			}
		}

		__global__ void MarkSolidCellsKernel(uint8_t* CellType, CudaVec3 BMin, CudaVec3 CellSize,
			int NX, int NY, int NZ, const CudaObstacle* Obstacles, int ObsCount)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= NX * NY * NZ)
			{
				return;
			}
			const int X = Id % NX;
			const int Y = (Id / NX) % NY;
			const int Z = Id / (NX * NY);
			CudaVec3 Pos = MakeVec3(
				BMin.x + ((float)X + 0.5f) * CellSize.x,
				BMin.y + ((float)Y + 0.5f) * CellSize.y,
				BMin.z + ((float)Z + 0.5f) * CellSize.z);
			for (int I = 0; I < ObsCount; ++I)
			{
				if (EvalObstacleSDF(Obstacles[I], Pos, nullptr, nullptr) < 0.0f)
				{
					CellType[Id] = kCellSolid;
					return;
				}
			}
		}

		__global__ void NormalizeAndApplyForcesUKernel(float* U, float* OldU, const float* WeightU,
			uint8_t* ValidU, const uint8_t* CellType, CudaVec3 BMin, CudaVec3 CellSize,
			int NX, int NY, int NZ, float GravityXDt, const CudaObstacle* Obstacles, int ObsCount)
		{
			const int Total = (NX + 1) * NY * NZ;
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Total)
			{
				return;
			}
			float Vel = 0.0f;
			uint8_t Valid = 0;
			if (WeightU[Id] > 1.0e-6f)
			{
				Vel = U[Id] / WeightU[Id];
				Valid = 1;
			}
			OldU[Id] = Vel;

			const int X = Id % (NX + 1);
			const int Y = (Id / (NX + 1)) % NY;
			const int Z = Id / ((NX + 1) * NY);
			if (X == 0 || X == NX)
			{
				U[Id] = 0.0f;
				ValidU[Id] = 1;
				return;
			}
			const uint8_t LT = CellType[CellIdx(X - 1, Y, Z, NX, NY)];
			const uint8_t RT = CellType[CellIdx(X, Y, Z, NX, NY)];
			if (LT == kCellSolid || RT == kCellSolid)
			{
				if (LT != kCellFluid && RT != kCellFluid)
				{
					U[Id] = 0.0f;
					ValidU[Id] = 0;
					return;
				}
				CudaVec3 FacePos = MakeVec3(
					BMin.x + (float)X * CellSize.x,
					BMin.y + ((float)Y + 0.5f) * CellSize.y,
					BMin.z + ((float)Z + 0.5f) * CellSize.z);
				float BestSdf = 1.0e9f;
				float SolidU = 0.0f;
				for (int I = 0; I < ObsCount; ++I)
				{
					CudaVec3 SV;
					float Sdf = EvalObstacleSDF(Obstacles[I], FacePos, nullptr, &SV);
					if (Sdf < BestSdf)
					{
						BestSdf = Sdf;
						SolidU = SV.x;
					}
				}
				const float FreeU = Valid != 0 ? (Vel + GravityXDt) : SolidU;
				U[Id] = LT == kCellSolid ? fmaxf(FreeU, SolidU) : fminf(FreeU, SolidU);
				ValidU[Id] = 1;
				return;
			}
			U[Id] = Valid != 0 ? (Vel + GravityXDt) : 0.0f;
			ValidU[Id] = Valid;
		}

		__global__ void NormalizeAndApplyForcesVKernel(float* V, float* OldV, const float* WeightV,
			uint8_t* ValidV, const uint8_t* CellType, CudaVec3 BMin, CudaVec3 CellSize,
			int NX, int NY, int NZ, float GravityYDt, int OpenTop, const CudaObstacle* Obstacles, int ObsCount)
		{
			const int Total = NX * (NY + 1) * NZ;
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Total)
			{
				return;
			}
			float Vel = 0.0f;
			uint8_t Valid = 0;
			if (WeightV[Id] > 1.0e-6f)
			{
				Vel = V[Id] / WeightV[Id];
				Valid = 1;
			}
			OldV[Id] = Vel;

			const int X = Id % NX;
			const int Y = (Id / NX) % (NY + 1);
			const int Z = Id / (NX * (NY + 1));
			if (Y == 0 || (OpenTop == 0 && Y == NY))
			{
				V[Id] = 0.0f;
				ValidV[Id] = 1;
				return;
			}
			if (Y == NY)
			{
				V[Id] = Valid != 0 ? (Vel + GravityYDt) : 0.0f;
				ValidV[Id] = Valid;
				return;
			}
			const uint8_t BT = CellType[CellIdx(X, Y - 1, Z, NX, NY)];
			const uint8_t TT = CellType[CellIdx(X, Y, Z, NX, NY)];
			if (BT == kCellSolid || TT == kCellSolid)
			{
				if (BT != kCellFluid && TT != kCellFluid)
				{
					V[Id] = 0.0f;
					ValidV[Id] = 0;
					return;
				}
				CudaVec3 FacePos = MakeVec3(
					BMin.x + ((float)X + 0.5f) * CellSize.x,
					BMin.y + (float)Y * CellSize.y,
					BMin.z + ((float)Z + 0.5f) * CellSize.z);
				float BestSdf = 1.0e9f;
				float SolidV = 0.0f;
				for (int I = 0; I < ObsCount; ++I)
				{
					CudaVec3 SV;
					float Sdf = EvalObstacleSDF(Obstacles[I], FacePos, nullptr, &SV);
					if (Sdf < BestSdf)
					{
						BestSdf = Sdf;
						SolidV = SV.y;
					}
				}
				const float FreeV = Valid != 0 ? (Vel + GravityYDt) : SolidV;
				V[Id] = BT == kCellSolid ? fmaxf(FreeV, SolidV) : fminf(FreeV, SolidV);
				ValidV[Id] = 1;
				return;
			}
			V[Id] = Valid != 0 ? (Vel + GravityYDt) : 0.0f;
			ValidV[Id] = Valid;
		}

		__global__ void NormalizeAndApplyForcesWKernel(float* W, float* OldW, const float* WeightW,
			uint8_t* ValidW, const uint8_t* CellType, CudaVec3 BMin, CudaVec3 CellSize,
			int NX, int NY, int NZ, float GravityZDt, const CudaObstacle* Obstacles, int ObsCount)
		{
			const int Total = NX * NY * (NZ + 1);
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Total)
			{
				return;
			}
			float Vel = 0.0f;
			uint8_t Valid = 0;
			if (WeightW[Id] > 1.0e-6f)
			{
				Vel = W[Id] / WeightW[Id];
				Valid = 1;
			}
			OldW[Id] = Vel;

			const int X = Id % NX;
			const int Y = (Id / NX) % NY;
			const int Z = Id / (NX * NY);
			if (Z == 0 || Z == NZ)
			{
				W[Id] = 0.0f;
				ValidW[Id] = 1;
				return;
			}
			const uint8_t BT = CellType[CellIdx(X, Y, Z - 1, NX, NY)];
			const uint8_t FT = CellType[CellIdx(X, Y, Z, NX, NY)];
			if (BT == kCellSolid || FT == kCellSolid)
			{
				if (BT != kCellFluid && FT != kCellFluid)
				{
					W[Id] = 0.0f;
					ValidW[Id] = 0;
					return;
				}
				CudaVec3 FacePos = MakeVec3(
					BMin.x + ((float)X + 0.5f) * CellSize.x,
					BMin.y + ((float)Y + 0.5f) * CellSize.y,
					BMin.z + (float)Z * CellSize.z);
				float BestSdf = 1.0e9f;
				float SolidW = 0.0f;
				for (int I = 0; I < ObsCount; ++I)
				{
					CudaVec3 SV;
					float Sdf = EvalObstacleSDF(Obstacles[I], FacePos, nullptr, &SV);
					if (Sdf < BestSdf)
					{
						BestSdf = Sdf;
						SolidW = SV.z;
					}
				}
				const float FreeW = Valid != 0 ? (Vel + GravityZDt) : SolidW;
				W[Id] = BT == kCellSolid ? fmaxf(FreeW, SolidW) : fminf(FreeW, SolidW);
				ValidW[Id] = 1;
				return;
			}
			W[Id] = Valid != 0 ? (Vel + GravityZDt) : 0.0f;
			ValidW[Id] = Valid;
		}

		__global__ void ComputeDivergenceKernel(const float* U, const float* V, const float* W,
			const float* CellDensity, const uint8_t* CellType, float* CgR, float* Pressure,
			int NX, int NY, int NZ, CudaVec3 InvCell, float InvTarget, float StiffnessInvDt)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= NX * NY * NZ)
			{
				return;
			}
			Pressure[Id] = 0.0f;
			if (CellType[Id] != kCellFluid)
			{
				CgR[Id] = 0.0f;
				return;
			}
			const int X = Id % NX;
			const int Y = (Id / NX) % NY;
			const int Z = Id / (NX * NY);
			float Div = (U[UIdx(X + 1, Y, Z, NX, NY)] - U[UIdx(X, Y, Z, NX, NY)]) * InvCell.x
				+ (V[VIdx(X, Y + 1, Z, NX, NY)] - V[VIdx(X, Y, Z, NX, NY)]) * InvCell.y
				+ (W[WIdx(X, Y, Z + 1, NX, NY)] - W[WIdx(X, Y, Z, NX, NY)]) * InvCell.z;
			if (StiffnessInvDt > 0.0f)
			{
				const float DensityNorm = CellDensity[Id] * InvTarget;
				const int Slice = NX * NY;
				const bool TouchesAir = (X > 0 && CellType[Id - 1] == kCellAir)
					|| (X + 1 < NX && CellType[Id + 1] == kCellAir)
					|| (Y > 0 && CellType[Id - NX] == kCellAir)
					|| (Y + 1 < NY && CellType[Id + NX] == kCellAir)
					|| (Z > 0 && CellType[Id - Slice] == kCellAir)
					|| (Z + 1 < NZ && CellType[Id + Slice] == kCellAir);
				float DensityError = TouchesAir
					? fmaxf(0.0f, fminf(0.45f, DensityNorm - 1.05f))
					: ClampF(DensityNorm - 1.0f, -0.25f, 0.55f);
				Div -= DensityError * StiffnessInvDt;
			}
			CgR[Id] = -Div;
		}

		__global__ void CoarsenCellTypeKernel(const uint8_t* FineType, uint8_t* CoarseType,
			int FX, int FY, int CX, int CY, int CZ)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= CX * CY * CZ)
			{
				return;
			}
			const int X = Id % CX;
			const int Y = (Id / CX) % CY;
			const int Z = Id / (CX * CY);
			bool HasAir = false;
			bool HasFluid = false;
			for (int DZ = 0; DZ < 2; ++DZ)
			{
				for (int DY = 0; DY < 2; ++DY)
				{
					for (int DX = 0; DX < 2; ++DX)
					{
						uint8_t T = FineType[(X * 2 + DX) + FX * ((Y * 2 + DY) + FY * (Z * 2 + DZ))];
						if (T == kCellAir)
						{
							HasAir = true;
						}
						else if (T == kCellFluid)
						{
							HasFluid = true;
						}
					}
				}
			}
			CoarseType[Id] = HasAir ? kCellAir : (HasFluid ? kCellFluid : kCellSolid);
		}

		__global__ void SmoothRedBlackKernel(const uint8_t* CellType, const float* Rhs, float* Pressure,
			int NX, int NY, int NZ, float WX, float WY, float WZ, int OpenTop, int Parity)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= NX * NY * NZ)
			{
				return;
			}
			if (CellType[Id] != kCellFluid)
			{
				return;
			}
			const int Slice = NX * NY;
			const int X = Id % NX;
			const int Y = (Id / NX) % NY;
			const int Z = Id / Slice;
			if (((X + Y + Z) & 1) != Parity)
			{
				return;
			}
			float Diag = 0.0f;
			float Sum = 0.0f;
			if (X > 0 && CellType[Id - 1] != kCellSolid)
			{
				Diag += WX;
				if (CellType[Id - 1] == kCellFluid)
				{
					Sum += WX * Pressure[Id - 1];
				}
			}
			if (X + 1 < NX && CellType[Id + 1] != kCellSolid)
			{
				Diag += WX;
				if (CellType[Id + 1] == kCellFluid)
				{
					Sum += WX * Pressure[Id + 1];
				}
			}
			if (Y > 0 && CellType[Id - NX] != kCellSolid)
			{
				Diag += WY;
				if (CellType[Id - NX] == kCellFluid)
				{
					Sum += WY * Pressure[Id - NX];
				}
			}
			if (Y + 1 < NY)
			{
				if (CellType[Id + NX] != kCellSolid)
				{
					Diag += WY;
					if (CellType[Id + NX] == kCellFluid)
					{
						Sum += WY * Pressure[Id + NX];
					}
				}
			}
			else if (OpenTop != 0)
			{
				Diag += WY;
			}
			if (Z > 0 && CellType[Id - Slice] != kCellSolid)
			{
				Diag += WZ;
				if (CellType[Id - Slice] == kCellFluid)
				{
					Sum += WZ * Pressure[Id - Slice];
				}
			}
			if (Z + 1 < NZ && CellType[Id + Slice] != kCellSolid)
			{
				Diag += WZ;
				if (CellType[Id + Slice] == kCellFluid)
				{
					Sum += WZ * Pressure[Id + Slice];
				}
			}
			if (Diag > 1.0e-12f)
			{
				Pressure[Id] = (Rhs[Id] + Sum) / Diag;
			}
		}

		__global__ void ComputeResidualAndRestrictKernel(const uint8_t* FineType, const float* FineRhs,
			const float* FineP, const uint8_t* CoarseType, float* CoarseRhs, float* CoarseP,
			int FX, int FY, int FZ, int CX, int CY, int CZ, float WX, float WY, float WZ, int OpenTop)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= CX * CY * CZ)
			{
				return;
			}
			CoarseP[Id] = 0.0f;
			if (CoarseType[Id] != kCellFluid)
			{
				CoarseRhs[Id] = 0.0f;
				return;
			}
			const int X = Id % CX;
			const int Y = (Id / CX) % CY;
			const int Z = Id / (CX * CY);
			const int FSlice = FX * FY;
			float SumRes = 0.0f;
			for (int DZ = 0; DZ < 2; ++DZ)
			{
				int FZCoord = Z * 2 + DZ;
				for (int DY = 0; DY < 2; ++DY)
				{
					int FYCoord = Y * 2 + DY;
					for (int DX = 0; DX < 2; ++DX)
					{
						int FXCoord = X * 2 + DX;
						int FId = FXCoord + FX * (FYCoord + FY * FZCoord);
						if (FineType[FId] != kCellFluid)
						{
							continue;
						}
						float Diag = 0.0f;
						float Sum = 0.0f;
						if (FXCoord > 0 && FineType[FId - 1] != kCellSolid)
						{
							Diag += WX;
							if (FineType[FId - 1] == kCellFluid)
							{
								Sum += WX * FineP[FId - 1];
							}
						}
						if (FXCoord + 1 < FX && FineType[FId + 1] != kCellSolid)
						{
							Diag += WX;
							if (FineType[FId + 1] == kCellFluid)
							{
								Sum += WX * FineP[FId + 1];
							}
						}
						if (FYCoord > 0 && FineType[FId - FX] != kCellSolid)
						{
							Diag += WY;
							if (FineType[FId - FX] == kCellFluid)
							{
								Sum += WY * FineP[FId - FX];
							}
						}
						if (FYCoord + 1 < FY)
						{
							if (FineType[FId + FX] != kCellSolid)
							{
								Diag += WY;
								if (FineType[FId + FX] == kCellFluid)
								{
									Sum += WY * FineP[FId + FX];
								}
							}
						}
						else if (OpenTop != 0)
						{
							Diag += WY;
						}
						if (FZCoord > 0 && FineType[FId - FSlice] != kCellSolid)
						{
							Diag += WZ;
							if (FineType[FId - FSlice] == kCellFluid)
							{
								Sum += WZ * FineP[FId - FSlice];
							}
						}
						if (FZCoord + 1 < FZ && FineType[FId + FSlice] != kCellSolid)
						{
							Diag += WZ;
							if (FineType[FId + FSlice] == kCellFluid)
							{
								Sum += WZ * FineP[FId + FSlice];
							}
						}
						SumRes += FineRhs[FId] - (Diag * FineP[FId] - Sum);
					}
				}
			}
			CoarseRhs[Id] = SumRes * 0.125f;
		}

		__global__ void ProlongateAddKernel(const uint8_t* FineType, float* FineP,
			const uint8_t* CoarseType, const float* CoarseP, int FX, int FY, int FZ, int CX, int CY)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= FX * FY * FZ)
			{
				return;
			}
			if (FineType[Id] != kCellFluid)
			{
				return;
			}
			const int X = Id % FX;
			const int Y = (Id / FX) % FY;
			const int Z = Id / (FX * FY);
			const int CId = (X >> 1) + CX * ((Y >> 1) + CY * (Z >> 1));
			if (CoarseType[CId] == kCellFluid)
			{
				FineP[Id] += CoarseP[CId];
			}
		}

		__global__ void ApplyAAndDotKernel(const uint8_t* CellType, const float* P, float* Ap,
			double* OutPAp, int NX, int NY, int NZ, float WX, float WY, float WZ, int OpenTop)
		{
			__shared__ double SharedSum[256];
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			double LocalProd = 0.0;
			if (Id < NX * NY * NZ)
			{
				if (CellType[Id] == kCellFluid)
				{
					const int Slice = NX * NY;
					const int X = Id % NX;
					const int Y = (Id / NX) % NY;
					const int Z = Id / Slice;
					float Diag = 0.0f;
					float Sum = 0.0f;
					if (X > 0 && CellType[Id - 1] != kCellSolid)
					{
						Diag += WX;
						if (CellType[Id - 1] == kCellFluid)
						{
							Sum += WX * P[Id - 1];
						}
					}
					if (X + 1 < NX && CellType[Id + 1] != kCellSolid)
					{
						Diag += WX;
						if (CellType[Id + 1] == kCellFluid)
						{
							Sum += WX * P[Id + 1];
						}
					}
					if (Y > 0 && CellType[Id - NX] != kCellSolid)
					{
						Diag += WY;
						if (CellType[Id - NX] == kCellFluid)
						{
							Sum += WY * P[Id - NX];
						}
					}
					if (Y + 1 < NY)
					{
						if (CellType[Id + NX] != kCellSolid)
						{
							Diag += WY;
							if (CellType[Id + NX] == kCellFluid)
							{
								Sum += WY * P[Id + NX];
							}
						}
					}
					else if (OpenTop != 0)
					{
						Diag += WY;
					}
					if (Z > 0 && CellType[Id - Slice] != kCellSolid)
					{
						Diag += WZ;
						if (CellType[Id - Slice] == kCellFluid)
						{
							Sum += WZ * P[Id - Slice];
						}
					}
					if (Z + 1 < NZ && CellType[Id + Slice] != kCellSolid)
					{
						Diag += WZ;
						if (CellType[Id + Slice] == kCellFluid)
						{
							Sum += WZ * P[Id + Slice];
						}
					}
					float Val = Diag * P[Id] - Sum;
					Ap[Id] = Val;
					LocalProd = (double)P[Id] * (double)Val;
				}
				else
				{
					Ap[Id] = 0.0f;
				}
			}
			SharedSum[threadIdx.x] = LocalProd;
			__syncthreads();
			for (int Stride = 128; Stride > 0; Stride >>= 1)
			{
				if (threadIdx.x < Stride)
				{
					SharedSum[threadIdx.x] += SharedSum[threadIdx.x + Stride];
				}
				__syncthreads();
			}
			if (threadIdx.x == 0 && SharedSum[0] != 0.0)
			{
				atomicAdd(OutPAp, SharedSum[0]);
			}
		}

		__global__ void DotRZKernel(const uint8_t* CellType, const float* R, const float* Z,
			double* OutDot, int Count)
		{
			__shared__ double SharedSum[256];
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			double Val = 0.0;
			if (Id < Count && CellType[Id] == kCellFluid)
			{
				Val = (double)R[Id] * (double)Z[Id];
			}
			SharedSum[threadIdx.x] = Val;
			__syncthreads();
			for (int Stride = 128; Stride > 0; Stride >>= 1)
			{
				if (threadIdx.x < Stride)
				{
					SharedSum[threadIdx.x] += SharedSum[threadIdx.x + Stride];
				}
				__syncthreads();
			}
			if (threadIdx.x == 0 && SharedSum[0] != 0.0)
			{
				atomicAdd(OutDot, SharedSum[0]);
			}
		}

		// Device scalars: [0]=rzOld, [1]=rzNew, [2]=pAp, [3]=alpha, [4]=beta
		__global__ void ComputeAlphaKernel(double* Scalars)
		{
			double RzOld = Scalars[0];
			double PAp = Scalars[2];
			Scalars[3] = (PAp > 1.0e-20 && RzOld > 1.0e-20) ? (RzOld / PAp) : 0.0;
		}

		__global__ void ComputeBetaKernel(double* Scalars)
		{
			double RzOld = Scalars[0];
			double RzNew = Scalars[1];
			Scalars[4] = (RzOld > 1.0e-20 && RzNew > 1.0e-20) ? (RzNew / RzOld) : 0.0;
			Scalars[0] = RzNew;
		}

		__global__ void UpdateXRKernel(const uint8_t* CellType, float* X, float* R,
			const float* P, const float* Ap, const double* Scalars, int Count)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id < Count && CellType[Id] == kCellFluid)
			{
				const float Alpha = (float)Scalars[3];
				X[Id] += Alpha * P[Id];
				R[Id] -= Alpha * Ap[Id];
			}
		}

		__global__ void UpdateSearchKernel(const uint8_t* CellType, float* P,
			const float* Z, const double* Scalars, int Count)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id < Count && CellType[Id] == kCellFluid)
			{
				const float Beta = (float)Scalars[4];
				P[Id] = Z[Id] + Beta * P[Id];
			}
		}

		__global__ void ProjectUKernel(float* U, uint8_t* ValidU, const float* Pressure,
			const uint8_t* CellType, int NX, int NY, int NZ, float InvDX)
		{
			const int Total = (NX + 1) * NY * NZ;
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Total)
			{
				return;
			}
			const int X = Id % (NX + 1);
			const int Y = (Id / (NX + 1)) % NY;
			const int Z = Id / ((NX + 1) * NY);
			if (X == 0 || X == NX)
			{
				ValidU[Id] = 1;
				return;
			}
			const int L = CellIdx(X - 1, Y, Z, NX, NY);
			const int R = CellIdx(X, Y, Z, NX, NY);
			const uint8_t LT = CellType[L];
			const uint8_t RT = CellType[R];
			if (LT == kCellSolid || RT == kCellSolid)
			{
				ValidU[Id] = (LT == kCellFluid || RT == kCellFluid) ? 1 : 0;
				return;
			}
			if (LT == kCellFluid || RT == kCellFluid)
			{
				float PL = LT == kCellFluid ? Pressure[L] : 0.0f;
				float PR = RT == kCellFluid ? Pressure[R] : 0.0f;
				U[Id] -= (PR - PL) * InvDX;
				ValidU[Id] = 1;
			}
			else
			{
				ValidU[Id] = 0;
			}
		}

		__global__ void ProjectVKernel(float* V, uint8_t* ValidV, const float* Pressure,
			const uint8_t* CellType, int NX, int NY, int NZ, float InvDY, int OpenTop)
		{
			const int Total = NX * (NY + 1) * NZ;
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Total)
			{
				return;
			}
			const int X = Id % NX;
			const int Y = (Id / NX) % (NY + 1);
			const int Z = Id / (NX * (NY + 1));
			if (Y == 0 || (OpenTop == 0 && Y == NY))
			{
				ValidV[Id] = 1;
				return;
			}
			if (Y == NY)
			{
				int B = CellIdx(X, NY - 1, Z, NX, NY);
				if (CellType[B] == kCellFluid)
				{
					V[Id] += Pressure[B] * InvDY;
					ValidV[Id] = 1;
				}
				return;
			}
			const int B = CellIdx(X, Y - 1, Z, NX, NY);
			const int T = CellIdx(X, Y, Z, NX, NY);
			const uint8_t BT = CellType[B];
			const uint8_t TT = CellType[T];
			if (BT == kCellSolid || TT == kCellSolid)
			{
				ValidV[Id] = (BT == kCellFluid || TT == kCellFluid) ? 1 : 0;
				return;
			}
			if (BT == kCellFluid || TT == kCellFluid)
			{
				float PB = BT == kCellFluid ? Pressure[B] : 0.0f;
				float PT = TT == kCellFluid ? Pressure[T] : 0.0f;
				V[Id] -= (PT - PB) * InvDY;
				ValidV[Id] = 1;
			}
			else
			{
				ValidV[Id] = 0;
			}
		}

		__global__ void ProjectWKernel(float* W, uint8_t* ValidW, const float* Pressure,
			const uint8_t* CellType, int NX, int NY, int NZ, float InvDZ)
		{
			const int Total = NX * NY * (NZ + 1);
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Total)
			{
				return;
			}
			const int X = Id % NX;
			const int Y = (Id / NX) % NY;
			const int Z = Id / (NX * NY);
			if (Z == 0 || Z == NZ)
			{
				ValidW[Id] = 1;
				return;
			}
			const int B = CellIdx(X, Y, Z - 1, NX, NY);
			const int F = CellIdx(X, Y, Z, NX, NY);
			const uint8_t BT = CellType[B];
			const uint8_t FT = CellType[F];
			if (BT == kCellSolid || FT == kCellSolid)
			{
				ValidW[Id] = (BT == kCellFluid || FT == kCellFluid) ? 1 : 0;
				return;
			}
			if (BT == kCellFluid || FT == kCellFluid)
			{
				float PB = BT == kCellFluid ? Pressure[B] : 0.0f;
				float PF = FT == kCellFluid ? Pressure[F] : 0.0f;
				W[Id] -= (PF - PB) * InvDZ;
				ValidW[Id] = 1;
			}
			else
			{
				ValidW[Id] = 0;
			}
		}

		__global__ void ExtrapolateFaceKernel(const float* InField, const uint8_t* InValid,
			float* OutField, uint8_t* OutValid, int DimX, int DimY, int DimZ)
		{
			const int Count = DimX * DimY * DimZ;
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Count)
			{
				return;
			}
			if (InValid[Id] != 0)
			{
				OutField[Id] = InField[Id];
				OutValid[Id] = 1;
				return;
			}
			const int Slice = DimX * DimY;
			const int X = Id % DimX;
			const int Y = (Id / DimX) % DimY;
			const int Z = Id / Slice;
			float Sum = 0.0f;
			int Nbr = 0;
			if (X > 0 && InValid[Id - 1] != 0)
			{
				Sum += InField[Id - 1];
				++Nbr;
			}
			if (X + 1 < DimX && InValid[Id + 1] != 0)
			{
				Sum += InField[Id + 1];
				++Nbr;
			}
			if (Y > 0 && InValid[Id - DimX] != 0)
			{
				Sum += InField[Id - DimX];
				++Nbr;
			}
			if (Y + 1 < DimY && InValid[Id + DimX] != 0)
			{
				Sum += InField[Id + DimX];
				++Nbr;
			}
			if (Z > 0 && InValid[Id - Slice] != 0)
			{
				Sum += InField[Id - Slice];
				++Nbr;
			}
			if (Z + 1 < DimZ && InValid[Id + Slice] != 0)
			{
				Sum += InField[Id + Slice];
				++Nbr;
			}
			if (Nbr > 0)
			{
				OutField[Id] = Sum / (float)Nbr;
				OutValid[Id] = 1;
			}
			else
			{
				OutField[Id] = 0.0f;
				OutValid[Id] = 0;
			}
		}

		__global__ void G2PAdvectCollideKernel(CudaParticle* Particles, FluidRenderParticle* RenderParticles,
			int Count, int WriteRender,
			const float* U, const float* V, const float* W,
			const float* OldU, const float* OldV, const float* OldW,
			const float* CellDensity,
			CudaVec3 BMin, CudaVec3 BMax, CudaVec3 InvCell, int NX, int NY, int NZ,
			float Dt, CudaVec3 LocalGravity, float FlipRatio, float InvTarget,
			float FoamDecayFactor, float WallMargin, float ObsMargin,
			float Restitution, float TangentialKeep, float WallFilmDrag, float ViscDamp,
			int OpenTop, const CudaObstacle* Obstacles, int ObsCount)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Count)
			{
				return;
			}
			CudaParticle P = Particles[Id];
			CudaVec3 Pos = MakeVec3(P.px, P.py, P.pz);
			CudaVec3 Vel = MakeVec3(P.vx, P.vy, P.vz);

			CudaVec3 NewG = MakeVec3(
				SampleU(U, Pos, BMin, InvCell, NX, NY, NZ),
				SampleV(V, Pos, BMin, InvCell, NX, NY, NZ),
				SampleW(W, Pos, BMin, InvCell, NX, NY, NZ));
			CudaVec3 OldG = MakeVec3(
				SampleU(OldU, Pos, BMin, InvCell, NX, NY, NZ),
				SampleV(OldV, Pos, BMin, InvCell, NX, NY, NZ),
				SampleW(OldW, Pos, BMin, InvCell, NX, NY, NZ));

			float DensityRatio = SampleCell(CellDensity, Pos, BMin, InvCell, NX, NY, NZ) * InvTarget;
			P.density = DensityRatio;

			const bool Airborne = DensityRatio < 0.14f;
			CudaVec3 NextVel = Vel;
			if (Airborne)
			{
				NextVel = Add3(Vel, Scale3(LocalGravity, Dt));
			}
			else
			{
				CudaVec3 FlipVel = Add3(Vel, Sub3(NewG, OldG));
				NextVel = Add3(Scale3(NewG, 1.0f - FlipRatio), Scale3(FlipVel, FlipRatio));
				if (ViscDamp < 1.0f)
				{
					NextVel = Add3(NewG, Scale3(Sub3(NextVel, NewG), ViscDamp));
				}
			}

			float SpeedSq = Dot3(NextVel, NextVel);
			const float MaxSpeed = 28.0f;
			if (SpeedSq > MaxSpeed * MaxSpeed)
			{
				NextVel = Scale3(NextVel, MaxSpeed / sqrtf(SpeedSq));
				SpeedSq = MaxSpeed * MaxSpeed;
			}
			const float Speed = sqrtf(SpeedSq);

			// Foam generation & decay (energetic breaking crests, splashes, and airborne spray)
			float SurfaceWeight = ClampF((0.74f - DensityRatio) * 2.2f, 0.0f, 1.0f);
			CudaVec3 DiffV = Sub3(NextVel, NewG);
			float VelDiff = sqrtf(Dot3(DiffV, DiffV));
			float GenFoam = SurfaceWeight * ClampF((Speed - 2.45f) * 0.36f, 0.0f, 1.0f)
				+ ClampF((VelDiff - 1.35f) * 0.45f, 0.0f, 0.85f) * (0.30f + 0.70f * SurfaceWeight);
			if (Airborne && Speed > 1.2f)
			{
				GenFoam = fmaxf(GenFoam, 0.72f);
			}
			float Foam = ClampF(fmaxf(P.foam * FoamDecayFactor, GenFoam), 0.0f, 1.0f);

			// Midpoint RK2 advection
			CudaVec3 AdvVel = NextVel;
			if (!Airborne)
			{
				CudaVec3 MidPos = Add3(Pos, Scale3(NewG, 0.5f * Dt));
				CudaVec3 MidVel = MakeVec3(
					SampleU(U, MidPos, BMin, InvCell, NX, NY, NZ),
					SampleV(V, MidPos, BMin, InvCell, NX, NY, NZ),
					SampleW(W, MidPos, BMin, InvCell, NX, NY, NZ));
				AdvVel = Add3(Scale3(MidVel, 0.70f), Scale3(NextVel, 0.30f));
			}
			Pos = Add3(Pos, Scale3(AdvVel, Dt));

			// Rigid body SDF collisions
			for (int I = 0; I < ObsCount; ++I)
			{
				CudaVec3 Normal;
				CudaVec3 SurfaceVel;
				float Sdf = EvalObstacleSDF(Obstacles[I], Pos, &Normal, &SurfaceVel);
				if (Sdf < ObsMargin)
				{
					Pos = Add3(Pos, Scale3(Normal, ObsMargin - Sdf));
					float RelVn = Dot3(Sub3(NextVel, SurfaceVel), Normal);
					if (RelVn < 0.0f)
					{
						NextVel = Sub3(NextVel, Scale3(Normal, (1.0f + Restitution) * RelVn));
						if (-RelVn > 2.4f)
						{
							Foam = fminf(1.0f, Foam + ClampF((-RelVn - 2.4f) * 0.22f, 0.0f, 0.65f));
						}
					}
				}
			}

			// Tank boundary collisions + delicate droplet wall film
			const float MinX = BMin.x + WallMargin;
			const float MinY = BMin.y + WallMargin;
			const float MinZ = BMin.z + WallMargin;
			const float MaxX = BMax.x - WallMargin;
			const float MaxY = BMax.y - WallMargin;
			const float MaxZ = BMax.z - WallMargin;
			bool TouchedSide = false;
			if (Pos.x < MinX)
			{
				Pos.x = MinX;
				if (NextVel.x < 0.0f)
				{
					NextVel.x *= -Restitution;
				}
				NextVel.y *= TangentialKeep;
				NextVel.z *= TangentialKeep;
				TouchedSide = true;
			}
			else if (Pos.x > MaxX)
			{
				Pos.x = MaxX;
				if (NextVel.x > 0.0f)
				{
					NextVel.x *= -Restitution;
				}
				NextVel.y *= TangentialKeep;
				NextVel.z *= TangentialKeep;
				TouchedSide = true;
			}
			if (Pos.y < MinY)
			{
				Pos.y = MinY;
				if (NextVel.y < 0.0f)
				{
					NextVel.y *= -Restitution;
				}
				NextVel.x *= TangentialKeep;
				NextVel.z *= TangentialKeep;
			}
			else if (OpenTop == 0 && Pos.y > MaxY)
			{
				Pos.y = MaxY;
				if (NextVel.y > 0.0f)
				{
					NextVel.y *= -Restitution;
				}
				NextVel.x *= TangentialKeep;
				NextVel.z *= TangentialKeep;
			}
			if (Pos.z < MinZ)
			{
				Pos.z = MinZ;
				if (NextVel.z < 0.0f)
				{
					NextVel.z *= -Restitution;
				}
				NextVel.x *= TangentialKeep;
				NextVel.y *= TangentialKeep;
				TouchedSide = true;
			}
			else if (Pos.z > MaxZ)
			{
				Pos.z = MaxZ;
				if (NextVel.z > 0.0f)
				{
					NextVel.z *= -Restitution;
				}
				NextVel.x *= TangentialKeep;
				NextVel.y *= TangentialKeep;
				TouchedSide = true;
			}
			if (TouchedSide && DensityRatio < 0.22f)
			{
				NextVel.y *= WallFilmDrag;
			}

			P.px = Pos.x;
			P.py = Pos.y;
			P.pz = Pos.z;
			P.vx = NextVel.x;
			P.vy = NextVel.y;
			P.vz = NextVel.z;
			P.foam = Foam;
			Particles[Id] = P;

			if (WriteRender != 0)
			{
				uint32_t FoamBits = (uint32_t)ClampF(Foam * 65535.0f, 0.0f, 65535.0f);
				uint32_t DensBits = (uint32_t)ClampF(DensityRatio * 0.5f * 65535.0f, 0.0f, 65535.0f);
				FluidRenderParticle RP;
				RP.X = Pos.x;
				RP.Y = Pos.y;
				RP.Z = Pos.z;
				RP.PackedAttr = (FoamBits & 0xffffu) | ((DensBits & 0xffffu) << 16);
				RenderParticles[Id] = RP;
			}
		}

		__global__ void InitCouplingFillKernel(const float* CellDensity, const uint8_t* CellType,
			float* OutFill, uint8_t* OutKnown, int Count, float InvTarget)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= Count)
			{
				return;
			}
			const uint8_t T = CellType[Id];
			if (T == kCellFluid)
			{
				OutFill[Id] = ClampF((CellDensity[Id] * InvTarget - 0.30f) / 0.65f, 0.0f, 1.0f);
				OutKnown[Id] = 1;
			}
			else if (T == kCellAir)
			{
				OutFill[Id] = 0.0f;
				OutKnown[Id] = 1;
			}
			else
			{
				OutFill[Id] = 0.0f;
				OutKnown[Id] = 0;
			}
		}

		// Horizontally floods surrounding fluid occupancy into SOLID rigid-body cells
		// so Archimedes buoyancy reads exact displaced water volume below the waterline.
		__global__ void FloodSolidFillKernel(const uint8_t* CellType, const float* InFill, const uint8_t* InKnown,
			float* OutFill, uint8_t* OutKnown, int NX, int NY, int NZ)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= NX * NY * NZ)
			{
				return;
			}
			if (CellType[Id] != kCellSolid)
			{
				OutFill[Id] = InFill[Id];
				OutKnown[Id] = 1;
				return;
			}
			const int Slice = NX * NY;
			const int X = Id % NX;
			const int Y = (Id / NX) % NY;
			const int Z = Id / Slice;
			float Sum = 0.0f;
			int Nbr = 0;
			if (X > 0 && InKnown[Id - 1] != 0)
			{
				Sum += InFill[Id - 1];
				++Nbr;
			}
			if (X + 1 < NX && InKnown[Id + 1] != 0)
			{
				Sum += InFill[Id + 1];
				++Nbr;
			}
			if (Z > 0 && InKnown[Id - Slice] != 0)
			{
				Sum += InFill[Id - Slice];
				++Nbr;
			}
			if (Z + 1 < NZ && InKnown[Id + Slice] != 0)
			{
				Sum += InFill[Id + Slice];
				++Nbr;
			}
			if (Nbr == 0)
			{
				if (Y + 1 < NY && InKnown[Id + NX] != 0)
				{
					Sum += InFill[Id + NX];
					++Nbr;
				}
				else if (Y > 0 && InKnown[Id - NX] != 0)
				{
					Sum += InFill[Id - NX];
					++Nbr;
				}
			}
			if (Nbr > 0)
			{
				OutFill[Id] = Sum / (float)Nbr;
				OutKnown[Id] = 1;
			}
			else
			{
				OutFill[Id] = 0.0f;
				OutKnown[Id] = 0;
			}
		}

		__global__ void DownsampleCouplingKernel(const float* FloodedFill, const uint8_t* CellType,
			const float* U, const float* V, const float* W,
			float* CouplingDensity, Vector3* CouplingVelocity,
			int NX, int NY, int NZ, int CX, int CY, int CZ, float RestDensity)
		{
			const int Id = blockIdx.x * blockDim.x + threadIdx.x;
			if (Id >= CX * CY * CZ)
			{
				return;
			}
			const int X = Id % CX;
			const int Y = (Id / CX) % CY;
			const int Z = Id / (CX * CY);
			float SumD = 0.0f;
			float SumU = 0.0f;
			float SumV = 0.0f;
			float SumW = 0.0f;
			float VelWeightSum = 0.0f;
			int Samples = 0;
			for (int DZ = 0; DZ < 2; ++DZ)
			{
				int FZ = Z * 2 + DZ < NZ ? Z * 2 + DZ : NZ - 1;
				for (int DY = 0; DY < 2; ++DY)
				{
					int FY = Y * 2 + DY < NY ? Y * 2 + DY : NY - 1;
					for (int DX = 0; DX < 2; ++DX)
					{
						int FX = X * 2 + DX < NX ? X * 2 + DX : NX - 1;
						const int CIdx = CellIdx(FX, FY, FZ, NX, NY);
						const float Fill = ClampF(FloodedFill[CIdx], 0.0f, 1.0f);
						SumD += Fill * RestDensity;
						const float VelW = CellType[CIdx] == kCellSolid ? 0.2f : 1.0f;
						SumU += VelW * 0.5f * (U[UIdx(FX, FY, FZ, NX, NY)] + U[UIdx(FX + 1, FY, FZ, NX, NY)]);
						SumV += VelW * 0.5f * (V[VIdx(FX, FY, FZ, NX, NY)] + V[VIdx(FX, FY + 1, FZ, NX, NY)]);
						SumW += VelW * 0.5f * (W[WIdx(FX, FY, FZ, NX, NY)] + W[WIdx(FX, FY, FZ + 1, NX, NY)]);
						VelWeightSum += VelW;
						++Samples;
					}
				}
			}
			float InvS = Samples > 0 ? (1.0f / (float)Samples) : 0.0f;
			float InvVelW = VelWeightSum > 1.0e-6f ? (1.0f / VelWeightSum) : 0.0f;
			CouplingDensity[Id] = SumD * InvS;
			CouplingVelocity[Id].x = SumU * InvVelW;
			CouplingVelocity[Id].y = SumV * InvVelW;
			CouplingVelocity[Id].z = SumW * InvVelW;
		}

		void CheckCuda(cudaError_t Status)
		{
			if (Status != cudaSuccess)
			{
				throw std::runtime_error(cudaGetErrorString(Status));
			}
		}

		template <class T>
		struct DeviceBuffer
		{
			T* Data = nullptr;
			size_t Capacity = 0;

			~DeviceBuffer()
			{
				Release();
			}

			void Release()
			{
				if (Data != nullptr)
				{
					cudaFree(Data);
					Data = nullptr;
					Capacity = 0;
				}
			}

			void Reserve(size_t Count)
			{
				if (Count <= Capacity)
				{
					return;
				}
				T* Next = nullptr;
				CheckCuda(cudaMalloc((void**)&Next, Count * sizeof(T)));
				if (Data != nullptr)
				{
					cudaFree(Data);
				}
				Data = Next;
				Capacity = Count;
			}
		};

		template <class T>
		struct PinnedHostBuffer
		{
			T* Data = nullptr;
			size_t Capacity = 0;

			~PinnedHostBuffer()
			{
				Release();
			}

			void Release()
			{
				if (Data != nullptr)
				{
					cudaFreeHost(Data);
					Data = nullptr;
					Capacity = 0;
				}
			}

			void Reserve(size_t Count)
			{
				if (Count <= Capacity)
				{
					return;
				}
				T* Next = nullptr;
				CheckCuda(cudaMallocHost((void**)&Next, Count * sizeof(T)));
				if (Data != nullptr)
				{
					cudaFreeHost(Data);
				}
				Data = Next;
				Capacity = Count;
			}
		};

		int FindCudaFluidDevice()
		{
			static const int Device = []()
			{
				int Count = 0;
				if (cudaGetDeviceCount(&Count) != cudaSuccess)
				{
					return -1;
				}
				for (int I = 0; I < Count; ++I)
				{
					cudaDeviceProp Prop = {};
					if (cudaGetDeviceProperties(&Prop, I) == cudaSuccess && Prop.major >= 6)
					{
						return I;
					}
				}
				return -1;
			}();
			return Device;
		}

		class CUDAFluidFlip final : public FluidFlipGPUBackend
		{
		public:
			~CUDAFluidFlip() override
			{
				if (m_Stream != nullptr)
				{
					cudaStreamSynchronize(m_Stream);
					cudaStreamDestroy(m_Stream);
					m_Stream = nullptr;
				}
			}

			bool Initialize(const FluidFlipGridParams& Params, std::string& Error) override
			{
				try
				{
					const int Device = FindCudaFluidDevice();
					if (Device < 0)
					{
						Error = "No compatible CUDA device (SM 6.0+)";
						return false;
					}
					CheckCuda(cudaSetDevice(Device));
					if (m_Stream == nullptr)
					{
						CheckCuda(cudaStreamCreateWithFlags(&m_Stream, cudaStreamNonBlocking));
					}

					m_Grid = Params;
					const size_t NX = (size_t)Params.Resolution.x;
					const size_t NY = (size_t)Params.Resolution.y;
					const size_t NZ = (size_t)Params.Resolution.z;
					const size_t CellCount = NX * NY * NZ;
					const size_t UCount = (NX + 1) * NY * NZ;
					const size_t VCount = NX * (NY + 1) * NZ;
					const size_t WCount = NX * NY * (NZ + 1);
					const size_t MaxFace = std::max(UCount, std::max(VCount, WCount));

					m_U.Reserve(UCount);
					m_V.Reserve(VCount);
					m_W.Reserve(WCount);
					m_OldU.Reserve(UCount);
					m_OldV.Reserve(VCount);
					m_OldW.Reserve(WCount);
					m_WeightU.Reserve(UCount);
					m_WeightV.Reserve(VCount);
					m_WeightW.Reserve(WCount);
					m_ValidU.Reserve(UCount);
					m_ValidV.Reserve(VCount);
					m_ValidW.Reserve(WCount);
					m_FaceScratch.Reserve(MaxFace);
					m_ValidScratch.Reserve(MaxFace);
					m_CellDensity.Reserve(CellCount);
					m_Pressure.Reserve(CellCount);
					m_CgR.Reserve(CellCount);
					m_CgP.Reserve(CellCount);
					m_CgAp.Reserve(CellCount);
					m_Scalars.Reserve(8);

					m_NumLevels = 0;
					Vector3i Res = Params.Resolution;
					Vector3 Cell = Params.CellSize;
					for (int L = 0; L < 4; ++L)
					{
						m_LevelRes[L] = Res;
						m_LevelCell[L] = Cell;
						const size_t LCount = (size_t)Res.x * (size_t)Res.y * (size_t)Res.z;
						m_LevelType[L].Reserve(LCount);
						m_LevelP[L].Reserve(LCount);
						m_LevelRhs[L].Reserve(LCount);
						++m_NumLevels;
						if (Res.x < 8 || Res.y < 8 || Res.z < 8
							|| (Res.x % 2) != 0 || (Res.y % 2) != 0 || (Res.z % 2) != 0)
						{
							break;
						}
						Res = Vector3i(Res.x / 2, Res.y / 2, Res.z / 2);
						Cell = Cell * 2.0f;
					}

					m_CouplingRes = Vector3i(
						std::max(1, Params.Resolution.x / 2),
						std::max(1, Params.Resolution.y / 2),
						std::max(1, Params.Resolution.z / 2));
					const size_t CouplingCount = (size_t)m_CouplingRes.x * (size_t)m_CouplingRes.y * (size_t)m_CouplingRes.z;
					m_CouplingDensity.Reserve(CouplingCount);
					m_CouplingVelocity.Reserve(CouplingCount);
					m_KnownA.Reserve(CellCount);
					m_KnownB.Reserve(CellCount);
					m_HostCouplingDensity.Reserve(CouplingCount);
					m_HostCouplingVelocity.Reserve(CouplingCount);
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					Error = Ex.what();
					return false;
				}
			}

			bool UploadParticles(const std::vector<FluidParticle>& Particles, std::string& Error) override
			{
				try
				{
					CheckCuda(cudaSetDevice(FindCudaFluidDevice()));
					m_ParticleCount = (int)Particles.size();
					if (m_ParticleCount == 0)
					{
						return true;
					}
					std::vector<CudaParticle> Packed((size_t)m_ParticleCount);
					for (size_t I = 0; I < Particles.size(); ++I)
					{
						Packed[I].px = Particles[I].Position.x;
						Packed[I].py = Particles[I].Position.y;
						Packed[I].pz = Particles[I].Position.z;
						Packed[I].foam = Particles[I].Foam;
						Packed[I].vx = Particles[I].Velocity.x;
						Packed[I].vy = Particles[I].Velocity.y;
						Packed[I].vz = Particles[I].Velocity.z;
						Packed[I].density = Particles[I].DensityRatio;
					}
					m_Particles.Reserve((size_t)m_ParticleCount);
					m_RenderParticles.Reserve((size_t)m_ParticleCount);
					m_HostRenderParticles.Reserve((size_t)m_ParticleCount);
					CheckCuda(cudaMemcpyAsync(m_Particles.Data, Packed.data(),
						(size_t)m_ParticleCount * sizeof(CudaParticle), cudaMemcpyHostToDevice, m_Stream));
					CheckCuda(cudaStreamSynchronize(m_Stream));
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					Error = Ex.what();
					return false;
				}
			}

			bool DownloadParticles(std::vector<FluidParticle>& OutParticles, std::string& Error) override
			{
				try
				{
					if (m_ParticleCount <= 0)
					{
						OutParticles.clear();
						return true;
					}
					CheckCuda(cudaSetDevice(FindCudaFluidDevice()));
					std::vector<CudaParticle> Packed((size_t)m_ParticleCount);
					CheckCuda(cudaMemcpyAsync(Packed.data(), m_Particles.Data,
						(size_t)m_ParticleCount * sizeof(CudaParticle), cudaMemcpyDeviceToHost, m_Stream));
					CheckCuda(cudaStreamSynchronize(m_Stream));
					const float S = m_Grid.ParticleSpacing;
					const float Mass = m_Grid.RestDensity * S * S * S;
					OutParticles.resize((size_t)m_ParticleCount);
					for (size_t I = 0; I < Packed.size(); ++I)
					{
						OutParticles[I].Position = Vector3(Packed[I].px, Packed[I].py, Packed[I].pz);
						OutParticles[I].Velocity = Vector3(Packed[I].vx, Packed[I].vy, Packed[I].vz);
						OutParticles[I].Foam = Packed[I].foam;
						OutParticles[I].DensityRatio = Packed[I].density;
						OutParticles[I].Density = Packed[I].density * m_Grid.RestDensity;
						OutParticles[I].Mass = Mass;
					}
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					Error = Ex.what();
					return false;
				}
			}

			bool Step(const FluidFlipStepParams& Params,
				const std::vector<FluidFlipLocalObstacle>& Obstacles,
				const std::vector<FluidFlipImpulse>& Impulses,
				std::vector<FluidRenderParticle>& OutRenderParticles,
				std::vector<float>& OutCouplingDensity,
				std::vector<Vector3>& OutCouplingVelocity,
				Vector3i& OutCouplingResolution,
				float& OutMaxDivergence,
				std::string& Error) override
			{
				try
				{
					if (m_ParticleCount <= 0)
					{
						OutRenderParticles.clear();
						return true;
					}
					CheckCuda(cudaSetDevice(FindCudaFluidDevice()));

					const int NX = m_Grid.Resolution.x;
					const int NY = m_Grid.Resolution.y;
					const int NZ = m_Grid.Resolution.z;
					const int CellCount = NX * NY * NZ;
					const int UCount = (NX + 1) * NY * NZ;
					const int VCount = NX * (NY + 1) * NZ;
					const int WCount = NX * NY * (NZ + 1);
					const CudaVec3 BMin = { m_Grid.BoundsMin.x, m_Grid.BoundsMin.y, m_Grid.BoundsMin.z };
					const CudaVec3 BMax = { m_Grid.BoundsMax.x, m_Grid.BoundsMax.y, m_Grid.BoundsMax.z };
					const CudaVec3 CellSize = { m_Grid.CellSize.x, m_Grid.CellSize.y, m_Grid.CellSize.z };
					const CudaVec3 InvCell = { 1.0f / CellSize.x, 1.0f / CellSize.y, 1.0f / CellSize.z };

					const int ObsCount = (int)Obstacles.size();
					if (ObsCount > 0)
					{
						m_Obstacles.Reserve((size_t)ObsCount);
						CheckCuda(cudaMemcpyAsync(m_Obstacles.Data, Obstacles.data(),
							(size_t)ObsCount * sizeof(CudaObstacle), cudaMemcpyHostToDevice, m_Stream));
					}
					const int ImpCount = (int)Impulses.size();
					if (ImpCount > 0)
					{
						m_Impulses.Reserve((size_t)ImpCount);
						CheckCuda(cudaMemcpyAsync(m_Impulses.Data, Impulses.data(),
							(size_t)ImpCount * sizeof(CudaImpulse), cudaMemcpyHostToDevice, m_Stream));
					}

					const int ParticleBlocks = (m_ParticleCount + 255) / 256;
					const int CellBlocks = (CellCount + 255) / 256;
					const int UBlocks = (UCount + 255) / 256;
					const int VBlocks = (VCount + 255) / 256;
					const int WBlocks = (WCount + 255) / 256;
					const float InvTarget = 1.0f / std::max(m_Grid.TargetParticlesPerCell, 1.0f);
					const float Dt = Params.DeltaTime;
					const int OpenTop = Params.OpenTopBoundary ? 1 : 0;
					const float WX0 = InvCell.x * InvCell.x;
					const float WY0 = InvCell.y * InvCell.y;
					const float WZ0 = InvCell.z * InvCell.z;
					const float WallMargin = 0.25f * m_Grid.ParticleSpacing;
					const float ObsMargin = 0.25f * std::min(CellSize.x, std::min(CellSize.y, CellSize.z));
					const float TangentialKeep = std::max(0.0f, std::min(1.0f, 1.0f - Params.BoundaryFriction));
					const float WallFilmDrag = std::max(0.4f, std::min(1.0f, 1.0f - Params.WallAdhesion * Dt * 8.0f));
					const float FoamDecayFactor = std::exp(-Dt * Params.FoamDecay);
					const float KinematicVisc = Params.DynamicViscosity / m_Grid.RestDensity;
					const float ViscDamp = KinematicVisc > 1.0e-4f ? std::exp(-KinematicVisc * Dt * 25.0f) : 1.0f;
					const CudaVec3 LocalGravity = { Params.LocalGravity.x, Params.LocalGravity.y, Params.LocalGravity.z };
					const CudaVec3 PivotLocal = { Params.PivotLocal.x, Params.PivotLocal.y, Params.PivotLocal.z };
					const float InvSubsteps = 1.0f / (float)std::max(1, Params.Substeps);
					const CudaVec3 SubAngular = {
						Params.AngularVelocity.x * InvSubsteps,
						Params.AngularVelocity.y * InvSubsteps,
						Params.AngularVelocity.z * InvSubsteps
					};

					const int PcgIterations = std::max(3, std::min(Params.PressureIterations, 5));

					for (int Sub = 0; Sub < Params.Substeps; ++Sub)
					{
						const int SubImpCount = (Sub == 0) ? ImpCount : 0;
						if (SubImpCount > 0 || (SubAngular.x * SubAngular.x + SubAngular.y * SubAngular.y + SubAngular.z * SubAngular.z) > 1.0e-8f)
						{
							ApplyImpulsesAndInertiaKernel<<<ParticleBlocks, 256, 0, m_Stream>>>(
								m_Particles.Data, m_ParticleCount, SubAngular, PivotLocal,
								SubImpCount > 0 ? m_Impulses.Data : nullptr, SubImpCount);
						}

						// Clear grid
						CheckCuda(cudaMemsetAsync(m_U.Data, 0, (size_t)UCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_V.Data, 0, (size_t)VCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_W.Data, 0, (size_t)WCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_WeightU.Data, 0, (size_t)UCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_WeightV.Data, 0, (size_t)VCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_WeightW.Data, 0, (size_t)WCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_CellDensity.Data, 0, (size_t)CellCount * sizeof(float), m_Stream));
						CheckCuda(cudaMemsetAsync(m_LevelType[0].Data, 0, (size_t)CellCount * sizeof(uint8_t), m_Stream));

						// P2G
						P2GKernel<<<ParticleBlocks, 256, 0, m_Stream>>>(
							m_Particles.Data, m_ParticleCount, BMin, InvCell, NX, NY, NZ,
							m_U.Data, m_WeightU.Data, m_V.Data, m_WeightV.Data, m_W.Data, m_WeightW.Data,
							m_CellDensity.Data, m_LevelType[0].Data);

						if (ObsCount > 0)
						{
							MarkSolidCellsKernel<<<CellBlocks, 256, 0, m_Stream>>>(
								m_LevelType[0].Data, BMin, CellSize, NX, NY, NZ, m_Obstacles.Data, ObsCount);
						}

						NormalizeAndApplyForcesUKernel<<<UBlocks, 256, 0, m_Stream>>>(
							m_U.Data, m_OldU.Data, m_WeightU.Data, m_ValidU.Data, m_LevelType[0].Data,
							BMin, CellSize, NX, NY, NZ, LocalGravity.x * Dt,
							ObsCount > 0 ? m_Obstacles.Data : nullptr, ObsCount);
						NormalizeAndApplyForcesVKernel<<<VBlocks, 256, 0, m_Stream>>>(
							m_V.Data, m_OldV.Data, m_WeightV.Data, m_ValidV.Data, m_LevelType[0].Data,
							BMin, CellSize, NX, NY, NZ, LocalGravity.y * Dt, OpenTop,
							ObsCount > 0 ? m_Obstacles.Data : nullptr, ObsCount);
						NormalizeAndApplyForcesWKernel<<<WBlocks, 256, 0, m_Stream>>>(
							m_W.Data, m_OldW.Data, m_WeightW.Data, m_ValidW.Data, m_LevelType[0].Data,
							BMin, CellSize, NX, NY, NZ, LocalGravity.z * Dt,
							ObsCount > 0 ? m_Obstacles.Data : nullptr, ObsCount);

						// Divergence + density preservation RHS
						ComputeDivergenceKernel<<<CellBlocks, 256, 0, m_Stream>>>(
							m_U.Data, m_V.Data, m_W.Data, m_CellDensity.Data, m_LevelType[0].Data,
							m_CgR.Data, m_Pressure.Data, NX, NY, NZ, InvCell, InvTarget,
							Params.DensityCorrectionStiffness / std::max(Dt, 1.0e-5f));

						// Coarsen multigrid cell types
						for (int L = 1; L < m_NumLevels; ++L)
						{
							const int CCount = m_LevelRes[L].x * m_LevelRes[L].y * m_LevelRes[L].z;
							CoarsenCellTypeKernel<<<(CCount + 255) / 256, 256, 0, m_Stream>>>(
								m_LevelType[L - 1].Data, m_LevelType[L].Data,
								m_LevelRes[L - 1].x, m_LevelRes[L - 1].y,
								m_LevelRes[L].x, m_LevelRes[L].y, m_LevelRes[L].z);
						}

						// Zero-sync GPU MGPCG solve
						RunVCycle(m_CgR.Data, OpenTop);
						CheckCuda(cudaMemcpyAsync(m_CgP.Data, m_LevelP[0].Data,
							(size_t)CellCount * sizeof(float), cudaMemcpyDeviceToDevice, m_Stream));
						CheckCuda(cudaMemsetAsync(m_Scalars.Data, 0, 8 * sizeof(double), m_Stream));
						DotRZKernel<<<CellBlocks, 256, 0, m_Stream>>>(
							m_LevelType[0].Data, m_CgR.Data, m_LevelP[0].Data, &m_Scalars.Data[0], CellCount);

						for (int Iter = 0; Iter < PcgIterations; ++Iter)
						{
							CheckCuda(cudaMemsetAsync(&m_Scalars.Data[2], 0, sizeof(double), m_Stream));
							ApplyAAndDotKernel<<<CellBlocks, 256, 0, m_Stream>>>(
								m_LevelType[0].Data, m_CgP.Data, m_CgAp.Data, &m_Scalars.Data[2],
								NX, NY, NZ, WX0, WY0, WZ0, OpenTop);
							ComputeAlphaKernel<<<1, 1, 0, m_Stream>>>(m_Scalars.Data);
							UpdateXRKernel<<<CellBlocks, 256, 0, m_Stream>>>(
								m_LevelType[0].Data, m_Pressure.Data, m_CgR.Data,
								m_CgP.Data, m_CgAp.Data, m_Scalars.Data, CellCount);

							if (Iter + 1 < PcgIterations)
							{
								RunVCycle(m_CgR.Data, OpenTop);
								CheckCuda(cudaMemsetAsync(&m_Scalars.Data[1], 0, sizeof(double), m_Stream));
								DotRZKernel<<<CellBlocks, 256, 0, m_Stream>>>(
									m_LevelType[0].Data, m_CgR.Data, m_LevelP[0].Data, &m_Scalars.Data[1], CellCount);
								ComputeBetaKernel<<<1, 1, 0, m_Stream>>>(m_Scalars.Data);
								UpdateSearchKernel<<<CellBlocks, 256, 0, m_Stream>>>(
									m_LevelType[0].Data, m_CgP.Data, m_LevelP[0].Data, m_Scalars.Data, CellCount);
							}
						}

						// Project velocities
						ProjectUKernel<<<UBlocks, 256, 0, m_Stream>>>(
							m_U.Data, m_ValidU.Data, m_Pressure.Data, m_LevelType[0].Data, NX, NY, NZ, InvCell.x);
						ProjectVKernel<<<VBlocks, 256, 0, m_Stream>>>(
							m_V.Data, m_ValidV.Data, m_Pressure.Data, m_LevelType[0].Data, NX, NY, NZ, InvCell.y, OpenTop);
						ProjectWKernel<<<WBlocks, 256, 0, m_Stream>>>(
							m_W.Data, m_ValidW.Data, m_Pressure.Data, m_LevelType[0].Data, NX, NY, NZ, InvCell.z);

						// Extrapolate velocities into air (4 layers)
						ExtrapolateDeviceArray(m_U, m_ValidU, NX + 1, NY, NZ, 4);
						ExtrapolateDeviceArray(m_V, m_ValidV, NX, NY + 1, NZ, 4);
						ExtrapolateDeviceArray(m_W, m_ValidW, NX, NY, NZ + 1, 4);

						// G2P + RK2 Advect + Collide (+ pack render particles on final substep)
						const int WriteRender = (Sub + 1 == Params.Substeps) ? 1 : 0;
						G2PAdvectCollideKernel<<<ParticleBlocks, 256, 0, m_Stream>>>(
							m_Particles.Data, m_RenderParticles.Data, m_ParticleCount, WriteRender,
							m_U.Data, m_V.Data, m_W.Data, m_OldU.Data, m_OldV.Data, m_OldW.Data,
							m_CellDensity.Data, BMin, BMax, InvCell, NX, NY, NZ,
							Dt, LocalGravity, Params.FlipRatio, InvTarget,
							FoamDecayFactor, WallMargin, ObsMargin, Params.BoundaryRestitution,
							TangentialKeep, WallFilmDrag, ViscDamp, OpenTop,
							ObsCount > 0 ? m_Obstacles.Data : nullptr, ObsCount);
					}

					// Flood fluid occupancy across SOLID rigid-body cells for exact Archimedes buoyancy
					InitCouplingFillKernel<<<CellBlocks, 256, 0, m_Stream>>>(
						m_CellDensity.Data, m_LevelType[0].Data, m_CgR.Data, m_KnownA.Data, CellCount, InvTarget);
					float* FillSrc = m_CgR.Data;
					float* FillDst = m_CgP.Data;
					uint8_t* KnownSrc = m_KnownA.Data;
					uint8_t* KnownDst = m_KnownB.Data;
					if (ObsCount > 0)
					{
						for (int Pass = 0; Pass < 10; ++Pass)
						{
							FloodSolidFillKernel<<<CellBlocks, 256, 0, m_Stream>>>(
								m_LevelType[0].Data, FillSrc, KnownSrc, FillDst, KnownDst, NX, NY, NZ);
							std::swap(FillSrc, FillDst);
							std::swap(KnownSrc, KnownDst);
						}
					}

					// Downsample coupling grid for FluidRigidCoupling
					const int CouplingCount = m_CouplingRes.x * m_CouplingRes.y * m_CouplingRes.z;
					DownsampleCouplingKernel<<<(CouplingCount + 255) / 256, 256, 0, m_Stream>>>(
						FillSrc, m_LevelType[0].Data, m_U.Data, m_V.Data, m_W.Data,
						m_CouplingDensity.Data, m_CouplingVelocity.Data,
						NX, NY, NZ, m_CouplingRes.x, m_CouplingRes.y, m_CouplingRes.z,
						m_Grid.RestDensity);

					CheckCuda(cudaGetLastError());

					m_HostRenderParticles.Reserve((size_t)m_ParticleCount);
					m_HostCouplingDensity.Reserve((size_t)CouplingCount);
					m_HostCouplingVelocity.Reserve((size_t)CouplingCount);
					CheckCuda(cudaMemcpyAsync(m_HostRenderParticles.Data, m_RenderParticles.Data,
						(size_t)m_ParticleCount * sizeof(FluidRenderParticle), cudaMemcpyDeviceToHost, m_Stream));
					CheckCuda(cudaMemcpyAsync(m_HostCouplingDensity.Data, m_CouplingDensity.Data,
						(size_t)CouplingCount * sizeof(float), cudaMemcpyDeviceToHost, m_Stream));
					CheckCuda(cudaMemcpyAsync(m_HostCouplingVelocity.Data, m_CouplingVelocity.Data,
						(size_t)CouplingCount * sizeof(Vector3), cudaMemcpyDeviceToHost, m_Stream));
					CheckCuda(cudaStreamSynchronize(m_Stream));

					OutRenderParticles.resize((size_t)m_ParticleCount);
					OutCouplingDensity.resize((size_t)CouplingCount);
					OutCouplingVelocity.resize((size_t)CouplingCount);
					OutCouplingResolution = m_CouplingRes;
					std::memcpy(OutRenderParticles.data(), m_HostRenderParticles.Data,
						(size_t)m_ParticleCount * sizeof(FluidRenderParticle));
					std::memcpy(OutCouplingDensity.data(), m_HostCouplingDensity.Data,
						(size_t)CouplingCount * sizeof(float));
					std::memcpy(OutCouplingVelocity.data(), m_HostCouplingVelocity.Data,
						(size_t)CouplingCount * sizeof(Vector3));

					OutMaxDivergence = 0.0f;
					Error.clear();
					return true;
				}
				catch (const std::exception& Ex)
				{
					if (m_Stream != nullptr)
					{
						cudaStreamSynchronize(m_Stream);
					}
					Error = Ex.what();
					return false;
				}
			}

		private:
			void RunVCycle(const float* FineRhs, int OpenTop)
			{
				const size_t FineCount = (size_t)m_LevelRes[0].x * (size_t)m_LevelRes[0].y * (size_t)m_LevelRes[0].z;
				CheckCuda(cudaMemcpyAsync(m_LevelRhs[0].Data, FineRhs,
					FineCount * sizeof(float), cudaMemcpyDeviceToDevice, m_Stream));
				CheckCuda(cudaMemsetAsync(m_LevelP[0].Data, 0, FineCount * sizeof(float), m_Stream));

				// Downward
				for (int L = 0; L + 1 < m_NumLevels; ++L)
				{
					const int LX = m_LevelRes[L].x;
					const int LY = m_LevelRes[L].y;
					const int LZ = m_LevelRes[L].z;
					const int LBlocks = (LX * LY * LZ + 255) / 256;
					const float WX = 1.0f / (m_LevelCell[L].x * m_LevelCell[L].x);
					const float WY = 1.0f / (m_LevelCell[L].y * m_LevelCell[L].y);
					const float WZ = 1.0f / (m_LevelCell[L].z * m_LevelCell[L].z);
					for (int S = 0; S < 2; ++S)
					{
						SmoothRedBlackKernel<<<LBlocks, 256, 0, m_Stream>>>(
							m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
							LX, LY, LZ, WX, WY, WZ, OpenTop, 0);
						SmoothRedBlackKernel<<<LBlocks, 256, 0, m_Stream>>>(
							m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
							LX, LY, LZ, WX, WY, WZ, OpenTop, 1);
					}

					const int CX = m_LevelRes[L + 1].x;
					const int CY = m_LevelRes[L + 1].y;
					const int CZ = m_LevelRes[L + 1].z;
					const int CBlocks = (CX * CY * CZ + 255) / 256;
					ComputeResidualAndRestrictKernel<<<CBlocks, 256, 0, m_Stream>>>(
						m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
						m_LevelType[L + 1].Data, m_LevelRhs[L + 1].Data, m_LevelP[L + 1].Data,
						LX, LY, LZ, CX, CY, CZ, WX, WY, WZ, OpenTop);
				}

				// Coarse solve
				{
					const int L = m_NumLevels - 1;
					const int LX = m_LevelRes[L].x;
					const int LY = m_LevelRes[L].y;
					const int LZ = m_LevelRes[L].z;
					const int LBlocks = (LX * LY * LZ + 255) / 256;
					const float WX = 1.0f / (m_LevelCell[L].x * m_LevelCell[L].x);
					const float WY = 1.0f / (m_LevelCell[L].y * m_LevelCell[L].y);
					const float WZ = 1.0f / (m_LevelCell[L].z * m_LevelCell[L].z);
					for (int S = 0; S < 12; ++S)
					{
						SmoothRedBlackKernel<<<LBlocks, 256, 0, m_Stream>>>(
							m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
							LX, LY, LZ, WX, WY, WZ, OpenTop, 0);
						SmoothRedBlackKernel<<<LBlocks, 256, 0, m_Stream>>>(
							m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
							LX, LY, LZ, WX, WY, WZ, OpenTop, 1);
					}
				}

				// Upward (reverse RB order for symmetric preconditioner)
				for (int L = m_NumLevels - 2; L >= 0; --L)
				{
					const int LX = m_LevelRes[L].x;
					const int LY = m_LevelRes[L].y;
					const int LZ = m_LevelRes[L].z;
					const int LBlocks = (LX * LY * LZ + 255) / 256;
					ProlongateAddKernel<<<LBlocks, 256, 0, m_Stream>>>(
						m_LevelType[L].Data, m_LevelP[L].Data,
						m_LevelType[L + 1].Data, m_LevelP[L + 1].Data,
						LX, LY, LZ, m_LevelRes[L + 1].x, m_LevelRes[L + 1].y);

					const float WX = 1.0f / (m_LevelCell[L].x * m_LevelCell[L].x);
					const float WY = 1.0f / (m_LevelCell[L].y * m_LevelCell[L].y);
					const float WZ = 1.0f / (m_LevelCell[L].z * m_LevelCell[L].z);
					for (int S = 0; S < 2; ++S)
					{
						SmoothRedBlackKernel<<<LBlocks, 256, 0, m_Stream>>>(
							m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
							LX, LY, LZ, WX, WY, WZ, OpenTop, 1);
						SmoothRedBlackKernel<<<LBlocks, 256, 0, m_Stream>>>(
							m_LevelType[L].Data, m_LevelRhs[L].Data, m_LevelP[L].Data,
							LX, LY, LZ, WX, WY, WZ, OpenTop, 0);
					}
				}
			}

			void ExtrapolateDeviceArray(DeviceBuffer<float>& Field, DeviceBuffer<uint8_t>& Valid,
				int DimX, int DimY, int DimZ, int Layers)
			{
				const int Count = DimX * DimY * DimZ;
				const int Blocks = (Count + 255) / 256;
				for (int Layer = 0; Layer < Layers; ++Layer)
				{
					ExtrapolateFaceKernel<<<Blocks, 256, 0, m_Stream>>>(
						Field.Data, Valid.Data, m_FaceScratch.Data, m_ValidScratch.Data, DimX, DimY, DimZ);
					std::swap(Field.Data, m_FaceScratch.Data);
					std::swap(Field.Capacity, m_FaceScratch.Capacity);
					std::swap(Valid.Data, m_ValidScratch.Data);
					std::swap(Valid.Capacity, m_ValidScratch.Capacity);
				}
			}

			FluidFlipGridParams m_Grid;
			int m_ParticleCount = 0;
			int m_NumLevels = 0;
			Vector3i m_LevelRes[4];
			Vector3 m_LevelCell[4];
			Vector3i m_CouplingRes;
			cudaStream_t m_Stream = nullptr;

			DeviceBuffer<CudaParticle> m_Particles;
			DeviceBuffer<FluidRenderParticle> m_RenderParticles;
			DeviceBuffer<CudaObstacle> m_Obstacles;
			DeviceBuffer<CudaImpulse> m_Impulses;

			DeviceBuffer<float> m_U, m_V, m_W;
			DeviceBuffer<float> m_OldU, m_OldV, m_OldW;
			DeviceBuffer<float> m_WeightU, m_WeightV, m_WeightW;
			DeviceBuffer<uint8_t> m_ValidU, m_ValidV, m_ValidW;
			DeviceBuffer<float> m_FaceScratch;
			DeviceBuffer<uint8_t> m_ValidScratch;
			DeviceBuffer<float> m_CellDensity;
			DeviceBuffer<float> m_Pressure;
			DeviceBuffer<float> m_CgR, m_CgP, m_CgAp;
			DeviceBuffer<double> m_Scalars;

			DeviceBuffer<uint8_t> m_LevelType[4];
			DeviceBuffer<float> m_LevelP[4];
			DeviceBuffer<float> m_LevelRhs[4];

			DeviceBuffer<float> m_CouplingDensity;
			DeviceBuffer<Vector3> m_CouplingVelocity;
			DeviceBuffer<uint8_t> m_KnownA;
			DeviceBuffer<uint8_t> m_KnownB;
			PinnedHostBuffer<FluidRenderParticle> m_HostRenderParticles;
			PinnedHostBuffer<float> m_HostCouplingDensity;
			PinnedHostBuffer<Vector3> m_HostCouplingVelocity;
		};
	}

	bool IsFluidCUDABackendAvailable()
	{
		int DeviceCount = 0;
		return cudaGetDeviceCount(&DeviceCount) == cudaSuccess && DeviceCount > 0;
	}

	bool ApplyFluidVelocityDeltaCUDA(const Vector3* Velocity, const Vector3* Delta,
		size_t Count, Vector3* Output)
	{
		if (Count == 0)
		{
			return true;
		}
		const size_t Bytes = Count * sizeof(Vector3);
		Vector3* DeviceVelocity = nullptr;
		Vector3* DeviceDelta = nullptr;
		Vector3* DeviceOutput = nullptr;
		bool Success = cudaMalloc(&DeviceVelocity, Bytes) == cudaSuccess
			&& cudaMalloc(&DeviceDelta, Bytes) == cudaSuccess
			&& cudaMalloc(&DeviceOutput, Bytes) == cudaSuccess;
		if (Success)
		{
			Success = cudaMemcpy(DeviceVelocity, Velocity, Bytes, cudaMemcpyHostToDevice) == cudaSuccess
				&& cudaMemcpy(DeviceDelta, Delta, Bytes, cudaMemcpyHostToDevice) == cudaSuccess;
		}
		if (Success)
		{
			ApplyVelocityDeltaKernel<<<(unsigned int)((Count + 255) / 256), 256>>>(
				DeviceVelocity, DeviceDelta, Count, DeviceOutput);
			Success = cudaGetLastError() == cudaSuccess
				&& cudaMemcpy(Output, DeviceOutput, Bytes, cudaMemcpyDeviceToHost) == cudaSuccess;
		}
		if (DeviceOutput != nullptr)
		{
			cudaFree(DeviceOutput);
		}
		if (DeviceDelta != nullptr)
		{
			cudaFree(DeviceDelta);
		}
		if (DeviceVelocity != nullptr)
		{
			cudaFree(DeviceVelocity);
		}
		return Success;
	}

	bool IsFluidFlipCUDAAvailable()
	{
		return FindCudaFluidDevice() >= 0;
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipCUDA()
	{
		return std::make_unique<CUDAFluidFlip>();
	}
}

#else

#include "FluidFlipGPU.h"

namespace Riemann
{
	bool IsFluidFlipCUDAAvailable()
	{
		return false;
	}

	std::unique_ptr<FluidFlipGPUBackend> CreateFluidFlipCUDA()
	{
		return nullptr;
	}
}

#endif
