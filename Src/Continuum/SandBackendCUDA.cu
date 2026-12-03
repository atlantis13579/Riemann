#include "SandGPUBackend.h"
#include <cuda_runtime.h>
#include <cmath>
#include <stdexcept>

namespace Riemann
{
	namespace
	{
	void Check(cudaError_t Status)
	{
	    if (Status != cudaSuccess)
		throw std::runtime_error(cudaGetErrorString(Status));
	}
		__device__ int OffsetX(int K) { return K==0 || K==4 || K==6 ? -1 : (K==1 || K==5 || K==7 ? 1 : 0); }
		__device__ int OffsetZ(int K) { return K==2 || K==4 || K==7 ? -1 : (K==3 || K==5 || K==6 ? 1 : 0); }
		__global__ void Flux(const float* Heights,const float* Limits,const float* Moisture,float* Flows,int N,float Slope,float Rate)
		{
		    const int I = blockIdx.x * blockDim.x + threadIdx.x;
		    if (I >= N * N)
			return;
		    const int X = I % N, Z = I / N;
		    const float H = Heights[I];
		    float F[8], Sum = 0;
		    for (int K = 0; K < 8; ++K)
		    {
			const int NX = X + OffsetX(K), NZ = Z + OffsetZ(K), J = NZ * N + NX;
			float Flow = 0;
			if (NX >= 0 && NX < N && NZ >= 0 && NZ < N && Heights[J] < Limits[J] - 1.e-6f)
			{
				const float Wet = fmaxf(Moisture[I], Moisture[J]);
				const float Yield = fmaxf(0.25f, 1.0f + 0.45f * Wet - 1.2f * Wet * Wet);
				const float Mobility = 1.0f - 0.7f * Wet + 1.5f * Wet * Wet * Wet * Wet;
				Flow = fmaxf(0.0f, H - Heights[J] - Slope * Yield * (K < 4 ? 1.0f : 1.41421356237f)) * Rate * Mobility;
			}
			F[K] = Flow;
			Sum += F[K];
		    }
			const float Scale=Sum>H ? H/Sum : 1;
			for (int K = 0; K < 8; ++K)
			    Flows[I * 8 + K] = F[K] * Scale;
		}
		__global__ void Gather(const float* Heights,const float* Flows,float* Next,int N)
		{
		    const int I = blockIdx.x * blockDim.x + threadIdx.x;
		    if (I >= N * N)
			return;
		    const int X = I % N, Z = I / N;
		    float H = Heights[I];
		    for (int K = 0; K < 8; ++K)
		    {
			H -= Flows[I * 8 + K];
			const int NX = X + OffsetX(K), NZ = Z + OffsetZ(K);
			if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
			    H += Flows[(NZ * N + NX) * 8 + (K ^ 1)];
		    }
			Next[I]=fmaxf(0,H);
		}
		__global__ void SeepFlux(const float* Heights,const float* Moisture,float* Flows,int N,float Rate)
		{
			const int I = blockIdx.x * blockDim.x + threadIdx.x;
			if (I >= N * N)
			{
				return;
			}
			const int X = I % N, Z = I / N;
			float Flow[8], Total = 0;
			for (int K = 0; K < 8; ++K)
			{
				const int NX = X + OffsetX(K), NZ = Z + OffsetZ(K);
				Flow[K] = 0;
				if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
				{
					const int J = NZ * N + NX;
					const float Head = Moisture[I] - Moisture[J] + 0.08f * (Heights[I] - Heights[J]);
					Flow[K] = fminf(fmaxf(0.0f, Head) * Rate, (1.0f - Moisture[J]) * 0.125f);
				}
				Total += Flow[K];
			}
			const float Scale = Total > Moisture[I] ? Moisture[I] / Total : 1.0f;
			for (int K = 0; K < 8; ++K)
			{
				Flows[I * 8 + K] = Flow[K] * Scale;
			}
		}
		__global__ void SeepGather(const float* Moisture,const float* Flows,float* Next,int N)
		{
			const int I = blockIdx.x * blockDim.x + threadIdx.x;
			if (I >= N * N)
			{
				return;
			}
			const int X = I % N, Z = I / N;
			float Water = Moisture[I];
			for (int K = 0; K < 8; ++K)
			{
				Water -= Flows[I * 8 + K];
				const int NX = X + OffsetX(K), NZ = Z + OffsetZ(K);
				if (NX >= 0 && NX < N && NZ >= 0 && NZ < N)
				{
					Water += Flows[(NZ * N + NX) * 8 + (K ^ 1)];
				}
			}
			Next[I] = Water;
		}
		class CudaSand final : public SandGPUBackend
		{
			float *m_Height=nullptr,*m_Next=nullptr,*m_Flux=nullptr,*m_Limits=nullptr;
			float *m_Moisture=nullptr,*m_NextMoisture=nullptr,*m_WaterFlux=nullptr;
			size_t m_Capacity=0;cudaStream_t m_Stream=nullptr;int m_Device=-1;
			std::vector<float> m_Readback, m_WaterReadback;
			void Release()
			{
				cudaFree(m_Height);cudaFree(m_Next);cudaFree(m_Flux);cudaFree(m_Limits);
				cudaFree(m_Moisture);cudaFree(m_NextMoisture);cudaFree(m_WaterFlux);
				m_Height=m_Next=m_Flux=m_Limits=nullptr;m_Capacity=0;
				m_Moisture=m_NextMoisture=m_WaterFlux=nullptr;
			}
		public:
			~CudaSand() override
			{
			    if (m_Device >= 0)
				cudaSetDevice(m_Device);
			    if (m_Stream)
				cudaStreamSynchronize(m_Stream);
			    Release();
			    if (m_Stream)
				cudaStreamDestroy(m_Stream);
			}
			bool Relax(std::vector<float>& Heights,const std::vector<float>& Limits,std::vector<float>& Moisture,
				int Resolution,float Slope,float Rate,float Seepage,int Iterations,std::string& Error) override
			{
				try
				{
					if(m_Device<0)
					{
						int Count=0;Check(cudaGetDeviceCount(&Count));
						for (int I = 0; I < Count; ++I)
						{
						    cudaDeviceProp P{};
						    Check(cudaGetDeviceProperties(&P, I));
						    if (P.major >= 7)
						    {
							m_Device = I;
							break;
						    }
						}
						if (m_Device < 0)
						    throw std::runtime_error("No compatible CUDA sand device");
					}
					Check(cudaSetDevice(m_Device));
					if (!m_Stream)
					    Check(cudaStreamCreate(&m_Stream));
					const int Count=Resolution*Resolution;const size_t Bytes=Count*sizeof(float);
					if(m_Capacity<Bytes)
					{
						Release();Check(cudaMalloc((void**)&m_Height,Bytes));Check(cudaMalloc((void**)&m_Next,Bytes));
						Check(cudaMalloc((void**)&m_Limits,Bytes));Check(cudaMalloc((void**)&m_Flux,Bytes*8));
						Check(cudaMalloc((void**)&m_Moisture,Bytes));Check(cudaMalloc((void**)&m_NextMoisture,Bytes));
						Check(cudaMalloc((void**)&m_WaterFlux,Bytes*8));m_Capacity=Bytes;
					}
					Check(cudaMemcpyAsync(m_Height,Heights.data(),Bytes,cudaMemcpyHostToDevice,m_Stream));
					Check(cudaMemcpyAsync(m_Limits,Limits.data(),Bytes,cudaMemcpyHostToDevice,m_Stream));
					Check(cudaMemcpyAsync(m_Moisture,Moisture.data(),Bytes,cudaMemcpyHostToDevice,m_Stream));
					for(int I=0;I<Iterations;++I)
					{
						Flux<<<(Count+255)/256,256,0,m_Stream>>>(m_Height,m_Limits,m_Moisture,m_Flux,Resolution,Slope,Rate);
						Gather<<<(Count+255)/256,256,0,m_Stream>>>(m_Height,m_Flux,m_Next,Resolution);
						SeepFlux<<<(Count+255)/256,256,0,m_Stream>>>(m_Height,m_Moisture,m_WaterFlux,Resolution,Seepage);
						SeepGather<<<(Count+255)/256,256,0,m_Stream>>>(m_Moisture,m_WaterFlux,m_NextMoisture,Resolution);
						std::swap(m_Height,m_Next);
						std::swap(m_Moisture,m_NextMoisture);
					}
					Check(cudaGetLastError());m_Readback.resize(Count);
					Check(cudaMemcpyAsync(m_Readback.data(),m_Height,Bytes,cudaMemcpyDeviceToHost,m_Stream));Check(cudaStreamSynchronize(m_Stream));
					for (float H : m_Readback)
					    if (!std::isfinite(H) || H < 0)
						throw std::runtime_error("CUDA sand produced invalid heights");
					m_WaterReadback.resize(Count);
					Check(cudaMemcpyAsync(m_WaterReadback.data(),m_Moisture,Bytes,cudaMemcpyDeviceToHost,m_Stream));
					Check(cudaStreamSynchronize(m_Stream));
					for (float Water : m_WaterReadback)
					{
					if (!std::isfinite(Water) || Water < -1.e-5f || Water > 1.00001f)
					{
						throw std::runtime_error("CUDA sand produced invalid moisture");
					}
					}
					Heights.swap(m_Readback);
					Moisture.swap(m_WaterReadback);Error.clear();return true;
				}
				catch (const std::exception &E)
				{
				    if (m_Stream)
					cudaStreamSynchronize(m_Stream);
				    Error = E.what();
				    return false;
				}
			}
		};
	}
	std::unique_ptr<SandGPUBackend> CreateSandCUDA() { return std::make_unique<CudaSand>(); }
}
