#pragma once

#include <atomic>
#include <algorithm>
#include <exception>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <functional>
#include <string>
#include "Graph.h"
#include "ThreadPool.h"


namespace Riemann
{
	class JobSystem;
	using JobFunction = std::function<void()>;

	#define MAX_JOB_QUEUE_SIZE	(1024)

	class Job
	{
	public:
		enum Job_status
		{
			Idle,
			WaitDependency,
			Queueing,
			Running,
			Finished,
		};

		Job(const char* name, const JobFunction& func)
		{
			AddRefCount();
			mJobName = std::string(name);
			mJobFunction = func;
			mStatus = Job_status::Idle;
			mDependencies = 0;
			mFreeOnRelease = false;
		}

		static Job* Create(const char* name, const JobFunction& func)
		{
			Job* job = new Job(name, func);
			job->mFreeOnRelease = true;
			return job;
		}

		void	AddChild(Job* job)
		{
			mChildJobs.push_back(job);
			job->AddDependency();
		}

		void	AddRefCount()
		{
			mRefCount.fetch_add(1, std::memory_order_relaxed);
		}

		void	Release()
		{
			if (mRefCount.fetch_sub(1, std::memory_order_release) == 1)
			{
				std::atomic_thread_fence(std::memory_order_acquire);
				if (mFreeOnRelease)
				{
					delete this;
				}
			}
		}

		bool	IsFreeOnRelease() const
		{
			return mFreeOnRelease;
		}

		void	ResetDependencies()
		{
			mDependencies.store(0, std::memory_order_relaxed);
		}

		void	AddDependency()
		{
			mDependencies.fetch_add(1, std::memory_order_relaxed);
		}

		bool	RemoveDependency()
		{
			if (mDependencies.fetch_sub(1, std::memory_order_acq_rel) == 1)
			{
				return true;
			}
			return false;
		}

		int		GetDependencies() const
		{
			return mDependencies;
		}

		void	Execute()
		{
			mStatus = Job_status::Running;
			mJobFunction();
			mStatus = Job_status::Finished;
		}

		const std::string& GetName() const
		{
			return mJobName;
		}

	private:
		std::string			mJobName;
		JobFunction 		mJobFunction;
		std::atomic<int>	mDependencies;
		std::atomic<int>	mRefCount{0};
		bool				mFreeOnRelease;

	public:
		std::atomic<int>	mStatus;
		std::vector<Job*>	mChildJobs;
	};

	struct JobGraph : public Graph<Job*>
	{
	public:
		JobGraph() = default;

		~JobGraph()
		{
			ReleaseOwnedJobs();
		}

		JobGraph(const JobGraph& rhs)
			: Graph<Job*>(rhs)
			, mDependenciesBuilt(rhs.mDependenciesBuilt)
			, mExecuted(rhs.mExecuted)
		{
			RetainOwnedJobs();
		}

		JobGraph& operator=(const JobGraph& rhs)
		{
			if (this != &rhs)
			{
				rhs.RetainOwnedJobs();
				ReleaseOwnedJobs();
				nodes = rhs.nodes;
				edges = rhs.edges;
				mDependenciesBuilt = rhs.mDependenciesBuilt;
				mExecuted = rhs.mExecuted;
			}
			return *this;
		}

		JobGraph(JobGraph&& rhs)
			: Graph<Job*>(std::move(rhs))
			, mDependenciesBuilt(rhs.mDependenciesBuilt)
			, mExecuted(rhs.mExecuted)
		{
			rhs.nodes.clear();
			rhs.edges.clear();
			rhs.mDependenciesBuilt = false;
			rhs.mExecuted = false;
		}

		JobGraph& operator=(JobGraph&& rhs)
		{
			if (this != &rhs)
			{
				ReleaseOwnedJobs();
				nodes = std::move(rhs.nodes);
				edges = std::move(rhs.edges);
				mDependenciesBuilt = rhs.mDependenciesBuilt;
				mExecuted = rhs.mExecuted;
				rhs.nodes.clear();
				rhs.edges.clear();
				rhs.mDependenciesBuilt = false;
				rhs.mExecuted = false;
			}
			return *this;
		}

		void AddJob(const char* name, const JobFunction& func)
		{
			Job* job = Job::Create(name, func);
			AddNode(job);
			mDependenciesBuilt = false;
		}

		void AddDependency(int s, int e)
		{
			AddEdge(s, e);
			mDependenciesBuilt = false;
		}

		void BuildDependencys()
		{
			BuildDependenciesIfNeeded();
		}

		void BuildDependenciesIfNeeded() const
		{
			if (mDependenciesBuilt)
			{
				return;
			}
			if (!edges.empty())
			{
				for (size_t i = 0; i < nodes.size(); ++i)
				{
					if (nodes[i] != nullptr)
					{
						nodes[i]->mChildJobs.clear();
						nodes[i]->ResetDependencies();
					}
				}
				for (size_t i = 0; i < edges.size(); ++i)
				{
					Graph<Job*>::Edge p = edges[i];
					if (p.n0 >= 0 && (size_t)p.n0 < nodes.size() && p.n1 >= 0 && (size_t)p.n1 < nodes.size())
					{
						if (nodes[p.n0] != nullptr && nodes[p.n1] != nullptr)
						{
							nodes[p.n0]->AddChild(nodes[p.n1]);
						}
					}
				}
			}
			mDependenciesBuilt = true;
		}

		void CreateParallelJobs(const std::vector<Job*>& _jobs)
		{
			ReleaseOwnedJobs();
			nodes = _jobs;
			edges.clear();
			mDependenciesBuilt = false;
			mExecuted = false;
		}

		void CreateSequentialJobs(const std::vector<Job*>& _jobs)
		{
			ReleaseOwnedJobs();
			nodes = _jobs;
			edges.clear();
			for (int i = 1; i < (int)_jobs.size(); ++i)
			{
				edges.emplace_back(i - 1, i);
			}
			mDependenciesBuilt = false;
			mExecuted = false;
		}

		mutable bool mDependenciesBuilt = false;
		mutable bool mExecuted = false;

	private:
		void RetainOwnedJobs() const
		{
			for (size_t i = 0; i < nodes.size(); ++i)
			{
				Job* job = nodes[i];
				if (job != nullptr && job->IsFreeOnRelease())
				{
					job->AddRefCount();
				}
			}
		}

		void ReleaseOwnedJobs()
		{
			for (size_t i = 0; i < nodes.size(); ++i)
			{
				Job* job = nodes[i];
				if (job != nullptr && job->IsFreeOnRelease())
				{
					job->Release();
				}
			}
		}
	};

	class JobSystem
	{
	public:
		JobSystem() = default;
		~JobSystem()
		{
			Terminate();
		}

		void CreateWorkers(int Count)
		{
			Terminate();
			mTerminate = false;
			mWorkerCount = Count < 0 ? std::max(1, ThreadPool::GetMaxHardwareConcurrency()) : Count;
			try
			{
				mWorkers.Start(mWorkerCount, [this](int) { JobThreadMain(); });
			}
			catch (...)
			{
				Terminate();
				throw;
			}
		}

		int GetWorkerCount() const { return mWorkerCount; }

		template<class Function>
		void ParallelFor(size_t Count, size_t Grain, const Function& Run)
		{
			if (!Count)
			{
				return;
			}
			Grain = std::max<size_t>(1, Grain);
			const size_t Batches = 1 + (Count - 1) / Grain;
			const size_t Jobs = std::min<size_t>(Batches, GetWorkerCount());
			if (Jobs < 2 || WorkerPool() == this)
			{
				for (size_t I = 0; I < Count; ++I)
				{
					Run(I);
				}
				return;
			}
			struct alignas(64) AlignedErrorSlot
			{
				std::exception_ptr Error;
			};
			std::atomic<size_t> Next{0};
			std::vector<AlignedErrorSlot> Errors(Jobs);
			JobGraph Graph;
			std::vector<std::unique_ptr<Job>> Workers;
			Workers.reserve(Jobs);
			Graph.nodes.reserve(Jobs);
			for (size_t J = 0; J < Jobs; ++J)
			{
				Workers.emplace_back(new Job("Parallel range", [&, J]
				{
					try
					{
						for (;;)
						{
							const size_t Batch = Next.fetch_add(1, std::memory_order_relaxed);
							if (Batch >= Batches)
							{
								break;
							}
							const size_t Begin = Batch * Grain;
							const size_t End = Begin + std::min(Grain, Count - Begin);
							for (size_t I = Begin; I < End; ++I)
							{
								Run(I);
							}
						}
					}
					catch (...)
					{
						Errors[J].Error = std::current_exception();
					}
				}));
				Graph.AddNode(Workers.back().get());
			}
			if (!ExecuteGraph(Graph))
			{
				throw std::logic_error("Worker pool is stopped");
			}
			for (size_t J = 0; J < Errors.size(); ++J)
			{
				if (Errors[J].Error)
				{
					std::rethrow_exception(Errors[J].Error);
				}
			}
		}

		bool ExecuteGraph(const JobGraph& graph)
		{
			if (!Execute(graph))
			{
				return false;
			}
			std::unique_lock<std::mutex> Lock(mMutex);
			mCompletion.wait(Lock, [this] { return mPending == 0; });
			return true;
		}

		bool ExecuteGraphAsync(const JobGraph& Graph)
		{
			return Execute(Graph);
		}

		void Terminate()
		{
			{
				std::unique_lock<std::mutex> Lock(mMutex);
				mCompletion.wait(Lock, [this] { return mPending == 0; });
				mTerminate = true;
			}
			mWorkAvailable.notify_all();
			mWorkers.Stop();
			mWorkerCount = 0;
		}

	private:
		static JobSystem*& WorkerPool()
		{
			static thread_local JobSystem* Current = nullptr;
			return Current;
		}

		void JobThreadMain()
		{
			WorkerPool() = this;
			std::unique_lock<std::mutex> Lock(mMutex);
			for (;;)
			{
				mWorkAvailable.wait(Lock, [this] { return mTerminate || !mReady.empty(); });
				if (mTerminate)
				{
					break;
				}
				Job* Work = mReady.back();
				mReady.pop_back();
				Lock.unlock();
				try
				{
					Work->Execute();
				}
				catch (...)
				{
					Work->mStatus = Job::Finished;
				}
				Lock.lock();
				size_t ReleasedChildren = 0;
				for (Job* Child : Work->mChildJobs)
				{
					if (Child->RemoveDependency())
					{
						Child->mStatus = Job::Queueing;
						mReady.push_back(Child);
						++ReleasedChildren;
					}
				}
				Work->Release();
				if (ReleasedChildren == 1)
				{
					mWorkAvailable.notify_one();
				}
				else if (ReleasedChildren > 1)
				{
					mWorkAvailable.notify_all();
				}
				if (--mPending == 0)
				{
					mCompletion.notify_all();
				}
			}
			WorkerPool() = nullptr;
		}

		bool Execute(const JobGraph& Graph)
		{
			std::lock_guard<std::mutex> Lock(mMutex);
			if (mTerminate || !mWorkerCount)
			{
				return false;
			}
			if (Graph.nodes.empty())
			{
				return true;
			}
			if (!Graph.edges.empty() && Graph.HasCycle())
			{
				return false;
			}
			Graph.BuildDependenciesIfNeeded();
			if (Graph.mExecuted)
			{
				for (size_t i = 0; i < Graph.nodes.size(); ++i)
				{
					if (Graph.nodes[i] != nullptr)
					{
						Graph.nodes[i]->ResetDependencies();
					}
				}
				for (size_t i = 0; i < Graph.nodes.size(); ++i)
				{
					Job* Parent = Graph.nodes[i];
					if (Parent != nullptr)
					{
						for (size_t j = 0; j < Parent->mChildJobs.size(); ++j)
						{
							if (Parent->mChildJobs[j] != nullptr)
							{
								Parent->mChildJobs[j]->AddDependency();
							}
						}
					}
				}
			}
			Graph.mExecuted = true;

			// Reserve for descendants too, so releasing dependencies cannot allocate.
			mReady.reserve(mPending + Graph.nodes.size());
			size_t ReadyCount = 0;
			for (auto It = Graph.nodes.rbegin(); It != Graph.nodes.rend(); ++It)
			{
				Job* Work = *It;
				if (Work == nullptr)
				{
					continue;
				}
				Work->AddRefCount();
				++mPending;
				if (Work->GetDependencies() == 0)
				{
					Work->mStatus = Job::Queueing;
					mReady.push_back(Work);
					++ReadyCount;
				}
				else
				{
					Work->mStatus = Job::WaitDependency;
				}
			}
			if (ReadyCount == 1)
			{
				mWorkAvailable.notify_one();
			}
			else if (ReadyCount > 1)
			{
				mWorkAvailable.notify_all();
			}
			return true;
		}

		ThreadPool mWorkers;
		std::vector<Job*> mReady;
		std::mutex mMutex;
		std::condition_variable mWorkAvailable, mCompletion;
		size_t mPending = 0;
		bool mTerminate = false;
		std::atomic<int> mWorkerCount{0};
	};

}