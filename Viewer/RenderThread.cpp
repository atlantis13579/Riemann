#include "RenderThread.h"

#include <chrono>
#include <utility>

#include "../Renderer/RiemannRenderer.h"

namespace Riemann
{
	bool RenderThread::SupportsDensityVolume() const
	{
		return m_Renderer != nullptr && m_Renderer->SupportsDensityVolume();
	}

	bool RenderThread::SupportsFluidParticles() const
	{
		return m_Renderer != nullptr && m_Renderer->SupportsFluidParticles();
	}

	RenderThread::RenderThread(Renderer* renderer)
		: m_Renderer(renderer)
		, m_RenderFps(0.0)
		, m_Running(false)
		, m_Started(false)
	{
	}

	RenderThread::~RenderThread()
	{
		Stop();
	}

	void RenderThread::Start()
	{
		if (m_Started || m_Renderer == nullptr)
		{
			return;
		}

		m_Running = true;
		m_Started = true;
		m_Thread = std::thread(&RenderThread::ThreadMain, this);
	}

	void RenderThread::Stop()
	{
		if (!m_Started)
		{
			return;
		}

		{
			std::lock_guard<std::mutex> lock(m_Mutex);
			m_Running = false;
		}
		m_Condition.notify_all();

		if (m_Thread.joinable())
		{
			m_Thread.join();
		}
		m_Started = false;
	}

	void RenderThread::Submit(Command command)
	{
		if (!command)
		{
			return;
		}

		if (!m_Started)
		{
			if (m_Renderer)
			{
				command(*m_Renderer);
			}
			return;
		}

		{
			std::lock_guard<std::mutex> lock(m_Mutex);
			m_Pending.push_back(std::move(command));
		}
		m_Condition.notify_one();
	}

	void RenderThread::SubmitAndWait(Command command)
	{
		if (!command)
		{
			return;
		}
		if (!m_Started || std::this_thread::get_id() == m_Thread.get_id())
		{
			if (m_Renderer != nullptr)
			{
				command(*m_Renderer);
			}
			return;
		}

		std::mutex doneMutex;
		std::condition_variable doneCond;
		bool done = false;
		{
			std::lock_guard<std::mutex> lock(m_Mutex);
			if (!m_Running)
			{
				if (m_Renderer != nullptr)
				{
					command(*m_Renderer);
				}
				return;
			}
			m_Pending.push_back([&command, &doneMutex, &doneCond, &done](Renderer& renderer)
			{
				command(renderer);
				{
					std::lock_guard<std::mutex> doneLock(doneMutex);
					done = true;
				}
				doneCond.notify_one();
			});
		}
		m_Condition.notify_one();

		std::unique_lock<std::mutex> waitLock(doneMutex);
		doneCond.wait(waitLock, [&done]()
		{
			return done;
		});
	}

	double RenderThread::GetRenderFps() const
	{
		return m_RenderFps.load();
	}

	void RenderThread::ThreadMain()
	{
		std::chrono::steady_clock::time_point fpsTime = std::chrono::steady_clock::now();
		int frameCount = 0;

		while (true)
		{
			{
				std::lock_guard<std::mutex> lock(m_Mutex);
				if (!m_Running)
				{
					break;
				}
			}

			DrainCommands();
			if (m_Renderer && m_Active.load())
			{
				m_Renderer->Render();
				++frameCount;

				const std::chrono::steady_clock::time_point curr = std::chrono::steady_clock::now();
				const std::chrono::duration<double> elapsed = curr - fpsTime;
				if (elapsed.count() >= 1.0)
				{
					m_RenderFps.store(frameCount / elapsed.count());
					frameCount = 0;
					fpsTime = curr;
				}
			}

			std::unique_lock<std::mutex> lock(m_Mutex);
			m_Condition.wait_for(lock, std::chrono::milliseconds(16), [this]() {
				return !m_Running || !m_Pending.empty();
			});
		}

		DrainCommands();
	}

	void RenderThread::DrainCommands()
	{
		std::vector<Command> commands;
		{
			std::lock_guard<std::mutex> lock(m_Mutex);
			commands.swap(m_Pending);
		}

		for (Command& command : commands)
		{
			command(*m_Renderer);
		}
	}
}
