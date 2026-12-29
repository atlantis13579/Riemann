#include <chrono>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include <windows.h>
#include <imm.h>
#include <shellapi.h>

#pragma comment(lib, "imm32.lib")

#include "RenderThread.h"
#include "Viewer.h"
#include "resource.h"
#include "../Renderer/RiemannRenderer.h"

HINSTANCE g_hInst = nullptr;
HWND g_hWnd = nullptr;
Riemann::Renderer* g_Renderer = nullptr;
Riemann::RenderThread* g_RenderThread = nullptr;
Riemann::WorldViewer* g_Viewer = nullptr;

LRESULT CALLBACK WndProc(HWND, UINT, WPARAM, LPARAM);

namespace
{
	const unsigned char kImguiMouseLeft = 0x01;
	const unsigned char kImguiMouseRight = 0x02;

	int g_MouseX = 0;
	int g_MouseY = 0;
	unsigned char g_ImguiMouseButtons = 0;
	bool g_ImguiMouseCapture = false;

	bool FileExists(const std::string& fileName)
	{
		std::ifstream file(fileName.c_str(), std::ios::in | std::ios::binary);
		return !!file;
	}

	std::string EnsureTrailingSlash(const std::string& path)
	{
		if (path.empty() || path.back() == '/' || path.back() == '\\')
		{
			return path;
		}
		return path + "/";
	}

	std::string GetAbsoluteDirectory(const std::string& path)
	{
		char absolutePath[MAX_PATH] = {};
		const DWORD length = GetFullPathNameA(path.c_str(), MAX_PATH, absolutePath, nullptr);
		return length > 0 && length < MAX_PATH ? EnsureTrailingSlash(absolutePath) : std::string();
	}

	std::string GetExecutableDirectory()
	{
		char executablePath[MAX_PATH] = {};
		const DWORD length = GetModuleFileNameA(nullptr, executablePath, MAX_PATH);
		if (length == 0 || length >= MAX_PATH)
		{
			return std::string();
		}
		const std::string path(executablePath, length);
		const size_t separator = path.find_last_of("/\\");
		return separator == std::string::npos ? std::string() : path.substr(0, separator + 1);
	}

	std::string ResolveRepositoryRoot()
	{
		std::vector<std::string> candidates;
		candidates.push_back(std::string());
		candidates.push_back("../");
		candidates.push_back("../../");
		candidates.push_back("../../../");
		candidates.push_back("../../../../");

		const std::string executableDirectory = GetExecutableDirectory();
		if (!executableDirectory.empty())
		{
			candidates.push_back(executableDirectory);
			candidates.push_back(executableDirectory + "../");
			candidates.push_back(executableDirectory + "../../");
			candidates.push_back(executableDirectory + "../../../");
			candidates.push_back(executableDirectory + "../../../../");
		}

		for (const std::string& candidate : candidates)
		{
			const std::string root = GetAbsoluteDirectory(candidate.empty() ? "." : candidate);
			if (FileExists(root + "Renderer/dx11_shader.hlsl") && FileExists(root + "Contents/Scenes/01_stack_boxes.json"))
			{
				return root;
			}
		}
		return std::string();
	}

	std::string WideToUtf8(const wchar_t* text)
	{
		if (text == nullptr || text[0] == L'\0')
		{
			return std::string();
		}

		const int needed = WideCharToMultiByte(CP_UTF8, 0, text, -1, nullptr, 0, nullptr, nullptr);
		if (needed <= 1)
		{
			return std::string();
		}

		std::string result;
		result.resize(needed);
		WideCharToMultiByte(CP_UTF8, 0, text, -1, &result[0], needed, nullptr, nullptr);
		result.resize(needed - 1);
		return result;
	}

	std::string GetCommandLineScene()
	{
		int argc = 0;
		LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
		if (argv == nullptr)
		{
			return std::string();
		}

		std::string scene;
		if (argc > 1)
		{
			scene = WideToUtf8(argv[1]);
		}
		LocalFree(argv);
		return scene;
	}

	std::string ResolveShaderPath(const std::string& repositoryRoot)
	{
		if (!repositoryRoot.empty())
		{
			return repositoryRoot + "Renderer/";
		}

		const char* candidates[] =
		{
			"Renderer/",
			"../Renderer/",
			"../../Renderer/",
			"../../../Renderer/",
			"../../../../Renderer/",
		};

		for (const char* candidate : candidates)
		{
			if (FileExists(std::string(candidate) + "dx11_shader.hlsl"))
			{
				return candidate;
			}
		}

		return "../Renderer/";
	}

	bool IsMouseOverImgui(int x, int y)
	{
		if (g_Viewer == nullptr || g_hWnd == nullptr)
		{
			return false;
		}

		RECT rc = {};
		GetClientRect(g_hWnd, &rc);
		return g_Viewer->IsImguiPanelHovered(x, y, rc.right - rc.left, rc.bottom - rc.top);
	}

	void SubmitImguiInput(int wheel)
	{
		if (g_Renderer == nullptr)
		{
			return;
		}

		Riemann::ImguiInputState input;
		input.MouseX = g_MouseX;
		input.MouseY = g_MouseY;
		input.MouseButtons = g_ImguiMouseButtons;
		input.MouseWheel = wheel;
		g_Renderer->UpdateImguiInput(input);
	}

	char ResolveMovementKeyChar(HWND hWnd, WPARAM wParam, LPARAM lParam)
	{
		UINT vk = static_cast<UINT>(wParam);
		if (vk == VK_PROCESSKEY)
		{
			vk = ImmGetVirtualKey(hWnd);
		}
		if (vk == 0u || vk == VK_PROCESSKEY)
		{
			const UINT scanCode = (static_cast<UINT>(lParam) >> 16) & 0xFFu;
			if (scanCode != 0u)
			{
				vk = MapVirtualKeyW(scanCode, MAPVK_VSC_TO_VK);
			}
		}
		if ((vk >= 'A' && vk <= 'Z') || (vk >= '0' && vk <= '9') || vk == VK_SPACE)
		{
			return static_cast<char>(vk);
		}
		const UINT scanCode = (static_cast<UINT>(lParam) >> 16) & 0xFFu;
		if (scanCode != 0u)
		{
			const UINT mappedVk = MapVirtualKeyW(scanCode, MAPVK_VSC_TO_VK);
			if ((mappedVk >= 'A' && mappedVk <= 'Z') || (mappedVk >= '0' && mappedVk <= '9') || mappedVk == VK_SPACE)
			{
				return static_cast<char>(mappedVk);
			}
		}
		return static_cast<char>(wParam);
	}
}

HRESULT InitWindow(HINSTANCE hInstance, int nCmdShow)
{
	WNDCLASSEXW wcex = {};
	wcex.cbSize = sizeof(WNDCLASSEXW);
	wcex.style = CS_HREDRAW | CS_VREDRAW;
	wcex.lpfnWndProc = WndProc;
	wcex.hInstance = hInstance;
	wcex.hIcon = LoadIconW(hInstance, MAKEINTRESOURCEW(IDI_APP));
	wcex.hCursor = LoadCursor(nullptr, IDC_ARROW);
	wcex.hbrBackground = (HBRUSH)(COLOR_WINDOW + 1);
	wcex.lpszClassName = L"RiemannViewerWindowClass";
	wcex.hIconSm = LoadIconW(wcex.hInstance, MAKEINTRESOURCEW(IDI_APP));
	if (!RegisterClassExW(&wcex))
	{
		return E_FAIL;
	}

	g_hInst = hInstance;
	const DWORD windowStyle = WS_OVERLAPPEDWINDOW;
	RECT rc = { 0, 0, 1280, 800 };
	AdjustWindowRect(&rc, windowStyle, FALSE);
	g_hWnd = CreateWindowW(
		L"RiemannViewerWindowClass",
		L"Riemann Viewer",
		windowStyle,
		CW_USEDEFAULT,
		CW_USEDEFAULT,
		rc.right - rc.left,
		rc.bottom - rc.top,
		nullptr,
		nullptr,
		hInstance,
		nullptr);
	if (!g_hWnd)
	{
		return E_FAIL;
	}

	ImmAssociateContext(g_hWnd, nullptr);
	ShowWindow(g_hWnd, nCmdShow);
	return S_OK;
}

int WINAPI wWinMain(_In_ HINSTANCE hInstance, _In_opt_ HINSTANCE hPrevInstance, _In_ LPWSTR lpCmdLine, _In_ int nCmdShow)
{
	UNREFERENCED_PARAMETER(hPrevInstance);
	UNREFERENCED_PARAMETER(lpCmdLine);

	if (FAILED(InitWindow(hInstance, nCmdShow)))
	{
		return 0;
	}

	const std::string repositoryRoot = ResolveRepositoryRoot();
	const std::string shaderPath = ResolveShaderPath(repositoryRoot);
	g_Renderer = Riemann::Renderer::CreateDX11Renderer(g_hWnd, shaderPath.c_str());
	if (g_Renderer == nullptr)
	{
		return 0;
	}
	SubmitImguiInput(0);

	g_RenderThread = new Riemann::RenderThread(g_Renderer);
	g_RenderThread->Start();

	std::string scene = GetCommandLineScene();
	if (!repositoryRoot.empty())
	{
		const std::string repositoryScene = repositoryRoot + "Contents/Scenes/" + (scene.empty() ? "01_stack_boxes.json" : scene);
		if (scene.empty() || (!FileExists(scene) && FileExists(repositoryScene)))
		{
			scene = repositoryScene;
		}
	}
	g_Viewer = new Riemann::WorldViewer(g_RenderThread, scene.empty() ? "01_stack_boxes.json" : scene);
	RECT client;
	GetClientRect(g_hWnd, &client);
	g_Viewer->SetViewportSize(client.right, client.bottom);

	const float fixedDt = 1.0f / 60.0f;
	const std::chrono::steady_clock::duration fixedStep = std::chrono::duration_cast<
		std::chrono::steady_clock::duration>(std::chrono::duration<double>(fixedDt));
	std::chrono::steady_clock::time_point last = std::chrono::steady_clock::now();

	MSG msg = { 0 };
	while (WM_QUIT != msg.message)
	{
		if (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE))
		{
			TranslateMessage(&msg);
			DispatchMessage(&msg);
		}
		else
		{
			const std::chrono::steady_clock::time_point curr = std::chrono::steady_clock::now();
			const std::chrono::steady_clock::time_point nextStep = last + fixedStep;
			if (curr < nextStep)
			{
				const std::chrono::steady_clock::duration remaining = nextStep - curr;
				if (remaining > std::chrono::milliseconds(1))
				{
					std::this_thread::sleep_for(remaining - std::chrono::milliseconds(1));
				}
				else
				{
					std::this_thread::yield();
				}
			}
			else
			{
				if (g_Viewer)
				{
					g_Viewer->UpdateCameraMovement(fixedDt);
					g_Viewer->UpdateSimulator(fixedDt);
				}
				last = nextStep;
				if (curr - last > fixedStep)
				{
					last = curr;
				}
			}
		}
	}

	return static_cast<int>(msg.wParam);
}

#ifndef GET_X_LPARAM
#define GET_X_LPARAM(lp) ((int)(short)LOWORD(lp))
#endif
#ifndef GET_Y_LPARAM
#define GET_Y_LPARAM(lp) ((int)(short)HIWORD(lp))
#endif

LRESULT CALLBACK WndProc(HWND hWnd, UINT message, WPARAM wParam, LPARAM lParam)
{
	PAINTSTRUCT ps;
	HDC hdc;

	switch (message)
	{
	case WM_ACTIVATEAPP:
	    if (g_RenderThread)
		g_RenderThread->SetActive(wParam != 0);
	    if (wParam != 0 && g_Viewer)
		g_Viewer->UpdateCamera();
	    break;
	case WM_SIZE:
	    if (g_Viewer)
		g_Viewer->SetViewportSize(LOWORD(lParam), HIWORD(lParam));
	    break;
	case WM_PAINT:
		hdc = BeginPaint(hWnd, &ps);
		EndPaint(hWnd, &ps);
		break;

	case WM_DESTROY:
		if (g_RenderThread)
		{
			g_RenderThread->Stop();
		}

		delete g_Viewer;
		g_Viewer = nullptr;

		delete g_RenderThread;
		g_RenderThread = nullptr;

		delete g_Renderer;
		g_Renderer = nullptr;

		PostQuitMessage(0);
		break;

	case WM_CHAR:
		if (g_Viewer)
		{
			g_Viewer->KeyboardMsg(static_cast<char>(wParam));
		}
		break;

	case WM_KEYDOWN:
		if (g_Viewer)
		{
			g_Viewer->SetMovementKey(ResolveMovementKeyChar(hWnd, wParam, lParam), true);
		}
		break;

	case WM_KEYUP:
		if (g_Viewer)
		{
			g_Viewer->SetMovementKey(ResolveMovementKeyChar(hWnd, wParam, lParam), false);
		}
		break;

	case WM_KILLFOCUS:
		if (g_Viewer)
		{
			g_Viewer->SetMovementKey('w', false);
			g_Viewer->SetMovementKey('a', false);
			g_Viewer->SetMovementKey('s', false);
			g_Viewer->SetMovementKey('d', false);
			g_Viewer->SetMovementKey('q', false);
			g_Viewer->SetMovementKey('e', false);
			g_Viewer->SetMovementKey('i', false);
			g_Viewer->SetMovementKey('j', false);
			g_Viewer->SetMovementKey('k', false);
			g_Viewer->SetMovementKey('l', false);
			g_Viewer->SetMovementKey(' ', false);
			g_Viewer->SceneDragEndMsg();
		}
		break;

	case WM_MOUSEMOVE:
		g_MouseX = GET_X_LPARAM(lParam);
		g_MouseY = GET_Y_LPARAM(lParam);
		g_ImguiMouseButtons = 0;
		if ((MK_LBUTTON & wParam) != 0)
		{
			g_ImguiMouseButtons |= kImguiMouseLeft;
		}
		if ((MK_RBUTTON & wParam) != 0)
		{
			g_ImguiMouseButtons |= kImguiMouseRight;
		}
		SubmitImguiInput(0);

		if (g_Viewer)
		{
			const bool imguiActive = g_ImguiMouseCapture || IsMouseOverImgui(g_MouseX, g_MouseY);
			g_Viewer->MouseMsg(g_MouseX, g_MouseY, !imguiActive && (MK_RBUTTON & wParam) != 0);
			if (!imguiActive && (MK_RBUTTON & wParam) == 0)
			{
				RECT rc = {};
				GetClientRect(hWnd, &rc);
				g_Viewer->MoveSnowCapsule(g_MouseX, g_MouseY, rc.right - rc.left, rc.bottom - rc.top);
			}
			if (!imguiActive && (MK_LBUTTON & wParam) != 0)
			{
				RECT rc = {};
				GetClientRect(hWnd, &rc);
				g_Viewer->SceneDragMsg(g_MouseX, g_MouseY, rc.right - rc.left, rc.bottom - rc.top);
			}
		}
		break;

	case WM_LBUTTONDOWN:
		g_MouseX = GET_X_LPARAM(lParam);
		g_MouseY = GET_Y_LPARAM(lParam);
		g_ImguiMouseButtons |= kImguiMouseLeft;
		g_ImguiMouseCapture = IsMouseOverImgui(g_MouseX, g_MouseY);
		SetCapture(hWnd);
		SubmitImguiInput(0);
		if (g_Viewer)
		{
			g_Viewer->MouseMsg(g_MouseX, g_MouseY, false);
			if (!g_ImguiMouseCapture)
			{
				RECT rc = {};
				GetClientRect(hWnd, &rc);
				g_Viewer->SceneRayMsg(g_MouseX, g_MouseY, rc.right - rc.left, rc.bottom - rc.top);
			}
		}
		break;

	case WM_LBUTTONUP:
		g_MouseX = GET_X_LPARAM(lParam);
		g_MouseY = GET_Y_LPARAM(lParam);
		g_ImguiMouseButtons &= ~kImguiMouseLeft;
		SubmitImguiInput(0);
		if (g_Viewer)
		{
			g_Viewer->MouseMsg(g_MouseX, g_MouseY, false);
			g_Viewer->SceneDragEndMsg();
		}
		g_ImguiMouseCapture = false;
		if (g_ImguiMouseButtons == 0)
		{
			ReleaseCapture();
		}
		break;

	case WM_RBUTTONDOWN:
		g_MouseX = GET_X_LPARAM(lParam);
		g_MouseY = GET_Y_LPARAM(lParam);
		g_ImguiMouseButtons |= kImguiMouseRight;
		g_ImguiMouseCapture = IsMouseOverImgui(g_MouseX, g_MouseY);
		SetCapture(hWnd);
		SubmitImguiInput(0);
		if (g_Viewer)
		{
			g_Viewer->MouseMsg(g_MouseX, g_MouseY, !g_ImguiMouseCapture);
		}
		break;

	case WM_RBUTTONUP:
		g_MouseX = GET_X_LPARAM(lParam);
		g_MouseY = GET_Y_LPARAM(lParam);
		g_ImguiMouseButtons &= ~kImguiMouseRight;
		SubmitImguiInput(0);
		if (g_Viewer)
		{
			g_Viewer->MouseMsg(g_MouseX, g_MouseY, false);
		}
		g_ImguiMouseCapture = false;
		if (g_ImguiMouseButtons == 0)
		{
			ReleaseCapture();
		}
		break;

	case WM_MOUSEWHEEL:
	{
		POINT pt = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
		ScreenToClient(hWnd, &pt);
		g_MouseX = pt.x;
		g_MouseY = pt.y;
		const int zDelta = GET_WHEEL_DELTA_WPARAM(wParam);
		SubmitImguiInput(zDelta > 0 ? -1 : 1);

		if (g_Viewer)
		{
			if (!IsMouseOverImgui(g_MouseX, g_MouseY))
			{
				g_Viewer->MouseWheel(zDelta, (wParam & MK_CONTROL) != 0);
			}
		}
		break;
	}

	default:
		return DefWindowProcW(hWnd, message, wParam, lParam);
	}

	return 0;
}
