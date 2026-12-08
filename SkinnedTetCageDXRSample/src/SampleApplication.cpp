// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "SampleApplication.h"
#include "../../utilities/WindowUtilities.h"

#include "DxrRenderer.h"
#include "SampleConfig.h"
#include "SceneLoader.h"
#include "StartupProgress.h"
#include "Win32Util.h"

#include <shellapi.h>
#include <windowsx.h>
#include <commctrl.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
using sample_utilities::windows::childContainsParentPoint;
using sample_utilities::windows::isMouseLookMessage;
using sample_utilities::windows::parentClientPointFromMessage;

DxrRenderer* g_renderer = nullptr;
HWND g_thresholdSlider = nullptr;
HWND g_thresholdLabel = nullptr;
HWND g_startupHeading = nullptr;
HWND g_startupExplanation = nullptr;
HWND g_startupStatus = nullptr;
HWND g_startupProgressBar = nullptr;
float g_startupProgress = 0.0f;
bool g_startupCancelled = false;
bool g_rendererReadyForResizeMessages = false;
int g_startupLastPaintedValue = -1;
std::string g_startupLastStatusText;
// True only while the main render window owns the right-button mouse-look
// capture.  This separate flag matters because the threshold trackbar is a
// child HWND that may temporarily own Win32 focus/capture while it is being
// dragged; the 3D camera should not infer its mouse-look state from arbitrary
// child-control focus.
bool g_mouseLookCapture = false;
constexpr int DynamicThresholdSliderID = 1001;

struct RuntimeQualificationState
{
    bool sceneLoaded = false;
    bool rendererInitialized = false;
    bool gpuLocalResourceAuditPassed = false;
    bool finalGpuWaitPassed = false;

    std::string sceneSummary;
    std::string skinningModel = "unknown";
    bool hasSkeletalPlayback = false;
    bool hasAnimatedSkeletalPlayback = false;
    bool hasTetReconstructionErrors = false;
    std::size_t cageVertexCount = 0;
    std::size_t referenceVertexCount = 0;
    std::size_t cageInfluenceRowCount = 0;
    std::size_t dqReferenceRowCount = 0;
    std::size_t tetCount = 0;
    std::size_t microMeshCount = 0;
    std::size_t nonEmptyMicroMeshCount = 0;
    std::size_t microVertexCount = 0;
    std::size_t microTriangleCount = 0;
    std::size_t sourceVertexCount = 0;
    std::size_t boneCount = 0;
    std::size_t positiveTetReconstructionErrorCount = 0;
    std::size_t surfaceSeamForcedTetCount = 0;
    std::size_t cageLodDirectRequiredTetCount = 0;
    std::size_t combinedForcedDirectTetCount = 0;
    float animationDurationSeconds = 0.0f;
    float minimumDqRealNorm = 0.0f;
    float maximumTetReconstructionError = 0.0f;

    uint32_t completedFrameCount = 0;
    uint32_t rendererFrameCount = 0;
    float playbackTimeSeconds = 0.0f;
    bool hybridDynamicBlasAvailable = false;
    bool pureTetOnlyAnimation = true;
    bool tetQualityFallbackEnabled = false;
    bool tetQualityClassificationActive = false;
    std::size_t currentTetQualityFallbackCandidateCount = 0;
    std::size_t maximumTetQualityFallbackCandidateCount = 0;
    float directSkinSliderFraction = 0.0f;
    float dynamicReconstructionErrorThreshold = 0.0f;
};

const char* jsonBoolean(bool value)
{
    return value ? "true" : "false";
}

std::string jsonString(const std::string& value)
{
    static constexpr char Hex[] = "0123456789abcdef";
    std::string escaped;
    escaped.reserve(value.size() + 2u);
    escaped.push_back('"');
    for (const unsigned char c : value)
    {
        switch (c)
        {
        case '"': escaped += "\\\""; break;
        case '\\': escaped += "\\\\"; break;
        case '\b': escaped += "\\b"; break;
        case '\f': escaped += "\\f"; break;
        case '\n': escaped += "\\n"; break;
        case '\r': escaped += "\\r"; break;
        case '\t': escaped += "\\t"; break;
        default:
            if (c < 0x20u)
            {
                escaped += "\\u00";
                escaped.push_back(Hex[(c >> 4u) & 0x0fu]);
                escaped.push_back(Hex[c & 0x0fu]);
            }
            else
            {
                escaped.push_back(static_cast<char>(c));
            }
            break;
        }
    }
    escaped.push_back('"');
    return escaped;
}

void writeJsonNumber(std::ostream& os, double value)
{
    if (std::isfinite(value))
        os << std::setprecision(9) << value;
    else
        os << "null";
}

std::string utcTimestamp()
{
    SYSTEMTIME utc = {};
    GetSystemTime(&utc);
    std::ostringstream os;
    os << std::setfill('0')
       << std::setw(4) << utc.wYear << '-'
       << std::setw(2) << utc.wMonth << '-'
       << std::setw(2) << utc.wDay << 'T'
       << std::setw(2) << utc.wHour << ':'
       << std::setw(2) << utc.wMinute << ':'
       << std::setw(2) << utc.wSecond << '.'
       << std::setw(3) << utc.wMilliseconds << 'Z';
    return os.str();
}

void captureQualificationScene(
    RuntimeQualificationState& state,
    const TetCageScene& scene)
{
    state.sceneLoaded = true;
    state.sceneSummary = sceneStats(scene);
    state.skinningModel = tet_cage_sample::runtimeSkinningModelName(scene.skinningModel);
    state.hasSkeletalPlayback = scene.hasSkeletalPlayback();
    state.hasAnimatedSkeletalPlayback = scene.skinningAsset.animated();
    state.hasTetReconstructionErrors = scene.hasTetReconstructionErrors;
    state.cageVertexCount = scene.restVertices.size();
    state.referenceVertexCount = cageReferenceVertices(scene).size();
    state.cageInfluenceRowCount = scene.cageVertexInfluences.size();
    state.dqReferenceRowCount = scene.cageVertexDqReferenceBones.size();
    state.tetCount = scene.tets.size();
    state.microMeshCount = scene.microMeshes.size();
    state.sourceVertexCount = scene.skinningAsset.sourceVertices().size();
    state.boneCount = scene.skinningAsset.boneCount();
    state.animationDurationSeconds = scene.skinningAsset.durationSeconds();
    state.minimumDqRealNorm = scene.minimumDqRealNorm;
    state.surfaceSeamForcedTetCount = scene.seamStats.forcedDirectTetCount;
    state.cageLodDirectRequiredTetCount = scene.cageLodDirectRequiredTetCount;
    state.combinedForcedDirectTetCount = scene.combinedForcedDirectTetCount;

    for (const MicroMesh& microMesh : scene.microMeshes)
    {
        state.microVertexCount += microMesh.vertices.size();
        state.microTriangleCount += microMesh.triangles.size();
        if (!microMesh.triangles.empty()) ++state.nonEmptyMicroMeshCount;
    }
    for (const float error : scene.tetReconstructionErrors)
    {
        if (std::isfinite(error) && error > 0.0f)
        {
            ++state.positiveTetReconstructionErrorCount;
            state.maximumTetReconstructionError = std::max(
                state.maximumTetReconstructionError,
                error);
        }
    }
}

void captureQualificationRuntime(
    RuntimeQualificationState& state,
    const DxrRenderer& renderer)
{
    state.rendererFrameCount = renderer.completedFrameCount();
    state.playbackTimeSeconds = renderer.playbackTimeSeconds();
    state.gpuLocalResourceAuditPassed =
        renderer.gpuLocalResourceAuditCompleted();
    state.hybridDynamicBlasAvailable = renderer.hybridDynamicBlasAvailable();
    state.pureTetOnlyAnimation = renderer.pureTetOnlyAnimationEnabled();
    state.tetQualityFallbackEnabled = renderer.tetQualityFallbackEnabled();
    state.tetQualityClassificationActive =
        state.tetQualityFallbackEnabled && !state.pureTetOnlyAnimation;
    state.currentTetQualityFallbackCandidateCount =
        renderer.currentTetQualityFallbackCandidateCount();
    state.maximumTetQualityFallbackCandidateCount = std::max(
        state.maximumTetQualityFallbackCandidateCount,
        state.currentTetQualityFallbackCandidateCount);
    state.directSkinSliderFraction = renderer.directSkinSliderFraction();
    state.dynamicReconstructionErrorThreshold =
        renderer.dynamicReconstructionErrorThreshold();
}

bool writeRuntimeQualificationReport(
    const SampleConfig& config,
    const RuntimeQualificationState& state,
    const char* status,
    int exitCode,
    const std::string& failure,
    std::string& writeError) noexcept
{
    try
    {
        const std::filesystem::path path =
            std::filesystem::u8path(config.qualificationReport);
        if (path.has_parent_path())
            std::filesystem::create_directories(path.parent_path());

        std::ofstream os(path, std::ios::binary | std::ios::trunc);
        if (!os)
            throw std::runtime_error(
                "Cannot open runtime qualification report for writing: " +
                config.qualificationReport);

        os << "{\n"
           << "  \"schema\": \"tetcage.runtime-qualification.v1\",\n"
           << "  \"created_at_utc\": " << jsonString(utcTimestamp()) << ",\n"
           << "  \"status\": " << jsonString(status) << ",\n"
           << "  \"exit_code\": " << exitCode << ",\n"
           << "  \"failure\": ";
        if (failure.empty()) os << "null";
        else os << jsonString(failure);
        os << ",\n"
           << "  \"request\": {\n"
           << "    \"frames\": " << config.qualificationFrames << ",\n"
           << "    \"width\": " << config.width << ",\n"
           << "    \"height\": " << config.height << ",\n"
           << "    \"vsync\": " << jsonBoolean(config.vsync) << ",\n"
           << "    \"paused\": " << jsonBoolean(config.pause) << ",\n"
           << "    \"playback_speed\": ";
        writeJsonNumber(os, config.playbackSpeed);
        os << "\n  },\n"
           << "  \"inputs\": {\n"
           << "    \"cage_obj\": " << jsonString(config.cageObj) << ",\n"
           << "    \"fragments_obj\": " << jsonString(config.fragmentsObj) << ",\n"
           << "    \"gltf\": " << jsonString(config.gltfFile) << ",\n"
           << "    \"animation_index\": " << config.animationIndex << ",\n"
           << "    \"raytracing_shader\": " << jsonString(config.shaderFile) << ",\n"
           << "    \"tet_update_shader\": " << jsonString(config.tetUpdateShaderFile) << ",\n"
           << "    \"reconstruction_error_obj\": "
           << jsonString(config.reconstructionErrorObj) << "\n"
           << "  },\n"
           << "  \"scene\": {\n"
           << "    \"loaded\": " << jsonBoolean(state.sceneLoaded) << ",\n"
           << "    \"summary\": " << jsonString(state.sceneSummary) << ",\n"
           << "    \"skinning_model\": " << jsonString(state.skinningModel) << ",\n"
           << "    \"has_skeletal_playback\": " << jsonBoolean(state.hasSkeletalPlayback) << ",\n"
           << "    \"has_animated_skeletal_playback\": " << jsonBoolean(state.hasAnimatedSkeletalPlayback) << ",\n"
           << "    \"has_tet_reconstruction_errors\": " << jsonBoolean(state.hasTetReconstructionErrors) << ",\n"
           << "    \"cage_vertices\": " << state.cageVertexCount << ",\n"
           << "    \"reference_vertices\": " << state.referenceVertexCount << ",\n"
           << "    \"cage_influence_rows\": " << state.cageInfluenceRowCount << ",\n"
           << "    \"dq_reference_rows\": " << state.dqReferenceRowCount << ",\n"
           << "    \"tetrahedra\": " << state.tetCount << ",\n"
           << "    \"micro_meshes\": " << state.microMeshCount << ",\n"
           << "    \"non_empty_micro_meshes\": " << state.nonEmptyMicroMeshCount << ",\n"
           << "    \"micro_vertices\": " << state.microVertexCount << ",\n"
           << "    \"micro_triangles\": " << state.microTriangleCount << ",\n"
           << "    \"source_vertices\": " << state.sourceVertexCount << ",\n"
           << "    \"bones\": " << state.boneCount << ",\n"
           << "    \"animation_duration_seconds\": ";
        writeJsonNumber(os, state.animationDurationSeconds);
        os << ",\n    \"minimum_dq_real_norm\": ";
        writeJsonNumber(os, state.minimumDqRealNorm);
        os << ",\n"
           << "    \"positive_tet_reconstruction_errors\": "
           << state.positiveTetReconstructionErrorCount << ",\n"
           << "    \"maximum_tet_reconstruction_error\": ";
        writeJsonNumber(os, state.maximumTetReconstructionError);
        os << ",\n"
           << "    \"surface_seam_forced_tets\": " << state.surfaceSeamForcedTetCount << ",\n"
           << "    \"cage_lod_direct_required_tets\": " << state.cageLodDirectRequiredTetCount << ",\n"
           << "    \"combined_forced_direct_tets\": " << state.combinedForcedDirectTetCount << "\n"
           << "  },\n"
           << "  \"runtime\": {\n"
           << "    \"device_shader_pipeline_resources_initialized\": "
           << jsonBoolean(state.rendererInitialized) << ",\n"
           << "    \"completed_frames\": " << state.completedFrameCount << ",\n"
           << "    \"renderer_frame_counter\": " << state.rendererFrameCount << ",\n"
           << "    \"gpu_local_resource_audit_passed\": "
           << jsonBoolean(state.gpuLocalResourceAuditPassed) << ",\n"
           << "    \"final_gpu_wait_passed\": "
           << jsonBoolean(state.finalGpuWaitPassed) << ",\n"
           << "    \"playback_time_seconds\": ";
        writeJsonNumber(os, state.playbackTimeSeconds);
        os << ",\n"
           << "    \"hybrid_dynamic_blas_available\": "
           << jsonBoolean(state.hybridDynamicBlasAvailable) << ",\n"
           << "    \"pure_tet_only_animation\": "
           << jsonBoolean(state.pureTetOnlyAnimation) << ",\n"
           << "    \"direct_skin_slider_fraction\": ";
        writeJsonNumber(os, state.directSkinSliderFraction);
        os << ",\n"
           << "    \"dynamic_reconstruction_error_threshold\": ";
        writeJsonNumber(os, state.dynamicReconstructionErrorThreshold);
        os << ",\n"
           << "    \"tet_quality_fallback_enabled\": "
           << jsonBoolean(state.tetQualityFallbackEnabled) << ",\n"
           << "    \"tet_quality_classification_active\": "
           << jsonBoolean(state.tetQualityClassificationActive) << ",\n"
           << "    \"current_tet_quality_fallback_candidates\": "
           << state.currentTetQualityFallbackCandidateCount << ",\n"
           << "    \"maximum_tet_quality_fallback_candidates\": "
           << state.maximumTetQualityFallbackCandidateCount << "\n"
           << "  },\n"
           << "  \"scope\": {\n"
           << "    \"gpu_readback_parity\": false,\n"
           << "    \"visual_quality_approval\": false,\n"
           << "    \"performance_benchmark\": false\n"
           << "  }\n"
           << "}\n";
        os.flush();
        if (!os)
            throw std::runtime_error(
                "Failed while writing runtime qualification report: " +
                config.qualificationReport);
        return true;
    }
    catch (const std::exception& e)
    {
        writeError = e.what();
        return false;
    }
    catch (...)
    {
        writeError = "Unknown error while writing runtime qualification report.";
        return false;
    }
}

class StartupCancelled final : public std::exception
{
public:
    const char* what() const noexcept override
    {
        return "Startup cancelled";
    }
};

void layoutStartupControls(HWND hwnd)
{
    if (!g_startupHeading && !g_startupExplanation &&
        !g_startupStatus && !g_startupProgressBar)
    {
        return;
    }

    RECT client = {};
    GetClientRect(hwnd, &client);
    constexpr int Margin = 24;
    const int clientWidth = static_cast<int>(client.right - client.left);
    const int availableWidth = std::max(120, clientWidth - 2 * Margin);
    if (g_startupHeading)
        MoveWindow(g_startupHeading, Margin, 30, availableWidth, 24, TRUE);
    if (g_startupExplanation)
        MoveWindow(g_startupExplanation, Margin, 60, availableWidth, 22, TRUE);
    if (g_startupStatus)
        MoveWindow(g_startupStatus, Margin, 100, availableWidth, 22, TRUE);
    if (g_startupProgressBar)
        MoveWindow(g_startupProgressBar, Margin, 130, availableWidth, 24, TRUE);
}

void setControlFont(HWND control)
{
    if (!control) return;
    const HFONT font = reinterpret_cast<HFONT>(
        GetStockObject(DEFAULT_GUI_FONT));
    SendMessage(control, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
}

void destroyStartupControls(HWND hwnd);

void createStartupControls(HWND hwnd, HINSTANCE instance)
{
    g_startupHeading = CreateWindowExW(
        0,
        L"STATIC",
        L"Initializing renderer: loading assets and creating GPU resources...",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_LEFT,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);
    g_startupExplanation = CreateWindowExW(
        0,
        L"STATIC",
        L"Initialization runs each time you launch the sample.",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_LEFT,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);
    g_startupStatus = CreateWindowExW(
        0,
        L"STATIC",
        L"0% - Preparing startup",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_LEFT,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);
    g_startupProgressBar = CreateWindowExW(
        0,
        PROGRESS_CLASSW,
        L"Startup progress",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | PBS_SMOOTH,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);

    if (!g_startupHeading || !g_startupExplanation ||
        !g_startupStatus || !g_startupProgressBar)
    {
        destroyStartupControls(hwnd);
        throw std::runtime_error("Cannot create native startup progress controls.");
    }

    setControlFont(g_startupHeading);
    setControlFont(g_startupExplanation);
    setControlFont(g_startupStatus);
    if (g_startupProgressBar)
    {
        SendMessage(g_startupProgressBar, PBM_SETRANGE32, 0, 1000);
        SendMessage(g_startupProgressBar, PBM_SETPOS, 0, 0);
    }
    layoutStartupControls(hwnd);
}

void destroyStartupControls(HWND hwnd)
{
    const HWND controls[] = {
        g_startupProgressBar,
        g_startupStatus,
        g_startupExplanation,
        g_startupHeading
    };
    for (HWND control : controls)
    {
        if (control && IsWindow(control)) DestroyWindow(control);
    }
    g_startupProgressBar = nullptr;
    g_startupStatus = nullptr;
    g_startupExplanation = nullptr;
    g_startupHeading = nullptr;
    InvalidateRect(hwnd, nullptr, TRUE);
}

void pumpStartupMessages(HWND hwnd)
{
    MSG msg = {};
    while (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE))
    {
        if (msg.message == WM_QUIT)
        {
            g_startupCancelled = true;
            break;
        }
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }
    if (!IsWindow(hwnd)) g_startupCancelled = true;
    if (g_startupCancelled) throw StartupCancelled();
}

void updateStartupProgress(HWND hwnd, float progress, const char* status)
{
    g_startupProgress = std::max(
        g_startupProgress,
        std::clamp(progress, 0.0f, 1.0f));
    const int progressValue = static_cast<int>(
        std::lround(g_startupProgress * 1000.0f));
    const int percent = static_cast<int>(
        std::lround(g_startupProgress * 100.0f));

    std::ostringstream text;
    text << percent << "% - " << (status ? status : "Working");
    const std::string statusText = text.str();
    if (progressValue != g_startupLastPaintedValue ||
        statusText != g_startupLastStatusText)
    {
        if (g_startupStatus)
            SetWindowTextA(g_startupStatus, statusText.c_str());
        if (g_startupProgressBar)
            SendMessage(g_startupProgressBar, PBM_SETPOS, progressValue, 0);

        std::ostringstream title;
        title << "Skinned Tet Cage DXR Sample - startup " << percent << "%";
        SetWindowTextA(hwnd, title.str().c_str());
        RedrawWindow(
            hwnd,
            nullptr,
            nullptr,
            RDW_INVALIDATE | RDW_UPDATENOW | RDW_ALLCHILDREN);
        g_startupLastPaintedValue = progressValue;
        g_startupLastStatusText = statusText;
    }
    pumpStartupMessages(hwnd);
}

void adjustThresholdByFraction(HWND hwnd, float deltaFraction);
void updateWindowTitle(HWND hwnd);

bool isKeyboardMessage(UINT msg)
{
    return msg == WM_KEYDOWN || msg == WM_KEYUP || msg == WM_SYSKEYDOWN || msg == WM_SYSKEYUP;
}

bool isKeyDownMessage(UINT msg)
{
    return msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN;
}

bool isKeyUpMessage(UINT msg)
{
    return msg == WM_KEYUP || msg == WM_SYSKEYUP;
}

bool isCameraMovementKey(WPARAM key)
{
    // Keyboard letters arrive as uppercase virtual-key values in WM_KEYDOWN.
    // `Y` is kept as an alternate right-strafe key for QWERTZ keyboards, while
    // `D` is the usual QWERTY right-strafe key.
    return key == 'W' || key == 'S' || key == 'A' || key == 'D' || key == 'Y';
}

void releaseCameraMovementKeys()
{
    if (!g_renderer) return;
    g_renderer->setKeyState('W', false);
    g_renderer->setKeyState('S', false);
    g_renderer->setKeyState('A', false);
    g_renderer->setKeyState('Y', false);
    g_renderer->setKeyState('D', false);
}


bool thresholdUiContainsParentPoint(HWND parent, POINT parentPoint)
{
    return childContainsParentPoint(parent, g_thresholdSlider, parentPoint) ||
           childContainsParentPoint(parent, g_thresholdLabel, parentPoint);
}

void beginRenderMouseLook(HWND hwnd, POINT parentPoint)
{
    if (!g_renderer) return;

    // Clicking the slider moves keyboard focus to a child control.  A later
    // right-drag in the 3D area should immediately return input ownership to
    // the render window; otherwise some Win32/control combinations keep routing
    // subsequent pointer messages through the child-control path.
    SetFocus(hwnd);
    SetCapture(hwnd);
    g_mouseLookCapture = true;
    g_renderer->beginMouseLook(parentPoint.x, parentPoint.y);
}

void finishRenderMouseLook(HWND hwnd, bool releaseCapture)
{
    if (g_renderer) g_renderer->endMouseLook();
    g_mouseLookCapture = false;
    if (releaseCapture && GetCapture() == hwnd)
        ReleaseCapture();
}

bool handleApplicationMouse(HWND hwnd, HWND messageHwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    return sample_utilities::windows::handleApplicationMouse(hwnd, messageHwnd, msg, wparam, lparam, g_renderer, g_mouseLookCapture, thresholdUiContainsParentPoint, beginRenderMouseLook, finishRenderMouseLook);
}

bool handleApplicationKey(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    // The threshold slider is a child HWND.  After it receives focus, Windows
    // sends keyboard messages to the trackbar instead of to the main render
    // window.  The render loop also calls this helper before TranslateMessage()
    // for keyboard messages targeted at child controls, so camera keys continue
    // to drive the 3D view even while the slider has focus.  Keeping the input
    // policy in one helper prevents the main HWND and child-control paths from
    // drifting apart as controls are added.
    if (!isKeyboardMessage(msg)) return false;

    // Escape must cancel the startup even though the renderer is
    // deliberately unpublished while progress callbacks pump messages.
    if (isKeyDownMessage(msg) && wparam == VK_ESCAPE)
    {
        if (!g_renderer)
        {
            g_startupCancelled = true;
            if (IsWindow(hwnd)) DestroyWindow(hwnd);
        }
        else
        {
            PostQuitMessage(0);
        }
        return true;
    }

    if (!g_renderer) return false;

    if (isKeyDownMessage(msg))
    {
        if (wparam == VK_SPACE || wparam == 'P')
        {
            const bool wasAlreadyDown = (lparam & (1 << 30)) != 0;
            if (!wasAlreadyDown) g_renderer->togglePause();
            return true;
        }
        if (wparam == 'M')
        {
            const bool wasAlreadyDown = (lparam & (1 << 30)) != 0;
            if (!wasAlreadyDown)
            {
                g_renderer->toggleTetColorMode();
                updateWindowTitle(hwnd);
            }
            return true;
        }
        if (g_renderer->dynamicThresholdSliderEnabled())
        {
            if (wparam == VK_OEM_MINUS || wparam == VK_SUBTRACT || wparam == VK_OEM_4)
            {
                adjustThresholdByFraction(hwnd, -0.02f);
                return true;
            }
            if (wparam == VK_OEM_PLUS || wparam == VK_ADD || wparam == VK_OEM_6)
            {
                adjustThresholdByFraction(hwnd, 0.02f);
                return true;
            }
        }
        if (isCameraMovementKey(wparam))
        {
            g_renderer->setKeyState(wparam, true);
            return true;
        }
    }
    else if (isKeyUpMessage(msg))
    {
        if (isCameraMovementKey(wparam))
        {
            g_renderer->setKeyState(wparam, false);
            return true;
        }
        if (wparam == VK_SPACE || wparam == 'P' || wparam == 'M')
        {
            return true;
        }
    }
    return false;
}

std::string thresholdStatusText()
{
    if (!g_renderer) return "Tet reconstruction error threshold";
    std::ostringstream os;
    if (g_renderer->tetColorModeEnabled())
    {
        os << "View: hybrid tet colors (red = directly skinned mini-BLAS; "
              "other colors = affine tet instances); ";
    }
    else
    {
        os << "View: lit GLB materials; ";
    }
    if (g_renderer->pureTetOnlyAnimationEnabled())
    {
        os << "Direct mini-BLAS slider: 0% - tet-only animation; "
              "no dynamic mini-BLAS updates (safety selectors suspended)";
    }
    else if (g_renderer->directSkinSliderFraction() <= 0.0f &&
             g_renderer->adaptiveDirectRequiredTetCount() != 0u)
    {
        os << "SkeletonAdaptive mandatory direct skinning: "
           << g_renderer->adaptiveDirectRequiredTetCount()
           << " tets (optional slider selectors suspended at zero)";
    }
    else if (g_renderer->errorDrivenDynamicBlasAvailable())
    {
        os << "Direct mini-BLAS slider: "
           << std::lround(g_renderer->directSkinSliderFraction() * 100.0f)
           << "% (strict te cutoff "
           << g_renderer->dynamicReconstructionErrorThreshold()
           << ", max " << g_renderer->maxTetReconstructionError() << ")";
        if (g_renderer->tetQualityFallbackEnabled())
        {
            os << " + animated-tet quality safety fallback ("
               << g_renderer->currentTetQualityFallbackCandidateCount()
               << " conservative candidates)";
        }
    }
    else if (g_renderer->tetQualityFallbackEnabled())
    {
        os << "Animated-tet quality safety fallback enabled ("
           << g_renderer->currentTetQualityFallbackCandidateCount()
           << " conservative candidates)";
        if (!g_renderer->loadedTetReconstructionErrors())
            os << "; no te slider data loaded";
        else if (!g_renderer->hasPositiveTetReconstructionErrors())
            os << "; all loaded te values are zero";
    }
    else if (!g_renderer->loadedTetReconstructionErrors())
    {
        os << "No te records; affine tet path only";
    }
    else if (!g_renderer->hasSkeletalPlayback())
    {
        os << "te records loaded; slider disabled until --gltf/--glb skeletal playback is provided";
    }
    else if (!g_renderer->hasPositiveTetReconstructionErrors())
    {
        os << "te records loaded, but all reconstruction errors are zero; affine tet path only";
    }
    else
    {
        os << "te records loaded; dynamic fallback unavailable";
    }
    if (g_renderer->surfaceSeamSafetyForcedTetCount() != 0u)
    {
        os << (g_renderer->pureTetOnlyAnimationEnabled()
            ? "; copied-surface safety is suspended at zero but has "
            : "; copied-surface safety forces ")
           << g_renderer->surfaceSeamSafetyForcedTetCount()
           << (g_renderer->pureTetOnlyAnimationEnabled()
                ? " eligible tets; differing copied weight pairs "
                : " tets to direct skinning; differing copied weight pairs ")
           << g_renderer->surfaceSeamSafetyWeightMismatchPairCount()
           << ", max TV mismatch "
           << g_renderer->surfaceSeamSafetyMaximumWeightMismatch();
    }
    if (g_renderer->cageLodDirectRequiredTetCount() != 0u)
    {
        os << (g_renderer->pureTetOnlyAnimationEnabled()
            ? "; cage-LOD detail is suspended at zero but has "
            : "; cage-LOD detail forces ")
           << g_renderer->cageLodDirectRequiredTetCount()
           << (g_renderer->pureTetOnlyAnimationEnabled()
                ? " eligible tets above zero"
                : " tets to direct skinning");
    }
    if (g_renderer->directSkinSliderFraction() > 0.0f && g_renderer->adaptiveDirectRequiredTetCount())
        os << "; SkeletonAdaptive mandatory direct tets: " << g_renderer->adaptiveDirectRequiredTetCount();
    return os.str();
}

void updateThresholdLabel()
{
    if (!g_thresholdLabel) return;
    SetWindowTextA(g_thresholdLabel, thresholdStatusText().c_str());
}

void updateWindowTitle(HWND hwnd)
{
    if (!g_renderer) return;
    std::ostringstream os;
    os << "Skinned Tet Cage DXR Sample";
    if (g_renderer->tetColorModeEnabled())
        os << " - tet colors (red = directly skinned mini-BLAS)";
    else
        os << " - lit materials";
    os << " - [M toggles lit/tet colors]";
    if (g_renderer->pureTetOnlyAnimationEnabled())
    {
        os << " - tet-only animation (no dynamic mini-BLAS updates)";
    }
    else if (g_renderer->directSkinSliderFraction() <= 0.0f &&
             g_renderer->adaptiveDirectRequiredTetCount() != 0u)
    {
        os << "SkeletonAdaptive mandatory direct skinning: "
           << g_renderer->adaptiveDirectRequiredTetCount()
           << " tets (optional slider selectors suspended at zero)";
    }
    else if (g_renderer->errorDrivenDynamicBlasAvailable())
    {
        os << " - direct mini-BLAS slider "
           << std::lround(g_renderer->directSkinSliderFraction() * 100.0f)
           << "% (te cutoff "
           << g_renderer->dynamicReconstructionErrorThreshold() << ")";
        if (g_renderer->tetQualityFallbackEnabled())
            os << " + quality safety fallback";
    }
    else if (g_renderer->tetQualityFallbackEnabled())
    {
        os << " - animated-tet quality safety fallback";
    }
    else if (!g_renderer->loadedTetReconstructionErrors())
    {
        os << " - affine tet mode (no te records)";
    }
    else if (!g_renderer->hasSkeletalPlayback())
    {
        os << " - te records loaded, but no skeletal glTF/GLB was loaded";
    }
    else if (!g_renderer->hasPositiveTetReconstructionErrors())
    {
        os << " - te records loaded, but all reconstruction errors are zero";
    }
    else
    {
        os << " - affine tet mode (dynamic fallback unavailable)";
    }
    if (g_renderer->surfaceSeamSafetyForcedTetCount() != 0u)
    {
        os << (g_renderer->pureTetOnlyAnimationEnabled()
            ? " - copied-surface safety suspended at slider zero: "
            : " - copied-surface safety: ")
           << g_renderer->surfaceSeamSafetyForcedTetCount()
           << " tets forced direct, "
           << g_renderer->surfaceSeamSafetyWeightMismatchPairCount()
           << " copied weight pairs differ, max TV "
           << g_renderer->surfaceSeamSafetyMaximumWeightMismatch();
    }
    if (g_renderer->cageLodDirectRequiredTetCount() != 0u)
    {
        os << (g_renderer->pureTetOnlyAnimationEnabled()
            ? " - cage-LOD detail suspended at slider zero: "
            : " - cage-LOD detail: ")
           << g_renderer->cageLodDirectRequiredTetCount()
           << (g_renderer->pureTetOnlyAnimationEnabled()
                ? " tets eligible for direct skinning above zero"
                : " tets forced direct above zero");
    }
    SetWindowTextA(hwnd, os.str().c_str());
    updateThresholdLabel();
}

void setSliderFromRenderer()
{
    if (!g_thresholdSlider || !g_renderer) return;
    SendMessage(
        g_thresholdSlider,
        TBM_SETPOS,
        TRUE,
        static_cast<LPARAM>(std::lround(
            g_renderer->directSkinSliderFraction() * 1000.0f)));
}

void repaintThresholdSlider()
{
    // Force a cheap child repaint after each frame so the reconstruction-error
    // authoring UI remains visible during live threshold scrubbing. The label
    // also reports missing skeletal playback or an all-zero te field.
    if (g_thresholdLabel)
        RedrawWindow(g_thresholdLabel, nullptr, nullptr, RDW_INVALIDATE | RDW_UPDATENOW | RDW_NOERASE);
    if (g_thresholdSlider)
        RedrawWindow(g_thresholdSlider, nullptr, nullptr, RDW_INVALIDATE | RDW_UPDATENOW | RDW_NOERASE);
}

void updateThresholdFromSlider(HWND hwnd)
{
    if (!g_thresholdSlider || !g_renderer) return;
    if (!g_renderer->dynamicThresholdSliderEnabled())
    {
        updateWindowTitle(hwnd);
        return;
    }
    const int pos = static_cast<int>(SendMessage(g_thresholdSlider, TBM_GETPOS, 0, 0));
    g_renderer->setDirectSkinSliderFraction(
        static_cast<float>(pos) / 1000.0f);
    updateWindowTitle(hwnd);
}

void adjustThresholdByFraction(HWND hwnd, float deltaFraction)
{
    if (!g_renderer || !g_renderer->dynamicThresholdSliderEnabled()) return;
    g_renderer->setDirectSkinSliderFraction(
        g_renderer->directSkinSliderFraction() + deltaFraction);
    setSliderFromRenderer();
    updateWindowTitle(hwnd);
}

void createThresholdSliderIfAvailable(HWND hwnd, HINSTANCE instance)
{
    sample_utilities::windows::createThresholdSliderIfAvailable(hwnd, instance, g_renderer, g_thresholdLabel, g_thresholdSlider, DynamicThresholdSliderID, setSliderFromRenderer, updateThresholdLabel, repaintThresholdSlider);
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    switch (msg)
    {
    case WM_SIZE:
        layoutStartupControls(hwnd);
        if (g_thresholdLabel)
            MoveWindow(g_thresholdLabel, 12, 6, 720, 20, TRUE);
        if (g_thresholdSlider)
            MoveWindow(g_thresholdSlider, 12, 28, 360, 32, TRUE);
        if (g_renderer && g_rendererReadyForResizeMessages &&
            wparam != SIZE_MINIMIZED)
        {
            const uint32_t w = LOWORD(lparam);
            const uint32_t h = HIWORD(lparam);
            g_renderer->resize(w, h);
        }
        return 0;
    case WM_HSCROLL:
        if (reinterpret_cast<HWND>(lparam) == g_thresholdSlider)
        {
            updateThresholdFromSlider(hwnd);
            return 0;
        }
        break;
    case WM_KEYDOWN:
    case WM_SYSKEYDOWN:
    case WM_KEYUP:
    case WM_SYSKEYUP:
        if (handleApplicationKey(hwnd, msg, wparam, lparam)) return 0;
        break;
    case WM_RBUTTONDOWN:
    case WM_RBUTTONUP:
    case WM_MOUSEMOVE:
        if (handleApplicationMouse(hwnd, hwnd, msg, wparam, lparam)) return 0;
        break;
    case WM_CONTEXTMENU:
        // Right mouse drag is used for free-look, so suppress the default
        // context-menu message that Windows may generate after a right click.
        return 0;
    case WM_CAPTURECHANGED:
        // Capture changes during normal right-button release are expected.  Only
        // clear the camera-drag state if capture is stolen while mouse look is
        // active; do not clear keyboard movement here, because releasing the
        // right mouse button while holding W/A/S/D should not stop translation.
        if (g_mouseLookCapture && reinterpret_cast<HWND>(lparam) != hwnd)
            finishRenderMouseLook(hwnd, false);
        break;
    case WM_KILLFOCUS:
    {
        // The threshold slider is a child HWND.  Moving focus from the parent to
        // that child should not be treated like the application losing focus;
        // otherwise camera input can appear to die after the slider is used.
        HWND nextFocus = reinterpret_cast<HWND>(wparam);
        if (!nextFocus || (nextFocus != hwnd && !IsChild(hwnd, nextFocus)))
        {
            finishRenderMouseLook(hwnd, true);
            releaseCameraMovementKeys();
        }
        break;
    }
    case WM_ACTIVATEAPP:
        if (!wparam && g_renderer)
        {
            // If the slider owns focus and the user Alt-Tabs away while a
            // movement key is held, the key-up message belongs to another app.
            // Clear movement here to avoid a stuck camera state when returning.
            finishRenderMouseLook(hwnd, true);
            releaseCameraMovementKeys();
        }
        break;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }
    return DefWindowProc(hwnd, msg, wparam, lparam);
}

HWND createMainWindow(HINSTANCE instance, uint32_t width, uint32_t height)
{
    INITCOMMONCONTROLSEX icc = {};
    icc.dwSize = sizeof(icc);
    icc.dwICC = ICC_BAR_CLASSES | ICC_PROGRESS_CLASS;
    if (!InitCommonControlsEx(&icc))
        throw std::runtime_error("InitCommonControlsEx failed for startup progress controls.");
    const wchar_t* className = L"SkinnedTetCageDXRSampleWindow";
    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = windowProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = GetSysColorBrush(COLOR_WINDOW);
    wc.lpszClassName = className;
    RegisterClassExW(&wc);

    RECT rect = { 0, 0, static_cast<LONG>(width), static_cast<LONG>(height) };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"Skinned Tet Cage DXR Sample",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        rect.right - rect.left,
        rect.bottom - rect.top,
        nullptr,
        nullptr,
        instance,
        nullptr);
    if (!hwnd) throw std::runtime_error("CreateWindowEx failed.");

    // Show the native window and startup controls before any asset or
    // D3D12/DXR work. Progress callbacks pump messages so this window paints,
    // resizes, and closes normally throughout initialization.
    createStartupControls(hwnd, instance);

    // The te-threshold UI is created after the renderer has loaded the cage.
    // Cages without reconstruction-error records use only the affine static-BLAS
    // path. The visible control is disabled when skeletal playback or a positive
    // error range is missing.
    ShowWindow(hwnd, SW_SHOWDEFAULT);
    UpdateWindow(hwnd);
    return hwnd;
}

void messageBoxError(const std::string& message)
{
    MessageBoxA(nullptr, message.c_str(), "SkinnedTetCageDXRSample error", MB_ICONERROR | MB_OK);
}
} // namespace

int runSampleApplication(HINSTANCE instance)
{
    SampleConfig config;
    bool configParsed = false;
    RuntimeQualificationState qualification;
    HWND hwnd = nullptr;
    std::unique_ptr<DxrRenderer> renderer;
    try
    {
        int argc = 0;
        wchar_t** argv = CommandLineToArgvW(GetCommandLineW(), &argc);
        if (!argv) throw std::runtime_error("CommandLineToArgvW failed.");
        try
        {
            config = parseCommandLine(argc, argv);
        }
        catch (...)
        {
            LocalFree(argv);
            throw;
        }
        LocalFree(argv);
        configParsed = true;

        hwnd = createMainWindow(instance, config.width, config.height);
        g_startupProgress = 0.0f;
        g_startupCancelled = false;
        g_rendererReadyForResizeMessages = false;
        g_startupLastPaintedValue = -1;
        g_startupLastStatusText.clear();
        const StartupProgressCallback startupProgress =
            [hwnd](float progress, const char* status)
            {
                updateStartupProgress(hwnd, progress, status);
            };
        reportStartupProgress(startupProgress, 0.0f, "Preparing asset paths and startup configuration");

        TetCageScene scene = loadTetCageScene(
            config.cageObj,
            config.fragmentsObj,
            config.gltfFile,
            config.animationIndex,
            config.cageAnimationFile,
            config.reconstructionErrorObj,
            mapStartupProgress(startupProgress, 0.02f, 0.60f),
            GltfSkinning::AssetLoadPolicy::Dxr, config.allowMissingTextures);

        OutputDebugStringA(("Loaded scene: " + sceneStats(scene) + "\n").c_str());

        if (config.qualificationEnabled())
        {
            captureQualificationScene(qualification, scene);
            if (!qualification.hasSkeletalPlayback ||
                !qualification.hasAnimatedSkeletalPlayback)
            {
                throw std::runtime_error(
                    "Runtime qualification requires a valid glTF/GLB skin, animation, "
                    "and complete cage skinning influences.");
            }
        }

        renderer = std::make_unique<DxrRenderer>(
            hwnd,
            config,
            std::move(scene),
            mapStartupProgress(startupProgress, 0.61f, 0.99f));
        if (config.qualificationEnabled())
        {
            qualification.rendererInitialized = true;
            captureQualificationRuntime(qualification, *renderer);
        }

        // WM_SIZE keeps the overlay laid out while g_renderer deliberately
        // remains unpublished. Reconcile those deferred sizes directly now
        // that all D3D12 objects exist.
        uint32_t preparedClientWidth = config.width;
        uint32_t preparedClientHeight = config.height;
        const auto reconcileClientSize =
            [&](const StartupProgressCallback& resizeProgress)
            {
                RECT client = {};
                if (!GetClientRect(hwnd, &client)) return false;
                const uint32_t clientWidth = static_cast<uint32_t>(
                    std::max(0L, client.right - client.left));
                const uint32_t clientHeight = static_cast<uint32_t>(
                    std::max(0L, client.bottom - client.top));
                if (clientWidth == 0u || clientHeight == 0u ||
                    (clientWidth == preparedClientWidth &&
                     clientHeight == preparedClientHeight))
                {
                    return false;
                }
                renderer->resize(clientWidth, clientHeight, resizeProgress);
                preparedClientWidth = clientWidth;
                preparedClientHeight = clientHeight;
                return true;
            };
        reconcileClientSize(
            mapStartupProgress(startupProgress, 0.990f, 0.994f));

        if (config.qualificationEnabled())
        {
            for (uint32_t frame = 0u; frame < config.qualificationFrames; ++frame)
            {
                const float frameBegin = 0.995f + 0.004f *
                    (static_cast<float>(frame) /
                     static_cast<float>(config.qualificationFrames));
                const float frameEnd = 0.995f + 0.004f *
                    (static_cast<float>(frame + 1u) /
                     static_cast<float>(config.qualificationFrames));
                std::ostringstream status;
                status << "Runtime qualification frame " << (frame + 1u)
                       << " of " << config.qualificationFrames;
                reportStartupProgress(
                    startupProgress,
                    frameBegin,
                    status.str().c_str());
                renderer->updateAndRender(
                    mapStartupProgress(startupProgress, frameBegin, frameEnd));
                ++qualification.completedFrameCount;
                captureQualificationRuntime(qualification, *renderer);
            }

            renderer->waitForGpu();
            qualification.finalGpuWaitPassed = true;
            captureQualificationRuntime(qualification, *renderer);
            if (qualification.completedFrameCount != config.qualificationFrames ||
                qualification.rendererFrameCount != config.qualificationFrames)
            {
                throw std::runtime_error(
                    "Runtime qualification frame-count invariant failed.");
            }

            reportStartupProgress(
                startupProgress,
                1.0f,
                "Runtime qualification complete; writing JSON result");
            destroyStartupControls(hwnd);
            renderer.reset();
            if (IsWindow(hwnd)) DestroyWindow(hwnd);
            hwnd = nullptr;

            std::string reportError;
            if (!writeRuntimeQualificationReport(
                    config,
                    qualification,
                    "passed",
                    0,
                    std::string(),
                    reportError))
            {
                OutputDebugStringA((reportError + "\n").c_str());
                return 3;
            }
            return 0;
        }

        // A progress heartbeat can dispatch another WM_SIZE while a frame or
        // startup resize is waiting on the GPU. Keep the renderer unpublished,
        // and repeat resize -> present -> recheck until the first visible frame
        // matches the latest client size. The equality check after the 100%
        // callback closes the final deferred-resize race as well.
        for (;;)
        {
            reportStartupProgress(
                startupProgress,
                0.995f,
                "Building and presenting the first interactive DXR frame");
            renderer->updateAndRender(
                mapStartupProgress(startupProgress, 0.995f, 0.998f));

            reportStartupProgress(
                startupProgress,
                0.999f,
                "Reconciling the final window size after first-frame startup");
            if (reconcileClientSize(
                    mapStartupProgress(startupProgress, 0.999f, 0.9995f)))
            {
                continue;
            }

            reportStartupProgress(
                startupProgress,
                1.0f,
                "Ready - the first interactive DXR frame has been presented");
            if (!reconcileClientSize(
                    mapStartupProgress(startupProgress, 1.0f, 1.0f)))
            {
                break;
            }
        }
        destroyStartupControls(hwnd);
        // Publish the renderer only after every startup callback/fence wait and
        // resize reconciliation has completed. A heartbeat can therefore never
        // dispatch WM_SIZE or input back into a renderer operation in progress.
        g_renderer = renderer.get();
        g_rendererReadyForResizeMessages = true;
        if (config.showSlider)
            createThresholdSliderIfAvailable(hwnd, instance);
        setSliderFromRenderer();
        updateWindowTitle(hwnd);

        MSG msg = {};
        while (msg.message != WM_QUIT)
        {
            if (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE))
            {
                if (msg.hwnd == hwnd || IsChild(hwnd, msg.hwnd))
                {
                    if (isKeyboardMessage(msg.message))
                    {
                        // Route application-wide keyboard controls before
                        // TranslateMessage()/DispatchMessage().  This is especially
                        // important for the reconstruction-error threshold trackbar: once the
                        // user clicks the slider, it owns keyboard focus and would
                        // otherwise swallow W/A/S/D/Y, pause, and threshold shortcut
                        // keys that are meant to control the 3D viewer.
                        if (handleApplicationKey(hwnd, msg.message, msg.wParam, msg.lParam))
                            continue;
                    }
                    if (isMouseLookMessage(msg.message))
                    {
                        // The same child-HWND issue applies to mouse look after
                        // a slider drag: queued mouse messages may still target
                        // the trackbar.  Route right-drag camera controls through
                        // the parent window using converted client coordinates.
                        if (handleApplicationMouse(hwnd, msg.hwnd, msg.message, msg.wParam, msg.lParam))
                            continue;
                    }
                }
                TranslateMessage(&msg);
                DispatchMessage(&msg);
            }
            else
            {
                renderer->updateAndRender();
                repaintThresholdSlider();
            }
        }

        if (g_thresholdSlider)
        {
            DestroyWindow(g_thresholdSlider);
            g_thresholdSlider = nullptr;
        }
        if (g_thresholdLabel)
        {
            DestroyWindow(g_thresholdLabel);
            g_thresholdLabel = nullptr;
        }
        g_renderer = nullptr;
        g_rendererReadyForResizeMessages = false;
        renderer.reset();
        return 0;
    }
    catch (const StartupCancelled&)
    {
        g_renderer = nullptr;
        g_rendererReadyForResizeMessages = false;
        if (configParsed && config.qualificationEnabled())
        {
            if (renderer) captureQualificationRuntime(qualification, *renderer);
            const std::string failure =
                "Runtime qualification was cancelled by Window Close or Escape.";
            std::string reportError;
            const bool wroteReport = writeRuntimeQualificationReport(
                config,
                qualification,
                "cancelled",
                2,
                failure,
                reportError);
            OutputDebugStringA((failure + "\n").c_str());
            if (!wroteReport)
                OutputDebugStringA((reportError + "\n").c_str());
            renderer.reset();
            if (hwnd && IsWindow(hwnd))
            {
                destroyStartupControls(hwnd);
                DestroyWindow(hwnd);
            }
            return wroteReport ? 2 : 3;
        }
        return 0;
    }
    catch (const std::exception& e)
    {
        g_renderer = nullptr;
        g_rendererReadyForResizeMessages = false;
        if (configParsed && config.qualificationEnabled())
        {
            if (renderer) captureQualificationRuntime(qualification, *renderer);
            std::string reportError;
            const bool wroteReport = writeRuntimeQualificationReport(
                config,
                qualification,
                "failed",
                1,
                e.what(),
                reportError);
            OutputDebugStringA((std::string(e.what()) + "\n").c_str());
            if (!wroteReport)
                OutputDebugStringA((reportError + "\n").c_str());
            renderer.reset();
            if (hwnd && IsWindow(hwnd))
            {
                destroyStartupControls(hwnd);
                DestroyWindow(hwnd);
            }
            return wroteReport ? 1 : 3;
        }
        messageBoxError(e.what());
        return 1;
    }
}
