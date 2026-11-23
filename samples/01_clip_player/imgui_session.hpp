#pragma once

// The Dear ImGui context and its GLFW input backend, for the lifetime of the window.

#include "sample_window.hpp"

#include <imgui.h>
#include <imgui_impl_glfw.h>

namespace bytee::samples {

class ImGuiSession {
public:
    explicit ImGuiSession(const SampleWindow& window) {
        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGui::GetIO().IniFilename = nullptr;
        ImGui_ImplGlfw_InitForOther(window.glfw_window(), true);
    }
    ImGuiSession(const ImGuiSession&) = delete;
    ImGuiSession& operator=(const ImGuiSession&) = delete;
    ~ImGuiSession() {
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
    }

    // Starts an ImGui frame (call ImGui::Render() when the UI is built).
    void new_frame() const {
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
    }
};

} // namespace bytee::samples
