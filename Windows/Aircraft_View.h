#pragma once

// "3D View" window (Flight tab): a 3D airplane that follows the vehicle's live roll, pitch and heading.
//
// The scene is drawn with OpenGL into an off-screen framebuffer whose texture is shown with
// ImGui::Image, so it docks, resizes and hides like any other window.
//
// Model: if assets/aircraft.obj exists it is loaded (positions and faces; centered and scaled
// automatically), otherwise a simple built-in airplane is shown. See the model-orientation
// constants at the top of Aircraft_View.cpp if your model points the wrong way.
//
// Mouse: left-drag orbits the camera, wheel zooms, double-click resets the view.

namespace AircraftView {
    inline constexpr const char* kWindowTitle = "3D View";

    void ShowWindow(bool* p_open);
    void Shutdown();  // frees GL objects; call before the GL context is destroyed
}
