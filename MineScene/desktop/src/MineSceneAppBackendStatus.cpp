#include "ms/MineSceneApp.h"

#include <GLFW/glfw3.h>

#include <filesystem>

namespace fs = std::filesystem;

namespace ms
{

void MineSceneApp::pollBackendStatus_()
{
    const double now = window_ ? glfwGetTime() : 0.0;
    if ( lastBackendStatusPollTime_ >= 0.0 &&
         now - lastBackendStatusPollTime_ < 1.0 )
        return;
    lastBackendStatusPollTime_ = now;
    backendStatus_ = ReadLocalBackendStatus(
        fs::path( localVdbRoot_ ) / "backend_comm_exec" );
}

} // namespace ms
