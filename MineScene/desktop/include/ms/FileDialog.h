#pragma once

#include "ms/SceneTypes.h"

#include <filesystem>
#include <string>
#include <vector>

namespace ms
{

struct OpenDataDialogLabels
{
    const char* title{ "" };
    const char* subtitle{ "" };
    const char* currentDirLabel{ "" };
    const char* pathLabel{ "" };
    const char* backLabel{ "" };
    const char* forwardLabel{ "" };
    const char* parentLabel{ "" };
    const char* refreshLabel{ "" };
    const char* openLabel{ "" };
    const char* cancelLabel{ "" };
};

struct OpenDataDialogResult
{
    std::vector<std::filesystem::path> pathsToOpen;
    std::string statusMessage;
};

OpenDataDialogResult DrawOpenDataDialog(
    FileDialogState& state,
    int windowWidth,
    int windowHeight,
    const OpenDataDialogLabels& labels );

} // namespace ms
