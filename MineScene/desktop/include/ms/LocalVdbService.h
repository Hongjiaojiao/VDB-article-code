#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace ms
{

using LocalVdbProgressCallback = std::function<bool( float progress, const std::string& detail )>;

struct InitialMapBuildRequest
{
    std::filesystem::path databaseRoot;
    std::filesystem::path buildExecutable;
    std::filesystem::path pointCloudPath;
    std::string mapId;
    std::string versionId{ "v000001_initial" };
    std::string storageMode{ "tiled" };
    double voxelSize{ 0.05 };
    double originX{ 0.0 };
    double originY{ 0.0 };
    double originZ{ 0.0 };
    double tileSizeX{ 100.0 };
    double tileSizeY{ 100.0 };
};

struct InitialMapBuildResult
{
    bool ok{ false };
    bool canceled{ false };
    std::string taskId;
    std::string message;
    std::string errorCode;
};

struct LocalMapTile
{
    std::int64_t x{ 0 };
    std::int64_t y{ 0 };
    std::string path;
    bool fileExists{ false };
};

struct LocalMapInfo
{
    std::string mapId;
    std::string versionId;
    std::string storageMode;
    double voxelSize{ 0.0 };
    double tileSizeX{ 100.0 };
    double tileSizeY{ 100.0 };
    double initialTime{ 0.0 };
    double latestTime{ 0.0 };
    std::uint64_t updateCount{ 0 };
    bool hasBounds{ false };
    double minX{ 0.0 };
    double maxX{ 0.0 };
    double minY{ 0.0 };
    double maxY{ 0.0 };
    std::vector<LocalMapTile> tiles;
};

struct LocalMapCatalogResult
{
    bool ok{ false };
    std::vector<LocalMapInfo> maps;
    std::string errorCode;
    std::string message;
};

struct LocalUpdateWindowSettingsResult
{
    bool ok{ false };
    int durationMinutes{ 10 };
    std::uint64_t activeWindowCount{ 0 };
    std::string errorCode;
    std::string message;
};

struct LocalBackendBatchStatus
{
    std::string receiptId;
    std::string vehicleId;
    std::string status;
    std::uint64_t addedFileCount{ 0 };
    std::uint64_t removedFileCount{ 0 };
};

struct LocalBackendWindowStatus
{
    std::string windowId;
    std::string mapId;
    std::string versionId;
    std::string status;
    std::string taskId;
    std::string errorMessage;
    double startTime{ 0.0 };
    double endTime{ 0.0 };
    std::uint64_t addedFileCount{ 0 };
    std::uint64_t removedFileCount{ 0 };
    std::vector<LocalBackendBatchStatus> batches;
};

struct LocalBackendStatusResult
{
    bool ok{ false };
    std::string serviceStatus;
    double generatedTime{ 0.0 };
    int windowDurationMinutes{ 10 };
    std::uint64_t uploadingFileCount{ 0 };
    std::uint64_t readyFileCount{ 0 };
    std::vector<LocalBackendWindowStatus> windows;
    std::string errorCode;
    std::string message;
};

struct LocalHistoryQueryRequest
{
    std::filesystem::path databaseRoot;
    std::filesystem::path queryExecutable;
    std::string mapId;
    std::string versionId;
    std::string queryType{ "global" };
    double timestamp{ 0.0 };
    double minX{ 0.0 };
    double maxX{ 0.0 };
    double minY{ 0.0 };
    double maxY{ 0.0 };
    std::vector<std::pair<std::int64_t, std::int64_t>> tiles;
    std::filesystem::path outputPath;
    std::filesystem::path reportPath;
};

struct LocalHistoryQueryResult
{
    bool ok{ false };
    bool canceled{ false };
    std::filesystem::path outputPath;
    std::filesystem::path reportPath;
    std::string processLog;
    std::string errorCode;
    std::string message;
    double elapsedSeconds{ 0.0 };
};

InitialMapBuildResult RunLocalInitialMapBuild(
    const InitialMapBuildRequest& request,
    const LocalVdbProgressCallback& progressCallback );

LocalMapCatalogResult ScanLocalMapCatalog( const std::filesystem::path& databaseRoot );

LocalUpdateWindowSettingsResult ReadLocalUpdateWindowSettings(
    const std::filesystem::path& backendTaskRoot );

LocalUpdateWindowSettingsResult WriteLocalUpdateWindowDuration(
    const std::filesystem::path& backendTaskRoot,
    int durationMinutes );

LocalBackendStatusResult ReadLocalBackendStatus(
    const std::filesystem::path& backendTaskRoot );

LocalHistoryQueryResult RunLocalHistoryQuery(
    const LocalHistoryQueryRequest& request,
    const LocalVdbProgressCallback& progressCallback );

} // namespace ms
