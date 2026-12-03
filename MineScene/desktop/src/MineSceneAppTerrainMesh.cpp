#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <future>
#include <utility>

namespace ms
{

bool MineSceneApp::isTerrainMeshRunning_() const
{
    return terrainMeshFuture_.valid() &&
        terrainMeshFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready;
}

void MineSceneApp::startTerrainMeshBuild_()
{
    if ( terrainMeshFuture_.valid() )
    {
        if ( terrainMeshFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
        {
            terrainMeshStatusMessage_ = trc( "已有 Mesh 构建任务正在运行。", "A mesh build is already running." );
            return;
        }
        pollTerrainMeshJob_();
    }

    const auto selected = std::find_if( objects_.begin(), objects_.end(), []( const SceneObject& object )
    {
        return object.selected;
    } );
    if ( selected == objects_.end() || selectedCount_() != 1 ||
         selected->kind != DataKind::PointCloud || selected->pointPositions.empty() )
    {
        terrainMeshStatusMessage_ = trc(
            "请选择一个已完整加载的点云图层。",
            "Select one fully loaded point-cloud layer." );
        return;
    }

    TerrainMeshOptions options = terrainMeshOptions_;
    options.cellSize = std::clamp( options.cellSize, 0.05f, 20.0f );
    options.minPointsPerCell = std::clamp<std::uint32_t>( options.minPointsPerCell, 3u, 100000u );
    options.maxTriangleHeightRange = std::max( options.maxTriangleHeightRange, 0.0f );
    options.maxOutlierRatio = std::clamp( options.maxOutlierRatio, 0.0f, 0.49f );
    const float madMultipliers[] = { 4.0f, 3.0f, 2.5f };
    terrainMeshFilterStrength_ = std::clamp( terrainMeshFilterStrength_, 0, 2 );
    options.elevationMadMultiplier = madMultipliers[terrainMeshFilterStrength_];
    options.planeResidualMadMultiplier = madMultipliers[terrainMeshFilterStrength_];
    options.neighborhoodResidualMadMultiplier = madMultipliers[terrainMeshFilterStrength_];
    terrainMeshOptions_ = options;

    std::vector<glm::vec3> points = selected->pointPositions;
    std::vector<glm::u8vec4> colors = selected->pointColors;
    const std::string sourceName = selected->name;
    const std::filesystem::path sourcePath = selected->sourcePath;
    const glm::dvec3 sourceCenterD = selected->sourceCenterD;
    const glm::vec3 renderTranslation = selected->renderTranslation;

    terrainMeshStatusMessage_ = trc( "正在后台构建 Mesh...", "Building mesh in the background..." );
    statusMessage_ = terrainMeshStatusMessage_;
    terrainMeshFuture_ = std::async( std::launch::async,
        [points = std::move( points ), colors = std::move( colors ), options,
         sourceName, sourcePath, sourceCenterD, renderTranslation]() mutable
        {
            const auto begin = std::chrono::steady_clock::now();
            TerrainMeshJobResult result;
            result.sourceName = sourceName;
            result.sourcePath = sourcePath;
            result.sourceCenterD = sourceCenterD;
            result.renderTranslation = renderTranslation;
            result.outlierFilterEnabled = options.rejectHeightOutliers;
            result.build = BuildTerrainMesh( points, colors, options );
            if ( result.build.ok )
            {
                SceneObject accelerationObject;
                accelerationObject.kind = DataKind::Mesh;
                accelerationObject.vertices = std::move( result.build.vertices );
                accelerationObject.indices = std::move( result.build.indices );
                BuildMeshAcceleration( accelerationObject );
                result.build.vertices = std::move( accelerationObject.vertices );
                result.build.indices = std::move( accelerationObject.indices );
                result.meshBvhTriangles = std::move( accelerationObject.meshBvhTriangles );
                result.meshBvhNodes = std::move( accelerationObject.meshBvhNodes );
            }
            result.elapsedSeconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - begin ).count();
            return result;
        } );
}

void MineSceneApp::pollTerrainMeshJob_()
{
    if ( !terrainMeshFuture_.valid() ||
         terrainMeshFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
        return;

    TerrainMeshJobResult result = terrainMeshFuture_.get();
    if ( !result.build.ok )
    {
        terrainMeshStatusMessage_ = std::string( trc( "Mesh 构建失败：", "Mesh build failed: " ) ) + result.build.error;
        statusMessage_ = terrainMeshStatusMessage_;
        return;
    }

    SceneObject mesh;
    mesh.name = result.sourceName + "_mesh";
    mesh.sourcePath = result.sourcePath;
    mesh.kind = DataKind::Mesh;
    mesh.vertices = std::move( result.build.vertices );
    mesh.indices = std::move( result.build.indices );
    mesh.localBounds = result.build.localBounds;
    mesh.bounds = mesh.localBounds;
    mesh.sourceCenterD = result.sourceCenterD;
    mesh.renderTranslation = result.renderTranslation;
    if ( mesh.bounds.valid )
    {
        mesh.bounds.min += mesh.renderTranslation;
        mesh.bounds.max += mesh.renderTranslation;
    }
    mesh.rawVertexCount = mesh.vertices.size();
    mesh.rawFaceCount = mesh.indices.size() / 3u;
    mesh.meshBvhTriangles = std::move( result.meshBvhTriangles );
    mesh.meshBvhNodes = std::move( result.meshBvhNodes );

    if ( !renderBackend_ || !renderBackend_->uploadSceneObject( mesh ) )
    {
        terrainMeshStatusMessage_ = trc( "Mesh 已生成，但上传 GPU 失败。", "Mesh was generated, but GPU upload failed." );
        statusMessage_ = terrainMeshStatusMessage_;
        return;
    }

    clearSelection_();
    mesh.selected = true;
    objects_.push_back( std::move( mesh ) );
    lastLayerSelectionIndex_ = static_cast<int>( objects_.size() - 1u );
    invalidateViewProjectionCache_();

    terrainMeshStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
        ? "Mesh 构建完成：" + HumanCount( objects_.back().rawVertexCount ) + " 个顶点，" +
            HumanCount( objects_.back().rawFaceCount ) + " 个三角面，耗时 " +
            std::to_string( result.elapsedSeconds ) + " 秒"
        : "Mesh build completed: " + HumanCount( objects_.back().rawVertexCount ) + " vertices, " +
            HumanCount( objects_.back().rawFaceCount ) + " triangles in " +
            std::to_string( result.elapsedSeconds ) + " s";
    if ( result.outlierFilterEnabled )
    {
        terrainMeshStatusMessage_ += language_ == UiLanguage::SimplifiedChinese
            ? "；自适应剔除 " + HumanCount( result.build.rejectedOutlierCount ) + " 个异常点，舍弃 " +
                HumanCount( result.build.rejectedCellCount ) + " 个点数不足栅格，" +
                HumanCount( result.build.correctedNeighborhoodVertexCount ) + " 个孤立凸起栅格已按邻域坡面修复，" +
                HumanCount( result.build.outlierCappedCellCount ) + " 个栅格达到剔除比例上限"
            : "; rejected " + HumanCount( result.build.rejectedOutlierCount ) + " outliers and " +
                HumanCount( result.build.rejectedCellCount ) + " low-density cells and " +
                HumanCount( result.build.correctedNeighborhoodVertexCount ) + " isolated protrusion cells repaired from the neighborhood surface; " +
                HumanCount( result.build.outlierCappedCellCount ) + " cells reached the rejection cap";
    }
    statusMessage_ = terrainMeshStatusMessage_;
}

void MineSceneApp::drawTerrainMeshDialog_()
{
    if ( !terrainMeshDialogVisible_ )
        return;

    ImGui::SetNextWindowSize( ImVec2( 560.0f, 420.0f ), ImGuiCond_FirstUseEver );
    if ( !ImGui::Begin(
             trc( "从点云构建地表 Mesh", "Build terrain mesh from point cloud" ),
             &terrainMeshDialogVisible_, ImGuiWindowFlags_NoCollapse ) )
    {
        ImGui::End();
        return;
    }

    const auto selected = std::find_if( objects_.begin(), objects_.end(), []( const SceneObject& object )
    {
        return object.selected;
    } );
    const bool validSelection = selected != objects_.end() && selectedCount_() == 1 &&
        selected->kind == DataKind::PointCloud && !selected->pointPositions.empty();
    const bool running = isTerrainMeshRunning_();

    if ( validSelection )
    {
        ImGui::Text( "%s: %s", trc( "点云", "Point cloud" ), selected->name.c_str() );
        ImGui::Text( "%s: %s", trc( "完整点数", "Full point count" ), HumanCount( selected->pointPositions.size() ).c_str() );
    }
    else
    {
        ImGui::TextWrapped( "%s", trc(
            "请在 DB 树中仅选择一个点云图层。构建使用内存中的完整点集，不使用 GPU 显示抽样。",
            "Select exactly one point-cloud layer. The build uses the full in-memory point set, not the GPU display sample." ) );
    }

    ImGui::Separator();
    ImGui::InputFloat( trc( "网格分辨率（米）", "Grid resolution (m)" ), &terrainMeshOptions_.cellSize, 0.05f, 0.5f, "%.2f" );
    int minPoints = static_cast<int>( terrainMeshOptions_.minPointsPerCell );
    if ( ImGui::InputInt( trc( "单元最少点数", "Minimum points per cell" ), &minPoints, 1, 10 ) )
        terrainMeshOptions_.minPointsPerCell = static_cast<std::uint32_t>( std::max( minPoints, 3 ) );
    ImGui::InputFloat(
        trc( "三角面最大高差（米，0=不限）", "Maximum triangle height range (m, 0=off)" ),
        &terrainMeshOptions_.maxTriangleHeightRange, 0.5f, 2.0f, "%.2f" );
    ImGui::Checkbox( trc( "异常高程自适应过滤", "Adaptive elevation outlier filtering" ),
        &terrainMeshOptions_.rejectHeightOutliers );
    if ( terrainMeshOptions_.rejectHeightOutliers )
    {
        ImGui::Combo( trc( "过滤强度", "Filter strength" ), &terrainMeshFilterStrength_,
            trc( "弱\0标准\0强\0", "Weak\0Standard\0Strong\0" ) );
        float maximumOutlierPercent = terrainMeshOptions_.maxOutlierRatio * 100.0f;
        if ( ImGui::SliderFloat(
                 trc( "最大剔除比例", "Maximum rejection ratio" ),
                 &maximumOutlierPercent, 0.0f, 49.0f, "%.0f%%" ) )
            terrainMeshOptions_.maxOutlierRatio = maximumOutlierPercent / 100.0f;
        ImGui::TextWrapped( "%s", trc(
            "先按栅格自身的中位数、MAD和坡面残差过滤点；对同时高于邻域鲁棒坡面且缺少周边支撑的孤立凸起，使用邻域坡面高程修复而不删除栅格。低点、连续陡坡和台阶不会在此阶段删除。",
            "Points are filtered by per-cell median, MAD and plane residuals. Isolated unsupported protrusions are repaired to the robust neighborhood-surface elevation without deleting their cells. Low cells, continuous steep slopes and benches are retained." ) );
    }
    terrainMeshOptions_.cellSize = std::clamp( terrainMeshOptions_.cellSize, 0.05f, 20.0f );
    terrainMeshOptions_.maxTriangleHeightRange = std::max( terrainMeshOptions_.maxTriangleHeightRange, 0.0f );
    terrainMeshOptions_.maxOutlierRatio = std::clamp( terrainMeshOptions_.maxOutlierRatio, 0.0f, 0.49f );

    ImGui::Separator();
    ImGui::BeginDisabled( !validSelection || running );
    if ( ImGui::Button( trc( "构建 Mesh", "Build mesh" ) ) )
        startTerrainMeshBuild_();
    ImGui::EndDisabled();
    if ( running )
    {
        ImGui::SameLine();
        ImGui::TextUnformatted( trc( "正在后台构建...", "Building in background..." ) );
    }
    if ( !terrainMeshStatusMessage_.empty() )
        ImGui::TextWrapped( "%s", terrainMeshStatusMessage_.c_str() );

    ImGui::End();
}

} // namespace ms
