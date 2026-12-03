#pragma once

#include <imgui.h>

#include <glm/glm.hpp>

#include <array>
#include <limits>

namespace ms
{

enum class DataKind
{
    PointCloud,
    Mesh,
    TexturedMesh
};

enum class UiLanguage
{
    SimplifiedChinese,
    English
};

struct Bounds
{
    glm::vec3 min{ std::numeric_limits<float>::max() };
    glm::vec3 max{ std::numeric_limits<float>::lowest() };
    bool valid{ false };

    void include( const glm::vec3& p )
    {
        if ( !valid )
        {
            min = max = p;
            valid = true;
            return;
        }
        min = glm::min( min, p );
        max = glm::max( max, p );
    }

    void include( const Bounds& other )
    {
        if ( !other.valid )
            return;
        include( other.min );
        include( other.max );
    }

    glm::vec3 center() const
    {
        return valid ? ( min + max ) * 0.5f : glm::vec3( 0.0f );
    }

    glm::vec3 size() const
    {
        return valid ? max - min : glm::vec3( 0.0f );
    }

    float radius() const
    {
        if ( !valid )
            return 1.0f;
        return std::max( 0.5f * glm::length( size() ), 0.5f );
    }

    std::array<glm::vec3, 8> corners() const
    {
        return {
            glm::vec3( min.x, min.y, min.z ),
            glm::vec3( max.x, min.y, min.z ),
            glm::vec3( min.x, max.y, min.z ),
            glm::vec3( max.x, max.y, min.z ),
            glm::vec3( min.x, min.y, max.z ),
            glm::vec3( max.x, min.y, max.z ),
            glm::vec3( min.x, max.y, max.z ),
            glm::vec3( max.x, max.y, max.z ),
        };
    }
};

struct Ray
{
    glm::vec3 origin{ 0.0f };
    glm::vec3 dir{ 0.0f, 0.0f, -1.0f };
};

struct ViewRect
{
    ImVec2 pos{ 0.0f, 0.0f };
    ImVec2 size{ 0.0f, 0.0f };

    bool contains( const ImVec2& p ) const
    {
        return p.x >= pos.x && p.y >= pos.y && p.x <= pos.x + size.x && p.y <= pos.y + size.y;
    }
};

} // namespace ms
