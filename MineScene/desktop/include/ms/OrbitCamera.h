#pragma once

#include "ms/CoreTypes.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>

#include <optional>

namespace ms
{

class OrbitCamera
{
public:
    void fitToBounds( const Bounds& bounds );
    glm::mat4 viewMatrix() const;
    glm::mat4 projectionMatrix( float aspect ) const;
    glm::vec3 position() const;
    glm::vec3 forward() const;
    glm::vec3 right() const;
    glm::vec3 up() const;
    glm::quat orientation() const;
    glm::vec3 target() const;
    void orbit( const ImVec2& prevPos, const ImVec2& currPos, const ViewRect& viewport );
    void pan( const ImVec2& prevPos, const ImVec2& currPos, const ViewRect& viewport );
    void zoom( float delta );
    void roll( float radians );
    void translate( const glm::vec3& delta );
    void toggleProjection();
    void setPerspective( bool perspective );
    void setOrbitPivot( const glm::vec3& pivot, const ImVec2& screenPoint, const ViewRect& viewport );
    bool perspective() const;
    void lookAlong( const glm::vec3& dir, const glm::vec3& upHint );
    Ray screenRay( const ImVec2& logicalPos, const ViewRect& viewport ) const;

private:
    std::optional<glm::vec3> screenPointOnPlane_( const ImVec2& logicalPos, const ViewRect& viewport, const glm::vec3& planePoint, const glm::vec3& planeNormal ) const;

    glm::vec3 target_{ 0.0f };
    float distance_{ 8.0f };
    glm::quat orientation_{ 1.0f, 0.0f, 0.0f, 0.0f };
    bool perspective_{ true };
    glm::vec3 orbitPivot_{ 0.0f };
    float orbitPivotDistance_{ 0.0f };
    ImVec2 orbitPivotScreen_{ 0.0f, 0.0f };
    ViewRect orbitViewport_{};
    bool orbitPivotValid_{ false };
};

} // namespace ms
