#include "ms/OrbitCamera.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>
#include <glm/mat4x4.hpp>

#include <algorithm>
#include <cmath>

namespace ms
{

void OrbitCamera::fitToBounds( const Bounds& bounds )
{
    if ( !bounds.valid )
        return;
    target_ = bounds.center();
    distance_ = std::max( bounds.radius() * 2.4f, 2.0f );
}

glm::mat4 OrbitCamera::viewMatrix() const
{
    return glm::lookAt( position(), target_, up() );
}

glm::mat4 OrbitCamera::projectionMatrix( float aspect ) const
{
    aspect = std::max( aspect, 0.01f );
    if ( perspective_ )
        return glm::perspective( glm::radians( 45.0f ), aspect, 0.05f, 50000.0f );

    const float halfHeight = std::max( distance_ * 0.5f, 0.5f );
    const float halfWidth = halfHeight * aspect;
    return glm::ortho( -halfWidth, halfWidth, -halfHeight, halfHeight, -50000.0f, 50000.0f );
}

glm::vec3 OrbitCamera::position() const
{
    return target_ - forward() * distance_;
}

glm::vec3 OrbitCamera::forward() const
{
    return orientation_ * glm::vec3( 0.0f, 0.0f, -1.0f );
}

glm::vec3 OrbitCamera::right() const
{
    return orientation_ * glm::vec3( 1.0f, 0.0f, 0.0f );
}

glm::vec3 OrbitCamera::up() const
{
    return orientation_ * glm::vec3( 0.0f, 1.0f, 0.0f );
}

glm::quat OrbitCamera::orientation() const
{
    return orientation_;
}

glm::vec3 OrbitCamera::target() const
{
    return target_;
}

std::optional<glm::vec3> OrbitCamera::screenPointOnPlane_( const ImVec2& logicalPos, const ViewRect& viewport, const glm::vec3& planePoint, const glm::vec3& planeNormal ) const
{
    const Ray ray = screenRay( logicalPos, viewport );
    const float denom = glm::dot( ray.dir, planeNormal );
    if ( std::abs( denom ) < 1e-6f )
        return std::nullopt;

    const float t = glm::dot( planePoint - ray.origin, planeNormal ) / denom;
    if ( t <= 0.0f )
        return std::nullopt;
    return ray.origin + ray.dir * t;
}

void OrbitCamera::orbit( const ImVec2& prevPos, const ImVec2& currPos, const ViewRect& viewport )
{
    const glm::vec3 pivot = orbitPivotValid_ ? orbitPivot_ : target_;
    const float pivotDistance = orbitPivotValid_
        ? orbitPivotDistance_
        : glm::max( glm::length( position() - pivot ), 0.15f );

    auto trackballPoint = [&]( const ImVec2& pos )
    {
        const ImVec2 center(
            viewport.pos.x + viewport.size.x * 0.5f,
            viewport.pos.y + viewport.size.y * 0.5f );
        const float radius = std::max( std::min( viewport.size.x, viewport.size.y ) * 0.46f, 1.0f );
        const float x = ( pos.x - center.x ) / radius;
        const float y = ( center.y - pos.y ) / radius;
        const float d2 = x * x + y * y;
        const float z = d2 < 1.0f ? std::sqrt( 1.0f - d2 ) : 0.0f;
        return glm::normalize( glm::vec3( x, y, z ) );
    };

    const glm::vec3 prev = trackballPoint( prevPos );
    const glm::vec3 curr = trackballPoint( currPos );
    glm::vec3 axisCamera = glm::cross( curr, prev );
    const float axisLen2 = glm::length2( axisCamera );
    if ( axisLen2 > 1e-8f )
    {
        axisCamera = glm::normalize( axisCamera );
        const float dotProd = std::clamp( glm::dot( prev, curr ), -1.0f, 1.0f );
        const float angle = std::acos( dotProd ) * 1.15f;
        const glm::vec3 axisWorld = glm::normalize( orientation_ * axisCamera );
        orientation_ = glm::normalize( glm::angleAxis( angle, axisWorld ) * orientation_ );
    }

    if ( orbitPivotValid_ )
    {
        target_ = pivot;
        distance_ = pivotDistance;

        const auto desiredPoint = screenPointOnPlane_( orbitPivotScreen_, orbitViewport_, pivot, forward() );
        if ( desiredPoint.has_value() )
            target_ += pivot - *desiredPoint;
    }
}

void OrbitCamera::pan( const ImVec2& prevPos, const ImVec2& currPos, const ViewRect& viewport )
{
    const glm::vec3 planePoint = orbitPivotValid_ ? orbitPivot_ : target_;
    const glm::vec3 planeNormal = forward();
    const auto prevWorld = screenPointOnPlane_( prevPos, viewport, planePoint, planeNormal );
    const auto currWorld = screenPointOnPlane_( currPos, viewport, planePoint, planeNormal );
    if ( prevWorld.has_value() && currWorld.has_value() )
    {
        target_ += *prevWorld - *currWorld;
        return;
    }

    const float dx = currPos.x - prevPos.x;
    const float dy = currPos.y - prevPos.y;
    const float scale = std::max( distance_, 1.0f ) * 0.0018f;
    const float sx = viewport.size.x > 0.0f ? viewport.size.x : 1.0f;
    const float sy = viewport.size.y > 0.0f ? viewport.size.y : 1.0f;
    target_ -= right() * ( dx * scale * sx / 100.0f );
    target_ += up() * ( dy * scale * sy / 100.0f );
}

void OrbitCamera::zoom( float delta )
{
    const float factor = std::pow( 0.88f, delta );
    distance_ = std::clamp( distance_ * factor, 0.15f, 100000.0f );
    if ( orbitPivotValid_ )
        orbitPivotDistance_ = std::max( glm::length( position() - orbitPivot_ ), 0.15f );
}

void OrbitCamera::roll( float radians )
{
    orientation_ = glm::normalize( glm::angleAxis( radians, forward() ) * orientation_ );
}

void OrbitCamera::translate( const glm::vec3& delta )
{
    target_ += delta;
    if ( orbitPivotValid_ )
        orbitPivot_ += delta;
}

void OrbitCamera::toggleProjection()
{
    perspective_ = !perspective_;
}

void OrbitCamera::setPerspective( bool perspective )
{
    perspective_ = perspective;
}

void OrbitCamera::setOrbitPivot( const glm::vec3& pivot, const ImVec2& screenPoint, const ViewRect& viewport )
{
    orbitPivot_ = pivot;
    orbitPivotDistance_ = std::max( glm::length( position() - pivot ), 0.15f );
    orbitPivotScreen_ = screenPoint;
    orbitViewport_ = viewport;
    orbitPivotValid_ = true;
}

bool OrbitCamera::perspective() const
{
    return perspective_;
}

void OrbitCamera::lookAlong( const glm::vec3& dir, const glm::vec3& upHint )
{
    const glm::vec3 f = glm::normalize( dir );
    glm::vec3 r = glm::normalize( glm::cross( f, upHint ) );
    if ( glm::length2( r ) < 1e-6f )
        r = glm::normalize( glm::cross( f, glm::vec3( 0.0f, 1.0f, 0.0f ) ) );
    const glm::vec3 u = glm::normalize( glm::cross( r, f ) );
    const glm::mat3 rot( r, u, -f );
    orientation_ = glm::normalize( glm::quat_cast( rot ) );
}

Ray OrbitCamera::screenRay( const ImVec2& logicalPos, const ViewRect& viewport ) const
{
    const float ndcX = ( ( logicalPos.x - viewport.pos.x ) / std::max( viewport.size.x, 1.0f ) ) * 2.0f - 1.0f;
    const float ndcY = 1.0f - ( ( logicalPos.y - viewport.pos.y ) / std::max( viewport.size.y, 1.0f ) ) * 2.0f;

    const glm::dmat4 inv = glm::inverse( glm::dmat4( projectionMatrix( viewport.size.x / std::max( viewport.size.y, 1.0f ) ) ) * glm::dmat4( viewMatrix() ) );
    const glm::dvec4 nearPoint = inv * glm::dvec4( ndcX, ndcY, -1.0, 1.0 );
    const glm::dvec4 farPoint = inv * glm::dvec4( ndcX, ndcY, 1.0, 1.0 );
    const glm::vec3 a = glm::vec3( glm::dvec3( nearPoint ) / nearPoint.w );
    const glm::vec3 b = glm::vec3( glm::dvec3( farPoint ) / farPoint.w );
    return { a, glm::normalize( b - a ) };
}

} // namespace ms
