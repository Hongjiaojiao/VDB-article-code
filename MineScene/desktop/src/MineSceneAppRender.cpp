#include "ms/MineSceneApp.h"

namespace ms
{

void MineSceneApp::renderScene_()
{
    if ( renderBackend_ )
        renderBackend_->renderScene( *this );
}

void MineSceneApp::renderCornerController_()
{
}

} // namespace ms
