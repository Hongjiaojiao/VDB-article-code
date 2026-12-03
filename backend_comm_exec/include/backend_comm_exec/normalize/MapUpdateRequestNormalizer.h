#pragma once

#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"

namespace backend_comm_exec {

class MapUpdateRequestNormalizer {
public:
    ApiResponse normalize(const MapUpdateUploadRequest& request,
                          NormalizedMapUpdateRequest& output) const;
};

} // namespace backend_comm_exec
