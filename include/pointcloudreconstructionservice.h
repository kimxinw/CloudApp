#pragma once

#include "reconstructionrequest.h"

class PointCloudReconstructionService
{
public:
    static ReconstructionValidationResult validate(const ReconstructionRequest &request);
    static ReconstructionResult run(const ReconstructionRequest &request);
};
