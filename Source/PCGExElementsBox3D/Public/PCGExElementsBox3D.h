// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "PCGExAddonModuleInterface.h"

class FPCGExElementsBox3DModule final : public IPCGExAddonModuleInterface
{
	PCGEX_MODULE_BODY

public:
	virtual void StartupModule() override;
};
