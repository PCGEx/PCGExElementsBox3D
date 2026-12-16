// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "PCGExElementsBox3D.h"

#include "PCGExBox3DWorld.h"

void FPCGExElementsBox3DModule::StartupModule()
{
	IPCGExAddonModuleInterface::StartupModule();

	// Before any world exists: a block must be freed by the allocator that made it.
	PCGExBox3D::InstallHostCallbacks();
}

PCGEX_IMPLEMENT_MODULE(FPCGExElementsBox3DModule, PCGExElementsBox3D)
