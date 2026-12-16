// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DTrajectories.h"

#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "Clusters/PCGExClustersHelpers.h"
#include "Core/PCGExBox3DPointBodies.h"
#include "Core/PCGExMT.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Helpers/PCGExPointArrayDataHelpers.h"
#include "Paths/PCGExPathsHelpers.h"

namespace PCGExBox3D
{
	void WriteTrajectories(const FPointBodies& InBodies, const FPCGExBox3DTrajectoryDetails& InDetails, PCGExData::FPointIOCollection& OutPaths, const TConstArrayView<int8> InKeep)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::WriteTrajectories);

		const TSharedRef<PCGExData::FPointIO>& Source = InBodies.GetFacade()->Source;
		const TArray<TArray<FTrajectorySample>>& Trajectories = InBodies.Trajectories;

		const double StartTime = FPlatformTime::Seconds();
		TArray<int32> Selected;
		for (int32 i = 0; i < Trajectories.Num(); i++)
		{
			const TArray<FTrajectorySample>& Samples = Trajectories[i];
			if (Samples.Num() < 2 || (!InKeep.IsEmpty() && !InKeep[i]))
			{
				continue;
			}

			double Length = 0;
			for (int32 k = 1; k < Samples.Num() && Length < InDetails.MinLength; k++)
			{
				Length += FVector::Dist(Samples[k - 1].Location, Samples[k].Location);
			}
			if (Length >= InDetails.MinLength)
			{
				Selected.Add(i);
			}
		}

		if (Selected.IsEmpty())
		{
			return;
		}

		TArray<TSharedPtr<PCGExData::FPointIO>> Paths;
		Paths.SetNum(Selected.Num());
		if (!OutPaths.EmplaceBatch(Paths, Source, PCGExData::EIOInit::New))
		{
			return;
		}

		PCGEX_PARALLEL_FOR(
			Selected.Num(),

			const int32 PointIndex = Selected[i];
			const TArray<FTrajectorySample>& Samples = Trajectories[PointIndex];
			const TSharedPtr<PCGExData::FPointIO>& Path = Paths[i];

			// Inputs add their paths at the same time.
			Path->SetSortKey(Source->IOIndex, PointIndex);

			// Made from vtx, it must not be mistaken for them.
			PCGExClusters::Helpers::CleanupClusterData(Path);
			PCGExPaths::Helpers::SetClosedLoop(Path, false);

			(void)PCGExPointArrayDataHelpers::SetNumPointsAllocated(
				Path->GetOut(), Samples.Num(), Path->GetAllocations() | EPCGPointNativeProperties::Transform);

			TArray<int32>& SourceIndices = Path->GetIdxMapping(Samples.Num());
			for (int32& SourceIndex : SourceIndices) { SourceIndex = PointIndex; }
			Path->ConsumeIdxMapping(EPCGPointNativeProperties::All);

			const TPCGValueRange<FTransform> OutTransforms = Path->GetOut()->GetTransformValueRange(false);

			PCGEX_MAKE_SHARED(PathFacade, PCGExData::FFacade, Path.ToSharedRef())
			const TSharedPtr<PCGExData::TBuffer<double>> TimeWriter = InDetails.bWriteTime ? PathFacade->GetWritable<double>(InDetails.TimeAttributeName, 0, true, PCGExData::EBufferInit::New) : nullptr;
			const TSharedPtr<PCGExData::TBuffer<double>> SpeedWriter = InDetails.bWriteSpeed ? PathFacade->GetWritable<double>(InDetails.SpeedAttributeName, 0, true, PCGExData::EBufferInit::New) : nullptr;
			const TSharedPtr<PCGExData::TBuffer<double>> ImpactWriter = InDetails.bWriteImpact ? PathFacade->GetWritable<double>(InDetails.ImpactAttributeName, 0, true, PCGExData::EBufferInit::New) : nullptr;

			for (int32 k = 0; k < Samples.Num(); k++)
			{
				const FTrajectorySample& Sample = Samples[k];
				OutTransforms[k].SetLocation(Sample.Location);
				OutTransforms[k].SetRotation(Sample.Rotation);
				if (TimeWriter) { TimeWriter->SetValue(k, Sample.Time); }
				if (SpeedWriter) { SpeedWriter->SetValue(k, Sample.Speed); }
				if (ImpactWriter) { ImpactWriter->SetValue(k, Sample.ImpactSpeed); }
			}

			PathFacade->WriteSynchronous();
		)

		UE_LOG(LogPCGEx, Verbose, TEXT("Box3D : %d trajectories written in %.1f ms."), Selected.Num(), (FPlatformTime::Seconds() - StartTime) * 1000);
	}
}
