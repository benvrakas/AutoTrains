#include "ATControlSubsystem.h"
#include "ATTrafficSubsystem.h"
#include "AutoTrains.h"
#include "Buildables/FGBuildableRailroadSignal.h"
#include "Buildables/FGBuildableRailroadTrack.h"
#include "EngineUtils.h"
#include "FGDismantleInterface.h"
#include "FGLocomotive.h"
#include "FGLocomotiveMovementComponent.h"
#include "FGRailroadSubsystem.h"
#include "FGRailroadTrackConnectionComponent.h"
#include "FGRailroadVehicle.h"
#include "FGTrain.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Subsystem/SubsystemActorManager.h"

namespace
{
	constexpr float CmPerSecondToKmh = 0.036f;
	constexpr float TelemetryInterval = 0.2f;
	// A telemetry file is closed and a new one started past this size; the oldest telemetry files are deleted while
	// all of them together are over the folder budget. [bytes]
	constexpr int64 TelemetryFileBytes = 256ll * 1024 * 1024;
	constexpr int64 TelemetryFolderBytes = 2048ll * 1024 * 1024;

	FString GetTelemetryDir()
	{
		return FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("AutoTrains"));
	}

	template <typename TEnum>
	FString EnumName(TEnum Value)
	{
		const UEnum* Enum = StaticEnum<TEnum>();
		return Enum ? Enum->GetNameStringByValue(static_cast<int64>(Value)) : FString::FromInt(static_cast<int32>(Value));
	}

	// Returns the remaining track distance along the train's path to its goal, or -1. [cm]
	float GetDistanceToGoal(const AFGTrain* Train)
	{
		const FTrainAtcData& Atc = Train->mAtcData;
		if (!Atc.Path.IsValid() || !Atc.Path->PathPoints.IsValidIndex(Atc.CurrentPathSegment))
		{
			return -1.f;
		}
		return Atc.Path->PathPoints[Atc.CurrentPathSegment].Distance + Atc.CurrentConnectionDistance;
	}

	FString DescribePosition(const AFGRailroadVehicle* Vehicle)
	{
		if (!Vehicle)
		{
			return TEXT(",");
		}
		const FRailroadTrackPosition& Position = Vehicle->GetTrackPosition();
		return FString::Printf(TEXT("%s,%.2f"), *GetNameSafe(Position.Track.Get()), Position.Offset / 100.f);
	}
}

AATControlSubsystem::AATControlSubsystem()
{
	ReplicationPolicy = ESubsystemReplicationPolicy::SpawnOnServer;
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.bStartWithTickEnabled = true;
}

AATControlSubsystem* AATControlSubsystem::Get(const UObject* WorldContext)
{
	UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	USubsystemActorManager* Manager = World ? World->GetSubsystem<USubsystemActorManager>() : nullptr;
	return Manager ? Manager->GetSubsystemActor<AATControlSubsystem>() : nullptr;
}

void AATControlSubsystem::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (!mLogging)
	{
		return;
	}
	mLogTime += DeltaSeconds;
	mSampleTimer -= DeltaSeconds;
	if (mSampleTimer <= 0.f)
	{
		mSampleTimer += TelemetryInterval;
		SampleTelemetry(TelemetryInterval);
	}
	mFlushTimer -= DeltaSeconds;
	if (mFlushTimer <= 0.f)
	{
		mFlushTimer = 2.f;
		FlushTelemetry();
	}
	mHookReportTimer -= DeltaSeconds;
	if (mHookReportTimer <= 0.f)
	{
		mHookReportTimer = 10.f;
		AT_LOG(Log, TEXT("Control hook: %d calls in 10 s, %.2f us each, %.3f ms per second"),
			mHookCalls, mHookCalls > 0 ? mHookSeconds * 1e6 / mHookCalls : 0.0, mHookSeconds * 100.0);
		mHookSeconds = 0.0;
		mHookCalls = 0;
	}
}

void AATControlSubsystem::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	FlushTelemetry();
	mTelemetryPipe.WaitUntilEmpty();
	Super::EndPlay(EndPlayReason);
}

void AATControlSubsystem::AfterTickAtc(AFGTrain* Train, float DeltaSeconds)
{
	const double Start = FPlatformTime::Seconds();
	FATTrainState& State = mStates.FindOrAdd(Train);
	FTrainAtcData& Atc = Train->mAtcData;
	const float Speed = FMath::Abs(Train->mSimulationData.Velocity);
	State.Odometer += Speed * DeltaSeconds;
	State.GameTargetSpeed = Atc.TargetSpeed;

	if (AATTrafficSubsystem* Traffic = AATTrafficSubsystem::Get(this))
	{
		Traffic->ApplyAuthority(Train, DeltaSeconds);
	}
	State.FinalTargetSpeed = Atc.TargetSpeed;

	mHookSeconds += FPlatformTime::Seconds() - Start;
	++mHookCalls;
}

void AATControlSubsystem::IgnoreSignalStops(AFGTrain* Train)
{
	FTrainAtcData& Atc = Train->mAtcData;
	for (FTrainAtcPoint& Point : Atc.TargetPoints)
	{
		if (Point.SignalAspect == ERailroadSignalAspect::RSA_Stop && Point.TrackConnection && Point.TrackConnection->GetFacingSignal())
		{
			Point.SignalAspect = ERailroadSignalAspect::RSA_Clear;
		}
	}
	if (Atc.NextRestrictiveSignalAspect != ERailroadSignalAspect::RSA_Stop)
	{
		return;
	}

	// Pick the restrictive point as FTrainAtcData::UpdateNextRestrictiveSignal does, now that signal stops are clear.
	const FTrainAtcPoint* Restrictive = nullptr;
	for (const FTrainAtcPoint& Point : Atc.TargetPoints)
	{
		if (!Point.TrackConnection || Point.Distance >= Train->mConsistData.MaxBrakeDistance)
		{
			break;
		}
		if (Point.SignalAspect == ERailroadSignalAspect::RSA_Stop || Point.SignalAspect == ERailroadSignalAspect::RSA_Dock)
		{
			Restrictive = &Point;
			break;
		}
	}
	Atc.NextRestrictiveSignalConnection = Restrictive ? Restrictive->TrackConnection.Get() : nullptr;
	Atc.NextRestrictiveSignalSpeed = 0.f;
	Atc.NextRestrictiveSignalDistance = Restrictive ? Restrictive->Distance : 0.f;
	Atc.NextRestrictiveSignalGrade = Restrictive ? Restrictive->AverageGrade : 0.f;
	Atc.NextRestrictiveSignalAspect = Restrictive ? Restrictive->SignalAspect : ERailroadSignalAspect::RSA_None;
	Atc.NextRestrictiveSignalStopOffset = !Restrictive ? 0.f
		: Restrictive->SignalAspect == ERailroadSignalAspect::RSA_Dock ? TrainConstants::DOCK_STOP_OFFSET : TrainConstants::SIGNAL_STOP_OFFSET;

	// Target speed as AFGTrain::TickAtc computes it from the restrictive point.
	float Target = Train->mConsistData.MaxSpeed;
	if (Restrictive)
	{
		const float Distance = Atc.NextRestrictiveSignalDistance;
		if (Distance > TrainConstants::RESTRICTED_SPEED_DISTANCE)
		{
			Atc.NextRestrictiveSignalSpeed = TrainConstants::RESTRICTED_SPEED;
			const float Mass = FMath::Max(Train->mConsistData.Mass, 1.f);
			const float Deceleration = FMath::Max(0.f, Train->mConsistData.MaxBrakeDeceleration - Train->mSimulationData.GravitationalForce * Atc.NextRestrictiveSignalGrade / Mass);
			Target = FMath::Min(Target, FMath::Sqrt(Deceleration * 2.f * (Distance - TrainConstants::RESTRICTED_SPEED_DISTANCE) + FMath::Square(TrainConstants::RESTRICTED_SPEED)));
		}
		else
		{
			Target = Distance >= Atc.NextRestrictiveSignalStopOffset + 1e-4f ? TrainConstants::RESTRICTED_SPEED : 0.f;
		}
	}
	const AFGLocomotive* Master = Train->GetMultipleUnitMaster();
	Atc.TargetSpeed = Master && Master->HasPower() ? Target : 0.f;
}

AFGTrain* AATControlSubsystem::FindTrain(const FString& Token) const
{
	const TArray<AFGTrain*> Trains = GetSortedTrains();
	if (Token.IsNumeric())
	{
		const int32 Index = FCString::Atoi(*Token) - 1;
		return Trains.IsValidIndex(Index) ? Trains[Index] : nullptr;
	}
	for (AFGTrain* Train : Trains)
	{
		if (Train->GetTrainName().ToString().Contains(Token, ESearchCase::IgnoreCase))
		{
			return Train;
		}
	}
	return nullptr;
}

TArray<FString> AATControlSubsystem::ListTrains() const
{
	TArray<FString> Lines;
	const TArray<AFGTrain*> Trains = GetSortedTrains();
	for (int32 Index = 0; Index < Trains.Num(); ++Index)
	{
		AFGTrain* Train = Trains[Index];
		const float DistanceToGoal = GetDistanceToGoal(Train);
		Lines.Add(FString::Printf(TEXT("%d. %s: %s, %.0f km/h, %.0f m long, %s to goal"), Index + 1,
			*Train->GetTrainName().ToString(), Train->IsSelfDrivingEnabled() ? TEXT("self-driving") : *EnumName(Train->GetTrainStatus()),
			FMath::Abs(Train->mSimulationData.Velocity) * CmPerSecondToKmh, Train->mConsistData.Length / 100.f,
			DistanceToGoal >= 0.f ? *FString::Printf(TEXT("%.0f m"), DistanceToGoal / 100.f) : TEXT("no path")));
	}
	if (Lines.Num() == 0)
	{
		Lines.Add(TEXT("No trains."));
	}
	for (const FString& Line : Lines)
	{
		AT_LOG(Log, TEXT("list: %s"), *Line);
	}
	return Lines;
}

FString AATControlSubsystem::SetTelemetry(bool bOn)
{
	if (bOn == mLogging)
	{
		return bOn ? FString::Printf(TEXT("already writing telemetry to %s"), *mTelemetryPath) : TEXT("no telemetry");
	}
	mLogging = bOn;
	if (!bOn)
	{
		FlushTelemetry();
		AT_LOG(Display, TEXT("Telemetry stopped: %s"), *mTelemetryPath);
		return FString::Printf(TEXT("telemetry saved to %s"), *mTelemetryPath);
	}

	mLogTime = 0.f;
	mSampleTimer = 0.f;
	mFlushTimer = 2.f;
	mHookReportTimer = 10.f;
	mHookSeconds = 0.0;
	mHookCalls = 0;
	mPendingRows.Reset();
	StartTelemetryFile();
	FlushTelemetry();
	AT_LOG(Display, TEXT("Telemetry started: %s"), *mTelemetryPath);
	return FString::Printf(TEXT("writing telemetry to %s"), *mTelemetryPath);
}

FString AATControlSubsystem::SetAutopilot(AFGTrain* Train, bool bEnabled)
{
	Train->SetSelfDrivingEnabled(bEnabled);
	const FString Message = FString::Printf(TEXT("%s: autopilot %s."), *Train->GetTrainName().ToString(), Train->IsSelfDrivingEnabled() ? TEXT("on") : TEXT("off"));
	AT_LOG(Display, TEXT("%s"), *Message);
	return Message;
}

FString AATControlSubsystem::SetAutopilotAll(bool bEnabled)
{
	int32 Changed = 0;
	for (AFGTrain* Train : GetSortedTrains())
	{
		if (Train->IsSelfDrivingEnabled() != bEnabled)
		{
			Train->SetSelfDrivingEnabled(bEnabled);
			Changed += Train->IsSelfDrivingEnabled() == bEnabled ? 1 : 0;
		}
	}
	const FString Message = FString::Printf(TEXT("Autopilot turned %s on %d trains."), bEnabled ? TEXT("on") : TEXT("off"), Changed);
	AT_LOG(Display, TEXT("%s"), *Message);
	return Message;
}

FString AATControlSubsystem::RemoveAllSignals()
{
	TArray<AFGBuildableRailroadSignal*> Signals;
	for (TActorIterator<AFGBuildableRailroadSignal> It(GetWorld()); It; ++It)
	{
		if (IsValid(*It))
		{
			Signals.Add(*It);
		}
	}
	int32 PathSignals = 0;
	int32 Forced = 0;
	for (AFGBuildableRailroadSignal* Signal : Signals)
	{
		PathSignals += Signal->IsPathSignal() ? 1 : 0;
		IFGDismantleInterface::Execute_Dismantle(Signal);
		// Destroys a signal the dismantle call left standing; normally it's already being destroyed.
		if (IsValid(Signal) && !Signal->IsActorBeingDestroyed())
		{
			Signal->Destroy();
			++Forced;
		}
	}
	const int32 Remaining = CountSignals();
	const FString Message = FString::Printf(TEXT("Removed %d signals (%d path, %d block; %d needed a forced destroy); %d left."), Signals.Num(), PathSignals,
		Signals.Num() - PathSignals, Forced, Remaining);
	AT_LOG(Display, TEXT("%s"), *Message);

	FTimerHandle Handle;
	GetWorldTimerManager().SetTimer(Handle, FTimerDelegate::CreateWeakLambda(this, [this]()
	{
		AT_LOG(Log, TEXT("Signals in the world one second after removal: %d"), CountSignals());
	}), 1.f, false);
	return Message;
}

int32 AATControlSubsystem::CountSignals() const
{
	int32 Count = 0;
	for (TActorIterator<AFGBuildableRailroadSignal> It(GetWorld()); It; ++It)
	{
		Count += IsValid(*It) && !It->IsActorBeingDestroyed() ? 1 : 0;
	}
	return Count;
}

TArray<AFGTrain*> AATControlSubsystem::GetSortedTrains() const
{
	TArray<AFGTrain*> Trains;
	if (AFGRailroadSubsystem* Railroad = AFGRailroadSubsystem::Get(GetWorld()))
	{
		Railroad->GetAllTrains(Trains);
	}
	Trains.RemoveAll([](const AFGTrain* Train) { return !IsValid(Train); });
	Trains.Sort([](const AFGTrain& A, const AFGTrain& B) { return A.GetTrainName().ToString() < B.GetTrainName().ToString(); });
	return Trains;
}

void AATControlSubsystem::SampleTelemetry(float SampleSeconds)
{
	const AATTrafficSubsystem* Traffic = AATTrafficSubsystem::Get(this);
	for (AFGTrain* Train : GetSortedTrains())
	{
		FATTrainState& State = mStates.FindOrAdd(Train);
		const FTrainAtcData& Atc = Train->mAtcData;
		const float Speed = FMath::Abs(Train->mSimulationData.Velocity);
		const float Acceleration = (Speed - State.LastSampleSpeed) / SampleSeconds / 100.f;
		State.LastSampleSpeed = Speed;
		const float GoalDistance = GetDistanceToGoal(Train);
		// Forces in the simulation, [kg cm/s^2] to [kN].
		const FTrainSimulationData& Simulation = Train->mSimulationData;
		const AFGLocomotive* Master = Train->GetMultipleUnitMaster();
		const UFGLocomotiveMovementComponent* MasterMovement = Master ? Master->GetLocomotiveMovementComponent() : nullptr;
		// Mass with cargo, from the vehicles. [kg]
		float Mass = 0.f;
		for (AFGRailroadSubsystem::TTrainIterator It(Train->GetFirstVehicle()); It; ++It)
		{
			const UFGRailroadVehicleMovementComponent* Movement = *It ? (*It)->GetRailroadVehicleMovementComponent() : nullptr;
			Mass += Movement ? Movement->GetMass() : 0.f;
		}
		const FString Forces = FString::Printf(TEXT("%.2f,%.0f,%.0f,%.0f,%.0f,%.1f"), MasterMovement ? MasterMovement->GetThrottle() : -1.f, Simulation.TractiveForce / 100000.f,
			(Simulation.AirBrakingForce + Simulation.DynamicBrakingForce) / 100000.f, Simulation.ResistiveForce / 100000.f, Simulation.GradientForce / 100000.f, Mass / 1000.f);
		mPendingRows.Add(FString::Printf(TEXT("%.2f,%s,%s,%d,%s,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f,%s,%.1f,%s,%.1f,%s,%s,%s,%s,%s,%s"),
			mLogTime, *Train->GetTrainName().ToString().Replace(TEXT(","), TEXT(" ")), *Train->GetName(), Train->IsSelfDrivingEnabled() ? 1 : 0, *EnumName(Train->GetTrainStatus()),
			Speed * CmPerSecondToKmh, State.GameTargetSpeed * CmPerSecondToKmh,
			State.FinalTargetSpeed * CmPerSecondToKmh, Acceleration, State.Odometer / 100.f,
			GoalDistance >= 0.f ? GoalDistance / 100.f : -1.f,
			*EnumName(Atc.NextRestrictiveSignalAspect), Atc.NextRestrictiveSignalDistance / 100.f,
			*EnumName(Atc.NextSignalAspect), Atc.NextSignalDistance / 100.f,
			*DescribePosition(Train->GetFirstVehicle()), *DescribePosition(Train->GetLastVehicle()),
			*EnumName(Train->GetDockingState()), *EnumName(Train->GetSelfDrivingError()),
			Traffic ? *Traffic->DescribeForTelemetry(Train) : TEXT("0,-1,0,0,,0,0,0"), *Forces));
	}
}

void AATControlSubsystem::StartTelemetryFile()
{
	mTelemetryPath = GetTelemetryDir() / FString::Printf(TEXT("telemetry-%s.csv"), *FDateTime::Now().ToString(TEXT("%Y%m%d-%H%M%S")));
	for (AFGTrain* Train : GetSortedTrains())
	{
		const FTrainConsist& Consist = Train->mConsistData;
		mPendingRows.Add(FString::Printf(TEXT("# consist,%s,%s,length_m=%.1f,mass_t=%.1f,max_speed_kmh=%.0f,tractive_kN=%.1f,air_brake_kN=%.1f,dynamic_brake_kN=%.1f,brake_decel_ms2=%.3f,brake_distance_m=%.0f"),
			*Train->GetTrainName().ToString().Replace(TEXT(","), TEXT(" ")), *Train->GetName(), Consist.Length / 100.f, Consist.Mass / 1000.f, Consist.MaxSpeed * CmPerSecondToKmh,
			Consist.MaxTractiveEffort / 100000.f, Consist.MaxAirBrakingEffort / 100000.f, Consist.MaxDynamicBrakingEffort / 100000.f,
			Consist.MaxBrakeDeceleration / 100.f, Consist.MaxBrakeDistance / 100.f));
	}
	mTelemetryBytes = 0;
	mPendingRows.Add(TEXT("time_s,train,train_id,self_driving,status,speed_kmh,game_target_kmh,final_target_kmh,accel_ms2,odometer_m,goal_distance_m,restrictive_aspect,restrictive_distance_m,next_signal_aspect,next_signal_distance_m,front_track,front_offset_m,rear_track,rear_offset_m,docking,error,traffic_managed,authority_m,claims,waiting_s,blocked_by,full_brake,catch_armed,plan_brake_ms2,throttle,tractive_kN,brake_kN,resistive_kN,gradient_kN,mass_t"));
	mTelemetryPipe.Launch(TEXT("AutoTrains telemetry prune"), [Keep = mTelemetryPath]() { PruneTelemetry(Keep); });
}

void AATControlSubsystem::PruneTelemetry(const FString& Keep)
{
	TArray<FString> Names;
	IFileManager::Get().FindFiles(Names, *(GetTelemetryDir() / TEXT("telemetry-*.csv")), true, false);
	// Newest first: the names hold the start time.
	Names.Sort([](const FString& A, const FString& B) { return A > B; });
	int64 Kept = 0;
	for (const FString& Name : Names)
	{
		const FString Path = GetTelemetryDir() / Name;
		if (Path == Keep)
		{
			continue;
		}
		const int64 Size = FMath::Max<int64>(IFileManager::Get().FileSize(*Path), 0);
		if (Kept + Size + TelemetryFileBytes <= TelemetryFolderBytes)
		{
			Kept += Size;
		}
		else if (IFileManager::Get().Delete(*Path))
		{
			AT_LOG(Log, TEXT("Telemetry: deleted %s (%.0f MB) to stay under %.0f MB"), *Name, Size / 1048576.0, TelemetryFolderBytes / 1048576.0);
		}
		else
		{
			AT_LOG(Warning, TEXT("Telemetry: could not delete %s"), *Path);
		}
	}
}

void AATControlSubsystem::FlushTelemetry()
{
	if (mPendingRows.Num() == 0 || mTelemetryPath.IsEmpty())
	{
		return;
	}
	for (const FString& Row : mPendingRows)
	{
		mTelemetryBytes += Row.Len() + 1;
	}
	mTelemetryPipe.Launch(TEXT("AutoTrains telemetry write"), [Rows = MoveTemp(mPendingRows), Path = mTelemetryPath]()
	{
		const FString Text = FString::Join(Rows, TEXT("\n")) + TEXT("\n");
		if (!FFileHelper::SaveStringToFile(Text, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append))
		{
			AT_LOG(Error, TEXT("Could not write telemetry to %s"), *Path);
		}
	});
	mPendingRows.Reset();
	if (mLogging && mTelemetryBytes >= TelemetryFileBytes)
	{
		const FString Finished = mTelemetryPath;
		StartTelemetryFile();
		FlushTelemetry();
		AT_LOG(Log, TEXT("Telemetry: %s is full, continuing in %s"), *Finished, *mTelemetryPath);
	}
}
