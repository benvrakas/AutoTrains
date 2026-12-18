#include "ATTrafficSubsystem.h"
#include "ATConfig.h"
#include "ATControlSubsystem.h"
#include "ATRouter.h"
#include "ATSipp.h"
#include "Algo/AnyOf.h"
#include "AutoTrains.h"
#include "Buildables/FGBuildableRailroadSignal.h"
#include "Buildables/FGBuildableRailroadStation.h"
#include "Buildables/FGBuildableRailroadTrack.h"
#include "EngineUtils.h"
#include "FGRailroadTimeTable.h"
#include "FGTrainStationIdentifier.h"
#include "RailroadNavigation.h"
#include "Curves/CurveFloat.h"
#include "FGLocomotive.h"
#include "FGLocomotiveMovementComponent.h"
#include "FGRailroadSubsystem.h"
#include "FGRailroadTrackConnectionComponent.h"
#include "FGRailroadVehicle.h"
#include "FGTrain.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Subsystem/SubsystemActorManager.h"

namespace
{
	// From the Mods menu: trains passing through each other.
	bool GPhaseThrough = false;
	// Some train is passing through a deadlock.
	bool GGhosting = false;
	// Seconds of slack for following and going first. [s]
	float GSafetyMargin = 0.f;
	int32 GPhaseThroughCount = 0;
	// A train passing through a deadlock does so until it has driven its length and this much further, or for at most
	// this long. [cm] [s]
	constexpr float GhostExtraDistance = 30000.f;
	constexpr double GhostMaxSeconds = 120.0;
	// A pass-through still on a junction or inside another train at its limit goes on at most this much longer. [s]
	constexpr double GhostClearSeconds = 60.0;
	// Vehicles closer than this across their way are on the same track. [cm]
	constexpr float OverlapAcross = 200.f;
	// How long a train with no train to wait for is watched before a plan departure that keeps moving away by at least
	// RecedeShare of the time passed lets it pass through what is in its way. [s]
	constexpr double RecedeWatchSeconds = 60.0;
	constexpr double RecedeShare = 0.5;
	// How long a train stands (not docked) before the STANDING lines name it, and how often they are written. [s]
	constexpr double StandingLogSeconds = 300.0;
	// Tracks the two vehicles of the last contact let through were on, and the trains on them at the next update.
	TWeakObjectPtr<AFGBuildableRailroadTrack> GPhaseTrack;
	TWeakObjectPtr<AFGBuildableRailroadTrack> GPhaseOtherTrack;
	bool GPhaseNamesPending = false;
	FString GPhaseNames;

	constexpr float SettingsInterval = 1.f;
	// Branches leaving a switch the same way foul it until their centre lines are the track clearance setting apart,
	// measured up to JointFoulMax; every track fouls it at least that clearance from the switch point. [cm]
	constexpr float JointFoulMax = 15000.f;
	constexpr float JointFoulStep = 200.f;
	// A vehicle counts as on the next track only once it reaches this far past the end of its own; station tracks
	// are exactly one vehicle long. [cm]
	constexpr float OverhangTolerance = 50.f;
	// Planning deceleration: shares of the measured full-brake deceleration and of the air brakes' force over the
	// train's mass with its cargo; the dynamic brakes come on top, strong at low speed and weaker above.
	float MeasuredBrakeShare() { return 0.95f; }
	float RatedBrakeShare() { return 0.8f; }
	// Seconds the brakes take to build up, counted as travel at the starting speed; about 1 s in the measurements.
	constexpr float BrakeLagSeconds = 0.75f;
	constexpr float MinPlanDeceleration = 50.f;
	// How far short of an ExternalDriveTo goal (a depot signal, a siding's end) the front stops, away from a switch. [cm]
	constexpr float DriveGoalStopDistance = 0.f;
	// Forced braking plans the stop with at least this distance left, so the last tick doesn't divide by nothing. [cm]
	constexpr float ForcedBrakeMinDistance = 100.f;
	// A brake sample counts for at most this multiple of the consist's rating; stronger ones came from catches or
	// contact with another train.
	constexpr float MaxRatedBrakeMultiple = 1.25f;
	// A train over its braking curve by more than this gets full brake; its target speed is the curve's this long
	// ahead. [cm/s] [s]
	constexpr float OverspeedTolerance = 100.f;
	constexpr float TargetLeadSeconds = 0.5f;
	constexpr double ConflictRebuildMinSeconds = 2.0;
	// How long a train without a path (the game finding a new one) keeps the authority distance it had; and the speed
	// above which a train with no room ahead is logged (detailed log). [s] [cm/s]
	constexpr float NoPathGraceSeconds = 2.f;
	// How many tracks the front left lately a train remembers (its body may still be over them).
	constexpr int32 FrontTrailTracks = 12;
	constexpr float NoRoomLogSpeed = 1000.f;

	// How far along its path a follower looks for the vehicles of the trains it follows. [cm]
	constexpr float GapSearchDistance = 300000.f;
	// Returned by GetDistanceToTrackStart for a track that isn't on the train's path.
	constexpr float TrackNotOnPath = -1e9f;

	// A deadlocked train slower than this shows the game's long-wait warning. [cm/s]
	constexpr float DeadlockShowSpeed = 50.f;
	// A deadlock not seen for this long is over. [s]
	constexpr double DeadlockForgetSeconds = 10.0;
	// A train slower than this counts as standing when the safeguard picks the core of a jam. [cm/s]
	constexpr float CoreStandSpeed = 50.f;
	// A blocked train slower than this counts as waiting. [cm/s]
	constexpr float PlannerWaitSpeed = 300.f;
	// A plan's wait this close ahead of a standing train's front is the wait it stands at. [cm]
	constexpr float PassPlanWaitReach = 5000.f;
	// A train in the way slower than this counts as standing there: the train behind queues instead of passing. [cm/s]
	constexpr float PassMovingSpeed = 100.f;
	// Clear in time (Docs/Debugging.md, "3.4.0"): a train leaving a resource is out of another train's way in time when
	// its rear is out this long before that train can get there; only a train at least this fast counts as leaving; a
	// train can get there no sooner than at this share of its locomotives' full traction (more than all of it: a slope
	// down or the hill help adds to it). [s] [cm/s]
	constexpr float ClearMarginSeconds = 1.5f;
	constexpr float ClearMovingSpeed = 100.f;
	constexpr float ArrivalTractionShare = 1.5f;
	// What a leaving train still needs to be out of a resource gets this added for vehicles' overhangs. [cm]
	constexpr float LeaveTolerance = 100.f;
	// A wait ends once the train is let go for this long without a break, or once it moves faster than PlannerWaitSpeed. [s]
	constexpr float WaitEndFreeSeconds = 3.f;

	// Learning how a train drives: per update, its cruising speed moves this share towards a higher speed and this share
	// towards a lower one; its acceleration this share towards each sample. Plans use at least these. [cm/s] [cm/s^2]
	constexpr float CruiseRiseRate = 0.1f;
	constexpr float CruiseFallRate = 0.005f;
	constexpr float AccelSampleRate = 0.05f;
	// Share of its locomotives' traction a train is planned to use until some has been measured.
	constexpr float UnseenTractionShare = 0.5f;
	constexpr float MinPlanCruise = 833.f;
	// Speeds for an estimate with no train and none known: a locomotive's top speed on level track, and a loaded
	// train's typical acceleration. [cm/s] [cm/s^2]
	constexpr float FleetDefaultCruise = 3333.f;
	constexpr float FleetDefaultAccel = 40.f;
	constexpr float MinPlanAcceleration = 10.f;
	// How long the Unjam when the world loads window lasts, as /at unjam with no time. [s]
	constexpr float UnjamAtStartSeconds = 60.f;
	// Hill help: starts below this speed when the slope's pull is over this share of its traction and it wants to go
	// this much faster; gives this much more traction than the pull; ends once the pull is under this share. [cm/s]
	constexpr float HillHelpSpeed = 417.f;
	constexpr float HillStallShare = 0.9f;
	constexpr float HillWantMargin = 100.f;
	constexpr float HillHelpHeadroom = 1.3f;
	constexpr float HillHelpEndShare = 0.8f;
	// A train told to go counts as standing under this speed; each stall time raises its help by this much. [cm/s]
	constexpr float HillStandSpeed = 56.f;
	constexpr float HillStallStep = 1.25f;
	// A train counts as told to go only with at least this much room to where it has to stop. [cm]
	constexpr float HillStallRoom = 500.f;
	// A switch is set for a train this far ahead of it, on top of this many updates of its driving. [cm]
	constexpr float SwitchThrowMargin = 2000.f;
	// Switches set close to another train kept for a derailment's report, and how far back the report looks. [s]
	constexpr int32 ForcedSwitchesKept = 64;
	constexpr double DerailLookbackSeconds = 60.0;
	constexpr float SwitchThrowUpdates = 2.f;

	void WriteFault(const FString& Fault)
	{
		const FString Path = FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("AutoTrains") / TEXT("faults.log"));
		// A full faults.log replaces faults-old.log, so the two together stay under twice this size. [bytes]
		constexpr int64 FaultsFileBytes = 16ll * 1024 * 1024;
		if (IFileManager::Get().FileSize(*Path) >= FaultsFileBytes)
		{
			const FString OldPath = FPaths::GetPath(Path) / TEXT("faults-old.log");
			if (!IFileManager::Get().Move(*OldPath, *Path, true))
			{
				AT_LOG(Warning, TEXT("Could not move the full %s to %s"), *Path, *OldPath);
			}
		}
		if (!FFileHelper::SaveStringToFile(Fault, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append))
		{
			AT_LOG(Error, TEXT("Could not write the fault to %s"), *Path);
		}
	}

	// What the train's driver is doing and the forces on the train, for the log.
	FString DescribeDrive(const AFGTrain& Train)
	{
		const AFGLocomotive* Master = Train.GetMultipleUnitMaster();
		const UFGLocomotiveMovementComponent* Movement = Master ? Master->GetLocomotiveMovementComponent() : nullptr;
		const FTrainSimulationData& Simulation = Train.mSimulationData;
		return FString::Printf(TEXT("target %.0f km/h, throttle %.2f, air brake %.2f, dynamic brake %.2f, traction %.0f kN, brakes %.0f kN, resistance %.0f kN, gradient %.0f kN, power %d, %d target points, %s"),
			Train.mAtcData.TargetSpeed * 0.036f, Movement ? Movement->GetThrottle() : -1.f, Movement ? Movement->GetAirBrake() : -1.f, Movement ? Movement->GetDynamicBrake() : -1.f,
			Simulation.TractiveForce / 100000.f, (Simulation.AirBrakingForce + Simulation.DynamicBrakingForce) / 100000.f, Simulation.ResistiveForce / 100000.f, Simulation.GradientForce / 100000.f,
			Master && Master->HasPower() ? 1 : 0, Train.mAtcData.TargetPoints.Num(), *StaticEnum<ESelfDrivingLocomotiveError>()->GetNameStringByValue(static_cast<int64>(Train.GetSelfDrivingError())));
	}

	// Top speed a train runs to: the consist's own. [cm/s]
	float GetTopSpeed(const AFGTrain* Train)
	{
		return Train ? Train->mConsistData.MaxSpeed : 0.f;
	}

	// Gravity. [cm/s^2]
	constexpr float GravityAcceleration = 980.f;

	// How much Connection's track rises per cm towards it. [cm/cm]
	float GetGrade(const UFGRailroadTrackConnectionComponent* Connection)
	{
		const UFGRailroadTrackConnectionComponent* Opposite = Connection ? Connection->GetOpposite() : nullptr;
		const AFGBuildableRailroadTrack* Track = Connection ? Connection->GetTrack() : nullptr;
		const float Length = Track ? Track->GetLength() : 0.f;
		return Opposite && Length > 0.f ? (Connection->GetComponentLocation().Z - Opposite->GetComponentLocation().Z) / Length : 0.f;
	}

	int32 GetBrakeBand(float Speed)
	{
		return FMath::Clamp(FMath::FloorToInt(Speed / ATBrakeBandWidth), 0, ATBrakeBands - 1);
	}

	FString TrackName(const AFGBuildableRailroadTrack* Track)
	{
		return GetNameSafe(Track).Replace(TEXT("Build_RailroadTrack_C_"), TEXT("track "));
	}

	FString TrainName(const AFGTrain* Train)
	{
		return ATTrainName(Train);
	}

	// The signals the train would pass from behind on its shortest path to its timetable's current stop with signals
	// ignored (the game's pathfinder doesn't leave a track end that has only a signal facing the other way), for the log.
	FString DescribeSignalsInWay(AFGTrain* Train)
	{
		const AFGRailroadTimeTable* TimeTable = Train ? Train->GetTimeTable() : nullptr;
		TArray<FTimeTableStop> Stops;
		if (TimeTable)
		{
			TimeTable->GetStops(Stops);
		}
		const FTimeTableStop* Stop = Stops.IsValidIndex(TimeTable ? TimeTable->GetCurrentStop() : INDEX_NONE) ? &Stops[TimeTable->GetCurrentStop()] : nullptr;
		AFGBuildableRailroadStation* Station = Stop && Stop->Station ? Stop->Station->GetStation() : nullptr;
		if (!Station)
		{
			return TEXT("no next stop to check");
		}
		FRailroadGraphAStarFilter Filter;
		Filter.IgnoreSignals = true;
		TArray<FString> Best;
		int32 BestPoints = MAX_int32;
		for (AFGRailroadSubsystem::TTrainIterator It(Train->GetFirstVehicle()); It; ++It)
		{
			AFGLocomotive* Locomotive = Cast<AFGLocomotive>(*It);
			if (!Locomotive)
			{
				continue;
			}
			const FRailroadPathFindingResult Result = FRailroadNavigation::FindPathSync(Locomotive, Station, Filter);
			if (Result.Result != ERailroadPathFindingResult::RPFR_Success || !Result.Path.IsValid() || Result.Path->PathPoints.Num() >= BestPoints)
			{
				continue;
			}
			BestPoints = Result.Path->PathPoints.Num();
			Best.Reset();
			for (const FRailroadPathPoint& Point : Result.Path->PathPoints)
			{
				const UFGRailroadTrackConnectionComponent* Connection = Point.TrackConnection.Get();
				const AFGBuildableRailroadSignal* Signal = Connection && !Connection->GetFacingSignal() ? Connection->GetTrailingSignal() : nullptr;
				if (Signal)
				{
					const FVector Location = Signal->GetActorLocation();
					Best.Add(FString::Printf(TEXT("%s at the end of %s (%.0f, %.0f, %.0f)"), *GetNameSafe(Signal), *TrackName(Connection->GetTrack()),
						Location.X / 100.f, Location.Y / 100.f, Location.Z / 100.f));
				}
			}
		}
		const FString StationText = Stop->Station->GetStationName().ToString();
		if (BestPoints == MAX_int32)
		{
			return FString::Printf(TEXT("no path to %s even with signals ignored (trains don't reverse: check the station faces the way trains arrive, and that a track leads in from its back end)"), *StationText);
		}
		return FString::Printf(TEXT("to %s it would pass %d signal(s) from behind: %s. If those signals are right, the station may face the wrong way: a train must arrive driving the way the station faces"),
			*StationText, Best.Num(), *FString::Join(Best, TEXT("; ")));
	}
}

AATTrafficSubsystem::AATTrafficSubsystem()
{
	ReplicationPolicy = ESubsystemReplicationPolicy::SpawnOnServer;
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.bStartWithTickEnabled = true;
}

AATTrafficSubsystem* AATTrafficSubsystem::Get(const UObject* WorldContext)
{
	UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	USubsystemActorManager* Manager = World ? World->GetSubsystem<USubsystemActorManager>() : nullptr;
	return Manager ? Manager->GetSubsystemActor<AATTrafficSubsystem>() : nullptr;
}

void AATTrafficSubsystem::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	mSettingsTimer -= DeltaSeconds;
	if (mSettingsTimer <= 0.f)
	{
		mSettingsTimer = SettingsInterval;
		ApplySettings();
	}
	if (!mEnabled)
	{
		return;
	}
	// A planning cycle's plans as soon as they are in.
	if (mCycle.IsValid() && mCycle->bDone.load(std::memory_order_acquire))
	{
		ApplyPlanCycle();
	}
	mUpdateTimer -= DeltaSeconds;
	mSinceUpdate += DeltaSeconds;
	if (mUpdateTimer <= 0.f)
	{
		mUpdateTimer = mSettings.UpdateIntervalSeconds;
		UpdateTraffic(mSinceUpdate);
		mSinceUpdate = 0.f;
		if (GPhaseNamesPending)
		{
			// Name the trains standing on the tracks of the last contact.
			auto NamesOn = [this](const AFGBuildableRailroadTrack* Track)
			{
				TArray<FString> Names;
				for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
				{
					if (Track && Pair.Value.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Track)))
					{
						Names.Add(TrainName(Pair.Value.Train.Get()));
					}
				}
				return Names.Num() > 0 ? FString::Join(Names, TEXT("/")) : FString(TEXT("?"));
			};
			GPhaseNames = FString::Printf(TEXT("%s on %s and %s on %s"), *NamesOn(GPhaseTrack.Get()), *TrackName(GPhaseTrack.Get()), *NamesOn(GPhaseOtherTrack.Get()),
				*TrackName(GPhaseOtherTrack.Get()));
			GPhaseNamesPending = false;
		}
	}
	mPhaseReportTimer -= DeltaSeconds;
	if (mPhaseReportTimer <= 0.f)
	{
		mPhaseReportTimer = 10.f;
		if (GPhaseThroughCount > 0)
		{
			AT_LOG(Log, TEXT("traffic: trains passed through each other %d times in the last 10 s; last %s"), GPhaseThroughCount, *GPhaseNames);
			GPhaseThroughCount = 0;
		}
	}
}

void AATTrafficSubsystem::BeginPlay()
{
	Super::BeginPlay();
	// Pass-through from the first frame, before any loaded train moves.
	FATSettings Settings;
	UATConfig::Read(this, Settings);
	GPhaseThrough = Settings.bTrafficControl && Settings.bPhaseThrough;
}

void AATTrafficSubsystem::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	GPhaseThrough = false;
	RestoreLocomotivePower();
	Super::EndPlay(EndPlayReason);
}

void AATTrafficSubsystem::ApplySettings()
{
	FATSettings Settings;
	if (!UATConfig::Read(this, Settings))
	{
		return;
	}
	if (!mConfigTraffic.IsSet() || mConfigTraffic.GetValue() != Settings.bTrafficControl)
	{
		mConfigTraffic = Settings.bTrafficControl;
		if (mEnabled != Settings.bTrafficControl)
		{
			SetEnabled(Settings.bTrafficControl);
		}
	}
	if (!mConfigRerouting.IsSet() || mConfigRerouting.GetValue() != Settings.bRerouting)
	{
		mConfigRerouting = Settings.bRerouting;
		if (mRerouteEnabled != Settings.bRerouting)
		{
			SetRerouteEnabled(Settings.bRerouting);
		}
	}
	const bool bPhaseThrough = mEnabled && Settings.bPhaseThrough;
	if (bPhaseThrough != GPhaseThrough || Settings.SafetyMargin != GSafetyMargin || Settings.bGhostDeadlocks != mSettings.bGhostDeadlocks
		|| Settings.PassAfterSeconds != mSettings.PassAfterSeconds)
	{
		AT_LOG(Display, TEXT("Settings: trains pass through each other %s, safety margin %.1f s, held-up trains pass through %s"),
			bPhaseThrough ? TEXT("on") : TEXT("off"), Settings.SafetyMargin,
			Settings.bGhostDeadlocks ? *FString::Printf(TEXT("after %.0f s"), Settings.PassAfterSeconds) : TEXT("never (off)"));
	}
	GPhaseThrough = bPhaseThrough;
	GSafetyMargin = Settings.SafetyMargin;
	if (Settings.SwitchClearanceMetres != mSettings.SwitchClearanceMetres)
	{
		AT_LOG(Display, TEXT("Settings: track clearance %.1f m; the conflict model is rebuilt"), Settings.SwitchClearanceMetres);
		mConflictsStale = true;
	}
	AATControlSubsystem* Control = AATControlSubsystem::Get(this);
	if (Control && (!mConfigDetailedLog.IsSet() || mConfigDetailedLog.GetValue() != Settings.bDetailedLog))
	{
		mConfigDetailedLog = Settings.bDetailedLog;
		LogAutoTrains.SetVerbosity(Settings.bDetailedLog ? ELogVerbosity::Verbose : ELogVerbosity::Log);
		AT_LOG(Display, TEXT("Settings: detailed log %s; %s"), Settings.bDetailedLog ? TEXT("on") : TEXT("off"), *Control->SetTelemetry(Settings.bDetailedLog));
	}
	mSettings = Settings;
}

bool AATTrafficSubsystem::ShouldPhaseThrough()
{
	return GPhaseThrough || GGhosting;
}

void AATTrafficSubsystem::CountPhaseThrough(AFGBuildableRailroadTrack* Track, AFGBuildableRailroadTrack* OtherTrack)
{
	++GPhaseThroughCount;
	GPhaseTrack = Track;
	GPhaseOtherTrack = OtherTrack;
	GPhaseNamesPending = true;
}

FString AATTrafficSubsystem::SetEnabled(bool bEnabled)
{
	mEnabled = bEnabled;
	if (!bEnabled)
	{
		GPhaseThrough = false;
		RestoreLocomotivePower();
	}
	mTrains.Reset();
	mBookings.Reset();
	mOwnerBookings.Reset();
	mCycle.Reset();
	mPlannedOnce = false;
	mPlanSummaryAt = GetWorld() ? GetWorld()->GetTimeSeconds() + 60.0 : 0.0;
	mUpdateTimer = 0.f;
	mSinceUpdate = 0.f;
	mDeadlocks.Reset();
	if (bEnabled)
	{
		RebuildConflicts();
	}
	const FString Message = bEnabled ? TEXT("Traffic control on: self-driving trains ignore signals and book track and switches in time.") : TEXT("Traffic control off.");
	AT_LOG(Display, TEXT("%s"), *Message);
	return Message;
}

float AATTrafficSubsystem::GetSafetyMarginSeconds()
{
	return GSafetyMargin;
}

FString AATTrafficSubsystem::SetRerouteEnabled(bool bEnabled)
{
	mRerouteEnabled = bEnabled;
	const FString Message = bEnabled ? TEXT("Congestion rerouting on.") : TEXT("Congestion rerouting off.");
	AT_LOG(Display, TEXT("%s"), *Message);
	return Message;
}

void AATTrafficSubsystem::UpdateTraffic(float DeltaSeconds)
{
	const double Now = FPlatformTime::Seconds();
	const double ReadBegin = Now;
	// The conflict model is rebuilt when a lookup found it out of date, and when the network was built on.
	if (mConflictsStale && Now - mConflictsBuiltAt > ConflictRebuildMinSeconds)
	{
		RebuildConflicts();
	}
	else if (Now - mNetworkCheckedAt > ATTuning::TrackRefreshSeconds)
	{
		mNetworkCheckedAt = Now;
		if (GetNetworkFingerprint() != mNetworkFingerprint)
		{
			RebuildConflicts();
		}
	}
	// Rebuilt since the last update, here or when traffic control came on: the crossings are numbered anew.
	const bool bRenumbered = mConflictsBuiltAt != mConflictsSeenAt;
	mConflictsSeenAt = mConflictsBuiltAt;
	if (bRenumbered)
	{
		mJointLeft.Reset();
		mCrossingLeft.Reset();
		// Switches and crossing zones are numbered anew: every route is indexed again.
		for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			Pair.Value.RouteHashSteps = -1;
		}
	}

	TArray<AFGTrain*> Trains;
	if (AFGRailroadSubsystem* Railroad = AFGRailroadSubsystem::Get(GetWorld()))
	{
		Railroad->GetAllTrains(Trains);
	}

	const double WorldNow = GetWorld()->GetTimeSeconds();
	TSet<TWeakObjectPtr<AFGTrain>> Seen;
	for (AFGTrain* Train : Trains)
	{
		if (!IsValid(Train))
		{
			continue;
		}
		Seen.Add(Train);
		FATTrafficTrain& State = mTrains.FindOrAdd(Train);
		const TSet<int32> WasOnCrossings = State.OccupiedCrossings;
		const TSet<int32> WasOnJoints = State.OccupiedJoints;
		// Derailed since the last update: reported with where it was then.
		TOptional<FATTrafficTrain> WasState;
		if (Train->IsDerailed() && !State.bDerailReported)
		{
			WasState.Emplace(State);
		}
		ReadTrain(State, Train);
		if (WasState.IsSet())
		{
			LogDerailment(WasState.GetValue(), Train, WorldNow);
		}
		State.bDerailReported = Train->IsDerailed();
		if (!bRenumbered)
		{
			LogCrossingEntries(State, WasOnCrossings, WorldNow);
			NoteHandovers(State, WasOnJoints, WasOnCrossings, WorldNow);
		}
		TrackDocking(State, Train, WorldNow);
		UpdateDrive(State, Train, WorldNow);
		UpdateHillHelp(State, WorldNow);
		WatchLostPath(State, WorldNow);
		ApplyLocomotivePower(Train, State.HillBoost);

		// Measure full-brake deceleration per speed band between updates with full brake on at both; a catch ends at
		// standstill, and docking catches and crashes are far above 20 m/s^2.
		if (State.bFullBrake && State.bWasFullBrake && !State.bForcedSinceUpdate && State.LastSpeed > 500.f && State.Speed > 300.f && DeltaSeconds > 0.f)
		{
			// Measured with the slope's pull taken out, so it is the brakes' alone.
			const float Raw = (State.LastSpeed - State.Speed) / DeltaSeconds;
			if (Raw > 50.f && Raw < 2000.f)
			{
				const float Deceleration = FMath::Clamp(Raw - GravityAcceleration * State.Grade, 1.f, Train->mConsistData.MaxBrakeDeceleration * MaxRatedBrakeMultiple);
				const int32 Band = GetBrakeBand((State.LastSpeed + State.Speed) * 0.5f);
				const float Force = Deceleration * State.Mass;
				float& Stored = State.BrakeForce[Band];
				const bool bFirst = Stored <= 0.f;
				// Weaker samples count more, so the plan errs on the safe side.
				Stored = bFirst ? Force : Force < Stored ? Stored * 0.5f + Force * 0.5f : Stored * 0.85f + Force * 0.15f;
				if (bFirst)
				{
					AT_LOG(Verbose, TEXT("traffic: %s brakes at %.2f m/s2 at %.0f-%.0f km/h (rated %.2f, %.0f t); planning with %.2f"), *TrainName(Train),
						Deceleration / 100.f, Band * ATBrakeBandWidth * 0.036f, (Band + 1) * ATBrakeBandWidth * 0.036f, Train->mConsistData.MaxBrakeDeceleration / 100.f,
						State.Mass / 1000.f, GetPlanningDeceleration(State) / 100.f);
				}
			}
		}
		// Motion as driven: the speed it runs at when nothing holds it back (rising quickly, falling slowly), and its
		// acceleration while the driver is speeding up.
		const float Target = Train->mAtcData.TargetSpeed;
		const bool bFree = State.bManaged && !State.bFullBrake && !State.bWasFullBrake && !State.bForcedSinceUpdate && Target >= State.Speed - 50.f;
		if (bFree && State.Speed > 500.f)
		{
			const float Rate = State.Speed > State.CruiseSeen ? CruiseRiseRate : CruiseFallRate;
			State.CruiseSeen = State.CruiseSeen <= 0.f ? State.Speed : State.CruiseSeen + (State.Speed - State.CruiseSeen) * Rate;
		}
		if (bFree && State.HillBoost == 1.f && DeltaSeconds > 0.f && Target > State.Speed + 100.f && State.Speed > State.LastSpeed)
		{
			const float Sample = (State.Speed - State.LastSpeed) / DeltaSeconds + GravityAcceleration * State.Grade;
			if (Sample > 5.f && Sample < 500.f)
			{
				const int32 Band = GetBrakeBand((State.LastSpeed + State.Speed) * 0.5f);
				float& Stored = State.TractionForce[Band];
				const float Force = Sample * State.Mass;
				if (Stored <= 0.f)
				{
					AT_LOG(Verbose, TEXT("traffic: %s speeds up at %.2f m/s2 at %.0f-%.0f km/h (%.0f t, slope %.1f %%)"), *TrainName(Train), Sample / 100.f,
						Band * ATBrakeBandWidth * 0.036f, (Band + 1) * ATBrakeBandWidth * 0.036f, State.Mass / 1000.f, State.Grade * 100.f);
				}
				Stored = Stored <= 0.f ? Force : Stored + (Force - Stored) * AccelSampleRate;
			}
		}
		State.bWasFullBrake = State.bFullBrake;
		State.bForcedSinceUpdate = State.bForcedBrake;
		State.LastSpeed = State.Speed;
		RefreshBrakePlan(State);
		RefreshTractionPlan(State);
		// Standing time not counting a dock, which is a stop on purpose.
		State.StoppedSeconds = State.Speed < 100.f && !(Train && Train->IsDocked()) ? State.StoppedSeconds + DeltaSeconds : 0.f;
		if (State.GhostUntil >= 0.0)
		{
			State.GhostLeft -= State.Speed * DeltaSeconds;
		}
		State.RerouteCooldown = FMath::Max(0.f, State.RerouteCooldown - DeltaSeconds);
	}
	for (auto It = mTrains.CreateIterator(); It; ++It)
	{
		if (!Seen.Contains(It.Key()))
		{
			It.RemoveCurrent();
		}
	}
	EndPassThroughs(WorldNow);
	// Unjam at start: once per world, at the first update that sees its trains.
	if (!mStartChecked && mTrains.Num() > 0)
	{
		mStartChecked = true;
		if (mSettings.bUnjamAtStart)
		{
			UnjamAll(UnjamAtStartSeconds, TEXT("Unjam when the world loads"));
		}
	}
	// The /at unjam window: every train phases through every other while it lasts.
	UpdateUnjam(GetWorld()->GetTimeSeconds());
	GGhosting = mUnjamUntil >= 0.0;
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		GGhosting = GGhosting || Pair.Value.GhostUntil >= 0.0;
	}

	TArray<FATTrafficTrain*> Managed;
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		ReleasePassedClaims(Pair.Value);
		RefreshClaimedJoints(Pair.Value);
		if (Pair.Value.bManaged)
		{
			Managed.Add(&Pair.Value);
		}
	}

	ThrowSwitches(DeltaSeconds);

	// Reasons carry times: logged again only when the train or place waited at changes.
	auto LogKey = [](const FATTrafficTrain* State) { return State->BlockedKey; };
	TMap<const FATTrafficTrain*, FString> PreviousReasons;
	for (const FATTrafficTrain* State : Managed)
	{
		PreviousReasons.Add(State, LogKey(State));
	}
	mTimeRead += FPlatformTime::Seconds() - ReadBegin;
	UpdatePlannedTraffic(DeltaSeconds);
	const double AfterBegin = FPlatformTime::Seconds();
	for (FATTrafficTrain* State : Managed)
	{
		if (LogKey(State) != PreviousReasons.FindRef(State) && !State->BlockedReason.IsEmpty())
		{
			AT_LOG(Verbose, TEXT("traffic: %s: %s"), *TrainName(State->Train.Get()), *State->BlockedReason);
		}

		// Held up, even while it rolls slowly up to its stop; with or without a train to wait for. Let go for moments
		// without moving off, it is still waiting.
		const bool bHeldUp = !State->BlockedReason.IsEmpty();
		State->FreeSeconds = bHeldUp ? 0.f : State->FreeSeconds + DeltaSeconds;
		const bool bWaitGoesOn = bHeldUp || (State->WaitingSeconds > 0.f && State->FreeSeconds < WaitEndFreeSeconds);
		State->WaitingSeconds = bWaitGoesOn && State->Speed < PlannerWaitSpeed ? State->WaitingSeconds + DeltaSeconds : 0.f;
		State->UnnamedWaitSeconds = bHeldUp && State->WaitingSeconds > 0.f && !State->BlockedBy.IsValid() ? State->UnnamedWaitSeconds + DeltaSeconds : 0.f;
	}
	PassHeldTrains();
	LogDeadlocks();
	mTimeAfter += FPlatformTime::Seconds() - AfterBegin;
}

void AATTrafficSubsystem::EndPassThroughs(double Now)
{
	if (!Algo::AnyOf(mTrains, [](const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair) { return Pair.Value.GhostUntil >= 0.0; }))
	{
		return;
	}
	// Every vehicle, with its train.
	TArray<TPair<const FATTrafficTrain*, const FATVehicleSpot*>> AllVehicles;
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		for (const FATVehicleSpot& Vehicle : Pair.Value.Vehicles)
		{
			AllVehicles.Add({&Pair.Value, &Vehicle});
		}
	}
	// Two vehicles overlap: their centres are closer along the first one's way than their half lengths together, and
	// closer across it than a track's width (in the world, so across track pieces shorter than a vehicle).
	auto Overlap = [](const FATVehicleSpot& Mine, const FATVehicleSpot& Other)
	{
		const FVector Between = Other.Location - Mine.Location;
		const float Along = FVector::DotProduct(Between, Mine.Forward);
		return FMath::Abs(Along) < Mine.HalfLength + Other.HalfLength && (Between - Along * Mine.Forward).SizeSquared() < FMath::Square(OverlapAcross);
	};
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		FATTrafficTrain& State = Pair.Value;
		if (State.GhostUntil < 0.0)
		{
			continue;
		}
		// It passes on until its whole body is clear of every switch and crossing (ending on a junction in a roundabout
		// blocks every entry) and of every other train's body (ending inside one locks both; Docs/Debugging.md, "1.18.1",
		// "3.5.0"); past its limit by GhostClearSeconds it ends wherever it is.
		const bool bOnJunction = State.OccupiedJoints.Num() > 0 || State.OccupiedCrossings.Num() > 0;
		const bool bInTrain = State.Vehicles.ContainsByPredicate([&State, &AllVehicles, &Overlap](const FATVehicleSpot& Mine)
		{
			return AllVehicles.ContainsByPredicate([&State, &Mine, &Overlap](const TPair<const FATTrafficTrain*, const FATVehicleSpot*>& Other)
			{
				return Other.Key != &State && Overlap(Mine, *Other.Value);
			});
		});
		const bool bClear = !bOnJunction && !bInTrain;
		const bool bLate = Now > State.GhostUntil + GhostClearSeconds;
		if ((bClear && (State.GhostLeft <= 0.f || Now > State.GhostUntil)) || bLate || !State.bManaged)
		{
			State.GhostUntil = -1.0;
			AT_LOG(Warning, TEXT("traffic: %s has passed through what was in its way%s%s"), *TrainName(State.Train.Get()), State.bUnjamGhost ? TEXT(" (unjam)") : TEXT(""),
				bClear || !State.bManaged ? TEXT("") : bInTrain ? TEXT(", still inside another train") : TEXT(", still on a switch or crossing"));
			State.bUnjamGhost = false;
		}
	}
}

void AATTrafficSubsystem::LogDerailment(const FATTrafficTrain& Was, const AFGTrain* Train, double Now)
{
	TArray<FString> Tracks;
	for (const FATVehicleSpot& Vehicle : Was.Vehicles)
	{
		Tracks.AddUnique(TrackName(Vehicle.Track));
	}
	TArray<FString> Switches;
	for (const FATSwitchSet& Set : mForcedSwitches)
	{
		if (Now - Set.At <= DerailLookbackSeconds)
		{
			Switches.Add(FString::Printf(TEXT("%.0f s ago for %s at the end of %s"), Now - Set.At, *Set.Train, *Set.Track));
		}
	}
	const FString Where = Was.Vehicles.Num() > 0
		? FString::Printf(TEXT("at the last update %s at %.0f km/h on %s%s"), Was.bManaged ? TEXT("driven") : TEXT("not driven"), Was.Speed * 0.036f,
			*FString::Join(Tracks, TEXT(", ")), Was.GhostUntil >= 0.0 ? TEXT(", passing through") : TEXT(""))
		: FString(TEXT("already derailed when traffic control first saw it (world load or traffic control turned on)"));
	const FString Fault = FString::Printf(TEXT("%s %s derailed: %s%s; trains passing through each other in the last 10 s: %d (last %s); switches set within 12 m of another train in the last %.0f s: %s\n"),
		*FDateTime::Now().ToString(TEXT("%Y-%m-%d %H:%M:%S")), *TrainName(Train), *Where, mUnjamUntil >= 0.0 ? TEXT(", in an unjam window") : TEXT(""), GPhaseThroughCount,
		GPhaseNames.IsEmpty() ? TEXT("none") : *GPhaseNames, DerailLookbackSeconds, Switches.Num() > 0 ? *FString::Join(Switches, TEXT("; ")) : TEXT("none"));
	AT_LOG(Warning, TEXT("traffic: DERAILED: %s"), *Fault.TrimEnd());
	WriteFault(Fault);
}

void AATTrafficSubsystem::ReadTrain(FATTrafficTrain& State, AFGTrain* Train) const
{
	State.Train = Train;
	State.Length = Train->mConsistData.Length;
	State.Speed = FMath::Abs(Train->mSimulationData.Velocity);
	AFGBuildableRailroadTrack* OldFrontTrack = State.Route.Num() > 0 ? State.Route[0].Track : nullptr;
	State.Route.Reset();
	State.Occupied.Reset();
	State.Vehicles.Reset();
	State.OccupiedJoints.Reset();
	State.OccupiedCrossings.Reset();
	State.FrontAhead = 0.f;
	State.Grade = 0.f;
	State.GradeAhead = 0.f;
	State.RoutePath = nullptr;
	State.Mass = 0.f;

	const FTrainAtcData& Atc = Train->mAtcData;
	State.bManaged = Train->IsSelfDrivingEnabled() && !Train->IsDocked() && Atc.Path.IsValid()
		&& Atc.Path->PathPoints.IsValidIndex(Atc.CurrentPathSegment);
	if (State.bManaged)
	{
		State.RoutePath = Atc.Path.Get();
		State.RouteFirstSegment = Atc.CurrentPathSegment;
		State.GoalStation = Atc.Path->Station;
		float Distance = Atc.CurrentConnectionDistance;
		for (int32 Index = Atc.CurrentPathSegment; Index < Atc.Path->PathPoints.Num(); ++Index)
		{
			UFGRailroadTrackConnectionComponent* Exit = Atc.Path->PathPoints[Index].TrackConnection.Get();
			AFGBuildableRailroadTrack* Track = Exit ? Exit->GetTrack() : nullptr;
			if (!Track)
			{
				break;
			}
			if (Index > Atc.CurrentPathSegment)
			{
				Distance += Track->GetLength();
			}
			State.Route.Add({Track, Exit, Distance});
		}
	}
	uint32 RouteHash = 0;
	for (const FATRouteStep& Step : State.Route)
	{
		RouteHash = HashCombineFast(RouteHash, HashCombineFast(GetTypeHash(Step.Track), GetTypeHash(Step.Exit)));
	}
	if (RouteHash != State.RouteHash || State.Route.Num() != State.RouteHashSteps)
	{
		IndexRoute(State);
		State.RouteHash = RouteHash;
		State.RouteHashSteps = State.Route.Num();
	}
	if (OldFrontTrack && (State.Route.Num() == 0 || State.Route[0].Track != OldFrontTrack))
	{
		State.FrontTrail.Add(OldFrontTrack);
		if (State.FrontTrail.Num() > FrontTrailTracks)
		{
			State.FrontTrail.RemoveAt(0);
		}
	}

	TArray<const UFGRailroadTrackConnectionComponent*> Overhangs;
	// Track ends a vehicle reaches past, with how far it reaches. [cm]
	TArray<TPair<const UFGRailroadTrackConnectionComponent*, float>> ZoneOverhangs;
	for (AFGRailroadSubsystem::TTrainIterator It(Train->GetFirstVehicle()); It; ++It)
	{
		const AFGRailroadVehicle* Vehicle = *It;
		const FRailroadTrackPosition& Position = Vehicle->GetTrackPosition();
		AFGBuildableRailroadTrack* Track = Position.Track.Get();
		if (!Track)
		{
			continue;
		}
		State.Occupied.Add(Track);
		if (const UFGRailroadVehicleMovementComponent* Movement = Vehicle->GetRailroadVehicleMovementComponent())
		{
			State.Mass += Movement->GetMass();
		}
		const float HalfLength = Vehicle->GetLength() * 0.5f;
		State.Vehicles.Add({Track, Position.Offset, HalfLength, Vehicle->GetActorLocation(), Vehicle->GetActorForwardVector()});
		for (int32 End = 0; End < 2; ++End)
		{
			const UFGRailroadTrackConnectionComponent* Connection = Track->GetConnection(End);
			if (!Connection)
			{
				continue;
			}
			const float ToEnd = FMath::Abs(Connection->GetTrackPosition().Offset - Position.Offset);
			if (ToEnd < HalfLength - OverhangTolerance)
			{
				Overhangs.Add(Connection);
			}
			if (ToEnd < HalfLength)
			{
				ZoneOverhangs.Add({Connection, HalfLength - ToEnd});
			}
			const int32 Joint = GetJoint(Connection);
			if (Joint != INDEX_NONE && ToEnd < HalfLength + GetFoulDistance(Connection))
			{
				State.OccupiedJoints.Add(Joint);
			}
		}
		for (const FATZone& Zone : GetZones(Track))
		{
			if (Position.Offset - HalfLength < Zone.To && Position.Offset + HalfLength > Zone.From)
			{
				State.OccupiedCrossings.Add(Zone.Crossing);
			}
		}
		// ATC distances are from the MU master; find how far the train's front is ahead of it. Only tracks within the
		// train's length count: a route can come back over a track the train stands on.
		for (const FATRouteStep& Step : State.Route)
		{
			if (Step.EndDistance - Step.Track->GetLength() > State.Length)
			{
				break;
			}
			if (Step.Track == Track && Step.Exit)
			{
				const float ToExit = FMath::Abs(Step.Exit->GetTrackPosition().Offset - Position.Offset);
				State.FrontAhead = FMath::Max(State.FrontAhead, Step.EndDistance - ToExit + HalfLength);
				break;
			}
		}
	}

	// A vehicle reaching past a track end overhangs onto the track it moves on to there: the only one attached, else (a
	// switch) the one the train's route, its front lately or another of its vehicles is on; the switch's fouling zone
	// covers the rest. Without the front's trail, a short track behind the front with no vehicle centred on it lost its
	// crossing zones under the body, and the next car "came onto" a crossing the train no longer held.
	const TSet<AFGBuildableRailroadTrack*> VehicleTracks = State.Occupied;
	const auto MovesOnTo = [&State, &VehicleTracks](const TArray<UFGRailroadTrackConnectionComponent*>& Attached, AFGBuildableRailroadTrack* Track)
	{
		return Track && (Attached.Num() == 1 || VehicleTracks.Contains(Track)
			|| State.Route.ContainsByPredicate([Track](const FATRouteStep& Step) { return Step.Track == Track; })
			|| State.FrontTrail.ContainsByPredicate([Track](const TWeakObjectPtr<AFGBuildableRailroadTrack>& Each) { return Each.Get() == Track; }));
	};
	for (const UFGRailroadTrackConnectionComponent* Connection : Overhangs)
	{
		const TArray<UFGRailroadTrackConnectionComponent*> Attached = Connection->GetConnections();
		for (const UFGRailroadTrackConnectionComponent* Other : Attached)
		{
			AFGBuildableRailroadTrack* Track = Other ? Other->GetTrack() : nullptr;
			if (MovesOnTo(Attached, Track))
			{
				State.Occupied.Add(Track);
			}
		}
	}
	// The overhanging part stands on that track's crossing zones near its end.
	for (const TPair<const UFGRailroadTrackConnectionComponent*, float>& Overhang : ZoneOverhangs)
	{
		const TArray<UFGRailroadTrackConnectionComponent*> Attached = Overhang.Key->GetConnections();
		for (const UFGRailroadTrackConnectionComponent* Other : Attached)
		{
			AFGBuildableRailroadTrack* Track = Other ? Other->GetTrack() : nullptr;
			if (!MovesOnTo(Attached, Track))
			{
				continue;
			}
			const float End = Other->GetTrackPosition().Offset;
			for (const FATZone& Zone : GetZones(Track))
			{
				if (Zone.From < End + Overhang.Value && Zone.To > End - Overhang.Value)
				{
					State.OccupiedCrossings.Add(Zone.Crossing);
				}
			}
		}
	}

	// Slope under the body: from the rear car's centre to the front car's, the way the train goes (gravity pulls on an
	// evenly loaded train as on that mean slope); a single car takes its route's first track.
	const AFGRailroadVehicle* Front = Train->mSimulationData.FirstVehicle ? Train->mSimulationData.FirstVehicle.Get() : Train->GetFirstVehicle();
	const AFGRailroadVehicle* Rear = Front == Train->GetFirstVehicle() ? Train->GetLastVehicle() : Train->GetFirstVehicle();
	if (Front && Rear)
	{
		State.FrontZ = Front->GetActorLocation().Z;
		State.RearZ = Rear->GetActorLocation().Z;
		State.FrontZAt = -Front->GetLength() * 0.5f;
		State.RearZAt = -(State.Length - Rear->GetLength() * 0.5f);
		const float Span = State.FrontZAt - State.RearZAt;
		State.Grade = Span > 100.f ? (State.FrontZ - State.RearZ) / Span : State.Route.Num() > 0 ? GetGrade(State.Route[0].Exit) : 0.f;
	}
	// Slope from the rear car to the route ahead.
	State.GradeAhead = State.Grade;
	for (int32 Index = 0; Index < State.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		const float Ahead = Step.EndDistance - State.FrontAhead;
		if (Ahead >= ATTuning::SlopeLookaheadMetres * 100.f || Index == State.Route.Num() - 1)
		{
			if (Ahead > 0.f && Step.Exit)
			{
				State.GradeAhead = (Step.Exit->GetComponentLocation().Z - State.RearZ) / (Ahead - State.RearZAt);
			}
			break;
		}
	}

	// The consist's own mass leaves out cargo loaded since it was last worked out.
	State.Mass = FMath::Max3(State.Mass, Train->mConsistData.Mass, 1.f);

	if (!State.bManaged)
	{
		State.Claims.Reset();
		State.ClaimedJoints.Reset();
		State.ClaimedCrossings.Reset();
		State.AuthorityCut = -1.f;
		State.FollowLeaders.Reset();
		State.FollowedTrains.Reset();
		State.AuthorityTrack = nullptr;
		State.bAuthorityToGoal = false;
		State.BlockedReason.Reset();
		State.BlockedBy = nullptr;
		State.WaitingSeconds = 0.f;
		State.UnnamedWaitSeconds = 0.f;
		State.bFullBrake = false;
		State.bForcedBrake = false;
		State.bCatchArmed = false;
		State.bHasPlan = false;
	}
}

const FATTrafficTrain* AATTrafficSubsystem::FindTrainInWay(const FATTrafficTrain& State, FString& OutWhere) const
{
	for (int32 Index = 1; Index < State.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		if (State.Occupied.Contains(Step.Track))
		{
			continue;
		}
		const int32 Joint = GetJoint(State.Route[Index - 1].Exit);
		for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			const FATTrafficTrain& Other = Pair.Value;
			if (&Other != &State && Other.Train.IsValid() && (Other.Occupied.Contains(Step.Track) || (Joint != INDEX_NONE && Other.OccupiedJoints.Contains(Joint))))
			{
				OutWhere = TrackName(Step.Track);
				return &Other;
			}
		}
	}
	return nullptr;
}

bool AATTrafficSubsystem::HasToLeaveThrough(const FATTrafficTrain& Other, const UFGRailroadTrackConnectionComponent* Exit, float Within) const
{
	const AFGBuildableRailroadTrack* Track = Exit->GetTrack();
	const auto HasVehicleOn = [&Other](const AFGBuildableRailroadTrack* On)
	{
		return Other.Vehicles.ContainsByPredicate([On](const FATVehicleSpot& Spot) { return Spot.Track == On; });
	};
	const bool bOnTrack = HasVehicleOn(Track);
	for (const FATRouteStep& Step : Other.Route)
	{
		if (Step.Track == Track)
		{
			return Step.Exit == Exit && Other.Speed >= HillStandSpeed && Step.EndDistance - Other.FrontAhead < Within;
		}
	}
	if (!bOnTrack)
	{
		return false;
	}
	// Its front is past the track or it has no route: it is leaving through Exit if it reaches past it.
	for (const UFGRailroadTrackConnectionComponent* Attached : Exit->GetConnections())
	{
		const AFGBuildableRailroadTrack* Next = Attached ? Attached->GetTrack() : nullptr;
		if (HasVehicleOn(Next) || Other.Route.ContainsByPredicate([Next](const FATRouteStep& Step) { return Step.Track == Next; }))
		{
			return true;
		}
	}
	return Other.Route.Num() == 0 && Other.Speed >= HillStandSpeed;
}

void AATTrafficSubsystem::ThrowSwitches(float DeltaSeconds)
{
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		FATTrafficTrain& State = Pair.Value;
		AFGTrain* Train = State.Train.Get();
		if (!Train || !State.bManaged)
		{
			continue;
		}
		const float Drives = State.Speed * DeltaSeconds * SwitchThrowUpdates;
		for (int32 Index = 0; Index + 1 < State.Route.Num(); ++Index)
		{
			UFGRailroadTrackConnectionComponent* Exit = State.Route[Index].Exit;
			const float Ahead = State.Route[Index].EndDistance - State.FrontAhead;
			if (Ahead > Drives + SwitchThrowMargin)
			{
				break;
			}
			if (Ahead < 0.f || !Exit || !Exit->IsFacingSwitch())
			{
				continue;
			}
			const int32 Position = Exit->GetSwitchPositionForTrack(State.Route[Index + 1].Track);
			if (Position == INDEX_NONE || Position == Exit->GetSwitchPosition())
			{
				continue;
			}
			const FATTrafficTrain* Leaving = nullptr;
			for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& OtherPair : mTrains)
			{
				if (&OtherPair.Value != &State && HasToLeaveThrough(OtherPair.Value, Exit, Ahead))
				{
					Leaving = &OtherPair.Value;
					break;
				}
			}
			if (!Leaving)
			{
				if (!Exit->IsSwitchClear(Train))
				{
					AT_LOG(Verbose, TEXT("traffic: %s sets the switch at the end of %s, %.0f m ahead, which the game wouldn't: another train is within 12 m of it"), *TrainName(Train),
						*TrackName(State.Route[Index].Track), Ahead / 100.f);
					mForcedSwitches.Add({GetWorld()->GetTimeSeconds(), TrainName(Train), TrackName(State.Route[Index].Track)});
					if (mForcedSwitches.Num() > ForcedSwitchesKept)
					{
						mForcedSwitches.RemoveAt(0);
					}
				}
				Exit->SetSwitchPosition(Position);
			}
			else if (Ahead <= Drives && State.WrongSwitch != Exit)
			{
				State.WrongSwitch = Exit;
				AT_LOG(Warning, TEXT("traffic: WRONG SWITCH: %s reaches the switch at the end of %s, %.0f m ahead, set for %s, which still has to go through it"), *TrainName(Train),
					*TrackName(State.Route[Index].Track), Ahead / 100.f, *TrainName(Leaving->Train.Get()));
			}
		}
	}
}

void AATTrafficSubsystem::WatchLostPath(FATTrafficTrain& State, double Now) const
{
	const AFGTrain* Train = State.Train.Get();
	if (State.bManaged && State.bLostReported)
	{
		AT_LOG(Log, TEXT("traffic: %s has a path again after %.0f s"), *TrainName(Train), Now - State.LostSince);
	}
	if (State.bManaged || !Train || !Train->IsSelfDrivingEnabled() || Train->IsDocked())
	{
		State.bHadPath = State.bManaged;
		State.LostSince = -1.0;
		State.bLostReported = false;
		return;
	}
	if (!State.bHadPath)
	{
		return;
	}
	State.LostSince = State.LostSince < 0.0 ? Now : State.LostSince;
	if (State.bLostReported || Now - State.LostSince < ATTuning::DeadlockWaitSeconds)
	{
		return;
	}
	State.bLostReported = true;
	const FString Where = State.Vehicles.Num() > 0 ? TrackName(State.Vehicles[0].Track) : TEXT("no track");
	const bool bSignals = Train->GetSelfDrivingError() == ESelfDrivingLocomotiveError::SDLE_StationUnreachableWithSignals;
	const FString Fault = FString::Printf(TEXT("%s %s has had no path for %.0f s (on %s, %.0f km/h): %s%s%s\n"), *FDateTime::Now().ToString(TEXT("%Y-%m-%d %H:%M:%S")), *TrainName(Train),
		Now - State.LostSince, *Where, State.Speed * 0.036f, *DescribeDrive(*Train), bSignals ? TEXT("; ") : TEXT(""),
		bSignals ? *DescribeSignalsInWay(const_cast<AFGTrain*>(Train)) : TEXT(""));
	AT_LOG(Warning, TEXT("traffic: LOST: %s"), *Fault.TrimEnd());
	WriteFault(Fault);
}

void AATTrafficSubsystem::ReleasePassedClaims(FATTrafficTrain& State) const
{
	// Keep only claims the train stands on or that run unbroken along its route from its front; a claim past a gap
	// (left over after a reroute, or after giving way) would block others without the train being able to use it.
	TSet<const AFGBuildableRailroadTrack*> Reachable;
	for (const FATRouteStep& Step : State.Route)
	{
		const bool bHeld = State.Occupied.Contains(Step.Track)
			|| State.Claims.ContainsByPredicate([&Step](const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim) { return Claim.Get() == Step.Track; });
		if (!bHeld)
		{
			break;
		}
		Reachable.Add(Step.Track);
	}
	State.Claims.RemoveAll([&State, &Reachable](const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim)
	{
		AFGBuildableRailroadTrack* Track = Claim.Get();
		return !Track || (!State.Occupied.Contains(Track) && !Reachable.Contains(Track));
	});
}

void AATTrafficSubsystem::RefreshClaimedJoints(FATTrafficTrain& State) const
{
	State.ClaimedJoints.Reset();
	for (int32 Index = 0; Index + 1 < State.Route.Num() && HoldsTrack(State, State.Route[Index].Track) && HoldsTrack(State, State.Route[Index + 1].Track); ++Index)
	{
		const int32 Joint = GetJoint(State.Route[Index].Exit);
		if (Joint == INDEX_NONE)
		{
			continue;
		}
		State.ClaimedJoints.Add(Joint);
		if (State.Occupied.Contains(State.Route[Index].Track) && State.Occupied.Contains(State.Route[Index + 1].Track))
		{
			State.OccupiedJoints.Add(Joint);
		}
	}
	// Crossing zones on its held tracks that its body hasn't passed yet; on the last one, only those before where its
	// grant ends.
	State.ClaimedCrossings.Reset();
	for (int32 Index = 0; Index < State.Route.Num() && HoldsTrack(State, State.Route[Index].Track); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		const bool bLast = Index + 1 == State.Route.Num() || !HoldsTrack(State, State.Route[Index + 1].Track);
		const float Begin = Step.EndDistance - Step.Track->GetLength() - State.FrontAhead;
		for (const FATZone& Zone : GetZones(Step.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
			if (Begin + To + State.Length <= 0.f)
			{
				continue;
			}
			if (!bLast || State.AuthorityCut < 0.f || Step.Track->GetLength() - From > State.AuthorityCut)
			{
				State.ClaimedCrossings.Add(Zone.Crossing);
			}
		}
	}
}

void AATTrafficSubsystem::UpdateAuthority(FATTrafficTrain& State) const
{
	State.AuthorityTrack = nullptr;
	State.AuthorityPath = nullptr;
	State.AuthoritySegment = INDEX_NONE;
	State.bAuthorityToGoal = false;
	State.StopMargin = GetStopDistance();
	int32 Last = INDEX_NONE;
	for (int32 Index = 0; Index < State.Route.Num() && HoldsTrack(State, State.Route[Index].Track); ++Index)
	{
		Last = Index;
	}
	if (Last != INDEX_NONE)
	{
		State.AuthorityTrack = State.Route[Last].Track;
		State.AuthorityPath = State.RoutePath;
		State.AuthoritySegment = State.RouteFirstSegment + Last;
		State.bAuthorityToGoal = Last == State.Route.Num() - 1;
		const UFGRailroadTrackConnectionComponent* Exit = State.Route[Last].Exit;
		const bool bAtDriveGoal = State.bAuthorityToGoal && State.DriveGoal.IsValid() && State.DriveGoal.Get() == Exit;
		State.StopMargin = FMath::Max(bAtDriveGoal ? GetDriveStopMargin(Exit) : GetStopMargin(Exit), State.AuthorityCut);
	}
	RefreshClaimedJoints(State);
}

float AATTrafficSubsystem::GetTailClearDistance(const FATTrafficTrain& Holder, const AFGBuildableRailroadTrack* Track, int32 Joint) const
{
	// The end of a track the train leaves it through: its route exit, or the end attached to a track a vehicle of the
	// train is on or its route starts with.
	auto GetForwardEnd = [&Holder](const AFGBuildableRailroadTrack* VehicleTrack) -> const UFGRailroadTrackConnectionComponent*
	{
		for (const FATRouteStep& Step : Holder.Route)
		{
			if (Step.Track == VehicleTrack)
			{
				return Step.Exit;
			}
		}
		for (int32 End = 0; End < 2; ++End)
		{
			const UFGRailroadTrackConnectionComponent* Connection = VehicleTrack->GetConnection(End);
			for (const UFGRailroadTrackConnectionComponent* Other : Connection ? Connection->GetConnections() : TArray<UFGRailroadTrackConnectionComponent*>())
			{
				const AFGBuildableRailroadTrack* OtherTrack = Other ? Other->GetTrack() : nullptr;
				if (OtherTrack && OtherTrack != VehicleTrack && ((Holder.Route.Num() > 0 && Holder.Route[0].Track == OtherTrack)
					|| Holder.Vehicles.ContainsByPredicate([OtherTrack](const FATVehicleSpot& Spot) { return Spot.Track == OtherTrack; })))
				{
					return Connection;
				}
			}
		}
		return nullptr;
	};
	float Distance = -1.f;
	for (const FATVehicleSpot& Vehicle : Holder.Vehicles)
	{
		const UFGRailroadTrackConnectionComponent* Forward = GetForwardEnd(Vehicle.Track);
		if (!Forward)
		{
			continue;
		}
		const float ToForward = FMath::Abs(Forward->GetTrackPosition().Offset - Vehicle.Offset);
		if (Joint != INDEX_NONE)
		{
			// Within the switch's fouling zone at one of its own track's ends: until its rear is out of it.
			for (int32 End = 0; End < 2; ++End)
			{
				const UFGRailroadTrackConnectionComponent* Connection = Vehicle.Track->GetConnection(End);
				if (!Connection || GetJoint(Connection) != Joint)
				{
					continue;
				}
				const float ToEnd = FMath::Abs(Connection->GetTrackPosition().Offset - Vehicle.Offset);
				const float Foul = GetFoulDistance(Connection);
				if (ToEnd >= Vehicle.HalfLength + Foul)
				{
					continue;
				}
				Distance = FMath::Max(Distance, Connection == Forward ? ToEnd + Vehicle.HalfLength + GetJointFoulDistance(Joint) : Vehicle.HalfLength + Foul - ToEnd);
			}
			continue;
		}
		if (Vehicle.Track == Track)
		{
			// Its rear has to pass the forward end.
			Distance = FMath::Max(Distance, ToForward + Vehicle.HalfLength + OverhangTolerance);
			continue;
		}
		// Overhanging onto Track attached at one of its own track's ends: until it no longer reaches past that end.
		for (int32 End = 0; End < 2; ++End)
		{
			const UFGRailroadTrackConnectionComponent* Connection = Vehicle.Track->GetConnection(End);
			const bool bAttached = Connection && Connection->GetConnections().ContainsByPredicate([Track](const UFGRailroadTrackConnectionComponent* Other)
			{
				return Other && Other->GetTrack() == Track;
			});
			const float ToEnd = Connection ? FMath::Abs(Connection->GetTrackPosition().Offset - Vehicle.Offset) : 0.f;
			if (!bAttached || ToEnd >= Vehicle.HalfLength - OverhangTolerance)
			{
				continue;
			}
			Distance = FMath::Max(Distance, Connection == Forward ? ToEnd + Vehicle.HalfLength : Vehicle.HalfLength - ToEnd);
		}
	}
	return Distance;
}

float AATTrafficSubsystem::GetLeaveDistance(const FATTrafficTrain& Holder, const FResourceKey& Key) const
{
	if (Holder.Route.Num() == 0 || !Holder.Route[0].Exit)
	{
		return -1.f;
	}
	// The far end of Key along the train's way [cm from the front], from the route as far as the front has come.
	auto Out = [&Holder](float Far) { return FMath::Max(Far + Holder.Length + LeaveTolerance, 0.f); };
	for (int32 Index = 0; Index < Holder.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = Holder.Route[Index];
		const float End = Step.EndDistance - Holder.FrontAhead;
		const float Begin = End - Step.Track->GetLength();
		const int32 Joint = Index > 0 ? GetJoint(Holder.Route[Index - 1].Exit) : INDEX_NONE;
		if (Key.Joint != INDEX_NONE && Joint == Key.Joint)
		{
			const float Foul = GetJointFoulDistance(Joint);
			return Begin - Foul <= 0.f ? Out(Begin + Foul) : -1.f;
		}
		if (Begin > 0.f)
		{
			return -1.f;
		}
		if (Key.Track && Step.Track == Key.Track)
		{
			return Out(End);
		}
		if (Key.Crossing != INDEX_NONE)
		{
			for (const FATZone& Zone : GetZones(Step.Track))
			{
				if (Zone.Crossing != Key.Crossing)
				{
					continue;
				}
				float From = 0.f;
				float To = 0.f;
				GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
				return Begin + From <= 0.f ? Out(Begin + To) : -1.f;
			}
		}
	}
	// Under the body behind the front's track: walked back from that track's entry over the tracks it stands on.
	const FATRouteStep& First = Holder.Route[0];
	float ExitAt = First.EndDistance - First.Track->GetLength() - Holder.FrontAhead;
	const UFGRailroadTrackConnectionComponent* Entry = First.Exit->GetOpposite();
	TSet<const AFGBuildableRailroadTrack*, DefaultKeyFuncs<const AFGBuildableRailroadTrack*>, TInlineSetAllocator<8>> Walked;
	Walked.Add(First.Track);
	while (Entry && Walked.Num() <= Holder.Occupied.Num())
	{
		const UFGRailroadTrackConnectionComponent* Behind = nullptr;
		for (const UFGRailroadTrackConnectionComponent* Other : Entry->GetConnections())
		{
			const AFGBuildableRailroadTrack* Track = Other ? Other->GetTrack() : nullptr;
			if (Track && Holder.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Track)) && !Walked.Contains(Track))
			{
				Behind = Other;
				break;
			}
		}
		if (!Behind)
		{
			break;
		}
		const AFGBuildableRailroadTrack* Track = Behind->GetTrack();
		Walked.Add(Track);
		if (Key.Joint != INDEX_NONE && GetJoint(Behind) == Key.Joint)
		{
			return Out(ExitAt + GetJointFoulDistance(Key.Joint));
		}
		if (Key.Track == Track)
		{
			return Out(ExitAt);
		}
		const float EntryAt = ExitAt - Track->GetLength();
		if (Key.Crossing != INDEX_NONE)
		{
			for (const FATZone& Zone : GetZones(Track))
			{
				if (Zone.Crossing == Key.Crossing)
				{
					float From = 0.f;
					float To = 0.f;
					GetZoneAlong(Zone, Track, Behind, From, To);
					return Out(EntryAt + To);
				}
			}
		}
		ExitAt = EntryAt;
		Entry = Behind->GetOpposite();
	}
	return -1.f;
}

float AATTrafficSubsystem::GetSureTravel(const FATTrafficTrain& Holder) const
{
	const AFGTrain* Train = Holder.Train.Get();
	if (!Train || !Holder.bManaged || Train->IsDocked() || Holder.Route.Num() == 0 || Holder.GhostUntil >= 0.0)
	{
		return 0.f;
	}
	float Sure = 0.f;
	if (Holder.bAuthorityToGoal)
	{
		Sure = Holder.Route.Last().EndDistance - Holder.FrontAhead - GetStopDistance();
	}
	else
	{
		const float Authority = GetAuthorityDistance(Train);
		if (Authority < 0.f)
		{
			return 0.f;
		}
		Sure = Authority - Holder.StopMargin;
	}
	float HardLimit = -1.f;
	const float FollowLimit = GetFollowLimit(Train, Holder, HardLimit);
	if (FollowLimit >= 0.f)
	{
		Sure = FMath::Min(Sure, FollowLimit - GetStopDistance());
	}
	return FMath::Max(Sure, 0.f);
}

float AATTrafficSubsystem::GetEarliestArrival(const FATTrafficTrain& State, float Distance) const
{
	if (Distance <= 0.f)
	{
		return 0.f;
	}
	const float Accel = GetAcceleration(State, ArrivalTractionShare);
	const float Speed = FMath::Abs(State.Speed);
	const float Top = FMath::Max3(Speed, GetTopSpeed(State.Train.Get()), GetRouteSpeed(State).Cruise);
	const float ToTop = (Top - Speed) / Accel;
	const float RunUp = Speed * ToTop + 0.5f * Accel * ToTop * ToTop;
	if (Distance <= RunUp)
	{
		return (FMath::Sqrt(Speed * Speed + 2.f * Accel * Distance) - Speed) / Accel;
	}
	return ToTop + (Distance - RunUp) / Top;
}

bool AATTrafficSubsystem::ClearsInTime(const FATTrafficTrain& State, const FATTrafficTrain& Holder, float Clear, float At, bool bMargin) const
{
	const float Speed = FMath::Abs(Holder.Speed);
	if (Clear < 0.f || At <= 0.f || Speed < ClearMovingSpeed)
	{
		return false;
	}
	const float Sure = GetSureTravel(Holder);
	if (Sure < Clear || Sure <= 0.f)
	{
		return false;
	}
	// Braking evenly from its speed to a stop at Sure, its rear is out by Latest.
	const float Latest = 2.f * Sure / Speed * (1.f - FMath::Sqrt(FMath::Max(0.f, 1.f - Clear / Sure)));
	return Latest + (bMargin ? ClearMarginSeconds : 0.f) <= GetEarliestArrival(State, At);
}

int32 AATTrafficSubsystem::GetRouteOrder(const FATTrafficTrain& Self, const FATTrafficTrain& Other) const
{
	if (Other.Route.Num() == 0 || Self.Route.Num() == 0)
	{
		return 0;
	}
	// Ahead as FrontIndexOn has it, the one test of two trains' order along a line.
	if (FrontIndexOn(Self, Other) != INDEX_NONE)
	{
		return 1;
	}
	return Self.RouteIndexOf.Contains(Other.Route[0].Track) ? -1 : 0;
}

bool AATTrafficSubsystem::IsLeaderOf(const FATTrafficTrain& Self, const FATTrafficTrain& Other) const
{
	if (!Other.bManaged)
	{
		return false;
	}
	const int32 Order = GetRouteOrder(Self, Other);
	// Merging or crossing traffic leads only if Self chose to follow it.
	return Order != 0 ? Order > 0 : Self.FollowedTrains.Contains(Other.Train);
}

void AATTrafficSubsystem::UpdateFollowLeaders(FATTrafficTrain& State) const
{
	const TArray<TWeakObjectPtr<AFGTrain>> Previous = State.FollowLeaders;
	State.FollowLeaders.Reset();
	// Only a train holding something this one holds can share it: those, in mTrains order.
	TArray<const FATTrafficTrain*, TInlineAllocator<16>> Candidates;
	if (mHoldersValid)
	{
		TArray<FATTrafficTrain*, TInlineAllocator<8>> Holders;
		auto AddHolding = [this, &Holders, &Candidates](const FResourceKey& Key)
		{
			GetHolders(Key, Holders);
			for (const FATTrafficTrain* Holder : Holders)
			{
				Candidates.AddUnique(Holder);
			}
		};
		for (const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim : State.Claims)
		{
			FResourceKey Key;
			Key.Track = Claim.Get();
			if (Key.Track)
			{
				AddHolding(Key);
			}
		}
		for (const int32 Joint : State.ClaimedJoints)
		{
			FResourceKey Key;
			Key.Joint = Joint;
			AddHolding(Key);
		}
		for (const int32 Crossing : State.ClaimedCrossings)
		{
			FResourceKey Key;
			Key.Crossing = Crossing;
			AddHolding(Key);
		}
		Candidates.Sort([](const FATTrafficTrain& A, const FATTrafficTrain& B) { return A.Order < B.Order; });
	}
	else
	{
		for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			Candidates.Add(&Pair.Value);
		}
	}
	for (const FATTrafficTrain* Candidate : Candidates)
	{
		const FATTrafficTrain& Other = *Candidate;
		if (&Other == &State)
		{
			continue;
		}
		if (Other.bManaged && !IsLeaderOf(State, Other))
		{
			continue;
		}
		bool bShares = State.Claims.ContainsByPredicate([this, &Other](const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim)
		{
			const AFGBuildableRailroadTrack* Track = Claim.Get();
			return Track && HoldsTrack(Other, Track);
		});
		for (auto It = State.ClaimedJoints.CreateConstIterator(); It && !bShares; ++It)
		{
			bShares = HoldsJoint(Other, *It);
		}
		for (auto It = State.ClaimedCrossings.CreateConstIterator(); It && !bShares; ++It)
		{
			bShares = HoldsCrossing(Other, *It);
		}
		if (bShares)
		{
			State.FollowLeaders.Add(Other.Train);
		}
	}
	for (auto It = State.FollowedTrains.CreateIterator(); It; ++It)
	{
		if (!State.FollowLeaders.Contains(*It))
		{
			It.RemoveCurrent();
		}
	}
	State.LeadersMovingAway.Reset();
	for (const TWeakObjectPtr<AFGTrain>& LeaderTrain : State.FollowLeaders)
	{
		const FATTrafficTrain* Leader = mTrains.Find(LeaderTrain);
		if (!Leader || !Leader->bManaged || GetRouteOrder(State, *Leader) < 0)
		{
			continue;
		}
		// A leader whose route runs over this train's route the other way comes towards it.
		const bool bOpposes = Leader->Route.ContainsByPredicate([&State](const FATRouteStep& LeaderStep)
		{
			const uint8* Exits = State.RouteExitsOf.Find(LeaderStep.Track);
			const uint8 Exit = LeaderStep.Exit == LeaderStep.Track->GetConnection(0) ? 1 : LeaderStep.Exit == LeaderStep.Track->GetConnection(1) ? 2 : 4;
			return Exits && (*Exits & ~Exit) != 0;
		});
		if (!bOpposes)
		{
			State.LeadersMovingAway.Add(LeaderTrain);
		}
	}
	const double Now = GetWorld()->GetTimeSeconds();
	for (auto It = State.FollowLeaderSince.CreateIterator(); It; ++It)
	{
		if (!State.FollowLeaders.Contains(It.Key()))
		{
			It.RemoveCurrent();
		}
	}
	for (const TWeakObjectPtr<AFGTrain>& Leader : State.FollowLeaders)
	{
		if (!Previous.Contains(Leader) || !State.FollowLeaderSince.Contains(Leader))
		{
			State.FollowLeaderSince.Add(Leader, Now);
		}
	}
}

float AATTrafficSubsystem::GetDistanceToTrackStart(const AFGTrain* Train, const FATTrafficTrain& State, const AFGBuildableRailroadTrack* Track) const
{
	const FTrainAtcData& Atc = Train->mAtcData;
	if (!Atc.Path.IsValid() || !Atc.Path->PathPoints.IsValidIndex(Atc.CurrentPathSegment))
	{
		return TrackNotOnPath;
	}
	float Distance = Atc.CurrentConnectionDistance;
	for (int32 Index = Atc.CurrentPathSegment; Index < Atc.Path->PathPoints.Num(); ++Index)
	{
		const UFGRailroadTrackConnectionComponent* Exit = Atc.Path->PathPoints[Index].TrackConnection.Get();
		const AFGBuildableRailroadTrack* PathTrack = Exit ? Exit->GetTrack() : nullptr;
		if (!PathTrack)
		{
			break;
		}
		if (Index > Atc.CurrentPathSegment)
		{
			Distance += PathTrack->GetLength();
		}
		if (PathTrack == Track)
		{
			return Distance - PathTrack->GetLength() - State.FrontAhead;
		}
	}
	return TrackNotOnPath;
}

float AATTrafficSubsystem::GetJunctionUnder(const AFGTrain* Train, const FATTrafficTrain& State, float Front) const
{
	const float Rear = Front - State.Length;
	// Each track's start along the train's path as far as walked so far, the first time it comes up (as
	// GetDistanceToTrackStart has it), so the path is walked once.
	const FTrainAtcData& Atc = Train->mAtcData;
	const bool bPath = Atc.Path.IsValid() && Atc.Path->PathPoints.IsValidIndex(Atc.CurrentPathSegment);
	int32 PathIndex = bPath ? Atc.CurrentPathSegment : 0;
	float PathDistance = bPath ? Atc.CurrentConnectionDistance : 0.f;
	bool bPathEnded = !bPath;
	TMap<const AFGBuildableRailroadTrack*, float, TInlineSetAllocator<16>> Starts;
	auto StartOf = [&](const AFGBuildableRailroadTrack* Track)
	{
		if (const float* Start = Starts.Find(Track))
		{
			return *Start;
		}
		while (!bPathEnded && PathIndex < Atc.Path->PathPoints.Num())
		{
			const UFGRailroadTrackConnectionComponent* Exit = Atc.Path->PathPoints[PathIndex].TrackConnection.Get();
			const AFGBuildableRailroadTrack* PathTrack = Exit ? Exit->GetTrack() : nullptr;
			if (!PathTrack)
			{
				break;
			}
			if (PathIndex > Atc.CurrentPathSegment)
			{
				PathDistance += PathTrack->GetLength();
			}
			++PathIndex;
			const float Start = PathDistance - PathTrack->GetLength() - State.FrontAhead;
			if (!Starts.Contains(PathTrack))
			{
				Starts.Add(PathTrack, Start);
			}
			if (PathTrack == Track)
			{
				return Start;
			}
		}
		bPathEnded = true;
		return TrackNotOnPath;
	};
	for (int32 Index = 0; Index < State.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		const float Start = StartOf(Step.Track);
		if (Start <= TrackNotOnPath || Start >= Front + GetClearance())
		{
			break;
		}
		const int32 Joint = Index > 0 ? GetJoint(State.Route[Index - 1].Exit) : INDEX_NONE;
		if (Joint != INDEX_NONE)
		{
			const float Foul = GetJointFoulDistance(Joint);
			if (Start - Foul > 0.f && Start - Foul < Front && Start + Foul > Rear)
			{
				return Start - Foul;
			}
		}
		for (const FATZone& Zone : GetZones(Step.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
			if (Start + From > 0.f && Start + From < Front && Start + To > Rear)
			{
				return Start + From;
			}
		}
	}
	return -1.f;
}

float AATTrafficSubsystem::GetFollowLimit(const AFGTrain* Train, const FATTrafficTrain& State, float& OutHardLimit, FATFollowInfo* OutInfo) const
{
	float Limit = -1.f;
	OutHardLimit = -1.f;
	const FATTrafficTrain* Current = nullptr;
	auto Add = [&Limit, &OutHardLimit, &Current, OutInfo](float Gap, float SoftBrake, float HardBrake, bool bVehicleOnPath)
	{
		const float Hard = Gap + HardBrake;
		if (OutHardLimit < 0.f || Hard < OutHardLimit)
		{
			OutHardLimit = Hard;
			if (OutInfo)
			{
				OutInfo->Leader = Current->Train;
				OutInfo->Gap = Gap;
				OutInfo->LeaderBrake = HardBrake;
				OutInfo->bVehicleOnPath = bVehicleOnPath;
			}
		}
		Limit = Limit < 0.f ? Gap + SoftBrake : FMath::Min(Limit, Gap + SoftBrake);
	};
	// The start of the first switch or crossing zone ahead of the front that the train would stand on if it stopped behind
	// a leader at Limit; -1 if none. [cm]
	auto JunctionBefore = [this, Train, &State](float Limit) { return GetJunctionUnder(Train, State, Limit - GetStopDistance()); };
	for (const TWeakObjectPtr<AFGTrain>& LeaderTrain : State.FollowLeaders)
	{
		const FATTrafficTrain* Leader = mTrains.Find(LeaderTrain);
		const AFGTrain* LeaderTrainNow = Leader ? Leader->Train.Get() : nullptr;
		if (!LeaderTrainNow)
		{
			continue;
		}
		Current = Leader;
		// The braking distance of a leader from its speed now: with the strongest braking a sample counts for, and
		// with its planning braking. A train this mod doesn't drive is a standing obstacle.
		float SoftBrake = 0.f;
		float HardBrake = 0.f;
		if (Leader->bManaged)
		{
			const float LeaderSpeed = FMath::Abs(LeaderTrainNow->mSimulationData.Velocity);
			const float Strongest = FMath::Max(LeaderTrainNow->mConsistData.MaxBrakeDeceleration * MaxRatedBrakeMultiple, GetPlanningDeceleration(*Leader, LeaderSpeed));
			SoftBrake = GetLeaderTravel(*Leader, FMath::Square(LeaderSpeed) / (2.f * Strongest));
			HardBrake = GetLeaderTravel(*Leader, GetStoppingDistance(*Leader, LeaderSpeed));
		}

		// A leader on this train's path: stop behind its nearest vehicle; one moving away along it also gets the
		// distance it travels before it stops.
		const float Gap = GetGapToVehicles(Train, State, *Leader);
		if (Gap >= 0.f)
		{
			const bool bMovesAway = State.LeadersMovingAway.Contains(LeaderTrain);
			Add(Gap, bMovesAway ? SoftBrake : 0.f, bMovesAway ? HardBrake : 0.f, true);
			// It doesn't stop on a switch or crossing behind the leader: it waits before it until there's room past it, if it
			// can still stop there.
			const float Junction = JunctionBefore(Gap + (bMovesAway ? HardBrake : 0.f));
			if (Junction >= 0.f && Junction - GetStopDistance() >= GetStoppingDistance(State, State.Speed))
			{
				Add(Junction, 0.f, 0.f, true);
			}
			continue;
		}
		// A leader following this train somewhere holds track there only behind it.
		if (!Leader->bManaged || Leader->FollowedTrains.Contains(State.Train))
		{
			continue;
		}
		// A leader merging in or crossing ahead: stop before the first switch along this train's route it holds, or the
		// first track it holds (or crosses). That step is the earliest on the route of anything the leader holds.
		int32 First = INDEX_NONE;
		auto Earliest = [&First](const int32* Index)
		{
			if (Index && (First == INDEX_NONE || *Index < First))
			{
				First = *Index;
			}
		};
		for (AFGBuildableRailroadTrack* Track : Leader->Occupied)
		{
			Earliest(State.RouteIndexOf.Find(Track));
		}
		for (const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim : Leader->Claims)
		{
			Earliest(State.RouteIndexOf.Find(Claim.Get()));
		}
		for (const int32 Joint : Leader->OccupiedJoints)
		{
			Earliest(State.JointIndexOf.Find(Joint));
		}
		for (const int32 Joint : Leader->ClaimedJoints)
		{
			Earliest(State.JointIndexOf.Find(Joint));
		}
		for (const int32 Crossing : Leader->OccupiedCrossings)
		{
			Earliest(State.CrossingIndexOf.Find(Crossing));
		}
		for (const int32 Crossing : Leader->ClaimedCrossings)
		{
			Earliest(State.CrossingIndexOf.Find(Crossing));
		}
		for (int32 Index = First; Index != INDEX_NONE && Index < State.Route.Num(); ++Index)
		{
			const FATRouteStep& Step = State.Route[Index];
			const UFGRailroadTrackConnectionComponent* JointEntry = Index > 0 ? State.Route[Index - 1].Exit : nullptr;
			const int32 Joint = GetJoint(JointEntry);
			const bool bHeldJoint = Joint != INDEX_NONE && HoldsJoint(*Leader, Joint);
			const bool bHeldTrack = HoldsTrack(*Leader, Step.Track);
			// The first crossing zone along the track that the leader holds, from the track's start. [cm]
			float ZoneAt = -1.f;
			for (const FATZone& Zone : GetZones(Step.Track))
			{
				float From = 0.f;
				float To = 0.f;
				GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
				if (HoldsCrossing(*Leader, Zone.Crossing) && (ZoneAt < 0.f || From < ZoneAt))
				{
					ZoneAt = From;
				}
			}
			if (!bHeldJoint && !bHeldTrack && ZoneAt < 0.f)
			{
				continue;
			}
			float Start = GetDistanceToTrackStart(Train, State, Step.Track);
			if (Start <= TrackNotOnPath)
			{
				break;
			}
			if (bHeldJoint)
			{
				Start -= GetFoulDistance(JointEntry);
			}
			else if (!bHeldTrack)
			{
				Start += ZoneAt;
			}
			// A leader merging the same way moves on ahead; one crossing leaves the conflict only once it has passed.
			const bool bSameWay = Leader->Route.ContainsByPredicate([&Step](const FATRouteStep& LeaderStep)
			{
				return LeaderStep.Track == Step.Track && LeaderStep.Exit == Step.Exit;
			});
			Add(FMath::Max(Start, 0.f), bSameWay ? SoftBrake : 0.f, bSameWay ? HardBrake : 0.f, false);
			break;
		}
	}
	return Limit;
}

float AATTrafficSubsystem::GetLeaderTravel(const FATTrafficTrain& Leader, float Braking) const
{
	float Travel = Braking;
	if (Leader.bAuthorityToGoal)
	{
		if (Leader.Route.Num() > 0)
		{
			Travel = FMath::Min(Travel, FMath::Max(0.f, Leader.Route.Last().EndDistance - Leader.FrontAhead));
		}
	}
	else
	{
		const float Authority = GetAuthorityDistance(Leader.Train.Get());
		if (Authority >= 0.f)
		{
			Travel = FMath::Min(Travel, FMath::Max(0.f, Authority - Leader.StopMargin));
		}
	}
	return Travel;
}

float AATTrafficSubsystem::GetGapToVehicles(const AFGTrain* Train, const FATTrafficTrain& State, const FATTrafficTrain& Other) const
{
	const FTrainAtcData& Atc = Train->mAtcData;
	if (Other.Vehicles.Num() == 0 || !Atc.Path.IsValid() || !Atc.Path->PathPoints.IsValidIndex(Atc.CurrentPathSegment))
	{
		return -1.f;
	}
	float Distance = Atc.CurrentConnectionDistance;
	for (int32 Index = Atc.CurrentPathSegment; Index < Atc.Path->PathPoints.Num(); ++Index)
	{
		const UFGRailroadTrackConnectionComponent* Exit = Atc.Path->PathPoints[Index].TrackConnection.Get();
		const AFGBuildableRailroadTrack* PathTrack = Exit ? Exit->GetTrack() : nullptr;
		if (!PathTrack)
		{
			break;
		}
		if (Index > Atc.CurrentPathSegment)
		{
			Distance += PathTrack->GetLength();
		}
		const float TrackStart = Distance - PathTrack->GetLength() - State.FrontAhead;
		if (TrackStart > GapSearchDistance)
		{
			break;
		}
		float Nearest = -1.f;
		for (const FATVehicleSpot& Vehicle : Other.Vehicles)
		{
			if (Vehicle.Track != PathTrack)
			{
				continue;
			}
			// From the track's start, in this train's direction, to the vehicle's centre; behind the front doesn't count.
			const float Centre = TrackStart + PathTrack->GetLength() - FMath::Abs(Exit->GetTrackPosition().Offset - Vehicle.Offset);
			if (Centre < 0.f)
			{
				continue;
			}
			const float Gap = FMath::Max(Centre - Vehicle.HalfLength, 0.f);
			Nearest = Nearest < 0.f ? Gap : FMath::Min(Nearest, Gap);
		}
		if (Nearest >= 0.f)
		{
			return Nearest;
		}
	}
	return -1.f;
}

void AATTrafficSubsystem::PassHeldTrains()
{
	const double Now = GetWorld()->GetTimeSeconds();
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		FATTrafficTrain& State = Pair.Value;
		const AFGTrain* Train = State.Train.Get();
		// Held in place or not planned yet, it counts from its stand, as any train (Docs/Debugging.md, "3.5.0").
		if (!Train || !State.bManaged || Train->IsDocked() || State.StoppedSeconds <= 0.f)
		{
			State.StandGo = -1.0;
			continue;
		}
		if (State.StandGo < 0.0)
		{
			const bool bPlannedHere = State.PlanWaitAt >= 0.f && State.PlanWaitAt <= PassPlanWaitReach && State.PlanDepart > Now;
			State.StandGo = bPlannedHere ? State.PlanDepart : Now;
		}
		// Queued behind a train standing or docked in its way, or one driving off with a vehicle on its path ahead and
		// not coming towards it: that one goes first, by passing, leaving or driving on (passing a train on the move
		// only follows it); a ring of such trains, or one that won't move, is LogDeadlocks'. Time spent so is no time
		// past its plan: the count starts again (Docs/Debugging.md, "3.5.6", "3.5.10").
		const FATTrafficTrain* Blocker = mTrains.Find(State.BlockedBy);
		const AFGTrain* BlockerTrain = Blocker ? Blocker->Train.Get() : nullptr;
		const bool bDrivesOff = BlockerTrain && GetGapToVehicles(Train, State, *Blocker) >= 0.f && GetRouteOrder(State, *Blocker) >= 0;
		if (BlockerTrain && (BlockerTrain->IsDocked() || Blocker->Speed < PassMovingSpeed || bDrivesOff))
		{
			State.StandGo = FMath::Max(State.StandGo, Now);
			continue;
		}
		if (!mSettings.bGhostDeadlocks || State.GhostUntil >= 0.0 || mUnjamUntil >= 0.0 || State.BlockedReason.IsEmpty()
			|| State.StoppedSeconds < mSettings.PassAfterSeconds || Now - State.StandGo < mSettings.PassAfterSeconds)
		{
			continue;
		}
		const FString Where = State.Vehicles.Num() > 0 ? TrackName(State.Vehicles[0].Track) : TEXT("no track");
		AT_LOG(Warning, TEXT("traffic: PASSED THROUGH: %s on %s passes %s after standing %.0f s, %.0f s past its plan: %s; its plan: %s"),
			*TrainName(Train), *Where, BlockerTrain ? *TrainName(BlockerTrain) : TEXT("what is in its way"), State.StoppedSeconds, Now - State.StandGo,
			*State.BlockedReason, State.PlanFailure.IsEmpty() ? TEXT("reaches its goal") : *State.PlanFailure);
		TArray<const FATTrafficTrain*> Chain;
		Chain.Add(&State);
		GhostThrough(Chain, Now - State.StandGo, false);
	}
}

void AATTrafficSubsystem::GhostThrough(const TArray<const FATTrafficTrain*>& Chain, double Seconds, bool bReport)
{
	const double Now = GetWorld()->GetTimeSeconds();
	if (Chain.ContainsByPredicate([](const FATTrafficTrain* Member) { return Member->GhostUntil >= 0.0; }))
	{
		return;
	}
	// One train at a time, so no two run onto the same switch together. The core of the jam goes: a train whose way is
	// taken by a train standing there (two trains each standing on the other's way out lock for good; passing a train
	// queued behind them only lets the queue refill). Else the first whose way is free, else the first.
	auto IsCore = [this](const FATTrafficTrain* Member)
	{
		const FATTrafficTrain* Blocker = mTrains.Find(Member->BlockedBy);
		return Blocker && IsWayTaken(*Member) && FMath::Abs(Blocker->Speed) < CoreStandSpeed;
	};
	const FATTrafficTrain* const* Core = Chain.FindByPredicate(IsCore);
	const FATTrafficTrain* const* Free = Chain.FindByPredicate([this](const FATTrafficTrain* Member) { return !IsWayTaken(*Member); });
	const FATTrafficTrain* Picked = Core ? *Core : Free ? *Free : Chain[0];
	FATTrafficTrain* Stuck = mTrains.Find(Picked->Train);
	if (!Stuck)
	{
		return;
	}
	Stuck->GhostUntil = Now + GhostMaxSeconds;
	Stuck->GhostLeft = Stuck->Length + GhostExtraDistance;
	GGhosting = true;
	++mPassThroughs;
	if (!bReport)
	{
		return;
	}
	TArray<FString> Lines;
	for (const FATTrafficTrain* Member : Chain)
	{
		const FString Where = Member->Vehicles.Num() > 0 ? TrackName(Member->Vehicles[0].Track) : TEXT("no track");
		Lines.Add(FString::Printf(TEXT("%s%s on %s, waited %.0f s: %s; its plan: %s"), Member == Picked ? TEXT("PASSES THROUGH: ") : TEXT(""), *TrainName(Member->Train.Get()),
			*Where, Member->WaitingSeconds, *Member->BlockedReason, Member->PlanFailure.IsEmpty() ? TEXT("reaches its goal") : *Member->PlanFailure));
	}
	const FString Fault = FString::Printf(TEXT("%s deadlock of %d trains passed through after %.0f s (a bug to report):\n  %s\n"), *FDateTime::Now().ToString(TEXT("%Y-%m-%d %H:%M:%S")),
		Chain.Num(), Seconds, *FString::Join(Lines, TEXT("\n  ")));
	AT_LOG(Warning, TEXT("traffic: DEADLOCK PASSED THROUGH: %s"), *Fault);
	WriteFault(Fault);
}

FString AATTrafficSubsystem::UnjamAll(float Seconds, const TCHAR* Why)
{
	const double Now = GetWorld()->GetTimeSeconds();
	mUnjamUntil = Now + Seconds;
	AT_LOG(Warning, TEXT("traffic: UNJAM for %.0f s: every train phases through every other, and trains held up pass through what is in their way (%s)"), Seconds, Why);
	UpdateUnjam(Now);
	return FString::Printf(TEXT("Auto Trains: for %.0f s every train passes through every other, and any train held up drives on through what is in its way. Moving trains keep their plans and their distance."), Seconds);
}

void AATTrafficSubsystem::UpdateUnjam(double Now)
{
	if (mUnjamUntil < 0.0)
	{
		return;
	}
	if (Now >= mUnjamUntil)
	{
		mUnjamUntil = -1.0;
		AT_LOG(Warning, TEXT("traffic: UNJAM window over"));
		return;
	}
	int32 Started = 0;
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		FATTrafficTrain& State = Pair.Value;
		const AFGTrain* Train = State.Train.Get();
		if (!Train || !State.bManaged || Train->IsDocked() || State.GhostUntil >= 0.0)
		{
			continue;
		}
		const bool bHeldUp = State.BlockedBy.IsValid() || State.bHeldInPlace || State.PlanFailedSince >= 0.0 || State.WaitingSeconds > 1.f;
		if (!bHeldUp)
		{
			continue;
		}
		// Like any pass-through: on past what holds it up until it is clear (Docs/Debugging.md, "3.5.2").
		State.GhostUntil = FMath::Min(mUnjamUntil, Now + GhostMaxSeconds);
		State.GhostLeft = State.Length + GhostExtraDistance;
		State.bUnjamGhost = true;
		++Started;
	}
	if (Started > 0)
	{
		AT_LOG(Log, TEXT("traffic: UNJAM: %d more trains held up pass through until the window ends in %.0f s"), Started, mUnjamUntil - Now);
	}
}

bool AATTrafficSubsystem::IsWayTaken(const FATTrafficTrain& State) const
{
	const FATTrafficTrain* Blocker = mTrains.Find(State.BlockedBy);
	if (!Blocker)
	{
		return true;
	}
	if (State.BlockedAtJoint != INDEX_NONE)
	{
		return HoldsJoint(*Blocker, State.BlockedAtJoint);
	}
	if (State.BlockedAtCrossing != INDEX_NONE)
	{
		return HoldsCrossing(*Blocker, State.BlockedAtCrossing);
	}
	return !State.BlockedAtTrack || HoldsTrack(*Blocker, State.BlockedAtTrack);
}

void AATTrafficSubsystem::LogDeadlocks()
{
	const double Now = GetWorld()->GetTimeSeconds();
	// Follow each long-waiting train's chain of trains it waits for; a chain that comes back is a deadlock. Every train
	// in one is marked; a cycle is logged when it first shows up. One that drops out of sight for a moment and comes back
	// within DeadlockForgetSeconds is the same deadlock still going on.
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		Pair.Value.bInDeadlock = false;
	}
	TSet<const FATTrafficTrain*> InCycle;
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		const FATTrafficTrain& Start = Pair.Value;
		if (!Start.bManaged || Start.WaitingSeconds < ATTuning::DeadlockWaitSeconds || InCycle.Contains(&Start))
		{
			continue;
		}
		TArray<const FATTrafficTrain*> Chain;
		const FATTrafficTrain* Current = &Start;
		while (Current && !Chain.Contains(Current) && Chain.Num() < 64)
		{
			Chain.Add(Current);
			Current = mTrains.Find(Current->BlockedBy);
			if (Current && (!Current->bManaged || Current->WaitingSeconds < ATTuning::DeadlockWaitSeconds))
			{
				Current = nullptr;
			}
		}
		if (Current != &Start)
		{
			continue;
		}
		TArray<FString> Names;
		// The cycle by its trains (names change when another mod renames a train), and how long it has gone on: since its
		// longest-waiting member first joined a cycle, so members coming and going don't restart the timer.
		TArray<FString> Keys;
		double Since = Now;
		for (const FATTrafficTrain* Member : Chain)
		{
			Names.Add(TrainName(Member->Train.Get()));
			Keys.Add(FString::Printf(TEXT("%p"), Member->Train.Get()));
			InCycle.Add(Member);
			if (FATTrafficTrain* Marked = mTrains.Find(Member->Train))
			{
				Marked->bInDeadlock = true;
				if (Marked->InDeadlockSince < 0.0)
				{
					Marked->InDeadlockSince = Now;
				}
				Marked->InDeadlockSeenAt = Now;
				Since = FMath::Min(Since, Marked->InDeadlockSince);
			}
		}
		Keys.Sort();
		const FString Signature = FString::Join(Keys, TEXT("|"));
		FDeadlockSeen* Seen = mDeadlocks.Find(Signature);
		const bool bNew = !Seen;
		if (bNew)
		{
			Seen = &mDeadlocks.Add(Signature, {Now, Now});
		}
		Seen->Last = Now;
		if (mSettings.bGhostDeadlocks && Now - Since >= mSettings.PassAfterSeconds)
		{
			GhostThrough(Chain, Now - Since);
		}
		if (!bNew)
		{
			continue;
		}
		AT_LOG(Warning, TEXT("traffic: DEADLOCK: %s -> %s"), *FString::Join(Names, TEXT(" -> ")), *Names[0]);
		// Every member's plan failed with no stop off the routes of the trains it waits for in reach: the ring is the layout's,
		// not the planner's choice (Docs/Debugging.md, "3.0.0"). Where each stands, so a passing place can go there.
		const bool bLayout = Chain.Num() > 0 && !Chain.ContainsByPredicate([](const FATTrafficTrain* Member) { return Member->PlanStandKind < 3; });
		if (bLayout)
		{
			TArray<FString> Places;
			for (const FATTrafficTrain* Member : Chain)
			{
				TArray<FString> Tracks;
				for (const AFGBuildableRailroadTrack* Track : Member->Occupied)
				{
					Tracks.Add(TrackName(Track));
				}
				Places.Add(FString::Printf(TEXT("%s on %s"), *TrainName(Member->Train.Get()), *FString::Join(Tracks, TEXT(", "))));
			}
			AT_LOG(Warning, TEXT("traffic: LAYOUT DEADLOCK: none of these trains has a place to wait off the others' routes in reach; a siding or passing loop near one of them would let it step aside: %s"),
				*FString::Join(Places, TEXT("; ")));
		}
		for (const FATTrafficTrain* Member : Chain)
		{
			AT_LOG(Warning, TEXT("traffic: DEADLOCK:   %s: %s; that train %s the place"), *TrainName(Member->Train.Get()), *Member->BlockedReason,
				IsWayTaken(*Member) ? TEXT("stands on or holds") : TEXT("neither stands on nor holds"));
			LogWaitDump(*Member, Now);
			// Every train in the cycle looks for another way at once; a train waiting for it counts as impassable.
			if (FATTrafficTrain* Stuck = mTrains.Find(Member->Train))
			{
				Stuck->RerouteCooldown = 0.f;
				Stuck->RerouteTimer = 0.f;
			}
		}
	}
	// Every other long wait ends somewhere along the chain of trains waited for. Two ends don't clear by themselves: a
	// train with no train to wait for all that time (STUCK), and a train waiting for one nobody drives, parked or driven
	// by hand (BLOCKED). Each is logged when it first shows up, with the trains whose chains end at it; a stuck train
	// looks for another way at once.
	auto IsWaiting = [this](const FATTrafficTrain* State) { return State && State->bManaged && State->WaitingSeconds >= ATTuning::DeadlockWaitSeconds; };
	// Parked or driven by hand, not docked, wherever it stands (a station too: it won't leave by itself; Docs/Debugging.md,
	// "3.5.0").
	auto IsUndriven = [](const FATTrafficTrain* State)
	{
		const AFGTrain* Train = State ? State->Train.Get() : nullptr;
		return Train && !State->bManaged && !Train->IsDocked() && !Train->IsSelfDrivingEnabled();
	};
	// Self-driving and standing still that long, not docked and not waiting for anything: nothing in traffic holds it,
	// so it holds the others for good (no timetable, no path, a stop it can't reach; Docs/Debugging.md, "2.1.0").
	auto IsIdle = [this, &IsWaiting](const FATTrafficTrain* State)
	{
		const AFGTrain* Train = State ? State->Train.Get() : nullptr;
		return Train && Train->IsSelfDrivingEnabled() && !Train->IsDocked() && !IsWaiting(State) && State->Speed < 100.f
			&& State->StoppedSeconds >= ATTuning::DeadlockWaitSeconds && State->GhostUntil < 0.0;
	};
	TMap<const FATTrafficTrain*, TArray<FString>> BehindOf;
	TSet<const FATTrafficTrain*> InStall;
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		Pair.Value.bWaitsForParked = false;
	}
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		const FATTrafficTrain* Root = &Pair.Value;
		if (!IsWaiting(Root) || InCycle.Contains(Root))
		{
			continue;
		}
		for (int32 Steps = 0; Steps < 64; ++Steps)
		{
			const FATTrafficTrain* Next = mTrains.Find(Root->BlockedBy);
			if (!IsWaiting(Next) || InCycle.Contains(Next))
			{
				break;
			}
			Root = Next;
		}
		const bool bStuck = Root->UnnamedWaitSeconds >= ATTuning::DeadlockWaitSeconds;
		const FATTrafficTrain* End = mTrains.Find(Root->BlockedBy);
		if (!bStuck && !IsUndriven(End) && !IsIdle(End))
		{
			continue;
		}
		TArray<FString>& Behind = BehindOf.FindOrAdd(Root);
		InStall.Add(&Pair.Value);
		if (Root != &Pair.Value)
		{
			Behind.Add(TrainName(Pair.Value.Train.Get()));
		}
	}
	for (TPair<const FATTrafficTrain*, TArray<FString>>& Stall : BehindOf)
	{
		FATTrafficTrain* Root = mTrains.Find(Stall.Key->Train);
		const FATTrafficTrain* By = mTrains.Find(Root->BlockedBy);
		const bool bParked = IsUndriven(By);
		const bool bIdle = !bParked && IsIdle(By);
		Root->bWaitsForParked = bParked;
		const FString Signature = (bParked ? TEXT("parked|") : bIdle ? TEXT("idle|") : TEXT("stuck|")) + FString::Printf(TEXT("%p|%p"), Root->Train.Get(),
			bParked || bIdle ? By->Train.Get() : nullptr);
		FDeadlockSeen* Seen = mDeadlocks.Find(Signature);
		const bool bNew = !Seen;
		if (bNew)
		{
			Seen = &mDeadlocks.Add(Signature, {Now, Now});
		}
		Seen->Last = Now;
		// Held for good by a train that won't move (nobody drives it, or it stands idle): the train at the head of the queue
		// passes through it after the safeguard's wait, as through a deadlock, and the next one after it.
		if ((bParked || bIdle) && mSettings.bGhostDeadlocks && Now - Seen->First >= mSettings.PassAfterSeconds && Root->GhostUntil < 0.0)
		{
			AT_LOG(Warning, TEXT("traffic: %s PASSED THROUGH: %s passes %s after %.0f s (%s)"), bParked ? TEXT("BLOCKED") : TEXT("IDLE"),
				*TrainName(Root->Train.Get()), *TrainName(By->Train.Get()), Now - Seen->First, *DescribeStanding(*By));
			TArray<const FATTrafficTrain*> Chain;
			Chain.Add(Root);
			GhostThrough(Chain, Now - Seen->First, false);
		}
		// Held with no train to wait for by a plan whose departure moves away as fast as time passes (bookings that keep
		// pushing each other later, Docs/Debugging.md, "3.5.1"): passes through the same way.
		if (Root->PlanDepart < 0.0)
		{
			Seen->Depart = -1.0;
		}
		else if (Seen->Depart < 0.0)
		{
			Seen->Depart = Root->PlanDepart;
			Seen->DepartAt = Now;
		}
		const double Watched = Now - Seen->DepartAt;
		if (!bParked && !bIdle && mSettings.bGhostDeadlocks && Root->GhostUntil < 0.0 && Watched >= FMath::Max<double>(RecedeWatchSeconds, mSettings.PassAfterSeconds)
			&& Seen->Depart >= 0.0 && Root->PlanDepart >= 0.0 && Root->PlanDepart - Seen->Depart >= Watched * RecedeShare)
		{
			AT_LOG(Warning, TEXT("traffic: STUCK PASSED THROUGH: %s passes what is in its way after %.0f s: its plan moved off in %.0f s when first seen, now in %.0f s (%s)"),
				*TrainName(Root->Train.Get()), Watched, Seen->Depart - Seen->DepartAt, Root->PlanDepart - Now, *Root->BlockedReason);
			TArray<const FATTrafficTrain*> Chain;
			Chain.Add(Root);
			GhostThrough(Chain, Watched, false);
			Seen->Depart = -1.0;
		}
		if (!bNew)
		{
			continue;
		}
		Stall.Value.Sort();
		const FString Behind = FString::Printf(TEXT("%d waiting behind it%s%s"), Stall.Value.Num(), Stall.Value.Num() > 0 ? TEXT(": ") : TEXT(""), *FString::Join(Stall.Value, TEXT(", ")));
		const FString Stamp = FDateTime::Now().ToString(TEXT("%Y-%m-%d %H:%M:%S"));
		FString Fault;
		if (bParked)
		{
			const FString Where = By->Vehicles.Num() > 0 ? TrackName(By->Vehicles[0].Track) : TEXT("no track");
			Fault = FString::Printf(TEXT("%s %s has waited %.0f s for %s, which nobody drives (parked, or driven by hand) on %s: %s; %s\n"), *Stamp, *TrainName(Root->Train.Get()),
				Root->WaitingSeconds, *TrainName(By->Train.Get()), *Where, *Root->BlockedReason, *Behind);
		}
		else if (bIdle)
		{
			const FString Where = By->Vehicles.Num() > 0 ? TrackName(By->Vehicles[0].Track) : TEXT("no track");
			Fault = FString::Printf(TEXT("%s %s has waited %.0f s for %s, which has stood idle %.0f s on %s, waiting for nothing (%s): %s; %s\n"), *Stamp,
				*TrainName(Root->Train.Get()), Root->WaitingSeconds, *TrainName(By->Train.Get()), By->StoppedSeconds, *Where, *DescribeStanding(*By), *Root->BlockedReason, *Behind);
		}
		else
		{
			Fault = FString::Printf(TEXT("%s %s has waited %.0f s with no train to wait for: %s; %s\n"), *Stamp, *TrainName(Root->Train.Get()), Root->UnnamedWaitSeconds,
				*Root->BlockedReason, *Behind);
			Root->RerouteCooldown = 0.f;
			Root->RerouteTimer = 0.f;
		}
		AT_LOG(Warning, TEXT("traffic: %s: %s"), bParked ? TEXT("BLOCKED") : bIdle ? TEXT("IDLE") : TEXT("STUCK"), *Fault.TrimEnd());
		WriteFault(Fault);
	}
	for (auto It = mDeadlocks.CreateIterator(); It; ++It)
	{
		if (Now - It.Value().Last > DeadlockForgetSeconds)
		{
			It.RemoveCurrent();
		}
	}
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		if (Pair.Value.InDeadlockSince >= 0.0 && Now - Pair.Value.InDeadlockSeenAt > DeadlockForgetSeconds)
		{
			Pair.Value.InDeadlockSince = -1.0;
		}
	}
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		Pair.Value.bDeadlocked = InCycle.Contains(&Pair.Value) || InStall.Contains(&Pair.Value);
	}
	// Every StandingLogSeconds, each train that has stood that long, not docked: everything needed to tell why.
	if (Now - mStandingLogAt >= StandingLogSeconds)
	{
		mStandingLogAt = Now;
		int32 Count = 0;
		for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			const FATTrafficTrain& State = Pair.Value;
			const AFGTrain* Train = State.Train.Get();
			if (!Train || Train->IsDocked() || State.StoppedSeconds < StandingLogSeconds)
			{
				continue;
			}
			++Count;
			const FString Where = State.Vehicles.Num() > 0 ? TrackName(State.Vehicles[0].Track) : TEXT("no track");
			AT_LOG(Log, TEXT("traffic: STANDING %s for %.0f s on %s: %s"), *TrainName(Train), State.StoppedSeconds, *Where, *DescribeStanding(State));
		}
		AT_LOG(Log, TEXT("traffic: STANDING: %d trains have stood %.0f s or more, not docked"), Count, StandingLogSeconds);
	}
}

FString AATTrafficSubsystem::DescribeStanding(const FATTrafficTrain& State) const
{
	const AFGTrain* Train = State.Train.Get();
	if (!Train)
	{
		return TEXT("gone");
	}
	const AFGRailroadTimeTable* TimeTable = Train->GetTimeTable();
	const int32 Stops = TimeTable ? TimeTable->GetNumStops() : 0;
	FString Next = TEXT("none");
	if (TimeTable && Stops > 0)
	{
		TArray<FTimeTableStop> All;
		TimeTable->GetStops(All);
		const int32 Current = TimeTable->GetCurrentStop();
		if (All.IsValidIndex(Current) && All[Current].Station)
		{
			Next = All[Current].Station->GetStationName().ToString();
		}
	}
	const FTrainAtcData& Atc = Train->mAtcData;
	const int32 PathTracks = Atc.Path.IsValid() ? Atc.Path->PathPoints.Num() : 0;
	const TCHAR* Plan = State.bHeldInPlace ? TEXT("none, held in place") : !State.bHasPlan ? TEXT("none") : State.PlanFailedSince >= 0.0 ? TEXT("fails") : TEXT("reaches its goal");
	return FString::Printf(TEXT("self-driving %s, %s, game error %s, timetable %d stops (next %s), game path %d tracks, route %d tracks, plan %s%s%s%s%s"),
		Train->IsSelfDrivingEnabled() ? TEXT("on") : TEXT("off"), State.bManaged ? TEXT("driven by Auto Trains") : TEXT("not driven by Auto Trains"),
		*StaticEnum<ESelfDrivingLocomotiveError>()->GetNameStringByValue(static_cast<int64>(Train->GetSelfDrivingError())), Stops, *Next, PathTracks, State.Route.Num(), Plan,
		State.HeldInPlaceBy.IsValid() ? *FString::Printf(TEXT("; held by %s"), *TrainName(State.HeldInPlaceBy.Get())) : TEXT(""),
		State.BlockedReason.IsEmpty() ? TEXT("") : TEXT("; "), *State.BlockedReason, State.GhostUntil >= 0.0 ? TEXT("; passing through") : TEXT(""));
}

AATTrafficSubsystem::FRouteSpeed AATTrafficSubsystem::GetRouteSpeed(const FATTrafficTrain& State) const
{
	FRouteSpeed Speed;
	// As the train has been seen to drive, within its top speed; until then its top speed.
	const float Top = FMath::Max(GetTopSpeed(State.Train.Get()), 500.f);
	Speed.Cruise = State.CruiseSeen > 0.f ? FMath::Clamp(State.CruiseSeen, FMath::Min(MinPlanCruise, Top), Top) : Top;
	Speed.Length = State.Length;
	// The planned acceleration's time-equivalent mean from standstill up to cruising speed, on level track.
	double Seconds = 0.0;
	for (int32 Band = 0; Band < ATBrakeBands && Band * ATBrakeBandWidth < Speed.Cruise; ++Band)
	{
		const float Low = Band * ATBrakeBandWidth;
		Seconds += (FMath::Min(Low + ATBrakeBandWidth, Speed.Cruise) - Low) / FMath::Max(State.PlanAccel[Band], MinPlanAcceleration);
	}
	const float Acceleration = Seconds > 0.0 ? Speed.Cruise / Seconds : GetAcceleration(State, UnseenTractionShare);
	// On level track: the planner adds each stretch's slope itself.
	const float Deceleration = FMath::Max(State.PlanDecel[GetBrakeBand(Speed.Cruise)], MinPlanDeceleration) * GetNormalBrakingShare();
	Speed.Accel = Acceleration;
	Speed.Brake = FMath::Max(Deceleration, MinPlanDeceleration);
	return Speed;
}

AATTrafficSubsystem::FRouteSpeed AATTrafficSubsystem::GetFleetRouteSpeed() const
{
	TArray<float> Cruises;
	TArray<float> Accels;
	TArray<float> Brakes;
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		if (!Pair.Key.IsValid())
		{
			continue;
		}
		const FRouteSpeed Speed = GetRouteSpeed(Pair.Value);
		Cruises.Add(Speed.Cruise);
		Accels.Add(Speed.Accel);
		Brakes.Add(Speed.Brake);
	}
	FRouteSpeed Fleet;
	if (Cruises.Num() == 0)
	{
		Fleet.Cruise = FleetDefaultCruise;
		Fleet.Accel = FleetDefaultAccel;
		return Fleet;
	}
	auto Median = [](TArray<float>& Values)
	{
		Values.Sort();
		return Values[Values.Num() / 2];
	};
	Fleet.Cruise = Median(Cruises);
	Fleet.Accel = Median(Accels);
	Fleet.Brake = Median(Brakes);
	return Fleet;
}

uint32 AATTrafficSubsystem::GetNetworkFingerprint() const
{
	uint32 Hash = 0;
	int32 Count = 0;
	for (TActorIterator<AFGBuildableRailroadTrack> It(GetWorld()); It; ++It)
	{
		const AFGBuildableRailroadTrack* Track = *It;
		if (!IsValid(Track))
		{
			continue;
		}
		++Count;
		uint32 TrackHash = GetTypeHash(Track);
		for (int32 End = 0; End < 2; ++End)
		{
			const UFGRailroadTrackConnectionComponent* Connection = Track->GetConnection(End);
			if (!Connection)
			{
				continue;
			}
			for (const UFGRailroadTrackConnectionComponent* Facing : Connection->GetConnections())
			{
				TrackHash = HashCombineFast(TrackHash, GetTypeHash(Facing) + End);
			}
		}
		// Summed, so the order the actors are visited in doesn't matter.
		Hash += TrackHash;
	}
	return HashCombineFast(Hash, GetTypeHash(Count));
}

void AATTrafficSubsystem::RebuildConflicts()
{
	const float Clearance = GetClearance();
	const double Begin = FPlatformTime::Seconds();
	mZonesOf.Reset();
	mCrossingCount = 0;
	mJointOf.Reset();
	mFoulOf.Reset();
	mJointFoul.Reset();

	TArray<AFGBuildableRailroadTrack*> Tracks;
	for (TActorIterator<AFGBuildableRailroadTrack> It(GetWorld()); It; ++It)
	{
		if (IsValid(*It))
		{
			Tracks.Add(*It);
		}
	}

	// Switch joints: the connections where three or more tracks meet.
	int32 JointCount = 0;
	for (AFGBuildableRailroadTrack* Track : Tracks)
	{
		for (int32 End = 0; End < 2; ++End)
		{
			const UFGRailroadTrackConnectionComponent* Connection = Track->GetConnection(End);
			if (!Connection)
			{
				continue;
			}
			TSet<const UFGRailroadTrackConnectionComponent*> Connections;
			Connections.Add(Connection);
			for (const UFGRailroadTrackConnectionComponent* Facing : Connection->GetConnections())
			{
				if (!Facing)
				{
					continue;
				}
				Connections.Add(Facing);
				for (const UFGRailroadTrackConnectionComponent* Beside : Facing->GetConnections())
				{
					if (Beside)
					{
						Connections.Add(Beside);
					}
				}
			}
			TSet<const AFGBuildableRailroadTrack*> JointTracks;
			for (const UFGRailroadTrackConnectionComponent* Member : Connections)
			{
				JointTracks.Add(Member->GetTrack());
			}
			if (JointTracks.Num() <= 2)
			{
				continue;
			}
			int32 Id = INDEX_NONE;
			for (const UFGRailroadTrackConnectionComponent* Member : Connections)
			{
				if (const int32* Existing = mJointOf.Find(Member))
				{
					Id = *Existing;
					break;
				}
			}
			if (Id == INDEX_NONE)
			{
				Id = JointCount++;
			}
			for (const UFGRailroadTrackConnectionComponent* Member : Connections)
			{
				mJointOf.Add(Member, Id);
			}
		}
	}

	// Fouling zones: two branches leaving a switch the same way foul it until their centre lines are far enough apart.
	auto PointAt = [](const UFGRailroadTrackConnectionComponent* Connection, float Distance, FVector& OutLocation)
	{
		const AFGBuildableRailroadTrack* Track = Connection->GetTrack();
		const float Length = Track->GetLength();
		const float Along = FMath::Clamp(Connection->GetTrackPosition().Offset < Length * 0.5f ? Distance : Length - Distance, 0.f, Length);
		FVector Direction;
		Track->GetWorldLocationAndDirectionAtDistance(Along, OutLocation, Direction);
	};
	TMap<int32, TArray<const UFGRailroadTrackConnectionComponent*>> JointMembers;
	for (const TPair<const UFGRailroadTrackConnectionComponent*, int32>& Pair : mJointOf)
	{
		if (Pair.Key->GetTrack())
		{
			JointMembers.FindOrAdd(Pair.Value).Add(Pair.Key);
		}
	}
	float LongestFoul = 0.f;
	for (const TPair<int32, TArray<const UFGRailroadTrackConnectionComponent*>>& Pair : JointMembers)
	{
		const TArray<const UFGRailroadTrackConnectionComponent*>& Members = Pair.Value;
		for (int32 A = 0; A < Members.Num(); ++A)
		{
			for (int32 B = A + 1; B < Members.Num(); ++B)
			{
				const AFGBuildableRailroadTrack* TrackA = Members[A]->GetTrack();
				const AFGBuildableRailroadTrack* TrackB = Members[B]->GetTrack();
				if (TrackA == TrackB)
				{
					continue;
				}
				// Only branches leaving the switch point the same way; the track on the other side runs away from both.
				FVector Origin, NearA, NearB;
				PointAt(Members[A], 0.f, Origin);
				PointAt(Members[A], 500.f, NearA);
				PointAt(Members[B], 500.f, NearB);
				if (FVector::DotProduct((NearA - Origin).GetSafeNormal(), (NearB - Origin).GetSafeNormal()) < 0.5f)
				{
					continue;
				}
				const float Reach = FMath::Min3(TrackA->GetLength(), TrackB->GetLength(), JointFoulMax);
				float Foul = Reach;
				for (float Distance = JointFoulStep; Distance <= Reach; Distance += JointFoulStep)
				{
					FVector OnA, OnB;
					PointAt(Members[A], Distance, OnA);
					PointAt(Members[B], Distance, OnB);
					if (FVector::Dist(OnA, OnB) >= Clearance)
					{
						Foul = FMath::Max(Distance, Clearance);
						break;
					}
				}
				for (const UFGRailroadTrackConnectionComponent* Member : {Members[A], Members[B]})
				{
					float& Stored = mFoulOf.FindOrAdd(Member, Clearance);
					Stored = FMath::Max(Stored, Foul);
				}
				float& JointFoul = mJointFoul.FindOrAdd(Pair.Key, Clearance);
				JointFoul = FMath::Max(JointFoul, Foul);
				LongestFoul = FMath::Max(LongestFoul, Foul);
			}
		}
	}

	// Crossings: the game's overlapping tracks, both ways, except branches of the same switch, which the joint covers.
	auto SharesJoint = [this](const AFGBuildableRailroadTrack* A, const AFGBuildableRailroadTrack* B)
	{
		for (int32 EndA = 0; EndA < 2; ++EndA)
		{
			const int32 Joint = GetJoint(A->GetConnection(EndA));
			if (Joint == INDEX_NONE)
			{
				continue;
			}
			for (int32 EndB = 0; EndB < 2; ++EndB)
			{
				if (GetJoint(B->GetConnection(EndB)) == Joint)
				{
					return true;
				}
			}
		}
		return false;
	};
	// The game counts tracks whose outlines overlap; they cross only where their centre lines come within the clearance.
	// Each crossing is a zone on either track: the stretch of it whose centre line comes that close to the other's.
	auto Sample = [](const AFGBuildableRailroadTrack* Track, TArray<TPair<float, FVector>>& Out)
	{
		const float Length = Track->GetLength();
		for (float Along = 0.f;; Along = FMath::Min(Along + JointFoulStep, Length))
		{
			FVector Location, Direction;
			Track->GetWorldLocationAndDirectionAtDistance(Along, Location, Direction);
			Out.Add({Along, Location});
			if (Along >= Length)
			{
				break;
			}
		}
	};
	auto Stretch = [Clearance](const TArray<TPair<float, FVector>>& Of, const TArray<TPair<float, FVector>>& Other, float& OutFrom, float& OutTo)
	{
		OutFrom = MAX_flt;
		OutTo = -MAX_flt;
		float Closest = MAX_flt;
		for (const TPair<float, FVector>& Point : Of)
		{
			float Nearest = MAX_flt;
			for (const TPair<float, FVector>& OtherPoint : Other)
			{
				Nearest = FMath::Min(Nearest, FVector::DistSquared(Point.Value, OtherPoint.Value));
			}
			Nearest = FMath::Sqrt(Nearest);
			Closest = FMath::Min(Closest, Nearest);
			if (Nearest < Clearance)
			{
				OutFrom = FMath::Min(OutFrom, Point.Key);
				OutTo = FMath::Max(OutTo, Point.Key);
			}
		}
		return Closest;
	};
	TSet<TPair<const AFGBuildableRailroadTrack*, const AFGBuildableRailroadTrack*>> Checked;
	int32 Clear = 0;
	for (AFGBuildableRailroadTrack* Track : Tracks)
	{
		for (AFGBuildableRailroadTrack* Overlapping : Track->GetOverlappingTracks())
		{
			if (!Overlapping || Overlapping == Track || SharesJoint(Track, Overlapping)
				|| Checked.Contains(TPair<const AFGBuildableRailroadTrack*, const AFGBuildableRailroadTrack*>(Overlapping, Track)))
			{
				continue;
			}
			Checked.Add(TPair<const AFGBuildableRailroadTrack*, const AFGBuildableRailroadTrack*>(Track, Overlapping));
			TArray<TPair<float, FVector>> PointsA, PointsB;
			Sample(Track, PointsA);
			Sample(Overlapping, PointsB);
			float FromA = 0.f, ToA = 0.f, FromB = 0.f, ToB = 0.f;
			const float Distance = Stretch(PointsA, PointsB, FromA, ToA);
			if (Distance >= Clearance)
			{
				++Clear;
				const FString Pair = TrackName(Track) + TEXT("|") + TrackName(Overlapping);
				if (!mLoggedClearPairs.Contains(Pair))
				{
					mLoggedClearPairs.Add(Pair);
					AT_LOG(Verbose, TEXT("traffic: %s and %s overlap for the game but their centre lines stay %.1f m apart: not a crossing"),
						*TrackName(Track), *TrackName(Overlapping), Distance / 100.f);
				}
				continue;
			}
			Stretch(PointsB, PointsA, FromB, ToB);
			const int32 Crossing = mCrossingCount++;
			// A sample step either side, as the stretch is only known to that.
			mZonesOf.FindOrAdd(Track).Add({Crossing, FMath::Max(FromA - JointFoulStep, 0.f), FMath::Min(ToA + JointFoulStep, Track->GetLength())});
			mZonesOf.FindOrAdd(Overlapping).Add({Crossing, FMath::Max(FromB - JointFoulStep, 0.f), FMath::Min(ToB + JointFoulStep, Overlapping->GetLength())});
		}
	}
	BuildSearchGraph(Tracks, JointCount);
	mNetworkFingerprint = GetNetworkFingerprint();
	mConflictsBuiltAt = FPlatformTime::Seconds();
	mNetworkCheckedAt = mConflictsBuiltAt;
	mConflictsStale = false;
	AT_LOG(Log, TEXT("traffic: conflict model rebuilt: %d tracks, %d switch joints (longest fouling zone %.0f m), %d crossings, %d overlapping pairs that don't cross, %.1f ms"),
		Tracks.Num(), JointCount, LongestFoul / 100.f, mCrossingCount, Clear, (mConflictsBuiltAt - Begin) * 1000.0);
}

void AATTrafficSubsystem::BuildSearchGraph(const TArray<AFGBuildableRailroadTrack*>& Tracks, int32 JointCount)
{
	const TSharedRef<FATSippGraph, ESPMode::ThreadSafe> Graph = MakeShared<FATSippGraph, ESPMode::ThreadSafe>();
	for (AFGBuildableRailroadTrack* Track : Tracks)
	{
		if (!Track || !Track->GetConnection(0) || !Track->GetConnection(1))
		{
			continue;
		}
		const int32 TrackIndex = Graph->Length.Add(Track->GetLength());
		Graph->Tracks.Add(Track);
		Graph->TrackIndex.Add(Track, TrackIndex);
		for (int32 End = 0; End < 2; ++End)
		{
			UFGRailroadTrackConnectionComponent* Connection = Track->GetConnection(End);
			Graph->ConnectionIndex.Add(Connection, Graph->Connections.Add(Connection));
			Graph->TrackOf.Add(TrackIndex);
		}
	}
	const int32 Count = Graph->Connections.Num();
	Graph->OppositeOf.Init(INDEX_NONE, Count);
	Graph->JointOf.Init(INDEX_NONE, Count);
	Graph->FoulOf.Init(0.f, Count);
	Graph->ZOf.Init(0.f, Count);
	Graph->StopMarginOf.Init(0.f, Count);
	Graph->JointFoul.Init(GetClearance(), JointCount);
	Graph->AtEnd.Init(false, Count);
	Graph->OneWay.Init(false, Count);
	Graph->Attached.SetNum(Count);
	for (int32 Index = 0; Index < Count; ++Index)
	{
		const UFGRailroadTrackConnectionComponent* Connection = Graph->Connections[Index].Get();
		const int32* Opposite = Graph->ConnectionIndex.Find(Connection->GetOpposite());
		Graph->OppositeOf[Index] = Opposite ? *Opposite : INDEX_NONE;
		const int32 Joint = GetJoint(Connection);
		Graph->JointOf[Index] = Joint;
		Graph->FoulOf[Index] = GetFoulDistance(Connection);
		Graph->ZOf[Index] = Connection->GetComponentLocation().Z;
		Graph->AtEnd[Index] = Connection->GetTrackPosition().Offset > Graph->Length[Graph->TrackOf[Index]] * 0.5f;
		Graph->StopMarginOf[Index] = GetStopMargin(Connection);
		if (Graph->JointFoul.IsValidIndex(Joint))
		{
			Graph->JointFoul[Joint] = GetJointFoulDistance(Joint);
			Graph->MaxJointFoul = FMath::Max(Graph->MaxJointFoul, Graph->JointFoul[Joint]);
		}
		// The game's one-way rule: no passing a signal from behind.
		Graph->OneWay[Index] = Connection->GetTrailingSignal() && !Connection->GetFacingSignal();
		for (const UFGRailroadTrackConnectionComponent* Other : Connection->GetConnections())
		{
			if (const int32* OtherIndex = Graph->ConnectionIndex.Find(Other))
			{
				Graph->Attached[Index].Add(*OtherIndex);
			}
		}
	}
	TArray<bool> Platform;
	for (const AFGBuildableRailroadTrack* Track : Graph->Tracks)
	{
		Platform.Add(Track && Track->GetIsOwnedByPlatform());
	}
	Graph->NumCrossings = mCrossingCount;
	Graph->StopDistance = GetStopDistance();
	Graph->ZonesOf.SetNum(Graph->Length.Num());
	for (const TPair<const AFGBuildableRailroadTrack*, int32>& Pair : Graph->TrackIndex)
	{
		for (const FATZone& Zone : GetZones(Pair.Key))
		{
			Graph->ZonesOf[Pair.Value].Add({Graph->CrossingResource(Zone.Crossing), Zone.From, Zone.To});
		}
	}
	// Nothing is decided where the only way on is a plain track: no switch, no one-way signal, no platform, no crossing.
	Graph->Through.Init(INDEX_NONE, Count);
	for (int32 Index = 0; Index < Count; ++Index)
	{
		if (Graph->Attached[Index].Num() != 1 || Graph->JointOf[Index] != INDEX_NONE || Graph->OneWay[Index] || Platform[Graph->TrackOf[Index]])
		{
			continue;
		}
		const int32 Entry = Graph->Attached[Index][0];
		const int32 NextTrack = Graph->TrackOf[Entry];
		if (Graph->OppositeOf[Entry] != INDEX_NONE && Graph->JointOf[Entry] == INDEX_NONE && !Platform[NextTrack] && Graph->ZonesOf[NextTrack].Num() == 0)
		{
			Graph->Through[Index] = Graph->OppositeOf[Entry];
		}
	}
	mSearchGraph = Graph;
}

float AATTrafficSubsystem::GetFoulDistance(const UFGRailroadTrackConnectionComponent* Connection) const
{
	const float* Foul = Connection ? mFoulOf.Find(Connection) : nullptr;
	return Foul ? *Foul : GetClearance();
}

float AATTrafficSubsystem::GetJointFoulDistance(int32 Joint) const
{
	const float* Foul = mJointFoul.Find(Joint);
	return Foul ? *Foul : GetClearance();
}

int32 AATTrafficSubsystem::GetJoint(const UFGRailroadTrackConnectionComponent* Connection) const
{
	const int32* Joint = Connection ? mJointOf.Find(Connection) : nullptr;
	return Joint ? *Joint : INDEX_NONE;
}

float AATTrafficSubsystem::GetStopMargin(const UFGRailroadTrackConnectionComponent* Exit) const
{
	return GetJoint(Exit) != INDEX_NONE ? GetFoulDistance(Exit) + GetStopDistance() : GetStopDistance();
}

float AATTrafficSubsystem::GetDriveStopMargin(const UFGRailroadTrackConnectionComponent* Goal) const
{
	return GetJoint(Goal) != INDEX_NONE ? GetFoulDistance(Goal) + DriveGoalStopDistance : DriveGoalStopDistance;
}

bool AATTrafficSubsystem::HoldsTrack(const FATTrafficTrain& State, const AFGBuildableRailroadTrack* Track) const
{
	return State.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Track))
		|| State.Claims.ContainsByPredicate([Track](const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim) { return Claim.Get() == Track; });
}

bool AATTrafficSubsystem::HoldsJoint(const FATTrafficTrain& State, int32 Joint)
{
	return State.OccupiedJoints.Contains(Joint) || State.ClaimedJoints.Contains(Joint);
}

bool AATTrafficSubsystem::HoldsCrossing(const FATTrafficTrain& State, int32 Crossing)
{
	return State.OccupiedCrossings.Contains(Crossing) || State.ClaimedCrossings.Contains(Crossing);
}

const TArray<FATZone>& AATTrafficSubsystem::GetZones(const AFGBuildableRailroadTrack* Track) const
{
	static const TArray<FATZone> None;
	const TArray<FATZone>* Zones = mZonesOf.Find(Track);
	return Zones ? *Zones : None;
}

void AATTrafficSubsystem::GetZoneAlong(const FATZone& Zone, const AFGBuildableRailroadTrack* Track, const UFGRailroadTrackConnectionComponent* Exit, float& OutFrom, float& OutTo)
{
	const float Length = Track->GetLength();
	const bool bAtEnd = Exit && Exit->GetTrackPosition().Offset > Length * 0.5f;
	OutFrom = bAtEnd ? Zone.From : Length - Zone.To;
	OutTo = bAtEnd ? Zone.To : Length - Zone.From;
}

void AATTrafficSubsystem::RefreshBrakePlan(FATTrafficTrain& State) const
{
	const AFGTrain* Train = State.Train.Get();
	const float Mass = FMath::Max(State.Mass, 1.f);
	const float AirBrakes = Train ? Train->mConsistData.MaxAirBrakingEffort / Mass * RatedBrakeShare() : 100.f;
	int32 Highest = INDEX_NONE;
	float Above = -1.f;
	for (int32 Band = ATBrakeBands - 1; Band >= 0; --Band)
	{
		if (State.BrakeForce[Band] > 0.f)
		{
			Above = State.BrakeForce[Band] / Mass * MeasuredBrakeShare();
			Highest = Highest == INDEX_NONE ? Band : Highest;
		}
		State.PlanDecel[Band] = Above;
	}
	for (int32 Band = 0; Band < ATBrakeBands; ++Band)
	{
		float& Plan = State.PlanDecel[Band];
		if (Highest == INDEX_NONE)
		{
			Plan = AirBrakes;
		}
		else if (Band > Highest)
		{
			Plan = FMath::Min(State.PlanDecel[Highest], AirBrakes);
		}
		Plan = FMath::Clamp(Plan, MinPlanDeceleration, 800.f);
	}
}

void AATTrafficSubsystem::RefreshTractionPlan(FATTrafficTrain& State) const
{
	const AFGTrain* Train = State.Train.Get();
	const float Mass = FMath::Max(State.Mass, 1.f);
	float Curve[ATBrakeBands] = {};
	for (AFGRailroadSubsystem::TTrainIterator It(Train ? Train->GetFirstVehicle() : nullptr); It; ++It)
	{
		const AFGLocomotive* Locomotive = Cast<AFGLocomotive>(*It);
		const UFGLocomotiveMovementComponent* Movement = Locomotive ? Locomotive->GetLocomotiveMovementComponent() : nullptr;
		for (int32 Band = 0; Movement && Band < ATBrakeBands; ++Band)
		{
			Curve[Band] += Movement->CalcTractiveEffort((Band + 0.5f) * ATBrakeBandWidth);
		}
	}
	float Share = 0.f;
	int32 Measured = 0;
	for (int32 Band = 0; Band < ATBrakeBands; ++Band)
	{
		if (State.TractionForce[Band] > 0.f && Curve[Band] > 0.f)
		{
			Share += State.TractionForce[Band] / Curve[Band];
			++Measured;
		}
	}
	Share = Measured > 0 ? Share / Measured : UnseenTractionShare;
	// Curve as applied, the hill help included.
	State.FullTraction = Curve[0] / FMath::Max(State.HillBoost, 1.f);
	const float Fallback = GetAcceleration(State, UnseenTractionShare);
	for (int32 Band = 0; Band < ATBrakeBands; ++Band)
	{
		const float Force = State.TractionForce[Band] > 0.f ? State.TractionForce[Band] : Curve[Band] * Share;
		State.PlanAccel[Band] = FMath::Clamp(Force > 0.f ? Force / Mass : Fallback, MinPlanAcceleration, 1200.f);
	}
}

void AATTrafficSubsystem::UpdateHillHelp(FATTrafficTrain& State, double Now) const
{
	const AFGTrain* Train = State.Train.Get();
	const float Pull = GravityAcceleration * State.Grade * State.Mass;
	const bool bOn = mSettings.bHillHelp && Train && Train->IsSelfDrivingEnabled() && State.bManaged && State.FullTraction > 0.f;
	// Braking with the throttle shut: more traction can't move it. Held up by its plan, braking or not on a climb, it
	// doesn't count as wanting to go.
	const AFGLocomotive* Master = Train ? Train->GetMultipleUnitMaster() : nullptr;
	const UFGLocomotiveMovementComponent* Movement = Master ? Master->GetLocomotiveMovementComponent() : nullptr;
	const bool bBraking = Movement && Movement->GetThrottle() <= 0.f && Movement->GetAirBrake() + Movement->GetDynamicBrake() > 0.f;
	const bool bWants = bOn && Train->mAtcData.TargetSpeed > State.Speed + HillWantMargin && !State.bFullBrake && State.Room >= HillStallRoom
		&& !(!State.BlockedReason.IsEmpty() && (bBraking || Pull <= State.FullTraction * HillStallShare));
	if (!bWants || State.Speed >= HillStandSpeed || State.StandSince < 0.0)
	{
		State.StandSince = Now;
		State.bStallReported = false;
	}
	// Help ends over the climb, or when switched off; not when a player takes over on the climb.
	const bool bCanHelp = mSettings.bHillHelp && Train && State.FullTraction > 0.f;
	if (State.HillBoost > 1.f && (!bCanHelp || (Pull < State.FullTraction * HillHelpEndShare && (State.Speed >= HillHelpSpeed || !bWants))))
	{
		AT_LOG(Log, TEXT("traffic: %s is over the climb at %.0f km/h (slope %.1f %%); its own traction again after %.0f s of hill help"), *TrainName(Train),
			State.Speed * 0.036f, State.Grade * 100.f, Now - State.HillSince);
		State.HillBoost = 1.f;
		return;
	}
	if (!bOn)
	{
		return;
	}
	// Help starts once it is slow and wants to go on, or stands though told to go on any slope; it is raised, never
	// lowered, while it lasts.
	const bool bStalled = Now - State.StandSince >= ATTuning::HillStallSeconds;
	const float Needed = FMath::Min(FMath::Max(Pull * HillHelpHeadroom / State.FullTraction, bStalled && !bBraking ? State.HillBoost * HillStallStep : 0.f), ATTuning::HillHelpMax);
	if (State.HillBoost == 1.f && !bStalled && !(bWants && State.Speed < HillHelpSpeed && Pull > State.FullTraction * HillStallShare))
	{
		return;
	}
	if (bStalled)
	{
		State.StandSince = Now;
	}
	if (Needed > State.HillBoost + 0.05f)
	{
		AT_LOG(Log, TEXT("traffic: %s %s on a %.1f %% climb at %.0f km/h (slope pulls %.0f kN, its traction %.0f kN): hill help x%.2f traction%s%s"), *TrainName(Train),
			bStalled ? TEXT("stands though told to go") : State.HillBoost == 1.f ? TEXT("stalls") : TEXT("still stalls"), State.Grade * 100.f, State.Speed * 0.036f, Pull / 100000.f,
			State.FullTraction / 100000.f, Needed, bStalled ? TEXT("; ") : TEXT(""), bStalled ? *DescribeDrive(*Train) : TEXT(""));
		if (State.HillBoost == 1.f)
		{
			State.HillSince = Now;
		}
		State.HillBoost = FMath::Max(Needed, 1.f);
	}
	else if (bStalled && !State.bStallReported)
	{
		State.bStallReported = true;
		const FString Fault = FString::Printf(TEXT("%s %s stands at x%.2f traction though told to go (slope %.1f %%, last driven %.1f s ago): %s\n"), *FDateTime::Now().ToString(TEXT("%Y-%m-%d %H:%M:%S")),
			*TrainName(Train), State.HillBoost, State.Grade * 100.f, Now - State.DrivenAt, *DescribeDrive(*Train));
		AT_LOG(Warning, TEXT("traffic: STALLED: %s"), *Fault.TrimEnd());
		WriteFault(Fault);
	}
}

float AATTrafficSubsystem::GetPlanningDeceleration(const FATTrafficTrain& State, float Speed)
{
	return FMath::Max(State.PlanDecel[GetBrakeBand(Speed >= 0.f ? Speed : State.Speed)] + GravityAcceleration * State.GradeAhead, MinPlanDeceleration);
}

float AATTrafficSubsystem::GetStoppingDistance(const FATTrafficTrain& State, float Speed)
{
	float Distance = Speed * BrakeLagSeconds;
	for (int32 Band = 0; Band < ATBrakeBands; ++Band)
	{
		const float Low = Band * ATBrakeBandWidth;
		if (Speed <= Low)
		{
			break;
		}
		const float High = Band == ATBrakeBands - 1 ? Speed : FMath::Min(Low + ATBrakeBandWidth, Speed);
		Distance += (FMath::Square(High) - FMath::Square(Low)) / (2.f * FMath::Max(State.PlanDecel[Band] + GravityAcceleration * State.GradeAhead, MinPlanDeceleration));
	}
	return Distance;
}

float AATTrafficSubsystem::GetAllowedSpeed(const FATTrafficTrain& State, float Distance, float Share)
{
	if (Distance <= 0.f)
	{
		return 0.f;
	}
	// Braking distance from the bottom of each band down to standstill, without the build-up.
	float Below = 0.f;
	for (int32 Band = 0; Band < ATBrakeBands; ++Band)
	{
		const float Low = Band * ATBrakeBandWidth;
		const float High = Low + ATBrakeBandWidth;
		const float Deceleration = FMath::Max(State.PlanDecel[Band] + GravityAcceleration * State.GradeAhead, MinPlanDeceleration) * Share;
		// The speed in this band whose stop takes Distance: Below + (v^2 - Low^2) / (2 a) + v * Lag = Distance.
		const float Constant = Below - FMath::Square(Low) / (2.f * Deceleration) - Distance;
		const float Speed = Deceleration * (FMath::Sqrt(FMath::Square(BrakeLagSeconds) - 2.f * Constant / Deceleration) - BrakeLagSeconds);
		if (Speed <= High || Band == ATBrakeBands - 1)
		{
			return FMath::Max(Speed, 0.f);
		}
		Below += (FMath::Square(High) - FMath::Square(Low)) / (2.f * Deceleration);
	}
	return 0.f;
}

float AATTrafficSubsystem::GetAcceleration(const FATTrafficTrain& State, float Share)
{
	const AFGTrain* Train = State.Train.Get();
	const float Tractive = Train ? Train->mConsistData.MaxTractiveEffort : 0.f;
	return FMath::Clamp(Tractive / FMath::Max(State.Mass, 1.f) * Share, 20.f, 1200.f);
}

float AATTrafficSubsystem::GetAuthorityDistance(const AFGTrain* Train, const TCHAR** OutWhy) const
{
	const FATTrafficTrain* State = mTrains.Find(Train);
	// To a station the game stops it at the dock; a driven-to goal is a plain track end, stopped at like any other.
	if (!State || !State->bManaged || (State->bAuthorityToGoal && !State->DriveGoal.IsValid()))
	{
		return -1.f;
	}
	const AFGBuildableRailroadTrack* Authority = State->AuthorityTrack.Get();
	const FTrainAtcData& Atc = Train->mAtcData;
	if (!Authority)
	{
		if (OutWhy)
		{
			*OutWhy = TEXT("it holds no track ahead");
		}
		return 0.f;
	}
	if (!Atc.Path.IsValid() || !Atc.Path->PathPoints.IsValidIndex(Atc.CurrentPathSegment))
	{
		// The game is finding a new path (its timetable changed): the track it holds ahead hasn't changed, so the
		// distance from the last tick with a path, less what it drove since, holds for a moment. Stopping it at 0 m
		// force-braked trains from full speed whenever another mod rewrote their timetable.
		if (State->LastAuthorityDistance >= 0.f && State->NoPathSeconds <= NoPathGraceSeconds)
		{
			return State->LastAuthorityDistance;
		}
		if (OutWhy)
		{
			*OutWhy = TEXT("the game has no path for it");
		}
		return 0.f;
	}
	// On the path the route was read from, the authority is at a known segment; a route can pass its track twice.
	const bool bSamePath = Atc.Path.Get() == State->AuthorityPath;
	const int32 AuthoritySegment = bSamePath ? State->AuthoritySegment : INDEX_NONE;
	float Distance = Atc.CurrentConnectionDistance;
	// Where the run of tracks this train holds along the path ends, from the track it is on.
	float HeldEnd = 0.f;
	bool bHeldRun = true;
	for (int32 Index = Atc.CurrentPathSegment; Index < Atc.Path->PathPoints.Num(); ++Index)
	{
		const UFGRailroadTrackConnectionComponent* Exit = Atc.Path->PathPoints[Index].TrackConnection.Get();
		const AFGBuildableRailroadTrack* Track = Exit ? Exit->GetTrack() : nullptr;
		if (!Track)
		{
			break;
		}
		if (Index > Atc.CurrentPathSegment)
		{
			Distance += Track->GetLength();
		}
		if (Track == Authority && (AuthoritySegment == INDEX_NONE || Index >= AuthoritySegment))
		{
			return FMath::Max(0.f, Distance - State->FrontAhead);
		}
		bHeldRun = bHeldRun && HoldsTrack(*State, Track);
		if (bHeldRun)
		{
			HeldEnd = Distance;
		}
	}
	// The game replaced the path (a new timetable stop, a reroute) and the authority isn't on it: until the next update
	// plans the new route, the train may still drive on the tracks it holds along the new path. Stopping it at 0 m
	// full-braked trains at speed whenever another mod rewrote their timetable mid-drive.
	if (OutWhy && (bSamePath || HeldEnd <= State->FrontAhead))
	{
		*OutWhy = bSamePath ? TEXT("its last held track isn't ahead on its path") : TEXT("its path left the track it holds");
	}
	return bSamePath ? 0.f : FMath::Max(0.f, HeldEnd - State->FrontAhead);
}

void AATTrafficSubsystem::ApplyAuthority(AFGTrain* Train, float DeltaSeconds)
{
	FATTrafficTrain* State = mEnabled ? mTrains.Find(Train) : nullptr;
	if (!State || !State->bManaged)
	{
		return;
	}
	AATControlSubsystem::IgnoreSignalStops(Train);
	State->DrivenAt = GetWorld()->GetTimeSeconds();
	// Without a path (the game finding a new one), the last authority distance runs down with the distance driven.
	const FTrainAtcData& PathData = Train->mAtcData;
	const bool bHasPath = PathData.Path.IsValid() && PathData.Path->PathPoints.IsValidIndex(PathData.CurrentPathSegment);
	if (bHasPath)
	{
		State->NoPathSeconds = 0.f;
	}
	else
	{
		State->NoPathSeconds += DeltaSeconds;
		if (State->LastAuthorityDistance >= 0.f)
		{
			State->LastAuthorityDistance = FMath::Max(0.f, State->LastAuthorityDistance - FMath::Abs(Train->mSimulationData.Velocity) * DeltaSeconds);
		}
	}
	const TCHAR* NoRoomWhy = nullptr;
	const float Distance = GetAuthorityDistance(Train, &NoRoomWhy);
	if (bHasPath)
	{
		State->LastAuthorityDistance = Distance;
	}
	if (NoRoomWhy && FMath::Abs(Train->mSimulationData.Velocity) > NoRoomLogSpeed && GetWorld()->GetTimeSeconds() - State->NoRoomLoggedAt > 5.0)
	{
		State->NoRoomLoggedAt = GetWorld()->GetTimeSeconds();
		AT_LOG(Verbose, TEXT("traffic: %s has no room ahead at %.0f km/h: %s (%.1f s without a path)"), *TrainName(Train),
			FMath::Abs(Train->mSimulationData.Velocity) * 0.036f, NoRoomWhy, State->NoPathSeconds);
	}
	// Behind a leader on shared track: keep able to stop where the leader could stop.
	float HardFollowLimit = -1.f;
	FATFollowInfo FollowInfo;
	// Passing through: it keeps its distance behind a moving train ahead, so trains stay spread out and it doesn't run
	// through one going its way; a standing one it passes through.
	float FollowLimit = GetFollowLimit(Train, *State, HardFollowLimit, &FollowInfo);
	if (State->GhostUntil >= 0.0 && FollowLimit >= 0.f)
	{
		const FATTrafficTrain* Leader = FollowInfo.Leader.IsValid() ? mTrains.Find(FollowInfo.Leader) : nullptr;
		if (!Leader || Leader->Speed < 100.f)
		{
			FollowLimit = -1.f;
			HardFollowLimit = -1.f;
		}
	}
	if (Distance < 0.f && FollowLimit < 0.f)
	{
		State->Room = MAX_flt;
		State->bFullBrake = false;
		State->bForcedBrake = false;
		State->bCatchArmed = false;
		return;
	}

	FTrainAtcData& Atc = Train->mAtcData;
	const float Speed = FMath::Abs(Train->mSimulationData.Velocity);
	const float Usable = Distance - State->StopMargin;
	// The follow limit with the leaders' strongest braking caps the speed; with their planning braking it decides
	// full brake.
	// The target follows a service-brake curve that far ahead, so the game's driver, braking gently and a little
	// behind its target, stays under the full-brake curve that decides full brake.
	const float StopDistance = GetStopDistance();
	auto GetAllowed = [State, Distance, Usable, StopDistance](float Follow, float Lead, float Share)
	{
		float Result = MAX_flt;
		if (Distance >= 0.f)
		{
			Result = GetAllowedSpeed(*State, Usable - Lead, Share);
		}
		if (Follow >= 0.f)
		{
			Result = FMath::Min(Result, GetAllowedSpeed(*State, Follow - StopDistance - Lead, Share));
		}
		return Result;
	};
	const float Deceleration = GetPlanningDeceleration(*State, Speed);
	const float Allowed = GetAllowed(FollowLimit, Speed * TargetLeadSeconds, GetNormalBrakingShare());
	const float AllowedHard = GetAllowed(HardFollowLimit, 0.f, 1.f);
	// Forced braking: when its own brakes won't stop the train in time, take off the rest of the speed directly, at
	// the deceleration that stops it at the stop point, the way the game's block signals hold a train. Once started
	// it holds, with full brake, until the train's own brakes suffice: what it slowed by itself since the last tick
	// (its brakes and the slope) counts, else its planned braking.
	const float StopWithin = FMath::Min(Distance >= 0.f ? Usable : MAX_flt, HardFollowLimit >= 0.f ? HardFollowLimit - StopDistance : MAX_flt);
	State->Room = StopWithin;
	const float Needed = StopWithin < MAX_flt ? FMath::Square(Speed) / (2.f * FMath::Max(StopWithin, ForcedBrakeMinDistance)) : 0.f;
	const bool bOverCurve = Speed > AllowedHard + OverspeedTolerance;
	const bool bWasFullBrake = State->bFullBrake;
	const bool bWasForced = State->bForcedBrake;
	const float Own = bWasForced && DeltaSeconds > 0.f ? (State->ForcedSpeed - Speed) / DeltaSeconds : Deceleration;
	State->bForcedBrake = DeltaSeconds > 0.f && Speed > 0.f && Needed > Own && (bOverCurve || bWasForced);
	State->bFullBrake = bOverCurve || State->bForcedBrake;
	Atc.TargetSpeed = State->bFullBrake ? 0.f : FMath::Min(Atc.TargetSpeed, Allowed);
	if (State->bForcedBrake)
	{
		const float Velocity = Train->mSimulationData.Velocity;
		const float NewSpeed = FMath::Max(0.f, Speed - (Needed - Own) * DeltaSeconds);
		Train->mSimulationData.Velocity = Velocity < 0.f ? -NewSpeed : NewSpeed;
		State->ForcedSpeed = NewSpeed;
		State->bForcedSinceUpdate = true;
		if (!bWasForced)
		{
			AT_LOG(Verbose, TEXT("traffic: %s forced braking at %.1f m/s2 (%.0f km/h, %.0f m to stop, its brakes %.1f m/s2)"), *TrainName(Train),
				Needed / 100.f, Speed * 0.036f, StopWithin / 100.f, Deceleration / 100.f);
		}
	}
	if (State->bFullBrake && !bWasFullBrake && Speed > AllowedHard + 500.f)
	{
		FString Behind;
		if (HardFollowLimit >= 0.f && (Distance < 0.f || HardFollowLimit - StopDistance < Usable))
		{
			const double* Since = State->FollowLeaderSince.Find(FollowInfo.Leader);
			Behind = FString::Printf(TEXT(", behind %s: %s %.0f m, its braking %.0f m, leader for %.1f s"), *TrainName(FollowInfo.Leader.Get()),
				FollowInfo.bVehicleOnPath ? TEXT("nearest vehicle") : TEXT("first track it holds"), FollowInfo.Gap / 100.f, FollowInfo.LeaderBrake / 100.f,
				Since ? GetWorld()->GetTimeSeconds() - *Since : -1.0);
		}
		AT_LOG(Log, TEXT("traffic: %s over its braking curve (%.0f km/h, allowed %.0f, %.0f m to go%s): full brake"), *TrainName(Train),
			Speed * 0.036f, AllowedHard * 0.036f, (Behind.IsEmpty() ? Distance : HardFollowLimit) / 100.f, *Behind);
	}
	if (Distance < 0.f)
	{
		State->bCatchArmed = false;
		return;
	}

	// Backstop: when the stop point lies before the master's next connection, point the restrictive point at that
	// connection with the stop offset that puts the stop there, so the game's catch holds the train at the stop point
	// whatever its speed. Clear keeps the wait timer and docking out.
	const UFGRailroadTrackConnectionComponent* Next = Atc.CurrentConnection.Get();
	const float ToStop = Distance - State->StopMargin;
	const float StopOffset = Atc.CurrentConnectionDistance - ToStop;
	const bool bArm = Next && ToStop > 0.f && StopOffset >= 0.f
		&& (!Atc.NextRestrictiveSignalConnection.IsValid() || Atc.NextRestrictiveSignalDistance > Atc.CurrentConnectionDistance);
	if (bArm)
	{
		Atc.NextRestrictiveSignalConnection = const_cast<UFGRailroadTrackConnectionComponent*>(Next);
		Atc.NextRestrictiveSignalSpeed = 0.f;
		Atc.NextRestrictiveSignalDistance = Atc.CurrentConnectionDistance;
		// The game's grade weakens its braking when positive (downhill); ours is positive uphill.
		Atc.NextRestrictiveSignalGrade = -State->GradeAhead;
		Atc.NextRestrictiveSignalAspect = ERailroadSignalAspect::RSA_Clear;
		Atc.NextRestrictiveSignalStopOffset = StopOffset;
	}
	if (bArm != State->bCatchArmed)
	{
		AT_LOG(Verbose, TEXT("traffic: %s catch %s (%.0f m to the connection, stop offset %.0f m, %.0f km/h)"), *TrainName(Train),
			bArm ? TEXT("armed") : TEXT("released"), Atc.CurrentConnectionDistance / 100.f, StopOffset / 100.f, Speed * 0.036f);
	}
	State->bCatchArmed = bArm;

	// A deadlocked train standing still shows the game's long-wait warning over it: its driver raises it while the
	// restrictive point says Stop, once its wait passes the threshold (the deadlock has lasted long enough already).
	if (State->bDeadlocked && Speed < DeadlockShowSpeed && Next)
	{
		if (!bArm)
		{
			Atc.NextRestrictiveSignalConnection = const_cast<UFGRailroadTrackConnectionComponent*>(Next);
			Atc.NextRestrictiveSignalSpeed = 0.f;
			Atc.NextRestrictiveSignalDistance = Atc.CurrentConnectionDistance;
			Atc.NextRestrictiveSignalGrade = -State->GradeAhead;
			Atc.NextRestrictiveSignalStopOffset = Atc.CurrentConnectionDistance;
		}
		Atc.NextRestrictiveSignalAspect = ERailroadSignalAspect::RSA_Stop;
		Train->mSelfDrivingData.TimeWaitingAtSignal = FMath::Max(Train->mSelfDrivingData.TimeWaitingAtSignal, Train->mLongWaitAtSignalThreshold);
	}
}

void AATTrafficSubsystem::ApplyLocomotivePower(AFGTrain* Train, float Scale)
{
	bool bChanged = false;
	for (AFGRailroadSubsystem::TTrainIterator It(Train->GetFirstVehicle()); It; ++It)
	{
		AFGRailroadVehicle* Vehicle = *It;
		UFGRailroadVehicleMovementComponent* Movement = Vehicle ? Vehicle->GetRailroadVehicleMovementComponent() : nullptr;
		if (!Movement)
		{
			continue;
		}
		AFGLocomotive* Locomotive = Cast<AFGLocomotive>(Vehicle);
		const bool bLocomotive = Locomotive && Locomotive->GetLocomotiveMovementComponent();
		FATVehicleBase* Base = mVehicleBase.Find(Vehicle);
		// The game has set its own values again: start over from those.
		const float Applied = Base ? Base->MaxTractiveEffort * Base->Scale : 0.f;
		if (Base && !FMath::IsNearlyEqual(Movement->mMaxTractiveEffort, Applied, FMath::Abs(Applied) * 1e-4f + 1.f))
		{
			mVehicleBase.Remove(Vehicle);
			Base = nullptr;
		}
		if (!bLocomotive)
		{
			continue;
		}
		if (!Base)
		{
			if (Scale == 1.f)
			{
				continue;
			}
			Base = &mVehicleBase.Add(Vehicle);
			Base->MaxTractiveEffort = Movement->mMaxTractiveEffort;
			const UFGLocomotiveMovementComponent* LocomotiveMovement = Locomotive->GetLocomotiveMovementComponent();
			Base->Traction = *LocomotiveMovement->mTractiveEffortCurve.GetRichCurveConst();
			Base->TractionAsset = LocomotiveMovement->mTractiveEffortCurve.ExternalCurve;
			Base->PowerConsumption = Locomotive->mPowerConsumption;
		}
		if (Base->Scale == Scale)
		{
			continue;
		}
		SetVehicleScale(*Vehicle, *Base, Scale);
		bChanged = true;
		if (Scale == 1.f)
		{
			mVehicleBase.Remove(Vehicle);
		}
	}
	if (bChanged)
	{
		Train->RecalculateConsistData();
		AT_LOG(Log, TEXT("traffic: %s locomotives at x%.2f traction and power draw (train tractive effort %.0f kN)"), *TrainName(Train), Scale,
			Train->mConsistData.MaxTractiveEffort / 100000.f);
	}
}

void AATTrafficSubsystem::SetVehicleScale(AFGRailroadVehicle& Vehicle, FATVehicleBase& Base, float Scale)
{
	AFGLocomotive* Locomotive = Cast<AFGLocomotive>(&Vehicle);
	if (UFGLocomotiveMovementComponent* LocomotiveMovement = Locomotive ? Locomotive->GetLocomotiveMovementComponent() : nullptr)
	{
		// Traction scaled by Scale at each speed; the power draw follows.
		FRuntimeFloatCurve& Curve = LocomotiveMovement->mTractiveEffortCurve;
		FRichCurve Traction = Base.Traction;
		for (FRichCurveKey& Key : Traction.Keys)
		{
			Key.Value *= Scale;
			Key.ArriveTangent *= Scale;
			Key.LeaveTangent *= Scale;
		}
		Curve.EditorCurveData = Traction;
		// The changed curve is this locomotive's own; the shared asset goes back once the scale is 1 again.
		Curve.ExternalCurve = Scale == 1.f ? Base.TractionAsset.Get() : nullptr;
		LocomotiveMovement->mMaxTractiveEffort = Base.MaxTractiveEffort * Scale;
		Locomotive->mPowerConsumption = FFloatInterval(Base.PowerConsumption.Min * Scale, Base.PowerConsumption.Max * Scale);
	}
	Base.Scale = Scale;
}

void AATTrafficSubsystem::RestoreLocomotivePower()
{
	TSet<AFGTrain*> Trains;
	for (TPair<TWeakObjectPtr<AFGRailroadVehicle>, FATVehicleBase>& Pair : mVehicleBase)
	{
		if (AFGRailroadVehicle* Vehicle = Pair.Key.Get())
		{
			SetVehicleScale(*Vehicle, Pair.Value, 1.f);
			Trains.Add(Vehicle->GetTrain());
		}
	}
	mVehicleBase.Reset();
	for (AFGTrain* Train : Trains)
	{
		if (IsValid(Train))
		{
			Train->RecalculateConsistData();
		}
	}
}

FString AATTrafficSubsystem::DescribeForTelemetry(const AFGTrain* Train) const
{
	const FATTrafficTrain* State = mEnabled ? mTrains.Find(Train) : nullptr;
	if (!State)
	{
		return TEXT("0,-1,0,0,,0,0,0");
	}
	const float Distance = GetAuthorityDistance(Train);
	return FString::Printf(TEXT("%d,%.1f,%d,%.1f,%s,%d,%d,%.2f"), State->bManaged ? 1 : 0, Distance >= 0.f ? Distance / 100.f : -1.f, State->Claims.Num(),
		State->WaitingSeconds, *TrainName(State->BlockedBy.Get()).Replace(TEXT(","), TEXT(" ")), State->bFullBrake ? 1 : 0, State->bCatchArmed ? 1 : 0,
		GetPlanningDeceleration(*State) / 100.f);
}

TArray<FString> AATTrafficSubsystem::DescribeAll() const
{
	TArray<FString> Lines;
	if (!mEnabled)
	{
		Lines.Add(TEXT("Traffic control is off (/at traffic on)."));
		return Lines;
	}
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		const FATTrafficTrain& State = Pair.Value;
		if (!State.bManaged)
		{
			continue;
		}
		const float Distance = GetAuthorityDistance(State.Train.Get());
		Lines.Add(FString::Printf(TEXT("%s: %.0f km/h (cruises %.0f, accelerates %.2f m/s2), %d claims, may drive %s, brakes at %.1f m/s2, waited %.0f s, rerouted %d times%s%s%s%s"),
			*TrainName(State.Train.Get()), State.Speed * 0.036f, State.CruiseSeen * 0.036f, State.PlanAccel[GetBrakeBand(State.Speed)] / 100.f, State.Claims.Num(),
			Distance < 0.f ? TEXT("to its stop") : *FString::Printf(TEXT("%.0f m"), FMath::Max(0.f, Distance - State.StopMargin) / 100.f),
			GetPlanningDeceleration(State) / 100.f, State.WaitingSeconds, State.Reroutes, State.BlockedReason.IsEmpty() ? TEXT("") : TEXT(", "), *State.BlockedReason,
			State.PlanNote.IsEmpty() ? TEXT("") : TEXT("; "), *State.PlanNote));
	}
	if (Lines.Num() == 0)
	{
		Lines.Add(TEXT("No self-driving trains on the move."));
	}
	for (const FString& Line : Lines)
	{
		AT_LOG(Log, TEXT("traffic status: %s"), *Line);
	}
	return Lines;
}
