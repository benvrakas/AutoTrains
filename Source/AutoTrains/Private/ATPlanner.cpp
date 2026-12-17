#include "ATTrafficSubsystem.h"
#include "ATRouter.h"
#include "ATSipp.h"
#include "AutoTrains.h"
#include "Algo/AnyOf.h"
#include "Buildables/FGBuildableRailroadStation.h"
#include "Buildables/FGBuildableRailroadTrack.h"
#include "Buildables/FGBuildableTrainPlatformCargo.h"
#include "FGLocomotive.h"
#include "FGRailroadSubsystem.h"
#include "FGRailroadTimeTable.h"
#include "FGRailroadTrackConnectionComponent.h"
#include "FGTrain.h"
#include "FGTrainPlatformConnection.h"
#include "FGTrainStationIdentifier.h"
#include "HAL/PlatformTime.h"
#include "RailroadNavigation.h"

namespace
{
	// An open-ended time: a stay nobody knows the end of, or everything after a wait for one. [s]
	constexpr double OpenTime = ATSippNever;
	// A docked train past its expected departure is expected to stay as long again as it has overstayed, at least this
	// and at most OverdueDepartMaxSeconds more. [s]
	constexpr double OverdueDepartSeconds = 1.0;
	constexpr double OverdueDepartMaxSeconds = 600.0;
	// A departure that couldn't be predicted is tried again after this long. [s]
	constexpr double PredictRetrySeconds = 10.0;
	// Trains that waited longer than WaitDumpSeconds are described in the log every WaitDumpInterval. [s]
	constexpr double WaitDumpSeconds = 60.0;
	constexpr double WaitDumpInterval = 30.0;
	// A train whose wait is unchanged is described again only after this long; a place lists at most this many bookings.
	// [s]
	constexpr double WaitDumpRepeatSeconds = 300.0;
	constexpr int32 WaitDumpBookings = 12;
	// A train slower than this whose follow limit leaves it less than this is named as held by its leader. [cm/s] [cm]
	constexpr float FollowStuckSpeed = 50.f;
	constexpr float FollowStuckDistance = 3000.f;
	// A train slower than this plans from standing. [cm/s]
	constexpr float StandingSpeed = 50.f;
	// A train standing this long after undocking gets a line saying what held it. [s]
	constexpr float PullOutLogSeconds = 1.f;
	// Most trains in a row followed into one junction group.
	constexpr int32 JunctionFollowMost = 4;
	// The farthest a switch fouls from its point (JointFoulMax), for what a standing body covers. [cm]
	constexpr float QueueCoverReach = 15000.f;
	// A switch or crossing zone is given no earlier than this long before the train must start braking for it, from the
	// speed it can reach within JunctionReachSeconds at its locomotives' full traction. [s]
	constexpr float JunctionGrantSeconds = 2.f;
	constexpr float JunctionReachSeconds = 10.f;
	// Most trains followed along a chain of waits when looking for one that waits on a given train.
	constexpr int32 JunctionWaitChain = 4;
	// A train coming onto a switch or crossing zone another train left at most this long before counts as a handover; one
	// that stood still at most HandoverStoodSeconds before came from a stand. [s]
	constexpr double HandoverWindowSeconds = 60.0;
	constexpr double HandoverStoodSeconds = 20.0;
	// A CHECK FAILED or CROSSING line is logged again at most this often while it lasts, and forgotten this long after it
	// was last logged. [s]
	constexpr double ConflictRelogSeconds = 60.0;
	constexpr double ConflictForgetSeconds = 600.0;
	// Least time between two log lines about a stuck train's route searches that found nothing. [s]
	constexpr double SearchNoneLogSeconds = 30.0;
	// A driven-to goal counts as reached by a standing train whose front is no more than this short of its stop point. [cm]
	constexpr float ArrivedSlackDistance = 500.f;
	// A drive whose path the train doesn't follow gets its path again at most this often. [s]
	constexpr double DriveRetrySeconds = 5.0;
	// A plan's wait this close to its end doesn't hold back the grant. [s]
	constexpr double PlanWaitGraceSeconds = 0.5;
	// Planner counters are logged this often. [s]
	constexpr double PlanSummarySeconds = 60.0;
	// Time the docking itself adds to a freight platform's transfer, until a stay has been measured, and the share a new
	// measurement moves the transfer stay by. [s]
	constexpr float DockingSeconds = 2.f;
	constexpr float TransferStayRate = 0.2f;
	// A climb whose slope pulls back with more than this share of a train's full traction is one it couldn't get going
	// on again.
	constexpr float HillStartShare = 0.9f;
	// Gravity, for the climbs. [cm/s^2]
	constexpr float ClimbGravity = 980.f;
	// Most platforms walked on one side of a station.
	constexpr int32 MaxPlatformChain = 64;
	// An update slower than this is logged, at most once per SlowLogSeconds. [s]
	constexpr double SlowUpdateSeconds = 0.02;
	constexpr double SlowLogSeconds = 10.0;

	bool IsOpen(double Time)
	{
		return Time >= OpenTime * 0.5;
	}

	FString NameOf(const AFGTrain* Train)
	{
		return ATTrainName(Train);
	}

	FString StationName(const AFGBuildableRailroadStation* Station)
	{
		const AFGTrainStationIdentifier* Identifier = Station ? Station->GetStationIdentifier() : nullptr;
		return Identifier ? Identifier->GetStationName().ToString() : TEXT("?");
	}

	FString ResourceName(const AFGBuildableRailroadTrack* Track, int32 Joint, int32 Crossing = INDEX_NONE)
	{
		return Crossing != INDEX_NONE ? FString::Printf(TEXT("crossing %d"), Crossing) : Joint != INDEX_NONE ? FString::Printf(TEXT("switch %d"), Joint)
			: GetNameSafe(Track).Replace(TEXT("Build_RailroadTrack_C_"), TEXT("track "));
	}

	// Name of a resource of the network copy for the log.
	FString CycleResourceName(const FATSippGraph& Graph, int32 Resource)
	{
		return Graph.Length.IsValidIndex(Resource) ? ResourceName(Graph.Tracks[Resource], INDEX_NONE)
			: Graph.IsJoint(Resource) ? ResourceName(nullptr, Resource - Graph.Length.Num()) : ResourceName(nullptr, INDEX_NONE, Resource - Graph.CrossingResource(0));
	}

	// Shortest distance [cm] over the network copy from any of Starts (connections a train leaves its track through) to
	// GoalNode, or with that INDEX_NONE to any connection of track GoalTrack reached by driving, never leaving a track
	// past a signal seen from behind; -1 if there is no way. OutNodes, when given, gets the connections on the way.
	float ShortestWay(const FATSippGraph& Graph, const TArray<int32>& Starts, int32 GoalNode, int32 GoalTrack, TArray<int32>* OutNodes)
	{
		TArray<float> Best;
		Best.Init(MAX_flt, Graph.TrackOf.Num());
		TArray<int32> From;
		From.Init(INDEX_NONE, Graph.TrackOf.Num());
		TArray<TPair<float, int32>> Open;
		const auto Less = [](const TPair<float, int32>& A, const TPair<float, int32>& B) { return A.Key < B.Key; };
		for (const int32 Start : Starts)
		{
			if (Best.IsValidIndex(Start))
			{
				Best[Start] = 0.f;
				Open.HeapPush({0.f, Start}, Less);
			}
		}
		while (Open.Num() > 0)
		{
			TPair<float, int32> Item;
			Open.HeapPop(Item, Less);
			if (Item.Key > Best[Item.Value])
			{
				continue;
			}
			if (GoalNode != INDEX_NONE ? Item.Value == GoalNode : (Graph.TrackOf[Item.Value] == GoalTrack && Item.Key > 0.f))
			{
				for (int32 Node = Item.Value; OutNodes && Node != INDEX_NONE; Node = From[Node])
				{
					OutNodes->Insert(Node, 0);
				}
				return Item.Key;
			}
			if (Graph.OneWay[Item.Value])
			{
				continue;
			}
			for (const int32 Entry : Graph.Attached[Item.Value])
			{
				const int32 Next = Graph.OppositeOf.IsValidIndex(Entry) ? Graph.OppositeOf[Entry] : INDEX_NONE;
				if (Next == INDEX_NONE)
				{
					continue;
				}
				const float Cost = Item.Key + Graph.Length[Graph.TrackOf[Next]];
				if (Cost < Best[Next])
				{
					Best[Next] = Cost;
					From[Next] = Item.Value;
					Open.HeapPush({Cost, Next}, Less);
				}
			}
		}
		return -1.f;
	}

	// A leg check nobody asked for again within this long is dropped. [s]
	constexpr double LegCheckForgetSeconds = 60.0;
	// A train whose plans have failed this long is reported in detail, again every this long. [s]
	constexpr double StuckPlanSeconds = 60.0;

	FString SecondsText(double Seconds)
	{
		return IsOpen(Seconds) ? FString(TEXT("an unknown time")) : FString::Printf(TEXT("%.0f s"), FMath::Max(Seconds, 0.0));
	}
}

void AATTrafficSubsystem::CollectPasses(const FATTrafficTrain& State, TArray<FPass>& Out) const
{
	Out.Reset();
	TSet<const AFGBuildableRailroadTrack*> OnRoute;
	TSet<int32> JointsOnRoute;
	TSet<int32> CrossingsOnRoute;
	for (int32 Index = 0; Index < State.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		const float End = Step.EndDistance - State.FrontAhead;
		const float Begin = End - Step.Track->GetLength();
		if (Index > 0)
		{
			const UFGRailroadTrackConnectionComponent* Entry = State.Route[Index - 1].Exit;
			const int32 Joint = GetJoint(Entry);
			if (Joint != INDEX_NONE)
			{
				FPass Pass;
				Pass.Key.Joint = Joint;
				Pass.Exit = Step.Exit;
				Pass.Via = Entry;
				Pass.RouteIndex = Index;
				Pass.EnterAt = Begin - GetFoulDistance(Entry);
				Pass.ClearAt = Begin + State.Length + GetJointFoulDistance(Joint);
				if (Pass.EnterAt <= 0.f && !State.OccupiedJoints.Contains(Joint))
				{
					// The front is in the zone already, though no vehicle counts as in it yet: entering now, unless it stands
					// short of the switch point, where it can still wait for a train through the switch.
					Pass.EnterAt = State.Speed < StandingSpeed && Begin > 0.f ? Begin : 0.f;
				}
				Out.Add(Pass);
				JointsOnRoute.Add(Joint);
			}
		}
		FPass Pass;
		Pass.Key.Track = Step.Track;
		Pass.Exit = Step.Exit;
		Pass.RouteIndex = Index;
		Pass.EnterAt = Index == 0 ? -1.f : Begin;
		Pass.ClearAt = End + State.Length;
		Out.Add(Pass);
		OnRoute.Add(Step.Track);
		for (const FATZone& Zone : GetZones(Step.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
			FPass Crossing;
			Crossing.Key.Crossing = Zone.Crossing;
			Crossing.Exit = Step.Exit;
			Crossing.RouteIndex = Index;
			// The front in the zone already, though no vehicle counts as on it yet: entering now.
			Crossing.EnterAt = Begin + From > 0.f || State.OccupiedCrossings.Contains(Zone.Crossing) ? Begin + From : 0.f;
			Crossing.ClearAt = Begin + To + State.Length;
			if (Crossing.ClearAt > 0.f)
			{
				Out.Add(Crossing);
				CrossingsOnRoute.Add(Zone.Crossing);
			}
		}
	}
	// The way the tail runs over the tracks and switches behind the route, walking back from the route's first track:
	// the connection it leaves each track through, and for each switch the connections it enters and leaves it by.
	TMap<const AFGBuildableRailroadTrack*, const UFGRailroadTrackConnectionComponent*> TailExit;
	TMap<int32, TPair<const UFGRailroadTrackConnectionComponent*, const UFGRailroadTrackConnectionComponent*>> TailJoint;
	if (State.Route.Num() > 0 && State.Route[0].Exit)
	{
		const UFGRailroadTrackConnectionComponent* Ahead = State.Route[0].Exit;
		const UFGRailroadTrackConnectionComponent* Entry = Ahead->GetOpposite();
		while (Entry && TailExit.Num() < State.Occupied.Num())
		{
			const UFGRailroadTrackConnectionComponent* Behind = nullptr;
			for (const UFGRailroadTrackConnectionComponent* Other : Entry->GetConnections())
			{
				const AFGBuildableRailroadTrack* Track = Other ? Other->GetTrack() : nullptr;
				if (!Behind && Track && State.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Track)) && !OnRoute.Contains(Track) && !TailExit.Contains(Track))
				{
					Behind = Other;
				}
			}
			if (!Behind)
			{
				break;
			}
			TailExit.Add(Behind->GetTrack(), Behind);
			const int32 Joint = GetJoint(Behind);
			if (Joint != INDEX_NONE)
			{
				TailJoint.Add(Joint, TPair<const UFGRailroadTrackConnectionComponent*, const UFGRailroadTrackConnectionComponent*>(Behind, Ahead));
			}
			Ahead = Behind;
			Entry = Behind->GetOpposite();
		}
	}
	// What the tail still holds behind the front.
	for (const AFGBuildableRailroadTrack* Track : State.Occupied)
	{
		if (OnRoute.Contains(Track))
		{
			continue;
		}
		FPass Pass;
		Pass.Key.Track = Track;
		Pass.Exit = TailExit.FindRef(Track);
		Pass.EnterAt = -1.f;
		const float Clear = GetTailClearDistance(State, Track, INDEX_NONE);
		Pass.ClearAt = Clear >= 0.f ? Clear : State.Length;
		Out.Add(Pass);
	}
	for (const int32 Joint : State.OccupiedJoints)
	{
		if (JointsOnRoute.Contains(Joint))
		{
			continue;
		}
		FPass Pass;
		Pass.Key.Joint = Joint;
		if (const TPair<const UFGRailroadTrackConnectionComponent*, const UFGRailroadTrackConnectionComponent*>* Way = TailJoint.Find(Joint))
		{
			Pass.Via = Way->Key;
			Pass.Exit = Way->Value;
		}
		Pass.EnterAt = -1.f;
		const float Clear = GetTailClearDistance(State, nullptr, Joint);
		Pass.ClearAt = Clear >= 0.f ? Clear : State.Length + GetJointFoulDistance(Joint);
		Out.Add(Pass);
	}
	for (const int32 Crossing : State.OccupiedCrossings)
	{
		if (CrossingsOnRoute.Contains(Crossing))
		{
			continue;
		}
		FPass Pass;
		Pass.Key.Crossing = Crossing;
		Pass.EnterAt = -1.f;
		Pass.ClearAt = State.Length;
		Out.Add(Pass);
	}
	Out.StableSort([](const FPass& A, const FPass& B) { return A.EnterAt < B.EnterAt; });
}

void AATTrafficSubsystem::RemoveBookings(const AFGTrain* Booker)
{
	FOwnerBookings Own;
	if (!mOwnerBookings.RemoveAndCopyValue(FObjectKey(Booker), Own))
	{
		return;
	}
	for (const FResourceKey& Key : Own.Keys)
	{
		if (TArray<FBooking>* Bookings = mBookings.Find(Key))
		{
			Bookings->RemoveAll([Booker](const FBooking& Booking) { return Booking.Owner == Booker; });
			if (Bookings->Num() == 0)
			{
				mBookings.Remove(Key);
			}
		}
	}
}

float AATTrafficSubsystem::GetExpectedStay(const AFGTrain* Train, const AFGBuildableRailroadStation* Station, const FTrainDockingRuleSet* Rules, int32 Transfer) const
{
	const TPair<FObjectKey, FObjectKey> Key{FObjectKey(Train), FObjectKey(Station)};
	if (Station && !HasCargoPlatforms(Station))
	{
		if (!mNoCargoLogged.Contains(FObjectKey(Station)))
		{
			mNoCargoLogged.Add(FObjectKey(Station));
			AT_LOG(Log, TEXT("planner: %s has no freight platforms; trains stay there only as long as seen, else not at all"), *StationName(Station));
		}
		const float* Own = mDwell.Find(Key);
		return Own ? *Own : 0.f;
	}
	if (!Station || !Rules || Rules->DockingDefinition == ETrainDockingDefinition::TDD_FullyLoadUnload)
	{
		const float* Own = Station ? mDwell.Find(Key) : nullptr;
		const float Stay = Own ? *Own : mSettings.DefaultStaySeconds;
		// The stop's time: with "and" it stays at least that long, with "or" at most.
		if (!Rules || Rules->DockForDuration <= 0.f)
		{
			return Stay;
		}
		return Rules->IsDurationAndRule ? FMath::Max(Stay, Rules->DockForDuration) : FMath::Min(Stay, Rules->DockForDuration);
	}
	const bool* Last = mLastTransfer.Find(Key);
	const bool bTransfer = Transfer >= 0 ? Transfer > 0 : !Last || *Last;
	const float Once = bTransfer ? GetTransferStay() : Rules->DockForDuration;
	return Rules->IsDurationAndRule ? FMath::Max(Rules->DockForDuration, Once) : Once;
}

float AATTrafficSubsystem::GetTransferStay() const
{
	return mTransferStay > 0.f ? mTransferStay : mPlatformSeconds > 0.f ? mPlatformSeconds + DockingSeconds : mSettings.DefaultStaySeconds;
}

bool AATTrafficSubsystem::HasCargoPlatforms(const AFGBuildableRailroadStation* Station) const
{
	AFGBuildableRailroadStation* Start = const_cast<AFGBuildableRailroadStation*>(Station);
	for (UFGTrainPlatformConnection* Side : {Start->mPlatformConnection0.Get(), Start->mPlatformConnection1.Get()})
	{
		UFGTrainPlatformConnection* Connection = Side;
		for (int32 Steps = 0; Connection && Steps < MaxPlatformChain; ++Steps)
		{
			UFGTrainPlatformConnection* Next = Connection->GetConnectedTo();
			AFGBuildableTrainPlatform* Platform = Next ? Next->GetPlatformOwner() : nullptr;
			if (!Platform || Platform->IsA<AFGBuildableRailroadStation>())
			{
				break;
			}
			if (Platform->IsA<AFGBuildableTrainPlatformCargo>())
			{
				return true;
			}
			Connection = Platform->GetConnectionInOppositeDirection(Next);
		}
	}
	return false;
}

const FTrainDockingRuleSet* AATTrafficSubsystem::GetStopRules(const AFGTrain* Train, int32 Index, const AFGBuildableRailroadStation* Station, FTrainDockingRuleSet& Storage)
{
	AFGRailroadTimeTable* TimeTable = Train ? Train->GetTimeTable() : nullptr;
	TArray<FTimeTableStop> Stops;
	if (TimeTable)
	{
		TimeTable->GetStops(Stops);
	}
	if (!Station || !Stops.IsValidIndex(Index) || !Stops[Index].Station || Stops[Index].Station->GetStation() != Station)
	{
		return nullptr;
	}
	Storage = Stops[Index].DockingRuleSet;
	return &Storage;
}

void AATTrafficSubsystem::TrackNextStop(FATTrafficTrain& State, AFGTrain* Train, double Now)
{
	// Trains have been seen standing a few metres past the dock point of the station they had just left, with that
	// station their next stop again: the game docks only within DOCK_DISTANCE of the stop point and never backs a train
	// up, so they stood for good (IB server 2026-12-03, Docs/Debugging.md "2.1.1"). These lines name who moved the stop.
	const AFGRailroadTimeTable* TimeTable = Train->GetTimeTable();
	const int32 Current = TimeTable && TimeTable->GetNumStops() > 0 ? TimeTable->GetCurrentStop() : -1;
	TArray<FTimeTableStop> Stops;
	if (TimeTable)
	{
		TimeTable->GetStops(Stops);
	}
	AFGBuildableRailroadStation* Next = Stops.IsValidIndex(Current) && Stops[Current].Station ? Stops[Current].Station->GetStation() : nullptr;
	if (Current != State.SeenStop || Next != State.SeenStopStation.Get())
	{
		// Ready to dock, the stop moves on as the train docks (a two-stop timetable's next is the station it left): not this.
		const bool bBack = !Train->IsDocked() && Train->GetDockingState() == ETrainDockingState::TDS_None && Next && Next == State.LeftStation.Get()
			&& State.LeftAt >= 0.0 && Now - State.LeftAt < 300.0;
		if (bBack)
		{
			AT_LOG(Warning, TEXT("traffic: STOP BACK: %s's next stop changed from %s (stop %d) back to %s (stop %d of %d), the station it left %.1f s ago; %.0f km/h, docking state %d, self-driving %s"),
				*NameOf(Train), *StationName(State.SeenStopStation.Get()), State.SeenStop + 1, *StationName(Next), Current + 1, Stops.Num(), Now - State.LeftAt,
				State.Speed * 0.036f, static_cast<int32>(Train->GetDockingState()), Train->IsSelfDrivingEnabled() ? TEXT("on") : TEXT("off"));
		}
		else if (State.SeenStop >= 0)
		{
			AT_LOG(Verbose, TEXT("traffic: %s's next stop: %s (stop %d) -> %s (stop %d of %d)%s"), *NameOf(Train), *StationName(State.SeenStopStation.Get()),
				State.SeenStop + 1, *StationName(Next), Current + 1, Stops.Num(), Train->IsDocked() ? TEXT(", docked") : TEXT(""));
		}
		State.SeenStop = Current;
		State.SeenStopStation = Next;
	}
	// Standing past its dock point: the game's restrictive point is the dock, nearer than the stop point less the
	// docking window, and it isn't ready to dock.
	const FTrainAtcData& Atc = Train->mAtcData;
	const bool bPast = Train->IsSelfDrivingEnabled() && Train->GetDockingState() == ETrainDockingState::TDS_None && State.Speed < 100.f
		&& Atc.NextRestrictiveSignalAspect == ERailroadSignalAspect::RSA_Dock
		&& Atc.NextRestrictiveSignalDistance < TrainConstants::DOCK_STOP_OFFSET - TrainConstants::DOCK_DISTANCE;
	if (!bPast)
	{
		State.PastDockSince = -1.0;
		State.bPastDockLogged = false;
		return;
	}
	if (State.PastDockSince < 0.0)
	{
		State.PastDockSince = Now;
	}
	else if (Now - State.PastDockSince >= 30.0 && !State.bPastDockLogged)
	{
		State.bPastDockLogged = true;
		AT_LOG(Warning, TEXT("traffic: PAST ITS DOCK: %s has stood 30 s %.1f m past its stop point at %s (stop %d of %d; it docks within %.1f m of the stop point); it left %s %.0f s ago"),
			*NameOf(Train), (TrainConstants::DOCK_STOP_OFFSET - Atc.NextRestrictiveSignalDistance) / 100.f, *StationName(Next), Current + 1, Stops.Num(),
			TrainConstants::DOCK_DISTANCE / 100.f, *StationName(State.LeftStation.Get()), State.LeftAt >= 0.0 ? Now - State.LeftAt : -1.0);
	}
}

void AATTrafficSubsystem::TrackDocking(FATTrafficTrain& State, AFGTrain* Train, double Now)
{
	const bool bDocked = Train->IsDocked();
	if (bDocked && !State.bWasDocked)
	{
		// A dock already going on when this mod first saw the train started at an unknown time.
		State.DockedAt = State.bSeenUndocked ? Now : -1.0;
		State.DockStation = Train->mDockedAtStation.Get();
		State.DockTransfer = -1;
		State.PredictedRoute.Reset();
		State.PredictedStation = nullptr;
		State.PredictedAt = -1e9;
	}
	else if (!bDocked && State.bWasDocked)
	{
		const AFGBuildableRailroadStation* Station = State.DockStation.Get();
		if (State.DockedAt >= 0.0 && Station)
		{
			const float Dwell = Now - State.DockedAt;
			const float Before = GetExpectedStay(Train, Station, &State.DockRules, State.DockTransfer);
			const TPair<FObjectKey, FObjectKey> Key{FObjectKey(Train), FObjectKey(Station)};
			const bool bFully = State.DockRules.DockingDefinition == ETrainDockingDefinition::TDD_FullyLoadUnload;
			if (bFully || !HasCargoPlatforms(Station))
			{
				mDwell.Add(Key, Dwell);
			}
			else
			{
				mLastTransfer.Add(Key, State.DockTransfer > 0);
				if (State.DockTransfer > 0)
				{
					mTransferStay = mTransferStay > 0.f ? mTransferStay + (Dwell - mTransferStay) * TransferStayRate : Dwell;
				}
			}
			AT_LOG(Verbose, TEXT("planner: %s left %s after %.1f s (expected %.1f s; %s, %s)"), *NameOf(Train), *StationName(Station), Dwell, Before,
				bFully ? TEXT("fully load/unload") : TEXT("load/unload once"), State.DockTransfer > 0 ? TEXT("cargo moved") : State.DockTransfer == 0 ? TEXT("no cargo to move") : TEXT("cargo unknown"));
		}
		State.DockedAt = -1.0;
		State.PredictedRoute.Reset();
		State.PredictedStation = nullptr;
		State.LegStart = -1.0;
		State.LeftStation = Station;
		State.LeftAt = Now;
		State.PullOutSince = Now;
		State.PullOutHeldBy.Reset();
	}
	if (State.PullOutSince >= 0.0)
	{
		if (bDocked)
		{
			State.PullOutSince = -1.0;
		}
		else if (State.Speed >= StandingSpeed)
		{
			const float Stood = Now - State.PullOutSince;
			mPullOuts.Add(Stood);
			if (Stood >= PullOutLogSeconds)
			{
				AT_LOG(Verbose, TEXT("planner: %s pulled out of %s %.1f s after undocking; last held by: %s"), *NameOf(Train), *StationName(State.LeftStation.Get()), Stood,
					State.PullOutHeldBy.IsEmpty() ? TEXT("nothing") : *State.PullOutHeldBy);
			}
			State.PullOutSince = -1.0;
		}
		else if (!State.BlockedReason.IsEmpty())
		{
			State.PullOutHeldBy = State.BlockedReason;
		}
	}
	TrackNextStop(State, Train, Now);
	// While docked: the stop's rules, and whether the freight platforms move cargo.
	AFGBuildableRailroadStation* Docked = bDocked ? State.DockStation.Get() : nullptr;
	if (Docked)
	{
		State.DockRules = Docked->GetDockedTrainRuleSet();
		bool bUndecided = false;
		for (AFGBuildableTrainPlatform* Platform : Docked->mDockedPlatformList)
		{
			const AFGBuildableTrainPlatformCargo* Cargo = Cast<AFGBuildableTrainPlatformCargo>(Platform);
			if (!Cargo)
			{
				continue;
			}
			if (mPlatformSeconds < 0.f)
			{
				mPlatformSeconds = FMath::Max(Cargo->mTimeToCompleteLoad, Cargo->mTimeToCompleteUnload);
				AT_LOG(Log, TEXT("planner: freight platforms move cargo in %.1f s"), mPlatformSeconds);
			}
			const ETrainPlatformDockingStatus Status = Cargo->GetDockingStatus();
			if (Status == ETrainPlatformDockingStatus::ETPDS_Loading || Status == ETrainPlatformDockingStatus::ETPDS_Unloading)
			{
				State.DockTransfer = 1;
			}
			bUndecided = bUndecided || (Status != ETrainPlatformDockingStatus::ETPDS_Complete && Status != ETrainPlatformDockingStatus::ETPDS_IdleWaitForTime);
		}
		if (State.DockTransfer < 0 && !bUndecided)
		{
			State.DockTransfer = 0;
		}
	}
	if (!bDocked)
	{
		State.bSeenUndocked = true;
	}
	State.bWasDocked = bDocked;
}

float AATTrafficSubsystem::ComputeFrontAhead(const FATTrafficTrain& State, const TArray<FATRouteStep>& Route) const
{
	float Front = 0.f;
	for (const FATVehicleSpot& Vehicle : State.Vehicles)
	{
		// Only tracks within the train's length count: a route can come back over a track the train stands on.
		for (const FATRouteStep& Step : Route)
		{
			if (Step.EndDistance - Step.Track->GetLength() > State.Length)
			{
				break;
			}
			if (Step.Track == Vehicle.Track && Step.Exit)
			{
				const float ToExit = FMath::Abs(Step.Exit->GetTrackPosition().Offset - Vehicle.Offset);
				Front = FMath::Max(Front, Step.EndDistance - ToExit + Vehicle.HalfLength);
				break;
			}
		}
	}
	return Front;
}

void AATTrafficSubsystem::PredictDeparture(FATTrafficTrain& State, double Now)
{
	State.PredictedAt = Now;
	State.PredictedRoute.Reset();
	State.PredictedStation = nullptr;
	AFGTrain* Train = State.Train.Get();
	AFGRailroadTimeTable* TimeTable = Train ? Train->GetTimeTable() : nullptr;
	if (!TimeTable)
	{
		return;
	}
	TArray<FTimeTableStop> Stops;
	TimeTable->GetStops(Stops);
	if (Stops.Num() == 0)
	{
		return;
	}
	// The next stop at another station than the one docked at, from the timetable's current stop on.
	const AFGBuildableRailroadStation* Docked = State.DockStation.Get();
	const int32 Current = FMath::Clamp(TimeTable->GetCurrentStop(), 0, Stops.Num() - 1);
	AFGBuildableRailroadStation* Next = nullptr;
	int32 NextStop = INDEX_NONE;
	for (int32 Offset = 0; Offset < Stops.Num() && !Next; ++Offset)
	{
		const FTimeTableStop& Stop = Stops[(Current + Offset) % Stops.Num()];
		AFGBuildableRailroadStation* Station = Stop.Station ? Stop.Station->GetStation() : nullptr;
		if (Station && Station != Docked)
		{
			Next = Station;
			NextStop = (Current + Offset) % Stops.Num();
		}
	}
	if (!Next)
	{
		return;
	}
	TArray<FATRouteStep> Best;
	float BestLength = MAX_flt;
	bool bLead = false;
	FindLeg(State, Next, Best, BestLength, bLead);
	if (Best.Num() == 0)
	{
		AT_LOG(Log, TEXT("planner: %s docked at %s: no path found to its next stop %s; it stays booked where it stands"), *NameOf(Train),
			*StationName(Docked), *StationName(Next));
		return;
	}
	State.PredictedRoute = MoveTemp(Best);
	State.PredictedFrontAhead = ComputeFrontAhead(State, State.PredictedRoute);
	State.PredictedStation = Next;
	State.PredictedStop = NextStop;
	++mPlanPredictions;
	AT_LOG(Verbose, TEXT("planner: %s docked at %s, expected to stay %.0f s; next leg to %s: %d tracks, %.0f m, leaving with %s"), *NameOf(Train),
		*StationName(Docked), GetExpectedStay(Train, Docked, &State.DockRules, State.DockTransfer), *StationName(Next), State.PredictedRoute.Num(), BestLength / 100.f,
		bLead ? TEXT("its lead locomotive") : TEXT("another locomotive (the other way)"));
}

bool AATTrafficSubsystem::FindLeg(const FATTrafficTrain& State, AFGBuildableRailroadStation* To, TArray<FATRouteStep>& OutRoute, float& OutLength, bool& bOutLead) const
{
	OutRoute.Reset();
	OutLength = MAX_flt;
	bOutLead = false;
	AFGTrain* Train = State.Train.Get();
	if (!Train || !To)
	{
		return false;
	}
	AFGBuildableRailroadStation* Next = To;
	// The game's pathfinder from each locomotive facing its own way; the train leaves with the one of the shortest path.
	const AFGLocomotive* BestLocomotive = nullptr;
	for (AFGRailroadSubsystem::TTrainIterator It(Train->GetFirstVehicle()); It; ++It)
	{
		AFGLocomotive* Locomotive = Cast<AFGLocomotive>(*It);
		if (!Locomotive)
		{
			continue;
		}
		const FRailroadPathFindingResult Result = FRailroadNavigation::FindPathSync(Locomotive, Next);
		if (Result.Result != ERailroadPathFindingResult::RPFR_Success || !Result.Path.IsValid() || Result.Path->PathPoints.Num() == 0)
		{
			continue;
		}
		const FRailroadTrackPosition& Position = Locomotive->GetTrackPosition();
		TArray<FATRouteStep> Route;
		float Distance = 0.f;
		for (int32 Index = 0; Index < Result.Path->PathPoints.Num(); ++Index)
		{
			UFGRailroadTrackConnectionComponent* Exit = Result.Path->PathPoints[Index].TrackConnection.Get();
			AFGBuildableRailroadTrack* Track = Exit ? Exit->GetTrack() : nullptr;
			if (!Track)
			{
				break;
			}
			// From the locomotive to its first connection, then whole tracks.
			Distance += Index == 0 ? (Track == Position.Track.Get() ? FMath::Abs(Exit->GetTrackPosition().Offset - Position.Offset) : 0.f) : Track->GetLength();
			Route.Add({Track, Exit, Distance});
		}
		if (Route.Num() > 0 && Distance < OutLength)
		{
			OutLength = Distance;
			OutRoute = MoveTemp(Route);
			BestLocomotive = Locomotive;
		}
	}
	bOutLead = BestLocomotive == Train->GetMultipleUnitMaster();
	return OutRoute.Num() > 0;
}

bool AATTrafficSubsystem::CanEnter(FATTrafficTrain& Self, const FResourceKey& Key, int32 Index, float At, double Enter, bool bHeldBefore, bool bCommitted,
	const UFGRailroadTrackConnectionComponent* Via, const UFGRailroadTrackConnectionComponent* Exit, double Now, const FATTrafficTrain*& OutBlocker,
	FString& OutWhy, bool bOrder) const
{
	const AFGTrain* SelfTrain = Self.Train.Get();
	// Without a slot in its plan nothing new is given, but what it held from its last grant it keeps, and what it can't
	// stop short of any more it enters anyway: refusing that only brakes it harder than it can (a moving train whose
	// route just changed has no plan for the new route yet). Others' bookings and holds below still apply.
	const bool bUnplanned = IsOpen(Enter);
	if (bUnplanned && !bHeldBefore && !bCommitted)
	{
		OutBlocker = mTrains.Find(Self.PlanWaitFor);
		OutWhy = TEXT("its plan has no slot there yet");
		return false;
	}
	// A train ahead of this one on its route the same way is followed through the same track or switch the same way; the
	// follow limit keeps the distance.
	auto IsFollowed = [this, &Self](const FATTrafficTrain* Other) { return Other && Other->bManaged && GetRouteOrder(Self, *Other) > 0; };
	// Among trains that don't own it, the plan's order decides: a train ahead on this route first, then the earlier
	// booking; a booking whose owner has passed the place no longer counts. What this train was granted before it keeps,
	// except behind a train ahead of it on its route. Inside a junction group whose entry it was given (bOrder false), an
	// earlier booking counts unless its owner waits on this train, or this train can't stop short of it: two trains each
	// booked first on a different zone of one group would otherwise refuse each other for good (Docs/Debugging.md,
	// "2.1.0", "3.4.0").
	if (const TArray<FBooking>* Bookings = bOrder || !bCommitted ? mBookings.Find(Key) : nullptr)
	{
		for (const FBooking& Booking : *Bookings)
		{
			if (Booking.Owner == SelfTrain)
			{
				continue;
			}
			// A train ahead on this route goes first here, and one behind can't get here before this one has passed. Else
			// bookings go in order of entry; ties by pointer so both trains see the same order.
			FATTrafficTrain* const* Other = mStateOf.Find(Booking.Owner);
			const int32 Ahead = Other ? FrontIndexOn(Self, **Other) : INDEX_NONE;
			const bool bAheadHere = Ahead != INDEX_NONE && Ahead <= Index;
			if (!bAheadHere && Other && IsBehind(**Other, Self, Key))
			{
				continue;
			}
			if (bHeldBefore && !bAheadHere)
			{
				continue;
			}
			const bool bEarlier = Booking.Enter < Enter || (Booking.Enter == Enter && Booking.Owner < SelfTrain);
			if (!bAheadHere && !bEarlier)
			{
				continue;
			}
			if (Exit && Booking.Exit == Exit && Booking.Via == Via && Other && IsFollowed(*Other))
			{
				Self.FollowedTrains.Add((*Other)->Train);
				continue;
			}
			// Passed it: the booking no longer counts. On its way out of it: whether it is out in time is the check below.
			if (Other && Booking.Enter <= Now)
			{
				if (HasPassed(**Other, Key))
				{
					++mPassedBookings;
					continue;
				}
				if (At > 0.f && GetLeaveDistance(**Other, Key) >= 0.f)
				{
					continue;
				}
			}
			if (!bOrder && !bAheadHere)
			{
				if (!Other || WaitsOn(**Other, Self))
				{
					++mGroupOrderYields;
					continue;
				}
				++mGroupOrderWaits;
			}
			OutBlocker = Other ? *Other : nullptr;
			OutWhy = FString::Printf(TEXT("booked first on %s (%s, enters in %s, clear in %s)"), *ResourceName(Key.Track, Key.Joint, Key.Crossing),
				Booking.bLocked ? TEXT("locked") : Booking.bHeld ? TEXT("held") : Booking.bCommitted ? TEXT("committed") : TEXT("planned"),
				*SecondsText(Booking.Enter - Now), *SecondsText(Booking.Clear - Now));
			return false;
		}
	}
	// Nobody else stands there or holds it from its own grant, apart from a train followed the same way that has no
	// vehicle there off this train's route: only one train at a time holds a resource, whatever the bookings say.
	TArray<FATTrafficTrain*, TInlineAllocator<8>> Holders;
	GetHolders(Key, Holders);
	for (const FATTrafficTrain* Holder : Holders)
	{
		const FATTrafficTrain& Other = *Holder;
		if (&Other == &Self)
		{
			continue;
		}
		const bool bHolds = Key.Joint != INDEX_NONE ? HoldsJoint(Other, Key.Joint) : Key.Crossing != INDEX_NONE ? HoldsCrossing(Other, Key.Crossing) : HoldsTrack(Other, Key.Track);
		// Holding it behind this train on the same line: it has to pass this one first.
		if (!bHolds || IsBehind(Other, Self, Key))
		{
			continue;
		}
		if (IsFollowed(&Other) && !HasVehicleOffRoute(Other, Self, Key))
		{
			Self.FollowedTrains.Add(Other.Train);
			continue;
		}
		// On its way out of it, and sure to be out before this train can get there: this one goes in behind it, keeping its
		// distance from it as from a train it follows (Docs/Debugging.md, "3.4.0").
		const float Leave = At > 0.f ? GetLeaveDistance(Other, Key) : -1.f;
		if (Leave >= 0.f && ClearsInTime(Self, Other, Leave, At, !bHeldBefore))
		{
			Self.FollowedTrains.Add(Other.Train);
			Self.ClearingTrains.Add(Other.Train);
			mClearInTimeGrants += bHeldBefore ? 0 : 1;
			continue;
		}
		// Given it at the last grant as that train was sure to be out in time, no longer sure to be out before this train
		// gets there, and this train past stopping short of it: it goes on, and the grant reports the miss. Held from a
		// pass-through, or able to stop, it is refused as any other.
		if (Leave >= 0.f && bHeldBefore && Self.WasClearing.Contains(Other.Train) && GetStoppingDistance(Self, Self.Speed) >= At - GetStopDistance()
			&& Other.GhostUntil < 0.0)
		{
			Self.FollowedTrains.Add(Other.Train);
			Self.ClearMissedBy = Other.Train;
			continue;
		}
		const bool bStands = Key.Joint != INDEX_NONE ? Other.OccupiedJoints.Contains(Key.Joint)
			: Key.Crossing != INDEX_NONE ? Other.OccupiedCrossings.Contains(Key.Crossing) : Other.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Key.Track));
		OutBlocker = &Other;
		OutWhy = FString::Printf(TEXT("%s %s"), bStands ? TEXT("stands on") : TEXT("holds"), *ResourceName(Key.Track, Key.Joint, Key.Crossing));
		if (Leave >= 0.f)
		{
			OutWhy += FString::Printf(TEXT(" (on its way out, %.0f m to go, sure of %.0f m at %.0f km/h; this train there in %.1f s at the soonest)"), Leave / 100.f,
				GetSureTravel(Other) / 100.f, Other.Speed * 0.036f, GetEarliestArrival(Self, At));
		}
		return false;
	}
	return true;
}

float AATTrafficSubsystem::GetGroupEnd(const FATTrafficTrain& State, int32 Index, float JunctionAt) const
{
	float Until = JunctionAt;
	auto Join = [&](float Start, float End)
	{
		if (Start >= JunctionAt - 1.f && Start <= Until)
		{
			Until = FMath::Max(Until, End + State.Length);
		}
	};
	for (int32 Step = FMath::Max(Index, 0); Step < State.Route.Num(); ++Step)
	{
		const FATRouteStep& Each = State.Route[Step];
		const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
		const int32 Joint = Step > 0 ? GetJoint(State.Route[Step - 1].Exit) : INDEX_NONE;
		const float Foul = Joint != INDEX_NONE ? GetJointFoulDistance(Joint) : 0.f;
		if (Begin - Foul > Until)
		{
			break;
		}
		if (Joint != INDEX_NONE)
		{
			Join(Begin - Foul, Begin + Foul);
		}
		TArray<TPair<float, float>, TInlineAllocator<4>> Zones;
		for (const FATZone& Zone : GetZones(Each.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Each.Track, Each.Exit, From, To);
			Zones.Add({Begin + From, Begin + To});
		}
		Zones.Sort([](const TPair<float, float>& A, const TPair<float, float>& B) { return A.Key < B.Key; });
		for (const TPair<float, float>& Zone : Zones)
		{
			Join(Zone.Key, Zone.Value);
		}
	}
	return State.Route.Num() > 0 ? FMath::Min(Until, State.Route.Last().EndDistance - State.FrontAhead) : Until;
}

const FATTrafficTrain* AATTrafficSubsystem::FindVehicleWithin(const FATTrafficTrain& State, float Until, const TArray<const FATTrafficTrain*>* Skip) const
{
	const AFGTrain* Train = State.Train.Get();
	if (!Train)
	{
		return nullptr;
	}
	// The route's tracks up to Until: only a train with a vehicle on one of them is measured.
	TSet<const AFGBuildableRailroadTrack*, DefaultKeyFuncs<const AFGBuildableRailroadTrack*>, TInlineSetAllocator<16>> Tracks;
	for (const FATRouteStep& Step : State.Route)
	{
		Tracks.Add(Step.Track);
		if (Step.EndDistance - State.FrontAhead >= Until)
		{
			break;
		}
	}
	TArray<const FATTrafficTrain*, TInlineAllocator<8>> OnTracks;
	if (mHoldersValid)
	{
		for (const AFGBuildableRailroadTrack* Track : Tracks)
		{
			if (const FATHolders* Trains = mVehicleTrains.Find(Track))
			{
				for (const FATTrafficTrain* Each : *Trains)
				{
					OnTracks.AddUnique(Each);
				}
			}
		}
		OnTracks.Sort([](const FATTrafficTrain& A, const FATTrafficTrain& B) { return A.Order < B.Order; });
	}
	else
	{
		for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			OnTracks.Add(&Pair.Value);
		}
	}
	const FATTrafficTrain* Nearest = nullptr;
	float Best = Until;
	for (const FATTrafficTrain* Each : OnTracks)
	{
		const FATTrafficTrain& Other = *Each;
		if (&Other == &State || (Skip && Skip->Contains(&Other))
			|| !Other.Vehicles.ContainsByPredicate([&Tracks](const FATVehicleSpot& Vehicle) { return Tracks.Contains(Vehicle.Track); }))
		{
			continue;
		}
		const float Gap = GetGapToVehicles(Train, State, Other);
		if (Gap >= 0.f && Gap < Best)
		{
			Best = Gap;
			Nearest = &Other;
		}
	}
	return Nearest;
}

bool AATTrafficSubsystem::IsLeaderThrough(const FATTrafficTrain& State, const FATTrafficTrain& Other, float GroupEnd) const
{
	if (!Other.bManaged || Other.Speed < StandingSpeed || GetRouteOrder(State, Other) <= 0)
	{
		return false;
	}
	const float Gap = GetGapToVehicles(State.Train.Get(), State, Other);
	if (Gap < 0.f || Gap + GetSureTravel(Other) < GroupEnd + GetStopDistance())
	{
		return false;
	}
	// Still coming onto this route from another track: out of the switch it comes on by in time (Docs/Debugging.md,
	// "3.4.0").
	if (!Other.Vehicles.ContainsByPredicate([&State](const FATVehicleSpot& Vehicle) { return !State.RouteIndexOf.Contains(Vehicle.Track); }))
	{
		return true;
	}
	bool bComesOn = false;
	for (int32 Step = 1; Step < State.Route.Num(); ++Step)
	{
		const FATRouteStep& Each = State.Route[Step];
		const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
		if (Begin > Gap + QueueCoverReach)
		{
			break;
		}
		const int32 Joint = GetJoint(State.Route[Step - 1].Exit);
		if (Joint == INDEX_NONE || !Other.OccupiedJoints.Contains(Joint))
		{
			continue;
		}
		FResourceKey Key;
		Key.Joint = Joint;
		if (!ClearsInTime(State, Other, GetLeaveDistance(Other, Key), Begin - GetJointFoulDistance(Joint)))
		{
			return false;
		}
		bComesOn = true;
	}
	return bComesOn;
}

float AATTrafficSubsystem::GetQueueStand(const FATTrafficTrain& State, const FATTrafficTrain& Leader) const
{
	const AFGTrain* LeaderTrain = Leader.Train.Get();
	if (!LeaderTrain || (Leader.Speed >= StandingSpeed && !LeaderTrain->IsDocked()) || Leader.Vehicles.Num() == 0)
	{
		return -1.f;
	}
	for (const FATVehicleSpot& Vehicle : Leader.Vehicles)
	{
		if (!State.RouteIndexOf.Contains(Vehicle.Track))
		{
			return -1.f;
		}
	}
	const float Gap = GetGapToVehicles(State.Train.Get(), State, Leader);
	const float StandAt = Gap - GetStopDistance();
	if (Gap < 0.f || StandAt <= 0.f)
	{
		return -1.f;
	}
	const float Rear = StandAt - State.Length;
	auto IsBookedByOthers = [&](const FResourceKey& Key)
	{
		if (const TArray<FBooking>* Bookings = mBookings.Find(Key))
		{
			for (const FBooking& Booking : *Bookings)
			{
				if (Booking.Owner != State.Train.Get() && Booking.Owner != LeaderTrain)
				{
					return true;
				}
			}
		}
		return false;
	};
	for (int32 Step = 0; Step < State.Route.Num(); ++Step)
	{
		const FATRouteStep& Each = State.Route[Step];
		const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
		if (Begin > StandAt + QueueCoverReach)
		{
			break;
		}
		const int32 Joint = Step > 0 ? GetJoint(State.Route[Step - 1].Exit) : INDEX_NONE;
		if (Joint != INDEX_NONE)
		{
			const float Foul = GetJointFoulDistance(Joint);
			FResourceKey Key;
			Key.Joint = Joint;
			if (Begin - Foul < StandAt && Begin + Foul > Rear && IsBookedByOthers(Key))
			{
				return -1.f;
			}
		}
		for (const FATZone& Zone : GetZones(Each.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Each.Track, Each.Exit, From, To);
			FResourceKey Key;
			Key.Crossing = Zone.Crossing;
			if (Begin + From < StandAt && Begin + To > Rear && IsBookedByOthers(Key))
			{
				return -1.f;
			}
		}
	}
	return StandAt;
}

const FATTrafficTrain* AATTrafficSubsystem::FindJunctionBlocker(const FATTrafficTrain& State, float GroupEnd, TArray<const FATTrafficTrain*>* OutFollowed,
	float* OutStandAt) const
{
	if (OutStandAt)
	{
		*OutStandAt = -1.f;
	}
	const float Reach = GroupEnd + GetStopDistance();
	TArray<const FATTrafficTrain*> Skip;
	for (int32 Leaders = 0; Leaders < JunctionFollowMost; ++Leaders)
	{
		const FATTrafficTrain* InWay = FindVehicleWithin(State, Reach, &Skip);
		if (InWay && OutStandAt && Skip.Num() == 0)
		{
			*OutStandAt = GetQueueStand(State, *InWay);
			if (*OutStandAt >= 0.f)
			{
				return nullptr;
			}
		}
		if (!InWay || !(IsLeaderThrough(State, *InWay, GroupEnd) || LeavesWayInTime(State, *InWay, Reach)))
		{
			return InWay;
		}
		Skip.Add(InWay);
		if (OutFollowed)
		{
			OutFollowed->Add(InWay);
		}
	}
	return FindVehicleWithin(State, Reach, &Skip);
}

float AATTrafficSubsystem::GetBookingHorizon(const FATTrafficTrain& State) const
{
	const float Least = GetStoppingDistance(State, FMath::Max(State.Speed, GetRouteSpeed(State).Cruise)) + State.Length + mSettings.LookaheadMetres * 100.f;
	// Another train's route runs the other way on the track of Step.
	auto IsAgainst = [this](const FATRouteStep& Step)
	{
		const TArray<const UFGRailroadTrackConnectionComponent*>* Exits = mRouteExits.Find(Step.Track);
		return Exits && Exits->ContainsByPredicate([&Step](const UFGRailroadTrackConnectionComponent* Exit) { return Exit != Step.Exit; });
	};
	for (int32 End = 0; End < State.Route.Num(); ++End)
	{
		const FATRouteStep& Last = State.Route[End];
		const float Finish = Last.EndDistance - State.FrontAhead;
		const float At = Finish - GetStopMargin(Last.Exit);
		if (At < Least)
		{
			continue;
		}
		const float Rear = At - State.Length;
		bool bSafe = true;
		// A switch just past the track end whose zone reaches back under the body.
		const int32 Ahead = GetJoint(Last.Exit);
		if (Ahead != INDEX_NONE && Finish - GetJointFoulDistance(Ahead) < At)
		{
			bSafe = false;
		}
		for (int32 Step = End; Step >= 0 && bSafe; --Step)
		{
			const FATRouteStep& Each = State.Route[Step];
			const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
			if (Each.EndDistance - State.FrontAhead <= Rear)
			{
				break;
			}
			if (IsAgainst(Each))
			{
				bSafe = false;
				break;
			}
			const int32 Joint = Step > 0 ? GetJoint(State.Route[Step - 1].Exit) : INDEX_NONE;
			if (Joint != INDEX_NONE && Begin - GetJointFoulDistance(Joint) < At && Begin + GetJointFoulDistance(Joint) > Rear)
			{
				bSafe = false;
				break;
			}
			for (const FATZone& Zone : GetZones(Each.Track))
			{
				float From = 0.f;
				float To = 0.f;
				GetZoneAlong(Zone, Each.Track, Each.Exit, From, To);
				if (Begin + From < At && Begin + To > Rear)
				{
					bSafe = false;
					break;
				}
			}
		}
		if (bSafe)
		{
			return At;
		}
	}
	return MAX_flt;
}

const FATTrafficTrain* AATTrafficSubsystem::FindPhysicalHold(const FATTrafficTrain& State) const
{
	if (!State.bManaged || State.Speed >= StandingSpeed || State.Route.Num() == 0 || State.GhostUntil >= 0.0)
	{
		return nullptr;
	}
	// Close ahead on plain track, as a train queues behind another.
	const float Close = GetStopDistance() + FollowStuckDistance;
	// The first switch or crossing zone ahead of the front: waiting at it, held by anything up to where the body would
	// stand clear of its junction group.
	for (int32 Step = 0; Step < State.Route.Num(); ++Step)
	{
		const FATRouteStep& Each = State.Route[Step];
		const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
		if (Begin > Close + GetClearance())
		{
			break;
		}
		float JunctionAt = MAX_flt;
		const int32 Joint = Step > 0 ? GetJoint(State.Route[Step - 1].Exit) : INDEX_NONE;
		if (Joint != INDEX_NONE && Begin - GetJointFoulDistance(Joint) > 0.f)
		{
			JunctionAt = Begin - GetJointFoulDistance(Joint);
		}
		for (const FATZone& Zone : GetZones(Each.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Each.Track, Each.Exit, From, To);
			if (Begin + From > 0.f)
			{
				JunctionAt = FMath::Min(JunctionAt, Begin + From);
			}
		}
		if (JunctionAt <= Close)
		{
			// Queued behind a standing train inside the group: held only once it stands right behind it.
			float StandAt = -1.f;
			const FATTrafficTrain* Blocker = FindJunctionBlocker(State, GetGroupEnd(State, Step, JunctionAt), nullptr, &StandAt);
			return Blocker || StandAt < 0.f || StandAt > Close ? Blocker : FindStandingWithin(State, Close);
		}
		if (JunctionAt < MAX_flt)
		{
			break;
		}
	}
	return FindStandingWithin(State, Close);
}

const FATTrafficTrain* AATTrafficSubsystem::FindStandingWithin(const FATTrafficTrain& State, float Until) const
{
	// A train ahead the same way that moves on holds nothing: the plan puts this one behind it, and the follow limit
	// keeps the distance (Docs/Debugging.md, "3.4.0").
	TArray<const FATTrafficTrain*> Skip;
	for (int32 Leaders = 0; Leaders < JunctionFollowMost; ++Leaders)
	{
		const FATTrafficTrain* InWay = FindVehicleWithin(State, Until, &Skip);
		if (!InWay || !InWay->bManaged || InWay->Speed < StandingSpeed || GetRouteOrder(State, *InWay) <= 0)
		{
			return InWay;
		}
		Skip.Add(InWay);
	}
	return FindVehicleWithin(State, Until, &Skip);
}

bool AATTrafficSubsystem::LeavesWayInTime(const FATTrafficTrain& State, const FATTrafficTrain& Other, float Until) const
{
	if (!Other.bManaged || Other.Speed < StandingSpeed || Other.Route.Num() == 0)
	{
		return false;
	}
	// Its front won't come onto this route within Until again: leaving it, not on its way on.
	auto OnWay = [&State, Until](const AFGBuildableRailroadTrack* Track)
	{
		const int32* Step = State.RouteIndexOf.Find(Track);
		return Step && State.Route[*Step].EndDistance - Track->GetLength() - State.FrontAhead <= Until;
	};
	for (int32 Index = 1; Index < Other.Route.Num(); ++Index)
	{
		if (OnWay(Other.Route[Index].Track))
		{
			return false;
		}
		if (Other.Route[Index].EndDistance - Other.FrontAhead > Until + Other.Length + QueueCoverReach)
		{
			break;
		}
	}
	// What it still has to drive until its rear is off every track and switch zone of this route within Until.
	float Clear = 0.f;
	for (int32 Step = 0; Step < State.Route.Num(); ++Step)
	{
		const FATRouteStep& Each = State.Route[Step];
		const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
		if (Begin > Until)
		{
			break;
		}
		FResourceKey Key;
		if (Other.Occupied.Contains(Each.Track))
		{
			Key.Track = Each.Track;
			const float Leave = GetLeaveDistance(Other, Key);
			if (Leave < 0.f)
			{
				return false;
			}
			Clear = FMath::Max(Clear, Leave);
		}
		const int32 Joint = Step > 0 ? GetJoint(State.Route[Step - 1].Exit) : INDEX_NONE;
		if (Joint != INDEX_NONE && Other.OccupiedJoints.Contains(Joint))
		{
			Key = FResourceKey();
			Key.Joint = Joint;
			const float Leave = GetLeaveDistance(Other, Key);
			if (Leave < 0.f)
			{
				return false;
			}
			Clear = FMath::Max(Clear, Leave);
		}
	}
	return ClearsInTime(State, Other, Clear, GetGapToVehicles(State.Train.Get(), State, Other));
}

bool AATTrafficSubsystem::HasPassed(const FATTrafficTrain& Booker, const FResourceKey& Key) const
{
	const AFGTrain* Train = Booker.Train.Get();
	if (!Train || !Booker.bManaged || Booker.Route.Num() == 0)
	{
		return false;
	}
	if (Key.Joint != INDEX_NONE ? HoldsJoint(Booker, Key.Joint) : Key.Crossing != INDEX_NONE ? HoldsCrossing(Booker, Key.Crossing) : HoldsTrack(Booker, Key.Track))
	{
		return false;
	}
	if (Key.Track)
	{
		return !Booker.RouteIndexOf.Contains(Key.Track);
	}
	for (const FATRouteStep& Step : Booker.Route)
	{
		if (Key.Joint != INDEX_NONE ? GetJoint(Step.Exit) == Key.Joint
			: GetZones(Step.Track).ContainsByPredicate([&Key](const FATZone& Zone) { return Zone.Crossing == Key.Crossing; }))
		{
			return false;
		}
	}
	return true;
}

bool AATTrafficSubsystem::WaitsOn(const FATTrafficTrain& Waiter, const FATTrafficTrain& Target) const
{
	const FATTrafficTrain* Each = &Waiter;
	for (int32 Hop = 0; Hop <= JunctionWaitChain && Each; ++Hop)
	{
		if (Each->BlockedBy == Target.Train)
		{
			return true;
		}
		Each = mTrains.Find(Each->BlockedBy);
	}
	return false;
}

void AATTrafficSubsystem::NoteHandovers(FATTrafficTrain& State, const TSet<int32>& WasOnJoints, const TSet<int32>& WasOnCrossings, double Now)
{
	if (State.Speed < StandingSpeed)
	{
		State.LastStoodAt = Now;
	}
	auto Note = [&](const TSet<int32>& WasOn, const TSet<int32>& IsOn, TMap<int32, FATLeft>& Left)
	{
		for (const int32 Resource : IsOn)
		{
			const FATLeft* Last = WasOn.Contains(Resource) ? nullptr : Left.Find(Resource);
			if (Last && Last->Train != State.Train && Now - Last->At <= HandoverWindowSeconds)
			{
				mHandoverGaps.Add(static_cast<float>(Now - Last->At));
				mHandoverSpeeds.Add(State.Speed);
				mHandoverStood += State.LastStoodAt >= 0.0 && Now - State.LastStoodAt <= HandoverStoodSeconds ? 1 : 0;
			}
		}
		for (const int32 Resource : WasOn)
		{
			if (!IsOn.Contains(Resource))
			{
				Left.Add(Resource, {State.Train, Now});
			}
		}
	};
	Note(WasOnJoints, State.OccupiedJoints, mJointLeft);
	Note(WasOnCrossings, State.OccupiedCrossings, mCrossingLeft);
}

void AATTrafficSubsystem::GrantFromPlan(FATTrafficTrain& State, double Now)
{
	// What the train held from its last grant.
	TSet<const AFGBuildableRailroadTrack*> HeldTracks;
	for (const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim : State.Claims)
	{
		HeldTracks.Add(Claim.Get());
	}
	const TSet<int32> HeldJoints = State.ClaimedJoints;
	const TSet<int32> HeldCrossings = State.ClaimedCrossings;
	State.Claims.Reset();
	State.FollowedTrains.Reset();
	State.WasClearing = MoveTemp(State.ClearingTrains);
	State.ClearingTrains.Reset();
	State.ClearMissedBy = nullptr;
	State.BlockedBy = nullptr;
	State.BlockedReason.Reset();
	State.BlockedKey.Reset();
	State.BlockedAtTrack = nullptr;
	State.BlockedAtJoint = INDEX_NONE;
	State.BlockedAtCrossing = INDEX_NONE;
	State.AuthorityCut = -1.f;
	// Enough to stop from the speed it is heading for, so it can speed up.
	const float Heading = FMath::Max(State.Speed, GetRouteSpeed(State).Cruise);
	const float Need = GetStoppingDistance(State, Heading) + State.Length + mSettings.LookaheadMetres * 100.f;
	// Switches and crossing zones are given only within this [cm], so a fast train doesn't hold a junction long before it
	// gets there and a train crossing or turning in can use the gap its plan found (Docs/Debugging.md, "3.1.0"); from the
	// speed it can reach soon, so a train getting going doesn't hold the junctions it reaches only much later ("3.4.0").
	const float Reachable = FMath::Min(Heading, State.Speed + GetAcceleration(State, 1.f) * JunctionReachSeconds);
	const float JunctionReach = GetStoppingDistance(State, Reachable) + Reachable * JunctionGrantSeconds + GetStopDistance();
	auto TrackEnter = [&State](const AFGBuildableRailroadTrack* Track) { const double* Enter = State.PlanTrackEnter.Find(Track); return Enter ? *Enter : OpenTime; };
	auto JointEnter = [&State](int32 Joint) { const double* Enter = State.PlanJointEnter.Find(Joint); return Enter ? *Enter : OpenTime; };
	auto CrossingEnter = [&State](int32 Crossing) { const double* Enter = State.PlanCrossingEnter.Find(Crossing); return Enter ? *Enter : OpenTime; };
	// Where the plan's first wait stands the front now.
	State.PlanWaitAt = -1.f;
	if (State.PlanDepart >= 0.0 && State.bPlanWaitHere)
	{
		State.PlanWaitAt = 0.f;
	}
	else if (State.PlanDepart >= 0.0 && State.PlanWaitExit.IsValid())
	{
		for (const FATRouteStep& Step : State.Route)
		{
			if (Step.Exit == State.PlanWaitExit.Get())
			{
				State.PlanWaitAt = FMath::Max(Step.EndDistance - State.FrontAhead - State.PlanWaitShort, 0.f);
				break;
			}
		}
	}
	bool bBlocked = false;
	// Passing through a deadlock: its way ahead whatever else is there.
	if (State.GhostUntil >= 0.0)
	{
		for (int32 Index = 0; Index < State.Route.Num(); ++Index)
		{
			State.Claims.Add(State.Route[Index].Track);
			if (State.Route[Index].EndDistance - State.FrontAhead >= Need)
			{
				break;
			}
		}
		UpdateAuthority(State);
		UpdateFollowLeaders(State);
		return;
	}
	// The plan waits somewhere ahead and doesn't move off right away.
	const bool bPlanWaits = State.PlanWaitAt >= 0.f && State.PlanDepart > Now + PlanWaitGraceSeconds;
	// A track climbing too steeply for the train to get going on again: granted all the way up or not at all.
	auto IsHardClimb = [&State](const FATRouteStep& Step)
	{
		const UFGRailroadTrackConnectionComponent* Entry = Step.Exit ? Step.Exit->GetOpposite() : nullptr;
		const float Length = Step.Track->GetLength();
		if (!Entry || Length < 100.f || State.FullTraction <= 0.f)
		{
			return false;
		}
		const float Grade = (Step.Exit->GetComponentLocation().Z - Entry->GetComponentLocation().Z) / Length;
		return ClimbGravity * Grade * State.Mass > State.FullTraction * HillStartShare;
	};
	// The route step the climb ahead of the last one granted starts at, INDEX_NONE if that isn't on one.
	int32 ClimbStart = INDEX_NONE;
	// The last route step it can't stop short of at its speed now (Docs/Debugging.md, "1.10.0").
	const int32 Commit = GetRouteCommit(State);
	// Junction groups (Docs/Debugging.md, "1.17.0"): a train that can still stop short of a switch or crossing zone is
	// given it only when no vehicle is on its way on up to where its whole body stands clear of the group, and every
	// zone of the group can be given now; then it is given the whole group, up to GroupTo [cm from the front].
	float GroupTo = -MAX_flt;
	auto GroupClear = [&](int32 From, float JunctionAt, const FATTrafficTrain*& OutBlocker, FString& OutWhy) -> bool
	{
		if (JunctionAt < GroupTo)
		{
			return true;
		}
		float StandAt = -1.f;
		TArray<const FATTrafficTrain*> Leaders;
		const FATTrafficTrain* InWay = FindJunctionBlocker(State, GetGroupEnd(State, From, JunctionAt), &Leaders, &StandAt);
		// Queued behind a standing train inside the group: given up to where it stands.
		const float Until = StandAt >= 0.f ? FMath::Min(GetGroupEnd(State, From, JunctionAt), StandAt) : GetGroupEnd(State, From, JunctionAt);
		for (const FATTrafficTrain* Leader : Leaders)
		{
			State.FollowedTrains.Add(Leader->Train);
		}
		if (InWay)
		{
			OutBlocker = InWay;
			OutWhy = FString::Printf(TEXT("%s is on its way on before it can stand clear of the junction, %.0f m ahead"), *NameOf(InWay->Train.Get()), Until / 100.f);
			return false;
		}
		for (int32 Step = From; Step < State.Route.Num(); ++Step)
		{
			const FATRouteStep& Each = State.Route[Step];
			const float Begin = Each.EndDistance - Each.Track->GetLength() - State.FrontAhead;
			if (Begin - GetClearance() > Until)
			{
				break;
			}
			if (Step > From && Begin < Until && !State.Occupied.Contains(Each.Track))
			{
				FResourceKey Key;
				Key.Track = Each.Track;
				if (!CanEnter(State, Key, Step, Begin, TrackEnter(Each.Track), HeldTracks.Contains(Each.Track), Step <= Commit, nullptr, Each.Exit, Now, OutBlocker, OutWhy, false))
				{
					OutWhy = FString::Printf(TEXT("%s in the same junction group: %s"), *ResourceName(Each.Track, INDEX_NONE), *OutWhy);
					return false;
				}
			}
			const UFGRailroadTrackConnectionComponent* Entry = Step > 0 ? State.Route[Step - 1].Exit : nullptr;
			const int32 Joint = GetJoint(Entry);
			if (Joint != INDEX_NONE && Begin > JunctionAt && Begin < Until && !State.OccupiedJoints.Contains(Joint))
			{
				FResourceKey Key;
				Key.Joint = Joint;
				if (!CanEnter(State, Key, Step, Begin - GetJointFoulDistance(Joint), JointEnter(Joint), HeldJoints.Contains(Joint), Step <= Commit, Entry, Each.Exit, Now, OutBlocker, OutWhy, false))
				{
					OutWhy = FString::Printf(TEXT("the switch before %s in the same junction group: %s"), *ResourceName(Each.Track, INDEX_NONE), *OutWhy);
					return false;
				}
			}
			for (const FATZone& Zone : GetZones(Each.Track))
			{
				float ZoneFrom = 0.f;
				float ZoneTo = 0.f;
				GetZoneAlong(Zone, Each.Track, Each.Exit, ZoneFrom, ZoneTo);
				if (Begin + ZoneFrom <= JunctionAt || Begin + ZoneFrom >= Until || State.OccupiedCrossings.Contains(Zone.Crossing))
				{
					continue;
				}
				FResourceKey Key;
				Key.Crossing = Zone.Crossing;
				if (!CanEnter(State, Key, Step, Begin + ZoneFrom, CrossingEnter(Zone.Crossing), HeldCrossings.Contains(Zone.Crossing), Step <= Commit, nullptr, Each.Exit, Now, OutBlocker, OutWhy, false))
				{
					OutWhy = FString::Printf(TEXT("%s in the same junction group: %s"), *ResourceName(nullptr, INDEX_NONE, Zone.Crossing), *OutWhy);
					return false;
				}
			}
		}
		GroupTo = Until;
		return true;
	};
	for (int32 Index = 0; Index < State.Route.Num() && !bBlocked; ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		const float Begin = Step.EndDistance - Step.Track->GetLength() - State.FrontAhead;
		const bool bHardClimb = IsHardClimb(Step);
		ClimbStart = !bHardClimb ? INDEX_NONE : ClimbStart != INDEX_NONE ? ClimbStart : Index;
		// Its plan stands it where it is: nothing past what it stands on.
		if (bPlanWaits && State.PlanWaitAt <= 100.f && !State.Occupied.Contains(Step.Track))
		{
			State.BlockedBy = State.PlanWaitFor;
			State.BlockedReason = FString::Printf(TEXT("waits for %s where it stands: its plan moves off in %s"), *NameOf(State.PlanWaitFor.Get()),
				*SecondsText(State.PlanDepart - Now));
			State.BlockedKey = NameOf(State.PlanWaitFor.Get()) + TEXT("|plan|here");
			State.BlockedAtTrack = Step.Track;
			bBlocked = true;
			break;
		}
		const FATTrafficTrain* Blocker = nullptr;
		FString Why;
		FString Where;
		const UFGRailroadTrackConnectionComponent* Entry = Index > 0 ? State.Route[Index - 1].Exit : nullptr;
		const int32 Joint = GetJoint(Entry);
		if (Joint != INDEX_NONE && !State.OccupiedJoints.Contains(Joint))
		{
			FResourceKey Key;
			Key.Joint = Joint;
			const float JointAt = Begin - GetJointFoulDistance(Joint);
			// Not yet in reach (and not inside a group it was given, nor held from before): the grant ends short of it.
			if (JointAt >= GroupTo && JointAt > JunctionReach && Index > Commit && !HeldJoints.Contains(Joint))
			{
				break;
			}
			if (!CanEnter(State, Key, Index, JointAt, JointEnter(Joint), HeldJoints.Contains(Joint), Index <= Commit, Entry, Step.Exit, Now, Blocker, Why, JointAt >= GroupTo)
				|| (Index > Commit && !GroupClear(Index, JointAt, Blocker, Why)))
			{
				Where = FString::Printf(TEXT("the switch before %s"), *ResourceName(Step.Track, INDEX_NONE));
				bBlocked = true;
			}
		}
		if (!bBlocked && !State.Occupied.Contains(Step.Track))
		{
			FResourceKey Key;
			Key.Track = Step.Track;
			if (!CanEnter(State, Key, Index, Begin, TrackEnter(Step.Track), HeldTracks.Contains(Step.Track), Index <= Commit, nullptr, Step.Exit, Now, Blocker, Why, Begin >= GroupTo))
			{
				Where = ResourceName(Step.Track, INDEX_NONE);
				bBlocked = true;
			}
		}
		if (bBlocked)
		{
			State.BlockedAtTrack = Where.StartsWith(TEXT("the switch")) ? nullptr : Step.Track;
			State.BlockedAtJoint = Where.StartsWith(TEXT("the switch")) ? Joint : INDEX_NONE;
			State.BlockedAtCrossing = INDEX_NONE;
			State.BlockedBy = Blocker ? Blocker->Train : nullptr;
			State.BlockedReason = FString::Printf(TEXT("waits for %s before %s, %.0f m ahead: %s"), *NameOf(Blocker ? Blocker->Train.Get() : nullptr), *Where,
				FMath::Max(Begin, 0.f) / 100.f, *Why);
			// Logged again only when the train or the place changes.
			State.BlockedKey = NameOf(Blocker ? Blocker->Train.Get() : nullptr) + TEXT("|") + Where;
			break;
		}
		State.Claims.Add(Step.Track);
		// Its crossing zones in turn, up to where its plan waits; the grant ends short of the first one it can't have.
		const float End = Step.EndDistance - State.FrontAhead;
		TArray<TPair<float, int32>, TInlineAllocator<4>> Zones;
		for (const FATZone& Zone : GetZones(Step.Track))
		{
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
			// Its whole body past the zone already: nothing to grant, as in the plan.
			if (Begin + To + State.Length > 0.f)
			{
				Zones.Add({Begin + From, Zone.Crossing});
			}
		}
		Zones.Sort([](const TPair<float, int32>& A, const TPair<float, int32>& B) { return A.Key < B.Key; });
		// Grants the zones up to where its plan waits, or those past it; false when it can't have one.
		auto GrantZones = [&](bool bPastWait)
		{
			for (const TPair<float, int32>& Zone : Zones)
			{
				if ((bPlanWaits && Zone.Key > State.PlanWaitAt) != bPastWait || State.OccupiedCrossings.Contains(Zone.Value))
				{
					continue;
				}
				// Not yet in reach: the grant ends the stop distance short of it, with nothing in the way.
				if (Zone.Key >= GroupTo && Zone.Key > JunctionReach && Index > Commit && !HeldCrossings.Contains(Zone.Value))
				{
					State.AuthorityCut = End - Zone.Key + GetStopDistance();
					return false;
				}
				FResourceKey Key;
				Key.Crossing = Zone.Value;
				if (!CanEnter(State, Key, Index, Zone.Key, CrossingEnter(Zone.Value), HeldCrossings.Contains(Zone.Value), Index <= Commit, nullptr, Step.Exit, Now, Blocker, Why, Zone.Key >= GroupTo)
					|| (Index > Commit && Zone.Key > 0.f && !GroupClear(Index, Zone.Key, Blocker, Why)))
				{
					Where = ResourceName(nullptr, INDEX_NONE, Zone.Value);
					State.AuthorityCut = End - Zone.Key + GetStopDistance();
					State.BlockedAtTrack = nullptr;
					State.BlockedAtJoint = INDEX_NONE;
					State.BlockedAtCrossing = Zone.Value;
					State.BlockedBy = Blocker ? Blocker->Train : nullptr;
					State.BlockedReason = FString::Printf(TEXT("waits for %s before %s, %.0f m ahead: %s"), *NameOf(Blocker ? Blocker->Train.Get() : nullptr), *Where,
						FMath::Max(Zone.Key, 0.f) / 100.f, *Why);
					State.BlockedKey = NameOf(Blocker ? Blocker->Train.Get() : nullptr) + TEXT("|") + Where;
					bBlocked = true;
					return false;
				}
			}
			return true;
		};
		if (!GrantZones(false))
		{
			break;
		}
		if (Step.EndDistance - State.FrontAhead >= Need && Step.EndDistance - State.FrontAhead >= GroupTo && !bHardClimb)
		{
			// It holds the whole track: the zones past where its plan waits too.
			GrantZones(true);
			break;
		}
		// No further than where its plan waits: that's a place it can stand without blocking anyone.
		if (bPlanWaits && Step.EndDistance - State.FrontAhead - GetStopMargin(Step.Exit) >= State.PlanWaitAt - 100.f)
		{
			// The plan may wait right at the start of a crossing zone it wasn't given; stop the stop distance short of it,
			// as before a zone it can't have, or the last centimetres of braking put the front on the crossing.
			float StopAt = State.PlanWaitAt;
			for (const TPair<float, int32>& Zone : Zones)
			{
				if (Zone.Key > State.PlanWaitAt && !State.OccupiedCrossings.Contains(Zone.Value))
				{
					StopAt = FMath::Min(StopAt, Zone.Key - GetStopDistance());
				}
			}
			// Zones just past the track's end, on the route's next track.
			if (State.Route.IsValidIndex(Index + 1))
			{
				const FATRouteStep& Next = State.Route[Index + 1];
				for (const FATZone& Zone : GetZones(Next.Track))
				{
					float From = 0.f;
					float To = 0.f;
					GetZoneAlong(Zone, Next.Track, Next.Exit, From, To);
					if (End + From > State.PlanWaitAt && !State.OccupiedCrossings.Contains(Zone.Crossing))
					{
						StopAt = FMath::Min(StopAt, End + From - GetStopDistance());
					}
				}
			}
			State.AuthorityCut = End - StopAt;
			State.BlockedBy = State.PlanWaitFor;
			State.BlockedReason = FString::Printf(TEXT("waits for %s at the end of %s: its plan moves off in %s"), *NameOf(State.PlanWaitFor.Get()),
				*ResourceName(Step.Track, INDEX_NONE), *SecondsText(State.PlanDepart - Now));
			State.BlockedKey = NameOf(State.PlanWaitFor.Get()) + TEXT("|plan|") + ResourceName(Step.Track, INDEX_NONE);
			State.BlockedAtTrack = Step.Track;
			bBlocked = true;
			break;
		}
	}
	// Held up on a climb it hasn't reached yet: it waits before the climb, where it can get going again, if it can still
	// stop there.
	if (bBlocked && ClimbStart > 0 && ClimbStart < State.Claims.Num() && !State.Occupied.Contains(State.Route[ClimbStart].Track))
	{
		const FATRouteStep& Foot = State.Route[ClimbStart - 1];
		const float Room = Foot.EndDistance - State.FrontAhead - GetStopMargin(Foot.Exit);
		if (Room >= GetStoppingDistance(State, State.Speed))
		{
			if (State.BlockedKey != State.ClimbWaitKey)
			{
				AT_LOG(Verbose, TEXT("traffic: %s waits before the climb at %s, %.0f m ahead, until its way up is clear (it %s)"), *NameOf(State.Train.Get()),
					*ResourceName(State.Route[ClimbStart].Track, INDEX_NONE), Room / 100.f, *State.BlockedReason);
				State.ClimbWaitKey = State.BlockedKey;
			}
			State.Claims.SetNum(ClimbStart);
			State.AuthorityCut = -1.f;
			State.BlockedReason += FString::Printf(TEXT("; waits before the climb at %s"), *ResourceName(State.Route[ClimbStart].Track, INDEX_NONE));
		}
	}
	UpdateAuthority(State);
	UpdateFollowLeaders(State);
	// Past stopping short of a resource a train given way to in time won't be out of in time after all: it passes through
	// rather than run into it (Docs/Debugging.md, "3.4.0").
	if (const FATTrafficTrain* Missed = mTrains.Find(State.ClearMissedBy))
	{
		++mClearMisses;
		AT_LOG(Warning, TEXT("traffic: CLEAR IN TIME MISSED: %s (%.0f km/h) can't stop short of where %s (%.0f km/h, sure of %.0f m) is still on its way out, later than it was sure to be; it passes through"),
			*NameOf(State.Train.Get()), State.Speed * 0.036f, *NameOf(Missed->Train.Get()), Missed->Speed * 0.036f, GetSureTravel(*Missed) / 100.f);
		TArray<const FATTrafficTrain*> Chain;
		Chain.Add(&State);
		GhostThrough(Chain, 0.0, false);
	}
	// The train it waits for, named here once for the log, the reports and other mods. Held up with none named: the
	// train it stands close behind that stands for good, else the first train standing in its way ahead.
	TWeakObjectPtr<AFGTrain> HeldBehind;
	FString InWayOn;
	if (bBlocked && !State.BlockedBy.IsValid() && IsHeldForGood(State, HeldBehind))
	{
		State.BlockedBy = HeldBehind;
		State.BlockedReason += FString::Printf(TEXT("; stays behind %s, which stands there for good"), *NameOf(HeldBehind.Get()));
	}
	else if (const FATTrafficTrain* InWay = bBlocked && !State.BlockedBy.IsValid() ? FindTrainInWay(State, InWayOn) : nullptr)
	{
		State.BlockedBy = InWay->Train;
		State.BlockedReason += FString::Printf(TEXT("; %s stands in its way on %s"), *NameOf(InWay->Train.Get()), *InWayOn);
	}
	// Standing behind a train in its way that holds it there: named, so a cycle of such trains shows as a deadlock.
	if (!bBlocked && State.Speed < FollowStuckSpeed)
	{
		if (const AFGTrain* Train = State.Train.Get())
		{
			float HardLimit = -1.f;
			FATFollowInfo Info;
			GetFollowLimit(Train, State, HardLimit, &Info);
			if (HardLimit >= 0.f && HardLimit < FollowStuckDistance && Info.Leader.IsValid())
			{
				State.BlockedBy = Info.Leader;
				State.BlockedReason = FString::Printf(TEXT("stays behind %s, %.0f m ahead"), *NameOf(Info.Leader.Get()), Info.Gap / 100.f);
				State.BlockedKey = NameOf(Info.Leader.Get()) + TEXT("|behind");
			}
		}
	}
}

bool AATTrafficSubsystem::IsHeldForGood(const FATTrafficTrain& State, TWeakObjectPtr<AFGTrain>& OutLeader) const
{
	OutLeader = nullptr;
	const AFGTrain* Train = State.Train.Get();
	if (!Train || State.Speed >= FollowStuckSpeed)
	{
		return false;
	}
	float HardLimit = -1.f;
	FATFollowInfo Info;
	GetFollowLimit(Train, State, HardLimit, &Info);
	const AFGTrain* LeaderTrain = Info.Leader.Get();
	const FATTrafficTrain* Leader = LeaderTrain ? mTrains.Find(LeaderTrain) : nullptr;
	const float Room = Leader ? GetStandRoom(*Leader) : -1.f;
	if (HardLimit < 0.f || Room < 0.f || HardLimit + Room >= FollowStuckDistance)
	{
		return false;
	}
	OutLeader = Info.Leader;
	return true;
}

float AATTrafficSubsystem::GetStandRoom(const FATTrafficTrain& Other) const
{
	const AFGTrain* Train = Other.Train.Get();
	if (!Train || Other.Speed >= StandingSpeed)
	{
		return -1.f;
	}
	// Not driven and not docked: nothing moves it on.
	if (!Other.bManaged)
	{
		return !Train->IsDocked() && !Train->IsSelfDrivingEnabled() ? 0.f : -1.f;
	}
	// Held where it stands: planned as standing there until it isn't.
	if (Other.bHeldInPlace)
	{
		return 0.f;
	}
	if (!Other.bHasPlan || Other.PlanDepart < 0.0 || !IsOpen(Other.PlanDepart))
	{
		return -1.f;
	}
	return Other.bPlanWaitHere ? 0.f : Other.PlanWaitAt;
}

int32 AATTrafficSubsystem::GetRouteCommit(const FATTrafficTrain& State) const
{
	const float Stopping = GetStoppingDistance(State, State.Speed);
	int32 Commit = 0;
	for (int32 Index = 0; Index < State.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		// Free once it can stop before the track: where it stands if standing, else short of the switch before it too.
		const float Margin = State.Speed < StandingSpeed || Index == 0 ? 0.f : GetStopMargin(State.Route[Index - 1].Exit);
		if (!HoldsTrack(State, Step.Track) && Step.EndDistance - Step.Track->GetLength() - State.FrontAhead >= Stopping + Margin)
		{
			break;
		}
		Commit = Index;
	}
	return Commit;
}

bool AATTrafficSubsystem::IsSearchDue(FATTrafficTrain& State, float DeltaSeconds)
{
	AFGTrain* Train = State.Train.Get();
	if (!Train || !mRerouteEnabled || !Train->mAtcData.Path.IsValid())
	{
		return false;
	}
	if (State.RerouteTimer < 0.f)
	{
		// Spread the searches out over the interval.
		State.RerouteTimer = FMath::FRandRange(0.f, mSettings.RouteSearchSeconds);
	}
	State.RerouteTimer -= DeltaSeconds;
	if (!State.PlanFailure.IsEmpty())
	{
		State.RerouteTimer = FMath::Min(State.RerouteTimer, ATTuning::RouteSearchStuckSeconds);
	}
	const bool bWorse = State.SearchedArrival >= 0.0 && !IsOpen(State.SearchedArrival) && State.PlanArrival - State.SearchedArrival > ATTuning::RouteSearchLateSeconds;
	if ((State.RerouteTimer > 0.f && !bWorse) || State.RerouteCooldown > 0.f || State.Route.Num() < 3)
	{
		return false;
	}
	State.RerouteTimer = State.PlanFailure.IsEmpty() ? mSettings.RouteSearchSeconds : ATTuning::RouteSearchStuckSeconds;
	State.SearchedArrival = State.PlanArrival;
	return true;
}

void AATTrafficSubsystem::FillSippTrain(const FATTrafficTrain& State, const FATSippGraph& Graph, const TMap<const AFGTrain*, int32>& SlotOf, FATSippTrain& Out) const
{
	auto ResourceOf = [&Graph](const FResourceKey& Key)
	{
		if (Key.Crossing != INDEX_NONE)
		{
			return Key.Crossing < Graph.NumCrossings ? Graph.CrossingResource(Key.Crossing) : INDEX_NONE;
		}
		if (Key.Joint != INDEX_NONE)
		{
			return Graph.JointFoul.IsValidIndex(Key.Joint) ? Graph.JointResource(Key.Joint) : INDEX_NONE;
		}
		const int32* Track = Graph.TrackIndex.Find(Key.Track);
		return Track ? *Track : INDEX_NONE;
	};
	auto NodeOf = [&Graph](const UFGRailroadTrackConnectionComponent* Connection)
	{
		const int32* Node = Connection ? Graph.ConnectionIndex.Find(Connection) : nullptr;
		return Node ? *Node : INDEX_NONE;
	};
	// The route as far as the network copy knows it; cut short, it has no goal.
	Out.Route.Reset();
	Out.bGoal = true;
	for (const FATRouteStep& Step : State.Route)
	{
		const int32 Node = NodeOf(Step.Exit);
		if (Node == INDEX_NONE)
		{
			// A live connection the copy lacks: the network was built on since; rebuild on the next update.
			mConflictsStale |= IsValid(Step.Exit);
			Out.bGoal = false;
			break;
		}
		Out.Route.Add(Node);
	}
	Out.FirstEnd = State.Route.Num() > 0 ? State.Route[0].EndDistance - State.FrontAhead : 0.f;
	const FRouteSpeed Speed = GetRouteSpeed(State);
	Out.Length = Speed.Length;
	Out.Cruise = Speed.Cruise;
	Out.Accel = Speed.Accel;
	Out.Brake = Speed.Brake;
	if (State.FullTraction > 0.f)
	{
		Out.Climb = State.FullTraction / FMath::Max(State.Mass, 1.f);
		Out.StartClimb = Out.Climb * (mSettings.bHillHelp ? ATTuning::HillHelpMax : 1.f);
		// Helped now, or on a climb too steep for its own traction: the hill help lasts until it is over the climb, so
		// the whole plan counts on it.
		if (mSettings.bHillHelp && (State.HillBoost > 1.f || ClimbGravity * State.Grade * State.Mass > State.FullTraction * HillStartShare))
		{
			Out.Climb = Out.StartClimb;
		}
	}
	Out.Speed = State.Speed;
	Out.Horizon = GetBookingHorizon(State);
	Out.FrontZ = State.FrontZ;
	Out.RearZ = State.RearZ;
	Out.FrontZAt = State.FrontZAt;
	Out.RearZAt = State.RearZAt;
	Out.bStanding = State.Speed < StandingSpeed;
	Out.bFrontOnJunction = Out.bStanding && GetJunctionUnder(State.Train.Get(), State, 0.f) >= 0.f;
	// Ownership, the one rule the planner and the grant share: a train owns what it stands on and what it was granted
	// ahead (route steps it holds from its front on, and the switches between them). Locked: owned and not given up, which
	// is what it stands on (or its front has entered) and, while it moves, everything it was granted. Held: granted ahead
	// of a standing train, which its plan may still give up by waiting short of it. Nothing it doesn't own is locked: its
	// speed is capped so it stops within what it owns.
	TArray<FPass> Passes;
	CollectPasses(State, Passes);
	int32 HeldIndex = INDEX_NONE;
	while (HeldIndex + 1 < State.Route.Num() && HoldsTrack(State, State.Route[HeldIndex + 1].Track))
	{
		++HeldIndex;
	}
	for (const FPass& Pass : Passes)
	{
		const int32 Resource = ResourceOf(Pass.Key);
		if (Resource == INDEX_NONE)
		{
			continue;
		}
		const bool bHolds = Pass.RouteIndex != INDEX_NONE && Pass.RouteIndex <= HeldIndex
			&& (Pass.Key.Crossing == INDEX_NONE || State.ClaimedCrossings.Contains(Pass.Key.Crossing));
		if (Pass.RouteIndex == INDEX_NONE || Pass.EnterAt <= 0.f || (bHolds && !Out.bStanding))
		{
			Out.Locked.Add(Resource);
		}
		else if (bHolds)
		{
			Out.Held.Add(Resource);
		}
		if (Pass.RouteIndex == INDEX_NONE)
		{
			FATSippPass Tail;
			Tail.Resource = Resource;
			Tail.Exit = NodeOf(Pass.Exit);
			Tail.Via = NodeOf(Pass.Via);
			Tail.EnterAt = -1.f;
			Tail.ClearAt = Pass.ClearAt;
			Out.Tail.Add(Tail);
		}
	}
	// Along one line the order is fixed: a train ahead on this route comes first wherever its bookings meet this
	// route, and one behind has to pass this train before it gets to the tracks both routes share from here on.
	Out.BehindAt = -1.f;
	Out.HeldAt = -1.f;
	Out.HeldBy = INDEX_NONE;
	for (const TPair<const AFGTrain*, FATTrafficTrain*>& Pair : mStateOf)
	{
		const FATTrafficTrain& Other = *Pair.Value;
		const int32* OtherSlot = SlotOf.Find(Pair.Key);
		if (!OtherSlot || Pair.Key == State.Train.Get())
		{
			continue;
		}
		if (FrontIndexOn(State, Other) != INDEX_NONE)
		{
			Out.First.Add(*OtherSlot);
			// A standing train ahead: the plan may stop this one behind it, on track both share, but not with its body on a
			// switch or crossing (as when following it).
			const float Gap = Other.Speed < StandingSpeed ? GetGapToVehicles(State.Train.Get(), State, Other) : -1.f;
			const float Junction = Gap >= 0.f ? GetJunctionUnder(State.Train.Get(), State, Gap - GetStopDistance()) : -1.f;
			const float At = (Junction >= 0.f ? Junction : Gap) - GetStopDistance();
			if (Gap >= 0.f && At > 0.f && (Out.BehindAt < 0.f || At < Out.BehindAt))
			{
				Out.BehindAt = At;
			}
			// One that stands there for good: this one's route goes no further than up to where that train still gets.
			const float Room = Gap >= 0.f ? GetStandRoom(Other) : -1.f;
			if (Room >= 0.f && (Out.HeldAt < 0.f || Gap + Room < Out.HeldAt))
			{
				Out.HeldAt = Gap + Room;
				Out.HeldBy = *OtherSlot;
			}
			continue;
		}
		if (State.MovedAheadOf.Contains(Other.Train))
		{
			Out.MovedAheadOf.Add(*OtherSlot);
		}
		const int32 SelfAt = FrontIndexOn(Other, State);
		if (SelfAt == INDEX_NONE)
		{
			continue;
		}
		TSet<int32>& Keys = Out.Behind.FindOrAdd(*OtherSlot);
		for (const FATZone& Zone : GetZones(State.Route[0].Track))
		{
			FResourceKey CrossingKey;
			CrossingKey.Crossing = Zone.Crossing;
			Keys.Add(ResourceOf(CrossingKey));
		}
		for (int32 Step = 1; Step < State.Route.Num() && SelfAt + Step < Other.Route.Num() && Other.Route[SelfAt + Step].Track == State.Route[Step].Track; ++Step)
		{
			FResourceKey TrackKey;
			TrackKey.Track = State.Route[Step].Track;
			Keys.Add(ResourceOf(TrackKey));
			FResourceKey JointKey;
			JointKey.Joint = GetJoint(State.Route[Step - 1].Exit);
			if (JointKey.Joint != INDEX_NONE)
			{
				Keys.Add(ResourceOf(JointKey));
			}
			for (const FATZone& Zone : GetZones(State.Route[Step].Track))
			{
				FResourceKey CrossingKey;
				CrossingKey.Crossing = Zone.Crossing;
				Keys.Add(ResourceOf(CrossingKey));
			}
		}
	}
}

void AATTrafficSubsystem::StartPlanCycle(double Now, float DeltaSeconds, bool bWait)
{
	if (!mSearchGraph.IsValid())
	{
		return;
	}
	const FATSippGraph& Graph = *mSearchGraph;
	// Turns: trains the mod doesn't drive first (they only stand), docked trains by departure, then self-driving trains
	// in rank order.
	struct FTurn
	{
		FATTrafficTrain* State = nullptr;
		float Order = 0.f;
		int32 Kind = 0;
	};
	TArray<FTurn> Turns;
	TArray<FATTrafficTrain*> SelfDriving;
	TArray<FATTrafficTrain*> Probes;
	for (auto It = mLegChecks.CreateIterator(); It; ++It)
	{
		if (!It.Key().IsValid() || Now - It.Value().AskedAt > LegCheckForgetSeconds)
		{
			It.RemoveCurrent();
		}
	}
	for (const TPair<const AFGTrain*, FATTrafficTrain*>& Pair : mStateOf)
	{
		FATTrafficTrain& State = *Pair.Value;
		const AFGTrain* Train = Pair.Key;
		State.PlanRank = INDEX_NONE;
		if (State.bManaged && State.Route.Num() > 0)
		{
			if (State.LegStart < 0.0 || State.LegGoal != State.GoalStation)
			{
				State.LegStart = Now;
				State.LegGoal = State.GoalStation;
				State.MovedAheadOf.Reset();
			}
			SelfDriving.Add(&State);
			continue;
		}
		const FLegCheck* Check = mLegChecks.Find(State.Train);
		if (Check && !Check->bDone)
		{
			Probes.Add(&State);
			continue;
		}
		FTurn Turn;
		Turn.State = &State;
		if (Train->IsDocked())
		{
			Turn.Kind = 1;
			Turn.Order = State.DockedAt >= 0.0 ? State.DockedAt + GetExpectedStay(Train, State.DockStation.Get(), &State.DockRules, State.DockTransfer) - Now : 0.f;
		}
		Turns.Add(Turn);
	}
	Turns.Sort([](const FTurn& A, const FTurn& B)
	{
		if (A.Kind != B.Kind)
		{
			return A.Kind < B.Kind;
		}
		if (A.Order != B.Order)
		{
			return A.Order < B.Order;
		}
		return NameOf(A.State->Train.Get()) < NameOf(B.State->Train.Get());
	});
	RankTrains(SelfDriving);
	for (FATTrafficTrain* State : SelfDriving)
	{
		Turns.Add({State, 0.f, 2});
	}
	for (FATTrafficTrain* State : Probes)
	{
		Turns.Add({State, 0.f, 3});
	}

	const TSharedRef<FATSippCycle, ESPMode::ThreadSafe> Cycle = MakeShared<FATSippCycle, ESPMode::ThreadSafe>();
	Cycle->Graph = mSearchGraph;
	Cycle->Now = Now;
	Cycle->Headway = GetSafetyMarginSeconds();
	// Retries end by half the update interval, so the cycle is in by the next update.
	Cycle->MaxStates = FMath::RoundToInt(mSettings.PlanSearchLimit);
	TMap<const AFGTrain*, int32> SlotOf;
	for (const FTurn& Turn : Turns)
	{
		SlotOf.Add(Turn.State->Train.Get(), Cycle->Owners.Num());
		Cycle->Owners.Add(Turn.State->Train);
	}
	auto ResourceOf = [&Graph](const FResourceKey& Key)
	{
		if (Key.Crossing != INDEX_NONE)
		{
			return Key.Crossing < Graph.NumCrossings ? Graph.CrossingResource(Key.Crossing) : INDEX_NONE;
		}
		if (Key.Joint != INDEX_NONE)
		{
			return Graph.JointFoul.IsValidIndex(Key.Joint) ? Graph.JointResource(Key.Joint) : INDEX_NONE;
		}
		const int32* Track = Graph.TrackIndex.Find(Key.Track);
		return Track ? *Track : INDEX_NONE;
	};
	auto NodeOf = [&Graph](const UFGRailroadTrackConnectionComponent* Connection)
	{
		const int32* Node = Connection ? Graph.ConnectionIndex.Find(Connection) : nullptr;
		return Node ? *Node : INDEX_NONE;
	};
	// Which way trains are headed on each track (their routes, and docked trains' next legs), for the booking horizon.
	mRouteExits.Reset();
	for (const FTurn& Turn : Turns)
	{
		auto AddRoute = [this](const TArray<FATRouteStep>& Route)
		{
			for (const FATRouteStep& Step : Route)
			{
				mRouteExits.FindOrAdd(Step.Track).AddUnique(Step.Exit);
			}
		};
		AddRoute(Turn.State->Route);
		AddRoute(Turn.State->PredictedRoute);
	}
	// One source of truth (Docs/Debugging.md, "1.18.0"): a self-driving train something physically holds where it stands is
	// booked as standing there for good, like a train nobody drives, so no plan counts on it moving as its plan said. All
	// are known before any turn is filled, as the trains behind one read it (GetStandRoom).
	for (const FTurn& Turn : Turns)
	{
		FATTrafficTrain& State = *Turn.State;
		const FATTrafficTrain* Hold = Turn.Kind == 2 ? FindPhysicalHold(State) : nullptr;
		if (Hold && !State.bHeldInPlace)
		{
			AT_LOG(Verbose, TEXT("planner: %s is held where it stands by %s: planned as standing until it isn't"), *NameOf(State.Train.Get()),
				*NameOf(Hold->Train.Get()));
			State.HeldInPlaceSince = Now;
		}
		else if (!Hold && State.bHeldInPlace && State.HeldInPlaceSince >= 0.0)
		{
			mHeldSpells.Add(static_cast<float>(Now - State.HeldInPlaceSince));
			State.HeldInPlaceSince = -1.0;
		}
		State.bHeldInPlace = Hold != nullptr;
		State.HeldInPlaceBy = Hold ? Hold->Train : nullptr;
	}
	Cycle->Trains.SetNum(Turns.Num());
	for (int32 Slot = 0; Slot < Turns.Num(); ++Slot)
	{
		FATTrafficTrain& State = *Turns[Slot].State;
		FATSippTrain& Out = Cycle->Trains[Slot];
		AFGTrain* Train = State.Train.Get();
		Out.Rank = State.PlanRank;
		if (Turns[Slot].Kind == 2 && !State.bHeldInPlace)
		{
			FillSippTrain(State, Graph, SlotOf, Out);
			Out.Turn = EATSippTurn::Plan;
			Out.Kind = EATSippKind::Moving;
			Out.bRanked = true;
			Out.MinDepart = Now;
			FTrainDockingRuleSet Rules;
			const AFGRailroadTimeTable* TimeTable = Train ? Train->GetTimeTable() : nullptr;
			// A driven-to goal: it stands there until it is sent on, and its route there isn't searched again.
			const bool bDrive = State.DriveGoal.IsValid();
			Out.GoalDwell = bDrive ? ATSippNever : GetExpectedStay(Train, State.GoalStation.Get(), GetStopRules(Train, TimeTable ? TimeTable->GetCurrentStop() : INDEX_NONE, State.GoalStation.Get(), Rules), -1);
			Out.Commit = GetRouteCommit(State);
			Out.bSearch = !bDrive && IsSearchDue(State, DeltaSeconds) && Out.Commit < Out.Route.Num() - 2;
			Out.MinGainSeconds = mSettings.RerouteMinGainSeconds;
			Out.MinGainPercent = ATTuning::RerouteMinGainPercent;
			continue;
		}
		if (Turns[Slot].Kind == 3)
		{
			// The leg asked about, from where it stands, after every other train and seen by none of them.
			const FLegCheck& Check = mLegChecks.FindChecked(State.Train);
			FATTrafficTrain Leaving = State;
			Leaving.Route = Check.Route;
			Leaving.FrontAhead = Check.FrontAhead;
			Leaving.Speed = 0.f;
			IndexRoute(Leaving);
			FillSippTrain(Leaving, Graph, SlotOf, Out);
			Out.Turn = EATSippTurn::Plan;
			Out.Kind = EATSippKind::Moving;
			Out.bRanked = true;
			Out.bProbe = true;
			Out.Commit = 0;
			Out.bSearch = false;
			const bool bDocked = Train && Train->IsDocked() && State.DockedAt >= 0.0;
			Out.MinDepart = bDocked ? FMath::Max(State.DockedAt + GetExpectedStay(Train, State.DockStation.Get(), &State.DockRules, State.DockTransfer), Now) : Now;
			Out.GoalDwell = GetExpectedStay(Train, Check.To.Get(), nullptr, -1);
			continue;
		}
		if (Turns[Slot].Kind == 1)
		{
			const double Start = State.DockedAt >= 0.0 ? State.DockedAt : Now;
			const double Expected = Start + GetExpectedStay(Train, State.DockStation.Get(), &State.DockRules, State.DockTransfer);
			const double Depart = Expected >= Now + OverdueDepartSeconds ? Expected : Now + FMath::Clamp(Now - Expected, OverdueDepartSeconds, OverdueDepartMaxSeconds);
			if (State.PredictedRoute.Num() == 0 && Now - State.PredictedAt > PredictRetrySeconds && Train && Train->IsSelfDrivingEnabled())
			{
				PredictDeparture(State, Now);
			}
			if (State.PredictedRoute.Num() > 0)
			{
				// The next leg, planned like a self-driving train standing at its start until it leaves. It goes before
				// what self-driving trains have booked but don't hold yet: they plan around it at their turn, so none
				// queues where the departing train needs to pass.
				FATTrafficTrain Leaving = State;
				Leaving.Route = State.PredictedRoute;
				Leaving.FrontAhead = State.PredictedFrontAhead;
				Leaving.Speed = 0.f;
				IndexRoute(Leaving);
				FillSippTrain(Leaving, Graph, SlotOf, Out);
				Out.Turn = EATSippTurn::Plan;
				Out.Kind = EATSippKind::Predicted;
				Out.bRanked = false;
				Out.MinDepart = Depart;
				FTrainDockingRuleSet Rules;
				Out.GoalDwell = GetExpectedStay(Train, State.PredictedStation.Get(), GetStopRules(Train, State.PredictedStop, State.PredictedStation.Get(), Rules), -1);
				continue;
			}
			Out.Kind = EATSippKind::Predicted;
			Out.StandUntil = Depart;
		}
		else
		{
			Out.Kind = EATSippKind::Standing;
			Out.StandUntil = ATSippNever;
		}
		Out.Turn = EATSippTurn::Standing;
		for (const AFGBuildableRailroadTrack* Track : State.Occupied)
		{
			FResourceKey Key;
			Key.Track = Track;
			Out.Standing.Add(ResourceOf(Key));
		}
		for (const int32 Joint : State.OccupiedJoints)
		{
			FResourceKey Key;
			Key.Joint = Joint;
			Out.Standing.Add(ResourceOf(Key));
		}
		for (const int32 Crossing : State.OccupiedCrossings)
		{
			FResourceKey Key;
			Key.Crossing = Crossing;
			Out.Standing.Add(ResourceOf(Key));
		}
		Out.Standing.Remove(INDEX_NONE);
	}
	// Whom each train waited for at the end of the last cycle, for the wait chains (Docs/Debugging.md, "3.0.0"): its
	// plan's wait or what held up its failed plan, the train in its way at the grants, the train holding it where it stands.
	for (int32 Slot = 0; Slot < Turns.Num(); ++Slot)
	{
		const FATTrafficTrain& State = *Turns[Slot].State;
		for (const TWeakObjectPtr<AFGTrain>& Other : {State.PlanWaitFor, State.BlockedBy, State.HeldInPlaceBy})
		{
			const int32* OtherSlot = Other.IsValid() ? SlotOf.Find(Other.Get()) : nullptr;
			if (OtherSlot && *OtherSlot != Slot)
			{
				Cycle->Trains[Slot].WaitsFor.AddUnique(*OtherSlot);
			}
		}
	}
	// The bookings as they are: what trains later in the order keep from earlier ones until their turn.
	Cycle->Table.Init(Graph.NumResources(), Turns.Num());
	for (const TPair<FResourceKey, TArray<FBooking>>& Pair : mBookings)
	{
		const int32 Resource = ResourceOf(Pair.Key);
		if (Resource == INDEX_NONE)
		{
			continue;
		}
		for (const FBooking& Booking : Pair.Value)
		{
			const int32* Slot = SlotOf.Find(Booking.Owner);
			if (!Slot)
			{
				continue;
			}
			FATSippBooking Copy;
			Copy.Owner = *Slot;
			Copy.Enter = Booking.Enter;
			Copy.Clear = IsOpen(Booking.Clear) ? ATSippNever : Booking.Clear;
			Copy.Exit = NodeOf(Booking.Exit);
			Copy.Via = NodeOf(Booking.Via);
			Copy.Kind = static_cast<EATSippKind>(Booking.Kind);
			Copy.bLocked = Booking.bLocked;
			Copy.bHeld = Booking.bHeld;
			Copy.bCommitted = Booking.bCommitted;
			// Ownership as it is now, known to every turn from the start: what a train was granted since its last plan
			// counts for the trains planned before it too.
			const FATSippTrain& Booker = Cycle->Trains[*Slot];
			if (Booker.Turn == EATSippTurn::Plan && Booker.Kind == EATSippKind::Moving)
			{
				Copy.bLocked = Copy.bLocked || Booker.Locked.Contains(Resource);
				Copy.bHeld = !Copy.bLocked && (Copy.bHeld || Booker.Held.Contains(Resource));
			}
			Cycle->Table.Add(Resource, Copy);
		}
	}
	mCycle = Cycle;
	if (bWait)
	{
		ATSipp::Run(*Cycle);
		ApplyPlanCycle();
		return;
	}
	ATSipp::Launch(Cycle);
}

void AATTrafficSubsystem::ApplyPlanCycle()
{
	const TSharedPtr<FATSippCycle, ESPMode::ThreadSafe> Cycle = MoveTemp(mCycle);
	mCycle.Reset();
	if (!Cycle.IsValid() || !Cycle->Graph.IsValid())
	{
		return;
	}
	const FATSippGraph& Graph = *Cycle->Graph;
	++mCycles;
	mCycleMilliseconds += Cycle->Milliseconds;
	mLastCycleMs = Cycle->Milliseconds;
	// The cycle's bookings replace all others.
	mBookings.Reset();
	mOwnerBookings.Reset();
	for (int32 Resource = 0; Resource < Cycle->Table.ByResource.Num(); ++Resource)
	{
		FResourceKey Key;
		if (Resource < Graph.Length.Num())
		{
			Key.Track = Graph.Tracks[Resource];
		}
		else if (Graph.IsJoint(Resource))
		{
			Key.Joint = Resource - Graph.Length.Num();
		}
		else
		{
			Key.Crossing = Resource - Graph.CrossingResource(0);
		}
		for (const FATSippBooking& Booking : Cycle->Table.ByResource[Resource])
		{
			const AFGTrain* Booker = Cycle->Owners.IsValidIndex(Booking.Owner) ? Cycle->Owners[Booking.Owner].Get() : nullptr;
			if (!Booker)
			{
				continue;
			}
			FBooking Copy;
			Copy.Owner = Booker;
			Copy.Enter = Booking.Enter;
			Copy.Clear = Booking.Clear;
			Copy.Exit = Graph.Connections.IsValidIndex(Booking.Exit) ? Graph.Connections[Booking.Exit].Get() : nullptr;
			Copy.Via = Graph.Connections.IsValidIndex(Booking.Via) ? Graph.Connections[Booking.Via].Get() : nullptr;
			Copy.Kind = static_cast<EBookingKind>(Booking.Kind);
			Copy.bLocked = Booking.bLocked;
			Copy.bHeld = Booking.bHeld;
			Copy.bCommitted = Booking.bCommitted;
			mBookings.FindOrAdd(Key).Add(Copy);
			FOwnerBookings& Own = mOwnerBookings.FindOrAdd(FObjectKey(Booker));
			Own.Owner = Booker;
			Own.Keys.Add(Key);
		}
	}
	// A train moved up after a failed plan is planned before the train in its way from the next cycle on, for the rest
	// of its leg.
	for (const TPair<int32, int32>& Move : Cycle->Reordered)
	{
		FATTrafficTrain* Moved = mTrains.Find(Cycle->Owners[Move.Key]);
		FATTrafficTrain* Passed = mTrains.Find(Cycle->Owners[Move.Value]);
		if (!Moved || !Passed)
		{
			continue;
		}
		Moved->LegStart = FMath::Min(Moved->LegStart, Passed->LegStart - 0.001);
		Moved->MovedAheadOf.Add(Passed->Train);
		++mPlanReorders;
		AT_LOG(Log, TEXT("planner: %s is planned before %s from now on: its plan found no way past %s's booking"), *NameOf(Moved->Train.Get()),
			*NameOf(Passed->Train.Get()), *NameOf(Passed->Train.Get()));
	}
	for (int32 Slot = 0; Slot < Cycle->Trains.Num(); ++Slot)
	{
		const FATSippTrain& Input = Cycle->Trains[Slot];
		FATTrafficTrain* State = mTrains.Find(Cycle->Owners[Slot]);
		if (State && Input.bProbe)
		{
			if (FLegCheck* Check = mLegChecks.Find(State->Train))
			{
				const FATSippResult& Result = Cycle->Results[Slot];
				Check->bDone = true;
				Check->Arrival = Result.bPlanned && !Result.bFailed ? Result.Arrival : ATSippNever;
				Check->Reason = !Result.bPlanned ? FString(TEXT("not planned"))
					: !Result.bFailed ? FString()
					: Result.BlockedAt != INDEX_NONE ? FString::Printf(TEXT("no way on past %s for %s"), *CycleResourceName(Graph, Result.BlockedAt), *NameOf(Cycle->Owners.IsValidIndex(Result.BlockedBy) ? Cycle->Owners[Result.BlockedBy].Get() : nullptr))
					: FString(TEXT("no way to it"));
				AT_LOG(Verbose, TEXT("planner: leg check for %s to %s: %s"), *NameOf(State->Train.Get()), *StationName(Check->To.Get()),
					Check->Reason.IsEmpty() ? *FString::Printf(TEXT("arrives in %.0f s"), Check->Arrival - Cycle->Now) : *Check->Reason);
			}
			continue;
		}
		if (State && Input.Turn == EATSippTurn::Plan && Input.Kind == EATSippKind::Predicted)
		{
			const FATSippResult& Result = Cycle->Results[Slot];
			State->PredictedArrival = Result.bPlanned && !Result.bFailed ? Result.Arrival : ATSippNever;
		}
		if (State && Input.Kind == EATSippKind::Moving)
		{
			State->PlanRank = Input.Rank;
		}
		if (State && State->bManaged && Input.Turn == EATSippTurn::Plan && Input.Kind == EATSippKind::Moving && Cycle->Results[Slot].bPlanned)
		{
			ApplyPlan(*State, *Cycle, Slot);
		}
		else if (State && State->bManaged && State->bHeldInPlace && Input.Turn == EATSippTurn::Standing)
		{
			// Held where it stands: no slot anywhere ahead until it is planned again; it waits for what holds it.
			State->bHasPlan = false;
			State->PlanTrackEnter.Reset();
			State->PlanJointEnter.Reset();
			State->PlanTrackLocked.Reset();
			State->PlanJointLocked.Reset();
			State->PlanCrossingEnter.Reset();
			State->PlanCrossingLocked.Reset();
			State->PlanDepart = -1.0;
			State->bPlanWaitHere = false;
			State->PlanWaitExit = nullptr;
			State->PlanWaitFor = State->HeldInPlaceBy;
			State->PlanFailedSince = -1.0;
			State->PlanFailure.Reset();
		}
	}
}

void AATTrafficSubsystem::ApplyPlan(FATTrafficTrain& State, const FATSippCycle& Cycle, int32 Slot)
{
	const FATSippGraph& Graph = *Cycle.Graph;
	const FATSippResult& Result = Cycle.Results[Slot];
	const double Now = Cycle.Now;
	AFGTrain* Train = State.Train.Get();
	auto TrainOf = [&Cycle](int32 Index) -> AFGTrain* { return Cycle.Owners.IsValidIndex(Index) ? Cycle.Owners[Index].Get() : nullptr; };
	auto Name = [&Graph](int32 Resource)
	{
		return Graph.Length.IsValidIndex(Resource) ? ResourceName(Graph.Tracks[Resource], INDEX_NONE)
			: Graph.IsJoint(Resource) ? ResourceName(nullptr, Resource - Graph.Length.Num()) : ResourceName(nullptr, INDEX_NONE, Resource - Graph.CrossingResource(0));
	};
	if (Result.bRerouted)
	{
		ApplyReroute(State, Cycle, Slot);
	}
	else if (Result.SearchStates > 0 && (Result.bFailed || IsOpen(Result.Arrival)) && Now - State.SearchNoneLoggedAt >= SearchNoneLogSeconds)
	{
		State.SearchNoneLoggedAt = Now;
		// Why: the booking that ended the attempt that got furthest, the state limit, and the waits the routes tried needed
		// where the train may not stand (Docs/Debugging.md, "1.16.1").
		FString Why = Result.SearchBlockedBy != INDEX_NONE
			? FString::Printf(TEXT("got furthest up to %s's booking on %s"), *NameOf(TrainOf(Result.SearchBlockedBy)), *Name(Result.SearchBlockedAt))
			: TEXT("no booking named");
		if (Result.bSearchOutOfRoom)
		{
			Why += TEXT(", stopped at its state limit");
		}
		Why += FString::Printf(TEXT("; waits it may not make: %d on a junction, %d where a train is booked"), Result.SearchRefusedJunction, Result.SearchRefusedBooked);
		AT_LOG(Verbose, TEXT("planner: %s searched for another route to its goal, as its plan %s: none found (%d states, %.2f ms on a worker): %s"),
			*NameOf(State.Train.Get()), Result.bFailed ? TEXT("finds no way") : TEXT("never gets there"), Result.SearchStates, Result.SearchMilliseconds, *Why);
	}
	++mPlans;
	State.bHasPlan = true;
	State.PlanTrackEnter.Reset();
	State.PlanJointEnter.Reset();
	State.PlanTrackLocked.Reset();
	State.PlanJointLocked.Reset();
	State.PlanCrossingEnter.Reset();
	State.PlanCrossingLocked.Reset();
	// Per place the next pass along the route, as the route index and the grant take it: a route over the same place
	// twice gets the later pass once the train is past the first. Passes come in route order.
	TSet<int32> Passed;
	for (const FATSippPass& Pass : Result.Passes)
	{
		if (Pass.Step == INDEX_NONE)
		{
			continue;
		}
		bool bSeen = false;
		Passed.Add(Pass.Resource, &bSeen);
		if (bSeen || IsOpen(Pass.Enter))
		{
			continue;
		}
		if (Graph.Length.IsValidIndex(Pass.Resource))
		{
			State.PlanTrackEnter.Add(Graph.Tracks[Pass.Resource], Pass.Enter);
			if (Pass.bLocked)
			{
				State.PlanTrackLocked.Add(Graph.Tracks[Pass.Resource]);
			}
		}
		else if (!Graph.IsJoint(Pass.Resource))
		{
			const int32 Crossing = Pass.Resource - Graph.CrossingResource(0);
			State.PlanCrossingEnter.Add(Crossing, Pass.Enter);
			if (Pass.bLocked)
			{
				State.PlanCrossingLocked.Add(Crossing);
			}
		}
		else
		{
			const int32 Joint = Pass.Resource - Graph.Length.Num();
			State.PlanJointEnter.Add(Joint, Pass.Enter);
			if (Pass.bLocked)
			{
				State.PlanJointLocked.Add(Joint);
			}
		}
	}
	const bool bWaits = Result.bWaits;
	State.bPlanWaitHere = bWaits && Result.WaitStep < 0;
	State.PlanWaitExit = bWaits && Result.Route.IsValidIndex(Result.WaitStep) ? Graph.Connections[Result.Route[Result.WaitStep]] : TWeakObjectPtr<UFGRailroadTrackConnectionComponent>();
	State.PlanWaitShort = Result.WaitShort;
	State.PlanDepart = bWaits ? Result.WaitUntil : -1.0;
	// The train it waits for: its plan's wait, else what held up a plan that found no way, else (failing on with none
	// named) the one it was held up by before, so a cycle of waits stays visible to the stall walk.
	AFGTrain* WaitFor = TrainOf(Result.WaitFor != INDEX_NONE ? Result.WaitFor : Result.bFailed ? Result.BlockedBy : INDEX_NONE);
	State.PlanWaitFor = WaitFor ? TWeakObjectPtr<AFGTrain>(WaitFor) : Result.bFailed && !State.PlanFailure.IsEmpty() ? State.PlanWaitFor : TWeakObjectPtr<AFGTrain>();
	State.PlanArrival = Result.bFailed ? OpenTime : Result.Arrival;
	State.PlanStandKind = Result.bFailed ? Result.StandKind : 0;
	if (State.SearchedArrival < 0.0 && !IsOpen(State.PlanArrival))
	{
		State.SearchedArrival = State.PlanArrival;
	}
	mPlanWaits += bWaits ? 1 : 0;

	FString Failure;
	State.PlanBlockedTrack = nullptr;
	State.PlanBlockedJoint = INDEX_NONE;
	State.PlanBlockedCrossing = INDEX_NONE;
	if (Result.bFailed && Result.BlockedAt != INDEX_NONE)
	{
		if (Graph.Length.IsValidIndex(Result.BlockedAt))
		{
			State.PlanBlockedTrack = Graph.Tracks[Result.BlockedAt];
		}
		else if (Graph.IsJoint(Result.BlockedAt))
		{
			State.PlanBlockedJoint = Result.BlockedAt - Graph.Length.Num();
		}
		else
		{
			State.PlanBlockedCrossing = Result.BlockedAt - Graph.CrossingResource(0);
		}
	}
	if (Result.bFailed)
	{
		// With no train in the way named: why the search ended.
		const FATSippTrain& Input = Cycle.Trains[Slot];
		const bool bTooClose = !Input.bStanding && Result.StandStep < 0 && Result.RejectedMotion > 0 && !Result.bOutOfRoom;
		const FString Why = !Input.bGoal ? FString(TEXT("its route runs past the network copy"))
			: bTooClose ? FString(TEXT("it is too close to its next stop to stop there at its normal braking (its timetable changed while it drove)"))
			: Result.bOutOfRoom ? FString::Printf(TEXT("the search ran out of room (%d states over its departures) with no train named"), Result.States)
			: FString::Printf(TEXT("no move on from route step %d"), Result.StandStep);
		Failure = Result.BlockedAt != INDEX_NONE ? FString::Printf(TEXT("no way on past %s for %s"), *Name(Result.BlockedAt), *NameOf(TrainOf(Result.BlockedBy)))
			: FString::Printf(TEXT("no way to its goal: %s"), *Why);
	}
	mPlanStoodInWay += Result.bFailed && Result.StandKind >= 3 ? 1 : 0;
	mPlanStoodOnRoute += Result.bFailed && Result.StandKind == 2 ? 1 : 0;
	const bool bNoStopInReach = Result.bFailed && !Cycle.Trains[Slot].bStanding && Result.StandStep < 0 && Result.RejectedMotion > 0 && !Result.bOutOfRoom;
	if (bNoStopInReach)
	{
		++mPlanTooClose;
	}
	else if (Result.bFailed && !Cycle.Trains.IsValidIndex(Result.BlockedBy))
	{
		++mPlanUnnamed;
		mPlanOutOfRoom += Result.bOutOfRoom ? 1 : 0;
	}
	// Failing for long: what holds it up, why it isn't moved up before that train, and who is booked next on what it
	// stands on (Docs/Debugging.md, "1.13.3").
	State.PlanFailedSince = !Result.bFailed ? -1.0 : State.PlanFailedSince < 0.0 ? Now : State.PlanFailedSince;
	if (Result.bFailed && Now - State.PlanFailedSince >= StuckPlanSeconds && Now - State.StuckPlanLoggedAt >= StuckPlanSeconds)
	{
		State.StuckPlanLoggedAt = Now;
		const FATSippTrain& Input = Cycle.Trains[Slot];
		auto KindName = [](EATSippKind Kind) { return Kind == EATSippKind::Moving ? TEXT("driving") : Kind == EATSippKind::Predicted ? TEXT("docked") : TEXT("not driven"); };
		auto TimeText = [Now](double T) { return IsOpen(T) ? FString(TEXT("never")) : FString::Printf(TEXT("%+.0f s"), T - Now); };
		FString By = TEXT("no train named");
		if (Cycle.Trains.IsValidIndex(Result.BlockedBy))
		{
			const FATSippTrain& Other = Cycle.Trains[Result.BlockedBy];
			const TCHAR* NotUp = !Result.bBlockedByRank ? TEXT("its booking counts whatever the order")
				: Other.Kind != EATSippKind::Moving ? TEXT("that train isn't driving")
				: Input.First.Contains(Result.BlockedBy) ? TEXT("that train goes first anyway (ahead on its route)")
				: Other.MovedAheadOf.Contains(Slot) ? TEXT("that train was moved up before it this leg")
				: Cycle.Reordered.Contains(TPair<int32, int32>(Slot, Result.BlockedBy)) ? TEXT("moved up before it from the next cycle")
				: TEXT("another train was moved up this cycle, or one between them goes first");
			By = FString::Printf(TEXT("%s (%s, rank %d) on %s: not moved up, %s"), *NameOf(TrainOf(Result.BlockedBy)), KindName(Other.Kind), Other.Rank,
				Result.BlockedAt != INDEX_NONE ? *Name(Result.BlockedAt) : TEXT("an unknown place"), NotUp);
		}
		FString Places;
		int32 Listed = 0;
		for (const int32 Resource : Input.Locked)
		{
			if (Listed++ >= 12 || !Cycle.Table.ByResource.IsValidIndex(Resource))
			{
				break;
			}
			FString Others;
			int32 Shown = 0;
			int32 Hidden = 0;
			for (const FATSippBooking& Booking : Cycle.Table.ByResource[Resource])
			{
				if (Booking.Owner == Slot || !Cycle.Trains.IsValidIndex(Booking.Owner))
				{
					continue;
				}
				if (Shown >= WaitDumpBookings)
				{
					++Hidden;
					continue;
				}
				++Shown;
				Others += FString::Printf(TEXT("%s%s (%s, rank %d) %s to %s%s%s%s"), Others.IsEmpty() ? TEXT("") : TEXT(", "), *NameOf(TrainOf(Booking.Owner)),
					KindName(Booking.Kind), Cycle.Trains[Booking.Owner].Rank, *TimeText(Booking.Enter), *TimeText(Booking.Clear), Booking.bLocked ? TEXT(" locked") : TEXT(""),
					Booking.bHeld ? TEXT(" held") : TEXT(""), Booking.bCommitted ? TEXT(" committed") : TEXT(""));
			}
			if (Hidden > 0)
			{
				Others += FString::Printf(TEXT(" and %d more"), Hidden);
			}
			Places += FString::Printf(TEXT("%s%s: %s"), Places.IsEmpty() ? TEXT("") : TEXT("; "), *Name(Resource), Others.IsEmpty() ? TEXT("nobody else") : *Others);
		}
		AT_LOG(Log, TEXT("planner: STUCKPLAN %s: its plans have failed for %.0f s (rank %d, %s, %d states%s, %d tail windows missed, stands at route step %d); held up by %s; what it stands on and who else is booked there: %s"),
			*NameOf(Train), Now - State.PlanFailedSince, Input.Rank, Input.bStanding ? TEXT("standing") : TEXT("moving"), Result.States, Result.bOutOfRoom ? TEXT(", out of room") : TEXT(""),
			Result.RejectedTail, Result.StandStep, *By,
			Places.IsEmpty() ? TEXT("nothing") : *Places);
	}
	if (Failure != State.PlanFailure)
	{
		if (!Failure.IsEmpty())
		{
			++mPlanFailures;
			// Docs/Debugging.md, "3.0.0".
			static const TCHAR* const Stands[] = { TEXT("at its goal"), TEXT("at its furthest stop in nobody's way"),
				TEXT("at its furthest stop off the routes of the trains it waits for, but on the route of a train that goes elsewhere (none off such routes in reach)"),
				TEXT("at its furthest stop clear of switches and crossings, with no stop off the routes of the trains it waits for in reach"),
				TEXT("where it is, with no stop off the routes of the trains it waits for in reach"),
				TEXT("at its furthest stop, with no stop clear of switches and crossings in reach"), TEXT("as far as it gets") };
			const FString OnRoute = Result.StandOnRouteOf != INDEX_NONE ? FString::Printf(TEXT(" (on the route of %s)"), *NameOf(TrainOf(Result.StandOnRouteOf))) : FString();
			AT_LOG(Verbose, TEXT("planner: %s: %s; it stands %s%s until that train has passed (%d states; left out: %d moves out of its reach, %d tail windows missed, %d stays at the goal that don't fit, %d moves it would stall on a climb, %d waits across a junction)"),
				*NameOf(Train), *Failure, Stands[FMath::Clamp(Result.StandKind, 0, 6)], *OnRoute, Result.States, Result.RejectedMotion, Result.RejectedTail, Result.RejectedStay, Result.RejectedClimb, Result.RejectedJunction);
		}
		State.PlanFailure = Failure;
	}
	const FString Committed = Result.CommittedWith != INDEX_NONE ? FString::Printf(TEXT("%s at %s"), *NameOf(TrainOf(Result.CommittedWith)), *Name(Result.CommittedAt)) : FString();
	if (Committed != State.PlanCommitted)
	{
		// Trains passing through a deadlock run into others on purpose.
		if (!Committed.IsEmpty() && State.GhostUntil < 0.0)
		{
			++mPlanCommitted;
			// How each train stands to the place now: on it, holding it from its grant, its speed.
			auto Relation = [this, &Graph, &Result](const FATTrafficTrain* Of)
			{
				if (!Of)
				{
					return FString(TEXT("gone"));
				}
				const int32 Resource = Result.CommittedAt;
				bool bOn = false;
				bool bHolds = false;
				if (Graph.Length.IsValidIndex(Resource))
				{
					AFGBuildableRailroadTrack* Track = const_cast<AFGBuildableRailroadTrack*>(Graph.Tracks[Resource]);
					bOn = Of->Occupied.Contains(Track);
					bHolds = HoldsTrack(*Of, Track);
				}
				else if (Graph.IsJoint(Resource))
				{
					const int32 Joint = Resource - Graph.Length.Num();
					bOn = Of->OccupiedJoints.Contains(Joint);
					bHolds = HoldsJoint(*Of, Joint);
				}
				else
				{
					const int32 Crossing = Resource - Graph.CrossingResource(0);
					bOn = Of->OccupiedCrossings.Contains(Crossing);
					bHolds = HoldsCrossing(*Of, Crossing);
				}
				return FString::Printf(TEXT("%s, %s, %s, %.0f km/h"), bOn ? TEXT("on it") : TEXT("not on it"), bHolds ? TEXT("holds it") : TEXT("doesn't hold it"),
					Of->bManaged ? TEXT("driving") : TEXT("not driven"), Of->Speed * 0.036f);
			};
			FATTrafficTrain* const* Other = mStateOf.Find(TrainOf(Result.CommittedWith));
			AT_LOG(Warning, TEXT("planner: CHECK FAILED: %s owns %s, and its plan there doesn't fit %s's booking: %s; now this one: %s; that one: %s"), *NameOf(Train),
				*Name(Result.CommittedAt), *NameOf(TrainOf(Result.CommittedWith)), *Result.CommittedDetail, *Relation(&State), *Relation(Other ? *Other : nullptr));
		}
		State.PlanCommitted = Committed;
	}
	State.PlanNote = FString::Printf(TEXT("at its goal in %s"), *SecondsText(State.PlanArrival - Now));
	if (bWaits)
	{
		const FString Where = State.bPlanWaitHere ? FString(TEXT("where it stands"))
			: FString::Printf(TEXT("at the end of %s"), *Name(Graph.TrackOf[Result.Route[Result.WaitStep]]));
		State.PlanNote += FString::Printf(TEXT(", plan waits %s for %s until %s from now"), *Where, *NameOf(TrainOf(Result.WaitFor)), *SecondsText(Result.WaitUntil - Now));
	}
}

void AATTrafficSubsystem::ApplyReroute(FATTrafficTrain& State, const FATSippCycle& Cycle, int32 Slot)
{
	AFGTrain* Train = State.Train.Get();
	const FATSippGraph& Graph = *Cycle.Graph;
	const FATSippTrain& Input = Cycle.Trains[Slot];
	const FATSippResult& Result = Cycle.Results[Slot];
	if (!Train || !Train->mAtcData.Path.IsValid() || !Input.Route.IsValidIndex(Input.Commit))
	{
		return;
	}
	// Only while the train is still on the route planned from, and can still change it after the planned commit.
	const UFGRailroadTrackConnectionComponent* CommitExit = Graph.Connections[Input.Route[Input.Commit]].Get();
	int32 Commit = INDEX_NONE;
	for (int32 Index = 0; Index < State.Route.Num() && Commit == INDEX_NONE; ++Index)
	{
		Commit = State.Route[Index].Exit == CommitExit ? Index : INDEX_NONE;
	}
	if (Commit == INDEX_NONE || Commit < GetRouteCommit(State) || State.Route.Num() - Commit != Input.Route.Num() - Input.Commit)
	{
		return;
	}
	for (int32 Index = 1; Commit + Index < State.Route.Num(); ++Index)
	{
		if (State.Route[Commit + Index].Exit != Graph.Connections[Input.Route[Input.Commit + Index]].Get())
		{
			return;
		}
	}
	TArray<UFGRailroadTrackConnectionComponent*> Connections;
	for (int32 Index = 0; Index <= Commit; ++Index)
	{
		Connections.Add(State.Route[Index].Exit);
	}
	for (int32 Index = Input.Commit + 1; Index < Result.Route.Num(); ++Index)
	{
		UFGRailroadTrackConnectionComponent* Connection = Graph.Connections[Result.Route[Index]].Get();
		if (!Connection || !Connection->GetTrack())
		{
			return;
		}
		Connections.Add(Connection);
	}
	UFGRailroadTrackConnectionComponent* Goal = Connections.Last();
	const FRailroadPathSharedPtr Path = FATRouter::BuildPath(Connections, Train->mAtcData.Path->Station.Get());
	const bool bApplied = FATRouter::ApplyPath(Train, Path, Goal);
	++State.Reroutes;
	++mPlanReroutes;
	State.RerouteCooldown = ATTuning::RerouteHoldSeconds;
	State.SearchedArrival = -1.0;
	AT_LOG(Log, TEXT("planner: %s rerouted after %s: %s -> %.0f s to its goal, %d -> %d tracks, applied %s (route search: %d states, %.2f ms on a worker)"),
		*NameOf(Train), *ResourceName(State.Route[Commit].Track, INDEX_NONE), IsOpen(Result.OldArrival) ? TEXT("no way") : *FString::Printf(TEXT("%.0f s"), Result.OldArrival - Cycle.Now),
		Result.Arrival - Cycle.Now, Input.Route.Num() - Input.Commit - 1, Result.Route.Num() - Input.Commit - 1, bApplied ? TEXT("yes") : TEXT("NO"), Result.SearchStates,
		Result.SearchMilliseconds);
	if (!bApplied)
	{
		return;
	}
	// The route as the new path has it, until the next update reads it from the train; the path starts at the first step.
	TArray<FATRouteStep> Route;
	for (int32 Index = 0; Index <= Commit; ++Index)
	{
		Route.Add(State.Route[Index]);
	}
	float Distance = State.Route[Commit].EndDistance;
	for (int32 Index = Commit + 1; Index < Connections.Num(); ++Index)
	{
		AFGBuildableRailroadTrack* Track = Connections[Index]->GetTrack();
		Distance += Track->GetLength();
		Route.Add({Track, Connections[Index], Distance});
	}
	State.Route = MoveTemp(Route);
	State.RouteHashSteps = -1;
	State.RoutePath = Train->mAtcData.Path.Get();
	State.RouteFirstSegment = 0;
	IndexRoute(State);
}

void AATTrafficSubsystem::UpdatePlannedTraffic(float DeltaSeconds)
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	const double Begin = FPlatformTime::Seconds();
	const double Now = World->GetTimeSeconds();
	if (mCycle.IsValid() && mCycle->bDone.load(std::memory_order_acquire))
	{
		ApplyPlanCycle();
	}
	const double Applied = FPlatformTime::Seconds();
	mTimeApply += Applied - Begin;

	mStateOf.Reset();
	TSet<FObjectKey> Present;
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		if (AFGTrain* Train = Pair.Value.Train.Get())
		{
			mStateOf.Add(Train, &Pair.Value);
			Present.Add(FObjectKey(Train));
		}
	}
	IndexHolders();
	// Bookings of trains that are gone.
	TArray<const AFGTrain*> Gone;
	for (const TPair<FObjectKey, FOwnerBookings>& Pair : mOwnerBookings)
	{
		if (!Present.Contains(Pair.Key))
		{
			Gone.Add(Pair.Value.Owner);
		}
	}
	for (const AFGTrain* Booker : Gone)
	{
		RemoveBookings(Booker);
	}

	// Movement authority from the bookings, in planning order.
	TArray<FATTrafficTrain*> Driving;
	for (const TPair<const AFGTrain*, FATTrafficTrain*>& Pair : mStateOf)
	{
		if (Pair.Value->bManaged && Pair.Value->Route.Num() > 0)
		{
			Driving.Add(Pair.Value);
		}
	}
	// Before the first cycle is in, no train would be given track: the first one is planned at once, on this thread.
	if (!mPlannedOnce && Driving.ContainsByPredicate([](const FATTrafficTrain* State) { return !State->bHasPlan; }))
	{
		mPlannedOnce = true;
		mCycle.Reset();
		StartPlanCycle(Now, mSinceCycle + DeltaSeconds, true);
		mSinceCycle = 0.f;
	}
	Driving.Sort([](const FATTrafficTrain& A, const FATTrafficTrain& B)
	{
		return static_cast<uint32>(A.PlanRank) < static_cast<uint32>(B.PlanRank);
	});
	const double Granting = FPlatformTime::Seconds();
	for (FATTrafficTrain* State : Driving)
	{
		GrantFromPlan(*State, Now);
		AddHolders(*State);
	}
	const double Granted = FPlatformTime::Seconds();
	mTimeGrant += Granted - Granting;
	CheckConflicts(Driving, Now);
	mTimeChecks += FPlatformTime::Seconds() - Granted;
	if (Now >= mWaitDumpAt)
	{
		mWaitDumpAt = Now + WaitDumpInterval;
		TMap<FObjectKey, TPair<FString, double>> Dumped;
		for (const FATTrafficTrain* State : Driving)
		{
			if (State->WaitingSeconds <= WaitDumpSeconds)
			{
				continue;
			}
			const FObjectKey Key(State->Train.Get());
			const TPair<FString, double>* Last = mWaitDumped.Find(Key);
			if (!Last || Last->Key != State->BlockedKey || Now - Last->Value >= WaitDumpRepeatSeconds)
			{
				LogWaitDump(*State, Now);
				Dumped.Add(Key, {State->BlockedKey, Now});
			}
			else
			{
				Dumped.Add(Key, *Last);
			}
		}
		mWaitDumped = MoveTemp(Dumped);
	}

	// The next planning cycle, once the last one is in.
	mSinceCycle += DeltaSeconds;
	if (!mCycle.IsValid())
	{
		const double Starting = FPlatformTime::Seconds();
		StartPlanCycle(Now, mSinceCycle, false);
		mTimeStart += FPlatformTime::Seconds() - Starting;
		mSinceCycle = 0.f;
	}
	else
	{
		++mCyclesLate;
	}
	mHoldersValid = false;

	++mPlanUpdates;
	const double Took = FPlatformTime::Seconds() - Begin;
	mPlanSeconds += Took;
	if (Took > SlowUpdateSeconds && Now >= mPlanSlowLoggedAt + SlowLogSeconds)
	{
		AT_LOG(Warning, TEXT("planner: an update took %.1f ms (%d trains)"), Took * 1000.0, mStateOf.Num());
		mPlanSlowLoggedAt = Now;
	}
	if (Now >= mPlanSummaryAt)
	{
		int32 Bookings = 0;
		for (const TPair<FResourceKey, TArray<FBooking>>& Pair : mBookings)
		{
			Bookings += Pair.Value.Num();
		}
		int32 HeldNow = 0;
		for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			HeldNow += Pair.Value.bHeldInPlace ? 1 : 0;
		}
		AT_LOG(Log, TEXT("planner: %d trains held where they stand now"), HeldNow);
		// Junction flow (Docs/Debugging.md, "3.4.0").
		auto Quantile = [](TArray<float>& Values, float Share) { return Values.Num() > 0 ? Values[FMath::Min(FMath::FloorToInt(Values.Num() * Share), Values.Num() - 1)] : 0.f; };
		mHandoverGaps.Sort();
		mHandoverSpeeds.Sort();
		mHeldSpells.Sort();
		AT_LOG(Log, TEXT("planner: junction flow, last %.0f s: %d handovers (a train onto a switch or crossing zone another left within %.0f s): gap median %.1f s, p90 %.1f s; speed onto it median %.0f km/h, %d of them had stood within %.0f s; %d held-in-place spells ended, median %.1f s, p90 %.1f s; %d bookings passed over as their trains had passed; inside junction groups %d refusals keeping the plan's order, %d orders given up for a train waiting on this one; %d grants past a train clearing in time, %d CLEAR IN TIME MISSED"),
			PlanSummarySeconds, mHandoverGaps.Num(), HandoverWindowSeconds, Quantile(mHandoverGaps, 0.5f), Quantile(mHandoverGaps, 0.9f), Quantile(mHandoverSpeeds, 0.5f) * 0.036f, mHandoverStood,
			HandoverStoodSeconds, mHeldSpells.Num(), Quantile(mHeldSpells, 0.5f), Quantile(mHeldSpells, 0.9f), mPassedBookings, mGroupOrderWaits, mGroupOrderYields, mClearInTimeGrants, mClearMisses);
		mPullOuts.Sort();
		AT_LOG(Log, TEXT("planner: departures, last %.0f s: %d trains pulled out; stood after undocking median %.1f s, p90 %.1f s, longest %.1f s"),
			PlanSummarySeconds, mPullOuts.Num(), Quantile(mPullOuts, 0.5f), Quantile(mPullOuts, 0.9f), mPullOuts.Num() > 0 ? mPullOuts.Last() : 0.f);
		mPullOuts.Reset();
		// Game-thread time by part (Docs/Debugging.md, "3.5.0").
		const double Seconds = PlanSummarySeconds;
		AT_LOG(Log, TEXT("planner: game thread, last %.0f s, ms per second: reading trains %.2f, applying plans %.2f, grants %.2f, checks %.2f, starting a cycle %.2f, after the planner %.2f; control hook in AATControlSubsystem's line"),
			Seconds, mTimeRead * 1000.0 / Seconds, mTimeApply * 1000.0 / Seconds, mTimeGrant * 1000.0 / Seconds, mTimeChecks * 1000.0 / Seconds, mTimeStart * 1000.0 / Seconds,
			mTimeAfter * 1000.0 / Seconds);
		mTimeRead = mTimeApply = mTimeGrant = mTimeChecks = mTimeStart = mTimeAfter = 0.0;
		for (auto It = mLoggedConflicts.CreateIterator(); It; ++It)
		{
			if (Now - It.Value().At > ConflictForgetSeconds)
			{
				It.RemoveCurrent();
			}
		}
		mHandoverGaps.Reset();
		mHandoverSpeeds.Reset();
		mHeldSpells.Reset();
		mHandoverStood = mPassedBookings = mGroupOrderWaits = mGroupOrderYields = mClearInTimeGrants = mClearMisses = 0;
		AT_LOG(Log, TEXT("planner: last %.0f s: %d trains (%d driving), %d bookings now, %.2f ms per update; %d cycles, %.1f ms each on a worker, %d updates waited for one, %d trains moved up after a failed plan; %d plans, %d with a wait, %d failed, %d failed plans naming no train (%d out of room), %d too close to a new stop to stop, %d with no stop off the routes of the trains they wait for in reach, %d on the route of a train going elsewhere, %d committed conflicts, %d reroutes, %d departures predicted"),
			PlanSummarySeconds, mStateOf.Num(), Driving.Num(), Bookings, mPlanUpdates > 0 ? mPlanSeconds * 1000.0 / mPlanUpdates : 0.0, mCycles,
			mCycles > 0 ? mCycleMilliseconds / mCycles : 0.0, mCyclesLate, mPlanReorders, mPlans, mPlanWaits, mPlanFailures, mPlanUnnamed, mPlanOutOfRoom, mPlanTooClose, mPlanStoodInWay, mPlanStoodOnRoute, mPlanCommitted,
			mPlanReroutes, mPlanPredictions);
		mPlans = mPlanWaits = mPlanFailures = mPlanUnnamed = mPlanOutOfRoom = mPlanTooClose = mPlanStoodInWay = mPlanStoodOnRoute = mPlanCommitted = mPlanReroutes = mPlanPredictions = mPlanUpdates = mCycles = mCyclesLate = mPlanReorders = 0;
		mCycleMilliseconds = 0.0;
		mPlanSeconds = 0.0;
		mPlanSummaryAt = Now + PlanSummarySeconds;
	}
}

void AATTrafficSubsystem::LogWaitDump(const FATTrafficTrain& State, double Now) const
{
	auto Describe = [this, Now](const FATTrafficTrain* Other) -> FString
	{
		if (!Other)
		{
			return TEXT("?");
		}
		const AFGTrain* Train = Other->Train.Get();
		FString Drive;
		if (Train && Other->bManaged)
		{
			float HardLimit = -1.f;
			FATFollowInfo Info;
			GetFollowLimit(Train, *Other, HardLimit, &Info);
			const float Authority = GetAuthorityDistance(Train);
			Drive = FString::Printf(TEXT(", may drive %s, target %.0f km/h%s"), Authority < 0.f ? TEXT("to its goal") : *FString::Printf(TEXT("%.0f m"), Authority / 100.f),
				Train->mAtcData.TargetSpeed * 0.036f,
				HardLimit >= 0.f ? *FString::Printf(TEXT(", follows %s with %.0f m"), *NameOf(Info.Leader.Get()), HardLimit / 100.f) : TEXT(""));
		}
		return FString::Printf(TEXT("%s (%s, rank %d, %.0f km/h, waited %.0f s, %d claims%s%s%s)"), *NameOf(Train), Other->bManaged ? TEXT("driving") : TEXT("not driven"),
			Other->PlanRank, Other->Speed * 0.036f, Other->WaitingSeconds, Other->Claims.Num(), *Drive, Other->BlockedReason.IsEmpty() ? TEXT("") : TEXT(", "), *Other->BlockedReason);
	};
	FResourceKey Key;
	Key.Joint = State.BlockedAtJoint;
	Key.Crossing = State.BlockedAtCrossing;
	Key.Track = Key.Joint == INDEX_NONE && Key.Crossing == INDEX_NONE ? State.BlockedAtTrack : nullptr;
	const double* Enter = Key.Joint != INDEX_NONE ? State.PlanJointEnter.Find(Key.Joint)
		: Key.Crossing != INDEX_NONE ? State.PlanCrossingEnter.Find(Key.Crossing) : State.PlanTrackEnter.Find(Key.Track);
	const bool bLocked = Key.Joint != INDEX_NONE ? State.PlanJointLocked.Contains(Key.Joint)
		: Key.Crossing != INDEX_NONE ? State.PlanCrossingLocked.Contains(Key.Crossing) : State.PlanTrackLocked.Contains(Key.Track);
	FString Lines = FString::Printf(TEXT("planner: WAIT %s: %s; %s; its booking there %s%s"), *Describe(&State), *State.PlanNote, *ResourceName(Key.Track, Key.Joint, Key.Crossing),
		Enter ? *FString::Printf(TEXT("enters in %s"), *SecondsText(*Enter - Now)) : TEXT("missing"), bLocked ? TEXT(", locked") : TEXT(""));
	// Every booking on a place, one line each.
	auto AddBookings = [&](const FResourceKey& At)
	{
		if (const TArray<FBooking>* Bookings = mBookings.Find(At))
		{
			if (Bookings->Num() > WaitDumpBookings)
			{
				Lines += FString::Printf(TEXT("\n    %s: %d bookings, the first %d:"), *ResourceName(At.Track, At.Joint, At.Crossing), Bookings->Num(), WaitDumpBookings);
			}
			for (int32 Index = 0; Index < FMath::Min(Bookings->Num(), WaitDumpBookings); ++Index)
			{
				const FBooking& Booking = (*Bookings)[Index];
				FATTrafficTrain* const* Other = mStateOf.Find(Booking.Owner);
				Lines += FString::Printf(TEXT("\n    %s: %s %s-%s s%s%s%s, kind %d; %s"), *ResourceName(At.Track, At.Joint, At.Crossing), *NameOf(Booking.Owner), *SecondsText(Booking.Enter - Now),
					*SecondsText(Booking.Clear - Now), Booking.bLocked ? TEXT(" locked") : TEXT(""), Booking.bHeld ? TEXT(" held") : TEXT(""),
					Booking.bCommitted ? TEXT(" committed") : TEXT(""), static_cast<int32>(Booking.Kind),
					Other ? *Describe(*Other) : TEXT("gone"));
			}
		}
	};
	AddBookings(Key);
	// Where its plan found no way on, if that is another place.
	FResourceKey PlanKey;
	PlanKey.Joint = State.PlanBlockedJoint;
	PlanKey.Crossing = State.PlanBlockedCrossing;
	PlanKey.Track = PlanKey.Joint == INDEX_NONE && PlanKey.Crossing == INDEX_NONE ? State.PlanBlockedTrack : nullptr;
	if ((PlanKey.Track || PlanKey.Joint != INDEX_NONE || PlanKey.Crossing != INDEX_NONE) && !(PlanKey == Key))
	{
		Lines += FString::Printf(TEXT("\n    its plan finds no way on past %s:"), *ResourceName(PlanKey.Track, PlanKey.Joint, PlanKey.Crossing));
		AddBookings(PlanKey);
	}
	AT_LOG(Log, TEXT("%s"), *Lines);
}

void AATTrafficSubsystem::LogCrossingEntries(const FATTrafficTrain& State, const TSet<int32>& WasOn, double Now) const
{
	// Trains passing through a deadlock run onto others' zones on purpose.
	if (!State.bManaged || State.GhostUntil >= 0.0)
	{
		return;
	}
	for (const int32 Crossing : State.OccupiedCrossings)
	{
		if (WasOn.Contains(Crossing) || State.ClaimedCrossings.Contains(Crossing))
		{
			continue;
		}
		const AFGTrain* Train = State.Train.Get();
		AT_LOG(Warning, TEXT("planner: CROSSING ENTRY: %s came onto %s without holding it (%.0f km/h, may drive %.0f m, full brake %s, forced brake %s, conflict model rebuilt %.0f s ago%s%s): %s"),
			*NameOf(Train), *ResourceName(nullptr, INDEX_NONE, Crossing), State.Speed * 0.036f, GetAuthorityDistance(Train) / 100.f, State.bFullBrake ? TEXT("on") : TEXT("off"),
			State.bForcedBrake ? TEXT("on") : TEXT("off"), FPlatformTime::Seconds() - mConflictsBuiltAt, State.BlockedReason.IsEmpty() ? TEXT("") : TEXT(", last "),
			*State.BlockedReason, *DescribeCrossing(State, Crossing, Now));
	}
}

FString AATTrafficSubsystem::DescribeCrossing(const FATTrafficTrain& State, int32 Crossing, double Now) const
{
	TArray<FString> Parts;
	Parts.Add(State.OccupiedCrossings.Contains(Crossing) ? TEXT("stands on it") : TEXT("doesn't stand on it"));
	Parts.Add(State.ClaimedCrossings.Contains(Crossing) ? TEXT("holds it") : TEXT("doesn't hold it"));
	if (State.GhostUntil >= 0.0)
	{
		Parts.Add(TEXT("passing through a deadlock"));
	}
	for (int32 Index = 0; Index < State.Route.Num(); ++Index)
	{
		const FATRouteStep& Step = State.Route[Index];
		const float Begin = Step.EndDistance - Step.Track->GetLength() - State.FrontAhead;
		for (const FATZone& Zone : GetZones(Step.Track))
		{
			if (Zone.Crossing != Crossing)
			{
				continue;
			}
			float From = 0.f;
			float To = 0.f;
			GetZoneAlong(Zone, Step.Track, Step.Exit, From, To);
			Parts.Add(FString::Printf(TEXT("route step %d (%s, %s): zone %.0f to %.0f m ahead of its front"), Index, *ResourceName(Step.Track, INDEX_NONE),
				HoldsTrack(State, Step.Track) ? TEXT("held") : TEXT("not held"), (Begin + From) / 100.f, (Begin + To) / 100.f));
		}
	}
	for (const FATVehicleSpot& Spot : State.Vehicles)
	{
		for (const FATZone& Zone : GetZones(Spot.Track))
		{
			if (Zone.Crossing == Crossing)
			{
				Parts.Add(FString::Printf(TEXT("a vehicle on %s from %.0f to %.0f m, the zone there %.0f to %.0f m"), *ResourceName(Spot.Track, INDEX_NONE),
					(Spot.Offset - Spot.HalfLength) / 100.f, (Spot.Offset + Spot.HalfLength) / 100.f, Zone.From / 100.f, Zone.To / 100.f));
			}
		}
	}
	const double* Enter = State.PlanCrossingEnter.Find(Crossing);
	Parts.Add(Enter ? FString::Printf(TEXT("its plan enters in %s%s"), *SecondsText(*Enter - Now), State.PlanCrossingLocked.Contains(Crossing) ? TEXT(", locked") : TEXT(""))
		: FString(TEXT("no slot in its plan")));
	Parts.Add(FString::Printf(TEXT("%d claims%s"), State.Claims.Num(),
		State.AuthorityCut >= 0.f ? *FString::Printf(TEXT(", the last cut %.0f m before its end"), State.AuthorityCut / 100.f) : TEXT("")));
	return FString::Join(Parts, TEXT("; "));
}

FString AATTrafficSubsystem::CrossingDetails(const FATTrafficTrain& A, const FATTrafficTrain& B, int32 Crossing, double Now) const
{
	const FString NameA = NameOf(A.Train.Get());
	const FString NameB = NameOf(B.Train.Get());
	FResourceKey Key;
	Key.Crossing = Crossing;
	FString Lines = FString::Printf(TEXT("\n    %s: %s\n    %s: %s"), *NameA, *DescribeCrossing(A, Crossing, Now), *NameB, *DescribeCrossing(B, Crossing, Now));
	Lines += FString::Printf(TEXT("\n    order on %s's route %d, on %s's route %d; %s behind %s there: %s, %s behind %s there: %s; %s follows %s: %s, %s follows %s: %s; ranks %d, %d"),
		*NameA, GetRouteOrder(A, B), *NameB, GetRouteOrder(B, A), *NameA, *NameB, IsBehind(B, A, Key) ? TEXT("yes") : TEXT("no"), *NameB, *NameA,
		IsBehind(A, B, Key) ? TEXT("yes") : TEXT("no"), *NameA, *NameB, A.FollowedTrains.Contains(B.Train) ? TEXT("yes") : TEXT("no"), *NameB, *NameA,
		B.FollowedTrains.Contains(A.Train) ? TEXT("yes") : TEXT("no"), A.PlanRank, B.PlanRank);
	if (const TArray<FBooking>* Bookings = mBookings.Find(Key))
	{
		for (const FBooking& Booking : *Bookings)
		{
			Lines += FString::Printf(TEXT("\n    booked: %s %s-%s s%s%s%s"), *NameOf(Booking.Owner), *SecondsText(Booking.Enter - Now), *SecondsText(Booking.Clear - Now),
				Booking.bLocked ? TEXT(" locked") : TEXT(""), Booking.bHeld ? TEXT(" held") : TEXT(""), Booking.bCommitted ? TEXT(" committed") : TEXT(""));
		}
	}
	return Lines;
}

void AATTrafficSubsystem::IndexRoute(FATTrafficTrain& State) const
{
	State.RouteIndexOf.Reset();
	State.JointIndexOf.Reset();
	State.CrossingIndexOf.Reset();
	State.RouteExitsOf.Reset();
	for (int32 Index = 0; Index < State.Route.Num(); ++Index)
	{
		State.RouteIndexOf.FindOrAdd(State.Route[Index].Track, Index);
		const UFGRailroadTrackConnectionComponent* Exit = State.Route[Index].Exit;
		State.RouteExitsOf.FindOrAdd(State.Route[Index].Track) |= Exit == State.Route[Index].Track->GetConnection(0) ? 1 : Exit == State.Route[Index].Track->GetConnection(1) ? 2 : 4;
		for (const FATZone& Zone : GetZones(State.Route[Index].Track))
		{
			State.CrossingIndexOf.FindOrAdd(Zone.Crossing, Index);
		}
		const int32 Joint = Index > 0 ? GetJoint(State.Route[Index - 1].Exit) : INDEX_NONE;
		if (Joint != INDEX_NONE)
		{
			State.JointIndexOf.FindOrAdd(Joint, Index);
		}
	}
}

void AATTrafficSubsystem::IndexHolders()
{
	mTrackHolders.Reset();
	mJointHolders.Reset();
	mCrossingHolders.Reset();
	mVehicleTrains.Reset();
	int32 Order = 0;
	for (TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		FATTrafficTrain& State = Pair.Value;
		State.Order = Order++;
		if (!State.Train.IsValid())
		{
			continue;
		}
		AddHolders(State);
		for (const FATVehicleSpot& Vehicle : State.Vehicles)
		{
			FATHolders& Trains = mVehicleTrains.FindOrAdd(Vehicle.Track);
			if (Trains.Num() == 0 || Trains.Last() != &State)
			{
				Trains.AddUnique(&State);
			}
		}
	}
	mHoldersValid = true;
}

void AATTrafficSubsystem::AddHolders(FATTrafficTrain& State)
{
	auto Add = [&State](FATHolders& Holders)
	{
		if (Holders.Num() == 0 || Holders.Last() != &State)
		{
			Holders.AddUnique(&State);
		}
	};
	for (AFGBuildableRailroadTrack* Track : State.Occupied)
	{
		Add(mTrackHolders.FindOrAdd(Track));
	}
	for (const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim : State.Claims)
	{
		if (const AFGBuildableRailroadTrack* Track = Claim.Get())
		{
			Add(mTrackHolders.FindOrAdd(Track));
		}
	}
	for (const int32 Joint : State.OccupiedJoints)
	{
		Add(mJointHolders.FindOrAdd(Joint));
	}
	for (const int32 Joint : State.ClaimedJoints)
	{
		Add(mJointHolders.FindOrAdd(Joint));
	}
	for (const int32 Crossing : State.OccupiedCrossings)
	{
		Add(mCrossingHolders.FindOrAdd(Crossing));
	}
	for (const int32 Crossing : State.ClaimedCrossings)
	{
		Add(mCrossingHolders.FindOrAdd(Crossing));
	}
}

void AATTrafficSubsystem::GetHolders(const FResourceKey& Key, TArray<FATTrafficTrain*, TInlineAllocator<8>>& Out) const
{
	Out.Reset();
	if (!mHoldersValid)
	{
		for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
		{
			Out.Add(const_cast<FATTrafficTrain*>(&Pair.Value));
		}
		return;
	}
	const FATHolders* Holders = Key.Joint != INDEX_NONE ? mJointHolders.Find(Key.Joint) : Key.Crossing != INDEX_NONE ? mCrossingHolders.Find(Key.Crossing) : mTrackHolders.Find(Key.Track);
	if (!Holders)
	{
		return;
	}
	Out.Append(*Holders);
	Out.Sort([](const FATTrafficTrain& A, const FATTrafficTrain& B) { return A.Order < B.Order; });
}

bool AATTrafficSubsystem::IsConflictLogDue(uint8 Kind, const FATTrafficTrain& State, const FATTrafficTrain& Other, const FResourceKey& Key, double Now, int32& OutSince)
{
	FATLogged& Logged = mLoggedConflicts.FindOrAdd(MakeTuple(Kind, FObjectKey(State.Train.Get()), FObjectKey(Other.Train.Get()), Key));
	const bool bFirst = Logged.At <= 0.0;
	if (!bFirst && Now - Logged.At < ConflictRelogSeconds)
	{
		++Logged.Since;
		return false;
	}
	OutSince = bFirst ? 0 : Logged.Since;
	Logged.At = Now;
	Logged.Since = 0;
	return true;
}

void AATTrafficSubsystem::CheckConflicts(const TArray<FATTrafficTrain*>& Driving, double Now)
{
	auto Seen = [](int32 Since) { return Since > 0 ? FString::Printf(TEXT(" (still, seen %d times since its last line)"), Since) : FString(); };
	TArray<FATTrafficTrain*, TInlineAllocator<8>> Holders;
	TArray<FATTrafficTrain*, TInlineAllocator<16>> Others;
	// No two trains hold the same track or crossing zone, apart from following the same way or passing through a deadlock.
	for (const FATTrafficTrain* Checked : Driving)
	{
		const FATTrafficTrain& State = *Checked;
		if (State.GhostUntil >= 0.0)
		{
			continue;
		}
		Others.Reset();
		for (const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim : State.Claims)
		{
			const AFGBuildableRailroadTrack* Track = Claim.Get();
			if (!Track || State.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Track)))
			{
				continue;
			}
			FResourceKey Key;
			Key.Track = Track;
			GetHolders(Key, Holders);
			for (FATTrafficTrain* Holder : Holders)
			{
				Others.AddUnique(Holder);
			}
		}
		for (const int32 Crossing : State.ClaimedCrossings)
		{
			if (State.OccupiedCrossings.Contains(Crossing))
			{
				continue;
			}
			FResourceKey Key;
			Key.Crossing = Crossing;
			GetHolders(Key, Holders);
			for (FATTrafficTrain* Holder : Holders)
			{
				Others.AddUnique(Holder);
			}
		}
		for (const FATTrafficTrain* Each : Others)
		{
			const FATTrafficTrain& Other = *Each;
			if (&Other == &State || !Other.Train.IsValid() || Other.GhostUntil >= 0.0 || State.FollowedTrains.Contains(Other.Train) || Other.FollowedTrains.Contains(State.Train))
			{
				continue;
			}
			TOptional<FResourceKey> Shared;
			for (const TWeakObjectPtr<AFGBuildableRailroadTrack>& Claim : State.Claims)
			{
				const AFGBuildableRailroadTrack* Track = Claim.Get();
				FResourceKey Key;
				Key.Track = Track;
				// One behind the other on the same line: the one behind can't get there first.
				if (Track && !State.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Track)) && HoldsTrack(Other, Track) && !IsBehind(Other, State, Key) && !IsBehind(State, Other, Key))
				{
					Shared = Key;
					break;
				}
			}
			for (const int32 Crossing : State.ClaimedCrossings)
			{
				FResourceKey Key;
				Key.Crossing = Crossing;
				if (!Shared.IsSet() && !State.OccupiedCrossings.Contains(Crossing) && HoldsCrossing(Other, Crossing) && !IsBehind(Other, State, Key) && !IsBehind(State, Other, Key))
				{
					Shared = Key;
				}
			}
			int32 Since = 0;
			if (Shared.IsSet() && IsConflictLogDue(0, State, Other, Shared.GetValue(), Now, Since))
			{
				const FResourceKey& Key = Shared.GetValue();
				AT_LOG(Warning, TEXT("planner: CHECK FAILED: %s was granted %s while %s holds it%s%s"), *NameOf(State.Train.Get()),
					*ResourceName(Key.Track, INDEX_NONE, Key.Crossing), *NameOf(Other.Train.Get()), *Seen(Since),
					Key.Crossing != INDEX_NONE ? *CrossingDetails(State, Other, Key.Crossing, Now) : TEXT(""));
			}
		}
	}
	// No train stands on a crossing zone another train holds, apart from following the same way or passing through.
	for (const TPair<const AFGTrain*, FATTrafficTrain*>& Checked : mStateOf)
	{
		const FATTrafficTrain& State = *Checked.Value;
		if (State.GhostUntil >= 0.0)
		{
			continue;
		}
		for (const int32 Crossing : State.OccupiedCrossings)
		{
			FResourceKey Key;
			Key.Crossing = Crossing;
			GetHolders(Key, Holders);
			for (const FATTrafficTrain* Each : Holders)
			{
				const FATTrafficTrain& Other = *Each;
				if (&Other == &State || !Other.Train.IsValid() || Other.GhostUntil >= 0.0 || !HoldsCrossing(Other, Crossing) || State.FollowedTrains.Contains(Other.Train)
					|| Other.FollowedTrains.Contains(State.Train))
				{
					continue;
				}
				int32 Since = 0;
				if (!IsConflictLogDue(1, State, Other, Key, Now, Since))
				{
					continue;
				}
				AT_LOG(Warning, TEXT("planner: CROSSING: %s (%s, %.0f km/h, may drive %.0f m%s%s) stands on %s, which %s (%s, %.0f km/h) %s%s%s"),
					*NameOf(State.Train.Get()), State.bManaged ? TEXT("driving") : TEXT("not driven"), State.Speed * 0.036f, GetAuthorityDistance(State.Train.Get()) / 100.f,
					State.BlockedReason.IsEmpty() ? TEXT("") : TEXT(", "), *State.BlockedReason, *ResourceName(nullptr, INDEX_NONE, Crossing), *NameOf(Other.Train.Get()),
					Other.bManaged ? TEXT("driving") : TEXT("not driven"), Other.Speed * 0.036f, Other.OccupiedCrossings.Contains(Crossing) ? TEXT("stands on too") : TEXT("was granted"),
					*Seen(Since), *CrossingDetails(State, Other, Crossing, Now));
			}
		}
	}
}

int32 AATTrafficSubsystem::FrontIndexOn(const FATTrafficTrain& Of, const FATTrafficTrain& Other) const
{
	if (Other.Route.Num() == 0)
	{
		return INDEX_NONE;
	}
	const int32* Index = Of.RouteIndexOf.Find(Other.Route[0].Track);
	if (!Index || Of.Route[*Index].Exit != Other.Route[0].Exit)
	{
		return INDEX_NONE;
	}
	// On Of's front track: ahead only if its front is nearer the track's end.
	return *Index > 0 || Other.Route[0].EndDistance - Other.FrontAhead < Of.Route[0].EndDistance - Of.FrontAhead ? *Index : INDEX_NONE;
}

void AATTrafficSubsystem::RankTrains(TArray<FATTrafficTrain*>& Trains) const
{
	Trains.Sort([](const FATTrafficTrain& A, const FATTrafficTrain& B)
	{
		if (A.LegStart != B.LegStart)
		{
			return A.LegStart < B.LegStart;
		}
		return NameOf(A.Train.Get()) < NameOf(B.Train.Get());
	});
	// Ahead[I]: how many of the trains not yet ranked are ahead of train I on its route.
	const int32 Count = Trains.Num();
	TArray<bool> Behind;
	Behind.SetNumZeroed(Count * Count);
	TArray<int32> Ahead;
	Ahead.SetNumZeroed(Count);
	for (int32 I = 0; I < Count; ++I)
	{
		for (int32 J = 0; J < Count; ++J)
		{
			if (I != J && FrontIndexOn(*Trains[I], *Trains[J]) != INDEX_NONE)
			{
				Behind[I * Count + J] = true;
				++Ahead[I];
			}
		}
	}
	// The first in leg order with none ahead of it, or the first in leg order if each has one ahead (a loop).
	TArray<FATTrafficTrain*> Ranked;
	TArray<bool> Done;
	Done.SetNumZeroed(Count);
	while (Ranked.Num() < Count)
	{
		int32 Pick = INDEX_NONE;
		for (int32 I = 0; I < Count && Pick == INDEX_NONE; ++I)
		{
			if (!Done[I] && Ahead[I] == 0)
			{
				Pick = I;
			}
		}
		for (int32 I = 0; I < Count && Pick == INDEX_NONE; ++I)
		{
			if (!Done[I])
			{
				Pick = I;
			}
		}
		Done[Pick] = true;
		Trains[Pick]->PlanRank = Ranked.Num();
		Ranked.Add(Trains[Pick]);
		for (int32 I = 0; I < Count; ++I)
		{
			if (Behind[I * Count + Pick])
			{
				--Ahead[I];
			}
		}
	}
	Trains = MoveTemp(Ranked);
}

bool AATTrafficSubsystem::HasVehicleOffRoute(const FATTrafficTrain& Other, const FATTrafficTrain& Self, const FResourceKey& Key) const
{
	if (Key.Joint == INDEX_NONE && Key.Crossing == INDEX_NONE)
	{
		return false;
	}
	for (const FATVehicleSpot& Vehicle : Other.Vehicles)
	{
		if (!Vehicle.Track || Self.RouteIndexOf.Contains(Vehicle.Track) || Self.Occupied.Contains(Vehicle.Track))
		{
			continue;
		}
		if (Key.Joint != INDEX_NONE)
		{
			for (int32 End = 0; End < 2; ++End)
			{
				const UFGRailroadTrackConnectionComponent* Connection = Vehicle.Track->GetConnection(End);
				if (Connection && GetJoint(Connection) == Key.Joint
					&& FMath::Abs(Connection->GetTrackPosition().Offset - Vehicle.Offset) < Vehicle.HalfLength + GetFoulDistance(Connection))
				{
					return true;
				}
			}
			continue;
		}
		for (const FATZone& Zone : GetZones(Vehicle.Track))
		{
			if (Zone.Crossing == Key.Crossing && Vehicle.Offset - Vehicle.HalfLength < Zone.To && Vehicle.Offset + Vehicle.HalfLength > Zone.From)
			{
				return true;
			}
		}
	}
	return false;
}

bool AATTrafficSubsystem::IsBehind(const FATTrafficTrain& Other, const FATTrafficTrain& Self, const FResourceKey& Key) const
{
	// Self's front on Other's route, Key further along it (a crossing zone also on Self's front track), and both routes
	// the same tracks from there up to Key: Self gets there first along one line.
	const int32 SelfAt = FrontIndexOn(Other, Self);
	if (SelfAt == INDEX_NONE)
	{
		return false;
	}
	// Standing on it, Other isn't behind there, whatever its route says.
	const bool bStands = Key.Joint != INDEX_NONE ? Other.OccupiedJoints.Contains(Key.Joint)
		: Key.Crossing != INDEX_NONE ? Other.OccupiedCrossings.Contains(Key.Crossing) : Other.Occupied.Contains(const_cast<AFGBuildableRailroadTrack*>(Key.Track));
	if (bStands)
	{
		return false;
	}
	auto KeyAt = [&Key](const FATTrafficTrain& Of)
	{
		return Key.Joint != INDEX_NONE ? Of.JointIndexOf.Find(Key.Joint) : Key.Crossing != INDEX_NONE ? Of.CrossingIndexOf.Find(Key.Crossing) : Of.RouteIndexOf.Find(Key.Track);
	};
	const int32* OtherKeyAt = KeyAt(Other);
	const int32* SelfKeyAt = KeyAt(Self);
	const int32 FirstAt = Key.Crossing != INDEX_NONE ? SelfAt : SelfAt + 1;
	if (!OtherKeyAt || !SelfKeyAt || *OtherKeyAt < FirstAt || *OtherKeyAt - SelfAt != *SelfKeyAt)
	{
		return false;
	}
	for (int32 Step = 0; Step <= *SelfKeyAt; ++Step)
	{
		if (Other.Route[SelfAt + Step].Track != Self.Route[Step].Track)
		{
			return false;
		}
	}
	return true;
}

bool AATTrafficSubsystem::ExternalGetWaitingFor(AFGTrain* Train, TArray<AFGTrain*>& OutWaitingFor, float& OutWaitedSeconds, FString& OutReason)
{
	OutWaitingFor.Reset();
	OutWaitedSeconds = 0.f;
	OutReason.Reset();
	const FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	if (!State || !State->bManaged)
	{
		return false;
	}
	for (const TWeakObjectPtr<AFGTrain>& Other : {State->BlockedBy, State->PlanWaitFor})
	{
		if (AFGTrain* OtherTrain = Other.Get())
		{
			OutWaitingFor.AddUnique(OtherTrain);
		}
	}
	OutWaitedSeconds = State->WaitingSeconds;
	OutReason = State->BlockedReason;
	return true;
}

float AATTrafficSubsystem::ExternalGetPlannedArrival(AFGTrain* Train, AFGBuildableRailroadStation*& OutGoal)
{
	OutGoal = nullptr;
	const FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	const UWorld* World = GetWorld();
	if (!State || !World)
	{
		return -1.f;
	}
	double Arrival = -1.0;
	if (State->bManaged)
	{
		OutGoal = State->GoalStation.Get();
		Arrival = State->PlanArrival;
	}
	else if (Train->IsDocked() && State->PredictedRoute.Num() > 0)
	{
		OutGoal = State->PredictedStation.Get();
		Arrival = State->PredictedArrival;
	}
	if (Arrival < 0.0 || IsOpen(Arrival))
	{
		return -1.f;
	}
	return FMath::Max(0.f, static_cast<float>(Arrival - World->GetTimeSeconds()));
}

float AATTrafficSubsystem::ExternalEstimateTravelSeconds(AFGTrain* Train, AFGBuildableRailroadStation* From, AFGBuildableRailroadStation* To)
{
	const FATSippGraph* Graph = mSearchGraph.Get();
	const AFGBuildableRailroadTrack* FromTrack = From ? From->GetTrackPosition().Track.Get() : nullptr;
	const AFGBuildableRailroadTrack* ToTrack = To ? To->GetTrackPosition().Track.Get() : nullptr;
	const int32* GoalTrack = Graph && ToTrack ? Graph->TrackIndex.Find(ToTrack) : nullptr;
	if (!Graph || !FromTrack || !GoalTrack)
	{
		return -1.f;
	}
	// Shortest distance over the network from either end of From's track to To's track, never past a signal from behind.
	TArray<int32> Starts;
	for (int32 End = 0; End < 2; ++End)
	{
		if (const int32* Node = Graph->ConnectionIndex.Find(FromTrack->GetConnection(End)))
		{
			Starts.Add(*Node);
		}
	}
	const float Distance = ShortestWay(*Graph, Starts, INDEX_NONE, *GoalTrack, nullptr);
	if (Distance < 0.f)
	{
		return -1.f;
	}
	const FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	const FRouteSpeed Speed = State ? GetRouteSpeed(*State) : GetFleetRouteSpeed();
	const float Cruise = FMath::Max(Speed.Cruise, 100.f);
	return Distance / Cruise + Cruise / (2.f * FMath::Max(Speed.Accel, 1.f)) + Cruise / (2.f * FMath::Max(Speed.Brake, 1.f));
}

int32 AATTrafficSubsystem::ExternalGetTroubledTrains(TArray<AFGTrain*>& OutTrains, TArray<FString>& OutKinds, TArray<float>& OutSeconds)
{
	OutTrains.Reset();
	OutKinds.Reset();
	OutSeconds.Reset();
	const UWorld* World = GetWorld();
	const double Now = World ? World->GetTimeSeconds() : 0.0;
	for (const TPair<TWeakObjectPtr<AFGTrain>, FATTrafficTrain>& Pair : mTrains)
	{
		const FATTrafficTrain& State = Pair.Value;
		AFGTrain* Train = State.Train.Get();
		if (!Train)
		{
			continue;
		}
		auto Add = [&](const TCHAR* Kind, float Seconds)
		{
			OutTrains.Add(Train);
			OutKinds.Add(Kind);
			OutSeconds.Add(Seconds);
		};
		if (State.bInDeadlock)
		{
			Add(TEXT("Deadlock"), State.WaitingSeconds);
		}
		else if (State.bManaged && State.UnnamedWaitSeconds >= ATTuning::DeadlockWaitSeconds)
		{
			Add(TEXT("Stuck"), State.UnnamedWaitSeconds);
		}
		else if (State.bWaitsForParked)
		{
			Add(TEXT("Blocked"), State.WaitingSeconds);
		}
		if (State.bLostReported)
		{
			Add(TEXT("Lost"), static_cast<float>(Now - State.LostSince));
		}
		if (State.bStallReported)
		{
			Add(TEXT("Stalled"), State.StoppedSeconds);
		}
	}
	return OutTrains.Num();
}

int32 AATTrafficSubsystem::ExternalCheckLeg(AFGTrain* Train, AFGBuildableRailroadStation* To, float& OutSeconds, FString& OutReason)
{
	OutSeconds = -1.f;
	OutReason.Reset();
	const FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	const UWorld* World = GetWorld();
	if (!mEnabled || !State || !To || !World)
	{
		OutReason = !mEnabled ? TEXT("traffic control is off") : !To ? TEXT("no station") : TEXT("train not seen yet");
		return 3;
	}
	if (State->bManaged)
	{
		OutReason = TEXT("it is driving; ask ExternalGetPlannedArrival");
		return 3;
	}
	const double Now = World->GetTimeSeconds();
	FLegCheck* Check = mLegChecks.Find(Train);
	if (Check && Check->To.Get() == To)
	{
		if (!Check->bDone)
		{
			return 0;
		}
		const int32 Answer = IsOpen(Check->Arrival) ? 2 : 1;
		OutSeconds = Answer == 1 ? FMath::Max(0.f, static_cast<float>(Check->Arrival - Now)) : -1.f;
		OutReason = Check->Reason;
		mLegChecks.Remove(Train);
		return Answer;
	}
	FLegCheck New;
	New.To = To;
	New.AskedAt = Now;
	float Length = 0.f;
	bool bLead = false;
	if (!FindLeg(*State, To, New.Route, Length, bLead))
	{
		OutReason = FString::Printf(TEXT("no path from where it stands to %s"), *StationName(To));
		return 3;
	}
	New.FrontAhead = ComputeFrontAhead(*State, New.Route);
	mLegChecks.Add(Train, MoveTemp(New));
	return 0;
}

void AATTrafficSubsystem::ExternalTimeTableChanged(AFGTrain* Train)
{
	FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	if (!State)
	{
		return;
	}
	State->PredictedRoute.Reset();
	State->PredictedStation = nullptr;
	State->PredictedAt = -1e9;
	AT_LOG(Verbose, TEXT("planner: %s's timetable changed; its next leg is predicted again"), *NameOf(Train));
	const AFGRailroadTimeTable* TimeTable = Train->GetTimeTable();
	if (State->DriveState != 0 && TimeTable && TimeTable->GetNumStops() > 0)
	{
		AT_LOG(Log, TEXT("drive: %s got timetable stops; its drive to %s ends"), *NameOf(Train), *ResourceName(State->DriveGoal.IsValid() ? State->DriveGoal->GetTrack() : nullptr, INDEX_NONE));
		State->DriveGoal = nullptr;
		State->DriveState = 0;
	}
}

bool AATTrafficSubsystem::ExternalDriveTo(AFGTrain* Train, UFGRailroadTrackConnectionComponent* Goal)
{
	FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	const UWorld* World = GetWorld();
	FString Why = !mEnabled ? TEXT("traffic control is off") : !State || !World ? TEXT("the train isn't known yet")
		: !Goal || !Goal->GetTrack() ? TEXT("the goal isn't a track end") : !Train->IsSelfDrivingEnabled() ? TEXT("it isn't self-driving") : TEXT("");
	TArray<UFGRailroadTrackConnectionComponent*> Route;
	if (Why.IsEmpty())
	{
		FindDriveRoute(Train, Goal, Route, Why);
	}
	if (!Why.IsEmpty())
	{
		AT_LOG(Warning, TEXT("drive: %s can't be sent to %s: %s"), *NameOf(Train), *ResourceName(Goal ? Goal->GetTrack() : nullptr, INDEX_NONE), *Why);
		if (State)
		{
			State->DriveGoal = Goal;
			State->DriveState = 3;
		}
		return false;
	}
	// The game follows a path without a station only while the timetable has no stops.
	if (AFGRailroadTimeTable* TimeTable = Train->GetTimeTable(); TimeTable && TimeTable->GetNumStops() > 0)
	{
		AT_LOG(Log, TEXT("drive: %s's timetable (%d stops) is emptied for its drive"), *NameOf(Train), TimeTable->GetNumStops());
		TimeTable->SetStops(TArray<FTimeTableStop>());
	}
	State->DriveGoal = Goal;
	State->DriveState = 1;
	State->DriveSetAt = -1.0;
	State->LegStart = -1.0;
	AT_LOG(Log, TEXT("drive: %s is sent to the end of %s, %d tracks ahead"), *NameOf(Train), *ResourceName(Goal->GetTrack(), INDEX_NONE), Route.Num());
	UpdateDrive(*State, Train, World->GetTimeSeconds());
	return State->DriveState != 3;
}

int32 AATTrafficSubsystem::ExternalGetDriveState(AFGTrain* Train)
{
	const FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	return State ? State->DriveState : 0;
}

void AATTrafficSubsystem::ExternalCancelDrive(AFGTrain* Train)
{
	FATTrafficTrain* State = Train ? mTrains.Find(Train) : nullptr;
	if (!State || State->DriveState == 0)
	{
		return;
	}
	AT_LOG(Log, TEXT("drive: %s's drive to %s is cancelled (it was %s)"), *NameOf(Train), *ResourceName(State->DriveGoal.IsValid() ? State->DriveGoal->GetTrack() : nullptr, INDEX_NONE),
		State->DriveState == 1 ? TEXT("under way") : State->DriveState == 2 ? TEXT("there") : TEXT("without a way"));
	// Still on its station-less path: dropped, or the game would drive on past the goal once nothing stops it there.
	const FTrainAtcData& Atc = Train->mAtcData;
	if (State->DriveState == 1 && Atc.Path.IsValid() && !Atc.Path->Station.IsValid())
	{
		Train->mAtcData.ClearPath();
		Train->GotoSelfDrivingState(ESelfDrivingLocomotiveState::SDLS_Idle);
	}
	State->DriveGoal = nullptr;
	State->DriveState = 0;
}

bool AATTrafficSubsystem::FindDriveRoute(AFGTrain* Train, const UFGRailroadTrackConnectionComponent* Goal, TArray<UFGRailroadTrackConnectionComponent*>& OutRoute, FString& OutWhy) const
{
	OutRoute.Reset();
	const FATSippGraph* Graph = mSearchGraph.Get();
	const AFGLocomotive* Master = Train ? Train->GetMultipleUnitMaster() : nullptr;
	const UFGRailroadTrackConnectionComponent* Start = Master ? Master->GetTrackPosition().GetForwardConnection() : nullptr;
	const int32* StartNode = Graph && Start ? Graph->ConnectionIndex.Find(Start) : nullptr;
	const int32* GoalNode = Graph && Goal ? Graph->ConnectionIndex.Find(Goal) : nullptr;
	if (!Graph || !StartNode || !GoalNode)
	{
		OutWhy = !Graph ? TEXT("the network isn't read yet") : !Start ? TEXT("its front isn't on a track") : TEXT("the goal isn't in the network yet");
		return false;
	}
	// Shortest way from the connection ahead of the front, never leaving a track past a signal seen from behind.
	TArray<int32> Nodes;
	if (ShortestWay(*Graph, {*StartNode}, *GoalNode, INDEX_NONE, &Nodes) < 0.f)
	{
		OutWhy = FString::Printf(TEXT("no way from %s, driving forward, that passes no signal from behind"), *ResourceName(Start->GetTrack(), INDEX_NONE));
		return false;
	}
	for (const int32 Node : Nodes)
	{
		UFGRailroadTrackConnectionComponent* Connection = Graph->Connections[Node].Get();
		if (!Connection)
		{
			OutWhy = TEXT("a track on the way was dismantled");
			OutRoute.Reset();
			return false;
		}
		OutRoute.Add(Connection);
	}
	return true;
}

bool AATTrafficSubsystem::StartDrive(FATTrafficTrain& State, AFGTrain* Train, double Now)
{
	UFGRailroadTrackConnectionComponent* Goal = State.DriveGoal.Get();
	TArray<UFGRailroadTrackConnectionComponent*> Route;
	FString Why = Goal ? TEXT("") : TEXT("the goal was dismantled");
	if (Goal)
	{
		FindDriveRoute(Train, Goal, Route, Why);
	}
	if (Why.IsEmpty() && !FATRouter::ApplyPath(Train, FATRouter::BuildPath(Route, nullptr), Goal))
	{
		Why = TEXT("the game refused the path");
	}
	State.DriveSetAt = Now;
	if (!Why.IsEmpty())
	{
		AT_LOG(Warning, TEXT("drive: NO WAY: %s can't drive to %s: %s"), *NameOf(Train), *ResourceName(Goal ? Goal->GetTrack() : nullptr, INDEX_NONE), *Why);
		State.DriveState = 3;
		return false;
	}
	// Idle, the game only looks for a timetable stop; it follows a path it is given only in this state.
	Train->GotoSelfDrivingState(ESelfDrivingLocomotiveState::SDLS_FollowPath);
	AT_LOG(Log, TEXT("drive: %s drives to the end of %s (%d tracks)"), *NameOf(Train), *ResourceName(Goal->GetTrack(), INDEX_NONE), Route.Num());
	return true;
}

void AATTrafficSubsystem::UpdateDrive(FATTrafficTrain& State, AFGTrain* Train, double Now)
{
	if (State.DriveState == 0 || State.DriveState == 3)
	{
		return;
	}
	const UFGRailroadTrackConnectionComponent* Goal = State.DriveGoal.Get();
	if (!Goal)
	{
		AT_LOG(Warning, TEXT("drive: NO WAY: %s's goal was dismantled"), *NameOf(Train));
		State.DriveState = 3;
		return;
	}
	const AFGRailroadTimeTable* TimeTable = Train->GetTimeTable();
	if (TimeTable && TimeTable->GetNumStops() > 0)
	{
		AT_LOG(Log, TEXT("drive: %s got timetable stops; its drive to %s ends"), *NameOf(Train), *ResourceName(Goal->GetTrack(), INDEX_NONE));
		State.DriveGoal = nullptr;
		State.DriveState = 0;
		return;
	}
	if (State.DriveState == 2 || !Train->IsSelfDrivingEnabled() || Train->IsDocked())
	{
		return;
	}
	// Arrived: standing with its front at the goal, the stop distance short of it give or take.
	const bool bOnGoalPath = State.bManaged && State.Route.Num() > 0 && State.Route.Last().Exit == Goal;
	const float Left = bOnGoalPath ? State.Route.Last().EndDistance - State.FrontAhead : MAX_flt;
	if (bOnGoalPath && Left <= GetDriveStopMargin(Goal) + ArrivedSlackDistance && State.Speed < StandingSpeed)
	{
		State.DriveState = 2;
		AT_LOG(Log, TEXT("drive: %s has arrived at the end of %s (%.0f m short)"), *NameOf(Train), *ResourceName(Goal->GetTrack(), INDEX_NONE), Left / 100.f);
		return;
	}
	// Not on its path to the goal (not given yet, or the game dropped it): given again, at most this often.
	const bool bFollowing = Train->mSelfDrivingData.State == ESelfDrivingLocomotiveState::SDLS_FollowPath && Train->mAtcData.HasPath() && Train->mAtcData.Path->PathPoints.Num() > 0
		&& Train->mAtcData.Path->PathPoints.Last().TrackConnection.Get() == Goal;
	if (!bFollowing && (State.DriveSetAt < 0.0 || Now - State.DriveSetAt >= DriveRetrySeconds))
	{
		StartDrive(State, Train, Now);
	}
}
