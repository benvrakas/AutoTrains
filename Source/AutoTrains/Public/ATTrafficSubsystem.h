#pragma once

#include "CoreMinimal.h"
#include "ATViews.h"
#include "ATConfig.h"
#include "FGTrainDockingRules.h"
#include "Curves/RichCurve.h"
#include "Subsystem/ModSubsystem.h"
#include "UObject/ObjectKey.h"
#include "ATTrafficSubsystem.generated.h"

class AFGBuildableRailroadStation;
class AFGBuildableRailroadTrack;
class AFGRailroadVehicle;
class AFGTrain;
class UCurveFloat;
class UFGRailroadTrackConnectionComponent;
struct FATSippCycle;
struct FATSippGraph;
struct FATSippResult;
struct FATSippTrain;

// Full-brake braking is measured and planned per speed band of this width, up to ATBrakeBands bands; the top band
// also covers every speed above it. [cm/s]
constexpr float ATBrakeBandWidth = 250.f;
constexpr int32 ATBrakeBands = 32;

// Where one vehicle of a train stands.
// A crossing zone on a track: the crossing and the stretch of the track it covers, from the end of the track's
// connection 0. [cm]
struct FATZone
{
	int32 Crossing = INDEX_NONE;
	float From = 0.f;
	float To = 0.f;
};

struct FATVehicleSpot
{
	AFGBuildableRailroadTrack* Track = nullptr;
	// Position of the vehicle's centre along the track, and half the vehicle's length. [cm]
	float Offset = 0.f;
	float HalfLength = 0.f;
	// The vehicle's centre in the world [cm] and the way it faces.
	FVector Location = FVector::ZeroVector;
	FVector Forward = FVector::ForwardVector;
};

// Fixed planning and control constants (once Mods menu settings).
namespace ATTuning
{
	// A train searches for another route at once when its planned arrival has got this much later since its last search. [s]
	constexpr float RouteSearchLateSeconds = 15.f;
	// How often a train whose plan finds no way searches for another route. [s]
	constexpr float RouteSearchStuckSeconds = 1.f;
	// A train keeps a new route at least this long. [s]
	constexpr float RerouteHoldSeconds = 60.f;
	// A new route must save at least this share of the trip besides RerouteMinGainSeconds. [%]
	constexpr float RerouteMinGainPercent = 20.f;
	// How often the track network is read again in full. [s]
	constexpr float TrackRefreshSeconds = 30.f;
	// How far ahead a train's slope is averaged for its braking. [m]
	constexpr float SlopeLookaheadMetres = 300.f;
	// A train told to go that stands this long on a climb gets more hill help, again each time this passes. [s]
	constexpr float HillStallSeconds = 4.f;
	// Hill help gives a train at most this many times its own traction.
	constexpr float HillHelpMax = 4.f;
	// How long a train waits before it counts for deadlock and stall detection. [s]
	constexpr float DeadlockWaitSeconds = 20.f;
}

// A locomotive's own traction curve, maximum tractive effort and power draw, kept while hill help scales them.
struct FATVehicleBase
{
	FRichCurve Traction;
	TWeakObjectPtr<UCurveFloat> TractionAsset;
	float MaxTractiveEffort = 0.f;
	FFloatInterval PowerConsumption;
	// Traction force scale set.
	float Scale = 1.f;
};

// One track on a train's route, from the track its front is on to its goal.
struct FATRouteStep
{
	AFGBuildableRailroadTrack* Track = nullptr;
	// Connection the train leaves the track through.
	UFGRailroadTrackConnectionComponent* Exit = nullptr;
	// Distance from the train's MU master to the end of this track when the route was read. [cm]
	float EndDistance = 0.f;
};

// The follow leader that sets a train's speed cap, for the log.
struct FATFollowInfo
{
	TWeakObjectPtr<AFGTrain> Leader;
	// Distance to the leader's nearest vehicle on the path, or to the first track it holds; the leader's braking
	// distance added to it. [cm]
	float Gap = -1.f;
	float LeaderBrake = 0.f;
	bool bVehicleOnPath = false;
};

// Traffic state of one train, rebuilt every update except its claims.
struct FATTrafficTrain
{
	TWeakObjectPtr<AFGTrain> Train;
	// Self-driving, not docked, following a path: this mod drives it.
	bool bManaged = false;
	TArray<FATRouteStep> Route;
	// Tracks the front was on lately, oldest first: the body still runs over them after they left the route.
	TArray<TWeakObjectPtr<AFGBuildableRailroadTrack>> FrontTrail;
	TSet<AFGBuildableRailroadTrack*> Occupied;
	TArray<FATVehicleSpot> Vehicles;
	// Switch joints with a vehicle of this train within their fouling zone, and crossing zones with one on them.
	TSet<int32> OccupiedJoints;
	TSet<int32> OccupiedCrossings;
	// Tracks ahead granted to this train, in route order; kept between updates until the train is past them.
	TArray<TWeakObjectPtr<AFGBuildableRailroadTrack>> Claims;
	// Switch joints the train's held tracks pass through, and crossing zones on them up to where its grant ends.
	TSet<int32> ClaimedJoints;
	TSet<int32> ClaimedCrossings;
	// Where its grant ends on its last held track, as a distance before that track's end; -1 at the track's own stop
	// margin. [cm]
	float AuthorityCut = -1.f;
	// Trains holding track this train has claimed too: it follows them and keeps its distance from them.
	TArray<TWeakObjectPtr<AFGTrain>> FollowLeaders;
	// World time each current follow leader became one, for the log. [s]
	TMap<TWeakObjectPtr<AFGTrain>, double> FollowLeaderSince;
	// Follow leaders whose vehicles on this train's path move away along it: ahead the same way, or turning off it.
	TSet<TWeakObjectPtr<AFGTrain>> LeadersMovingAway;
	// Trains this one counted as moving out of its way when it claimed track they hold. Apart from trains ahead of it
	// the same way, only these lead it.
	TSet<TWeakObjectPtr<AFGTrain>> FollowedTrains;
	// Trains this one was given a resource behind as they were sure to be out of it in time (clear in time): at this
	// grant, and at the last one.
	TSet<TWeakObjectPtr<AFGTrain>> ClearingTrains;
	TSet<TWeakObjectPtr<AFGTrain>> WasClearing;
	// The train leaving a resource this train can no longer stop short of that is no longer sure to be out of it in time;
	// set by the grant, handled after it.
	TWeakObjectPtr<AFGTrain> ClearMissedBy;
	float Length = 0.f;
	float Speed = 0.f;
	// Mass with cargo, from the vehicles. [kg]
	float Mass = 0.f;
	// How far the train's front is ahead of its MU master, which the ATC distances are measured from. [cm]
	float FrontAhead = 0.f;
	// Slope the way it drives, positive uphill: under its body (from its rear car's centre to its front car's), and from
	// its rear car to its route a few hundred metres ahead. [cm/cm]
	float Grade = 0.f;
	float GradeAhead = 0.f;
	// Heights of its front and rear cars' centres, and how far ahead of its front they are (negative). [cm]
	float FrontZ = 0.f;
	float RearZ = 0.f;
	float FrontZAt = 0.f;
	float RearZAt = 0.f;
	// The ATC path the route was read from and the path segment of its first step.
	const void* RoutePath = nullptr;
	int32 RouteFirstSegment = 0;
	float WaitingSeconds = 0.f;
	// Of that, how long it has been held up with no train named to wait for, without a break.
	float UnnamedWaitSeconds = 0.f;
	// How long it has not been held up, without a break.
	float FreeSeconds = 0.f;
	// Full-brake braking force measured on this train per speed band, as deceleration times mass so a train that
	// takes on cargo plans with less; 0 where not measured. [cm/s^2 kg]
	float BrakeForce[ATBrakeBands] = {};
	// Deceleration planned with in each speed band, from BrakeForce, the consist's mass and rating. [cm/s^2]
	float PlanDecel[ATBrakeBands] = {};
	// Speed at the previous update. [cm/s]
	float LastSpeed = 0.f;
	// Speed the train runs at when nothing holds it back, as seen; 0 until seen. [cm/s]
	float CruiseSeen = 0.f;
	// Traction measured per speed band, as acceleration with the slope taken out times mass, 0 where not measured; and
	// the acceleration planned with in each band on level track. [cm/s^2 kg] [cm/s^2]
	float TractionForce[ATBrakeBands] = {};
	float PlanAccel[ATBrakeBands] = {};
	// Its locomotives' full traction at low speed without the hill help, 0 until known [cm/s^2 kg]; the traction
	// multiple the hill help gives it (1 for none), and since when (world s).
	float FullTraction = 0.f;
	float HillBoost = 1.f;
	double HillSince = 0.0;
	// Since when it has stood though told to go, below 0 until seen; whether that was reported at the full hill help;
	// when the mod last drove it. [world s]
	double StandSince = -1.0;
	bool bStallReported = false;
	double DrivenAt = 0.0;
	// Whether it had a path since it last docked, since when it has had none, below 0 while it has; whether that was
	// reported. [world s]
	bool bHadPath = false;
	double LostSince = -1.0;
	bool bLostReported = false;
	// The track end another mod sent it to with ExternalDriveTo, the drive's state (0 none, 1 under way, 2 arrived, 3 no
	// way) and when its path to there was last set. [world s]
	TWeakObjectPtr<UFGRailroadTrackConnectionComponent> DriveGoal;
	int32 DriveState = 0;
	double DriveSetAt = -1.0;
	// Room ahead to where it has to stop as last driven, MAX_flt with nothing to stop for. [cm]
	float Room = MAX_flt;
	// Whether it was in a deadlock at the last update, and whether it has waited the deadlock wait time for a train
	// nobody drives (parked, or driven by hand).
	bool bInDeadlock = false;
	// Held where it stands by another train's vehicle (FindPhysicalHold) as the last planning cycle began: planned as
	// standing there for good, with no plan of its own, until it isn't (Docs/Debugging.md, "1.18.0").
	bool bHeldInPlace = false;
	TWeakObjectPtr<AFGTrain> HeldInPlaceBy;
	// Since when it has been held in place (world seconds, -1 if not), for the planner summary.
	double HeldInPlaceSince = -1.0;
	// The last update it stood still (world seconds, -1 if never), for the handover counts.
	double LastStoodAt = -1.0;
	bool bWaitsForParked = false;
	// The last switch reported as set for another train as it reached it.
	const UFGRailroadTrackConnectionComponent* WrongSwitch = nullptr;
	// Blocked key of the last wait before a climb, so each is logged once.
	FString ClimbWaitKey;
	// Whether the train is on full brake, and whether it was at the previous update.
	bool bFullBrake = false;
	bool bWasFullBrake = false;
	// Whether the mod is taking speed off the train directly, and whether it did since the previous update.
	bool bForcedBrake = false;
	bool bForcedSinceUpdate = false;
	// Speed forced braking left the train at, the last tick it acted. [cm/s]
	float ForcedSpeed = 0.f;
	// Seconds the train has stood still.
	float StoppedSeconds = 0.f;
	// The authority distance at the last tick the game had a path for the train, run down by the distance driven since,
	// and how long it has had none: the game drops the path when the timetable changes and finds a new one a moment
	// later. [cm] [s]
	float LastAuthorityDistance = -1.f;
	float NoPathSeconds = 0.f;
	// When "no room ahead" was last logged for it (detailed log). [s]
	double NoRoomLoggedAt = -1e9;
	// Whether the game's catch is set to hold the train at its stop point.
	bool bCatchArmed = false;
	// Seconds until this train's route is next checked for congestion, and how often it was rerouted.
	float RerouteTimer = -1.f;
	int32 Reroutes = 0;
	// Seconds before this train may reroute again after a reroute.
	float RerouteCooldown = 0.f;
	// Last track the train may drive to the end of; null means no limit beyond its route.
	TWeakObjectPtr<AFGBuildableRailroadTrack> AuthorityTrack;
	// ATC path and path segment of the authority track.
	const void* AuthorityPath = nullptr;
	int32 AuthoritySegment = INDEX_NONE;
	bool bAuthorityToGoal = false;
	// How far before the end of the authority track the train stops: more when a switch is there. [cm]
	float StopMargin = 1000.f;
	// Why the claims stop where they do, for the log and /at traffic, and what of it is logged on change (the planner's
	// reasons carry times).
	FString BlockedReason;
	FString BlockedKey;
	TWeakObjectPtr<AFGTrain> BlockedBy;

	// Space-time planner. The station the route leads to.
	TWeakObjectPtr<AFGBuildableRailroadStation> GoalStation;
	// When the train set off for the station of its current leg (world seconds, -1 before), and that station.
	double LegStart = -1.0;
	TWeakObjectPtr<AFGBuildableRailroadStation> LegGoal;
	// Place in this update's planning order of self-driving trains, first 0; INDEX_NONE for other trains.
	int32 PlanRank = INDEX_NONE;
	// Whether a planning cycle has planned it since it was last driven by the game or a player.
	bool bHasPlan = false;
	// Trains it was planned before on this leg after its plan failed behind them; they don't go back before it.
	TSet<TWeakObjectPtr<AFGTrain>> MovedAheadOf;
	// When the plan has the front enter each route track and switch (world seconds), and which of those bookings are
	// locked.
	TMap<const AFGBuildableRailroadTrack*, double> PlanTrackEnter;
	TMap<int32, double> PlanJointEnter;
	TSet<const AFGBuildableRailroadTrack*> PlanTrackLocked;
	TSet<int32> PlanJointLocked;
	TMap<int32, double> PlanCrossingEnter;
	TSet<int32> PlanCrossingLocked;
	// The plan's first wait still ahead: PlanWaitShort short of the end of the track left through PlanWaitExit, or
	// where the train stands (bPlanWaitHere); when it moves off (world seconds, -1 for none), and the train it waits
	// for. PlanWaitAt: how far ahead of the front that is, as of the last grant [cm].
	TWeakObjectPtr<UFGRailroadTrackConnectionComponent> PlanWaitExit;
	float PlanWaitShort = 0.f;
	bool bPlanWaitHere = false;
	float PlanWaitAt = -1.f;
	double PlanDepart = -1.0;
	TWeakObjectPtr<AFGTrain> PlanWaitFor;
	// When the plan has the front reach the goal's track end, and what it was at the last route search (world seconds,
	// -1 unknown).
	double PlanArrival = -1.0;
	double SearchedArrival = -1.0;
	// When the log last said a route search of this train found nothing. [s]
	double SearchNoneLoggedAt = -1000.0;
	// Since when its plans have failed without a break (below 0 while they don't), and when that was last reported.
	double PlanFailedSince = -1.0;
	double StuckPlanLoggedAt = -1000.0;
	// Where its last plan stood it if that plan failed (FATSippResult::StandKind; 0 if it didn't fail).
	int32 PlanStandKind = 0;
	// Why the last plan failed and which train it is committed against, empty if neither; a summary for /at traffic.
	FString PlanFailure;
	FString PlanCommitted;
	FString PlanNote;
	// Docking: whether the train was docked at the previous update, whether it was seen undocked since traffic control
	// started (so a dock's start is known), when the current dock started (world seconds), and the station.
	bool bWasDocked = false;
	bool bSeenUndocked = false;
	double DockedAt = -1.0;
	TWeakObjectPtr<AFGBuildableRailroadStation> DockStation;
	// The station it last left and when (world seconds), its timetable's current stop at the last update (index and
	// station), and since when it has stood past its dock point (-1 not), for the STOP BACK and PAST ITS DOCK lines.
	TWeakObjectPtr<const AFGBuildableRailroadStation> LeftStation;
	double LeftAt = -1.0;
	int32 SeenStop = -1;
	TWeakObjectPtr<AFGBuildableRailroadStation> SeenStopStation;
	double PastDockSince = -1.0;
	bool bPastDockLogged = false;
	// Since when it has stood after undocking (world seconds; -1 once it moves) and what held it last, for the departures line.
	double PullOutSince = -1.0;
	FString PullOutHeldBy;
	// The current dock's rules, and whether its freight platforms move cargo: 1 one has, 0 all finished without, -1 not
	// known yet.
	FTrainDockingRuleSet DockRules;
	int32 DockTransfer = -1;
	// The next leg from the station the train is docked at, as the game's pathfinder finds it from the locomotive the
	// train would leave with: route, front ahead of that locomotive [cm], the station it leads to, and when it was worked
	// out (world seconds).
	TArray<FATRouteStep> PredictedRoute;
	float PredictedFrontAhead = 0.f;
	// When the plan of that next leg gets it to its station, ATSippNever if it doesn't, below 0 if not planned. [world s]
	double PredictedArrival = -1.0;
	TWeakObjectPtr<AFGBuildableRailroadStation> PredictedStation;
	int32 PredictedStop = INDEX_NONE;
	double PredictedAt = -1e9;
	// The route step of each track on the route (first time), of each switch and of each crossing zone, by track, by
	// joint and by crossing.
	TMap<const AFGBuildableRailroadTrack*, int32> RouteIndexOf;
	TMap<int32, int32> JointIndexOf;
	TMap<int32, int32> CrossingIndexOf;
	// Which ends of each route track the route leaves it through: bit 0 its connection 0, bit 1 its connection 1.
	TMap<const AFGBuildableRailroadTrack*, uint8> RouteExitsOf;
	// The route's tracks and exits as last indexed (a hash and how many steps), so an unchanged route isn't indexed again;
	// RouteHashSteps -1 has it indexed at the next read.
	uint32 RouteHash = 0;
	int32 RouteHashSteps = -1;
	// Its place in mTrains in the current update: every pass over a few of the trains goes in this order, as a pass over
	// all of them would.
	int32 Order = 0;
	// Derailed at the last update, already reported.
	bool bDerailReported = false;
	// In a cycle of trains waiting for each other.
	bool bDeadlocked = false;
	// When its plan had it move off from where it now stands (world seconds): the plan's departure if it came to a stand
	// at the wait its plan made, else when it stopped; -1 while it moves. PassHeldTrains measures from this.
	double StandGo = -1.0;
	// Passing through what is in its way: until when at most (world seconds, -1 if not) and how far it still drives so. [cm]
	double GhostUntil = -1.0;
	float GhostLeft = 0.f;
	// Passing through in an /at unjam window: until the window ends, behind a moving train ahead at its distance.
	bool bUnjamGhost = false;
	// Since when it has been in some cycle of waiting trains (world seconds, -1 if not), and when it last was: a cycle
	// whose members change, or whose trains are renamed, is still the same jam for the pass-through timer.
	double InDeadlockSince = -1.0;
	double InDeadlockSeenAt = -1.0;
	// The track or switch the train waits at.
	const AFGBuildableRailroadTrack* BlockedAtTrack = nullptr;
	int32 BlockedAtJoint = INDEX_NONE;
	int32 BlockedAtCrossing = INDEX_NONE;
	// Where its last plan found no way on (none if it found one), for the log.
	const AFGBuildableRailroadTrack* PlanBlockedTrack = nullptr;
	int32 PlanBlockedJoint = INDEX_NONE;
	int32 PlanBlockedCrossing = INDEX_NONE;
};

// Server only. Train traffic without signals, planned in space and time (ATPlanner.cpp): every train books the tracks
// and switch fouling zones on its way as time slots around the others' bookings and routes itself the fastest way
// through them; a train is granted (claims) a track or switch only when nobody else stands on or holds it and no other
// train is booked there before it. Each train's speed is limited so it can always stop before the end of its claims,
// with the game's catch as the backstop.
UCLASS()
class AUTOTRAINS_API AATTrafficSubsystem : public AModSubsystem
{
	GENERATED_BODY()

public:
	AATTrafficSubsystem();

	static AATTrafficSubsystem* Get(const UObject* WorldContext);

	//~ UI (ATReadouts.cpp)
	// What the locomotive menu and the ride HUD show of Train.
	FATTrainView MakeTrainView(AFGTrain* Train) const;
	// The traffic monitor: counts, the planner's round time and the trains in trouble.
	FATMonitorView MakeMonitorView() const;
	// Puts Player's marker on the train Train waits for (or on Train); returns the chat line saying so.
	FString MarkForPlayer(AFGTrain* Train, APlayerController* Player);

	virtual void Tick(float DeltaSeconds) override;
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

	FString SetEnabled(bool bEnabled);

	// Turns congestion rerouting on or off (on by default while traffic control is on).
	FString SetRerouteEnabled(bool bEnabled);

	// The /at unjam window: until when it lasts (world seconds, -1 none), and the trains held up in it start passing.
	double mUnjamUntil = -1.0;
	void UpdateUnjam(double Now);
	// Whether this world's first traffic update with trains has run (the Unjam at start setting acts on it once).
	bool mStartChecked = false;

	// One line on a train that stands: how it is driven, the game's self-driving error, docked, timetable and next stop,
	// the game's path, its route and plan, what holds it and what it waits for.
	FString DescribeStanding(const FATTrafficTrain& State) const;
	// When the STANDING lines were last written (world seconds).
	double mStandingLogAt = 0.0;

	// /at unjam: for Seconds every train phases through every other, and every self-driving train held up in that time
	// (waiting for a train, held where it stands, or with a plan that finds no way) passes through what is in its way until
	// the window ends; moving trains drive by their plans as ever. Why names what started it in the log. Returns the chat
	// line.
	FString UnjamAll(float Seconds, const TCHAR* Why = TEXT("/at unjam"));


	// Returns true if trains should pass through each other instead of colliding (traffic control and the setting on).
	static bool ShouldPhaseThrough();

	// Called by the collision hook each time a train contact was let through, with the tracks the two vehicles are on.
	static void CountPhaseThrough(AFGBuildableRailroadTrack* Track, AFGBuildableRailroadTrack* OtherTrack);

	// Called after the game's AFGTrain::TickAtc for managed trains; caps the target speed to the train's authority.
	void ApplyAuthority(AFGTrain* Train, float DeltaSeconds);

	// For other mods, by reflection (FindFunction and ProcessEvent), on the server's game thread.

	// Returns true if Auto Trains drives Train now. OutWaitingFor: the trains it waits for, the one holding it up first,
	// parked trains and trains it doesn't drive included; OutWaitedSeconds: how long it has been held up; OutReason:
	// why, as in the log, empty if it isn't held up.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	bool ExternalGetWaitingFor(AFGTrain* Train, TArray<AFGTrain*>& OutWaitingFor, float& OutWaitedSeconds, FString& OutReason);

	// Seconds until Train reaches the station it heads for by its plan, around every other train's booking and queue
	// (for a docked train: the station of its next stop, its stay included); -1 without a plan that gets there.
	// OutGoal: that station, null if none.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	float ExternalGetPlannedArrival(AFGTrain* Train, AFGBuildableRailroadStation*& OutGoal);

	// Seconds Train would take from station From to station To on the shortest way the signals allow, leaving either
	// way, at its cruising speed and acceleration with no other train in the way; -1 if there is no such way.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	float ExternalEstimateTravelSeconds(AFGTrain* Train, AFGBuildableRailroadStation* From, AFGBuildableRailroadStation* To);

	// The trains in trouble now, each with its kind and for how long [s]: "Deadlock" (in a cycle of trains waiting for
	// each other), "Stuck" (held up with no train to wait for), "Blocked" (waiting for a train nobody drives: parked,
	// or driven by hand), "Lost" (self-driving without a path) and "Stalled" (standing at the full hill help though
	// told to go). Returns how many.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	int32 ExternalGetTroubledTrains(TArray<AFGTrain*>& OutTrains, TArray<FString>& OutKinds, TArray<float>& OutSeconds);

	// Asks whether Train, standing (docked, or parked with self-driving off), could go to station To now: the leg is
	// planned at the next planning cycle, after every other train, so only into gaps the others leave. Returns 0 while
	// that is under way (ask again), 1 with OutSeconds until it would arrive, 2 if no plan gets it there (OutSeconds -1,
	// OutReason: what is in the way), 3 if it can't be asked (OutReason says why: driving, unknown train, no path).
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	int32 ExternalCheckLeg(AFGTrain* Train, AFGBuildableRailroadStation* To, float& OutSeconds, FString& OutReason);

	// Called after Train's timetable changed: its next leg is predicted again from the new timetable.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	void ExternalTimeTableChanged(AFGTrain* Train);

	// Sends the self-driving Train to Goal, a track end connection that isn't a station: it is planned and driven there
	// like any leg and stops its front at Goal (clear of the switch if Goal is at one), then stands there. Its timetable is emptied
	// (the game follows a path without a station only then). Returns false if Goal can't be reached driving forward from
	// the train's front, the signals' directions respected, or the train isn't self-driving.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	bool ExternalDriveTo(AFGTrain* Train, UFGRailroadTrackConnectionComponent* Goal);

	// The state of Train's ExternalDriveTo: 0 none, 1 under way, 2 arrived (standing at the goal), 3 no way (the log
	// says why). Not kept in the save.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	int32 ExternalGetDriveState(AFGTrain* Train);

	// Ends Train's ExternalDriveTo; a train still under way stops where it can. Giving it a timetable with stops ends
	// the drive by itself.
	UFUNCTION(BlueprintCallable, Category = "Auto Trains")
	void ExternalCancelDrive(AFGTrain* Train);

	// Returns the distance from Train's front to the end of its authority track, or -1 for no limit. [cm]
	// OutWhy, when given, says why the distance is 0 when it is ("no path", ...), else stays null.
	float GetAuthorityDistance(const AFGTrain* Train, const TCHAR** OutWhy = nullptr) const;

	// Returns a one-line traffic summary of Train for telemetry.
	FString DescribeForTelemetry(const AFGTrain* Train) const;

	// Logs every train's traffic state; returns lines for chat.
	TArray<FString> DescribeAll() const;

private:
	// Applies the Mods menu settings; a changed switch overrides what /at set for this session.
	void ApplySettings();
	// How far trains stop short of track they haven't been given; before a switch, its fouling zone plus this. [cm]
	static float GetStopDistance() { return 1000.f; }
	// Share of its planned braking a train's normal stops use.
	static float GetNormalBrakingShare() { return 0.85f; }
	void UpdateTraffic(float DeltaSeconds);
	void ReadTrain(FATTrafficTrain& State, AFGTrain* Train) const;
	void ReleasePassedClaims(FATTrafficTrain& State) const;
	// Returns true if Other has a vehicle across Exit, or its moving front gets there within Within. [cm]
	bool HasToLeaveThrough(const FATTrafficTrain& Other, const UFGRailroadTrackConnectionComponent* Exit, float Within) const;
	// Sets the switches just ahead of each managed train for its route, unless another train has to go through first.
	void ThrowSwitches(float DeltaSeconds);
	// Reports a self-driving train that had a path and has been without one for the deadlock wait time.
	void WatchLostPath(FATTrafficTrain& State, double Now) const;
	// Fills OutRoute with the connections Train leaves each track through from its front to Goal, the signals'
	// directions respected; returns false with OutWhy set if there is none.
	bool FindDriveRoute(AFGTrain* Train, const UFGRailroadTrackConnectionComponent* Goal, TArray<UFGRailroadTrackConnectionComponent*>& OutRoute, FString& OutWhy) const;
	// Gives Train its path to its drive goal and has the game follow it; returns false (drive state 3) if there is no way.
	bool StartDrive(FATTrafficTrain& State, AFGTrain* Train, double Now);
	// Moves a drive on: starts it once the train can go, notes arrival, restarts a dropped path, ends it when the train
	// got timetable stops.
	void UpdateDrive(FATTrafficTrain& State, AFGTrain* Train, double Now);

	void UpdateAuthority(FATTrafficTrain& State) const;
	void RefreshClaimedJoints(FATTrafficTrain& State) const;
	void LogDeadlocks();
	// Ends each pass-through that is done, once the train is clear of junctions and of other trains' bodies.
	void EndPassThroughs(double Now);
	// DERAILED warning and fault line for Train, which derailed since the last update; Was is its state at that update.
	void LogDerailment(const FATTrafficTrain& Was, const AFGTrain* Train, double Now);
	// The beta safeguard's main rule: a managed train that has stood held up PassAfterSeconds past when its plan had it
	// move off passes through what is in its way, unless it queues behind a train standing or docked there
	// (Docs/Debugging.md, "3.1.0").
	void PassHeldTrains();
	// The timetable's current stop: STOP BACK when it turns to the station the train just left, PAST ITS DOCK when it
	// stands past its dock point.
	void TrackNextStop(FATTrafficTrain& State, AFGTrain* Train, double Now);
	// Lets one train of a chain held up for Seconds pass through the others, and reports it as a fault.
	// bReport: log and write it as a deadlock (a ring); false when the caller has logged its own line.
	void GhostThrough(const TArray<const FATTrafficTrain*>& Chain, double Seconds, bool bReport = true);
	// Whether the train it waits for stands on or holds the place it waits at (true if either is unknown).
	bool IsWayTaken(const FATTrafficTrain& State) const;
	// Logs what a long-waiting train waits for: its booking and every booking at that resource, with their trains.
	void LogWaitDump(const FATTrafficTrain& State, double Now) const;
	// Logs each crossing zone a driven train has come to stand on without holding it. WasOn: the zones it stood on before.
	void LogCrossingEntries(const FATTrafficTrain& State, const TSet<int32>& WasOn, double Now) const;
	// One train's footing on a crossing zone: where the zone lies on its route and under it, its claim and plan there.
	FString DescribeCrossing(const FATTrafficTrain& State, int32 Crossing, double Now) const;
	// Both trains on the crossing zone, how they stand to each other there, and the zone's bookings; one line each.
	FString CrossingDetails(const FATTrafficTrain& A, const FATTrafficTrain& B, int32 Crossing, double Now) const;

	// Returns how far Holder still travels until none of its vehicles is on Track, a track off its route, or reaches
	// onto it past an end (or is in Joint's fouling zone); -1 if none does. [cm]
	float GetTailClearDistance(const FATTrafficTrain& Holder, const AFGBuildableRailroadTrack* Track, int32 Joint) const;

	// Returns 1 if Other is ahead on Self's route going the same way, -1 if it's on Self's route the other way or
	// behind Self on its track, 0 if the track Other's master is on isn't on Self's route.
	int32 GetRouteOrder(const FATTrafficTrain& Self, const FATTrafficTrain& Other) const;

	// Returns true if Other leads Self: it's ahead on Self's route going the same way, or Self followed it when
	// claiming. A train following Self is never its leader.
	bool IsLeaderOf(const FATTrafficTrain& Self, const FATTrafficTrain& Other) const;

	// Sets State's follow leaders: leaders holding track it has claimed, and trains it doesn't drive standing on it.
	void UpdateFollowLeaders(FATTrafficTrain& State) const;

	// Returns how far Train may go behind its follow leaders: to the nearest vehicle of one along its path (or the
	// first track along it one holds), plus the braking distance of a leader moving on ahead the same way, counted
	// with the strongest braking a sample counts for; -1 if it follows none. OutHardLimit is the same with the
	// leaders' planning braking, for full brake. [cm]
	float GetFollowLimit(const AFGTrain* Train, const FATTrafficTrain& State, float& OutHardLimit, FATFollowInfo* OutInfo = nullptr) const;
	// Returns true if State stands close behind a leader on its route that stands there for good and can't move on far;
	// OutLeader is that train.
	bool IsHeldForGood(const FATTrafficTrain& State, TWeakObjectPtr<AFGTrain>& OutLeader) const;
	// Returns how far a standing train that stands there for good still moves on: none when not driven, else up to the
	// wait its plan stands it at with no departure; -1 if it isn't standing there for good. [cm]
	float GetStandRoom(const FATTrafficTrain& Other) const;

	// Returns Braking, but no further than Leader may still travel: the end of its authority or its goal. [cm]
	float GetLeaderTravel(const FATTrafficTrain& Leader, float Braking) const;

	// Returns the distance from Train's front along its path to the nearest vehicle of Other ahead of it, or -1 if
	// none is within GapSearchDistance. [cm]
	float GetGapToVehicles(const AFGTrain* Train, const FATTrafficTrain& State, const FATTrafficTrain& Other) const;

	// Returns the start of the first switch fouling zone or crossing zone along Train's route that its body would stand on
	// with its front at Front, or -1 if none. [cm from the front]
	float GetJunctionUnder(const AFGTrain* Train, const FATTrafficTrain& State, float Front) const;

	// Returns the distance from Train's front to the start of Track along its path (negative once on it), or a large
	// negative number if Track isn't on it. [cm]
	float GetDistanceToTrackStart(const AFGTrain* Train, const FATTrafficTrain& State, const AFGBuildableRailroadTrack* Track) const;

	// The crossing zones on Track.
	const TArray<FATZone>& GetZones(const AFGBuildableRailroadTrack* Track) const;
	// Where Zone lies along Track driven towards Exit, from the track's start that way. [cm]
	static void GetZoneAlong(const FATZone& Zone, const AFGBuildableRailroadTrack* Track, const UFGRailroadTrackConnectionComponent* Exit, float& OutFrom, float& OutTo);

	// Returns the switch joint Connection belongs to, or INDEX_NONE.
	int32 GetJoint(const UFGRailroadTrackConnectionComponent* Connection) const;

	// Fouling zone of the switch at Connection along its track, and the longest of a joint's tracks. [cm]
	float GetFoulDistance(const UFGRailroadTrackConnectionComponent* Connection) const;
	float GetJointFoulDistance(int32 Joint) const;
	// The track clearance setting. [cm]
	float GetClearance() const { return mSettings.SwitchClearanceMetres * 100.f; }

	// Stop margin before a track end leaving through Exit. [cm]
	float GetStopMargin(const UFGRailroadTrackConnectionComponent* Exit) const;
	// How far short of an ExternalDriveTo goal the front stops: at it, or clear of the fouling zone at a switch. [cm]
	float GetDriveStopMargin(const UFGRailroadTrackConnectionComponent* Goal) const;

	// Rebuilds the conflict model for every track in the world: switch joints (three or more tracks meeting) and the
	// game's overlapping tracks, made symmetric, that don't share a switch joint (crossings).
	void RebuildConflicts();
	// A hash of every track and what each of its ends connects to: it changes when the network is built on.
	uint32 GetNetworkFingerprint() const;

	bool HoldsTrack(const FATTrafficTrain& State, const AFGBuildableRailroadTrack* Track) const;
	static bool HoldsJoint(const FATTrafficTrain& State, int32 Joint);
	static bool HoldsCrossing(const FATTrafficTrain& State, int32 Crossing);

	// How a train is timed along a route: cruising speed and length [cm/s] [cm], and the acceleration and service
	// braking it plans with [cm/s^2].
	struct FRouteSpeed
	{
		float Cruise = 500.f;
		float Length = 0.f;
		float Accel = 100.f;
		float Brake = 100.f;
	};
	FRouteSpeed GetRouteSpeed(const FATTrafficTrain& State) const;
	// The median cruise, acceleration and braking of every known train; defaults when there is none.
	FRouteSpeed GetFleetRouteSpeed() const;

	// Sets State.PlanDecel: a share of the deceleration measured in each band; a band without a measurement takes the
	// nearest measured band above it (braking is weaker at higher speed), or above every measured band the highest
	// one's but no more than a share of the air brakes' force over the train's mass with cargo; a train never
	// measured plans with that share of the air brakes.
	void RefreshBrakePlan(FATTrafficTrain& State) const;
	// Sets State.PlanAccel: measured bands as measured; the others from its locomotives' traction curves at that speed,
	// scaled by the share of them the train was seen to use in measured bands (half until measured).
	void RefreshTractionPlan(FATTrafficTrain& State) const;
	// Sets State.HillBoost: extra traction while the train, wanting to go on and slow, has less traction than the slope
	// under it pulls back with, or stands though told to go, until that slope is one it manages on its own and it is
	// moving. Reports a train that stands even at the full help.
	void UpdateHillHelp(FATTrafficTrain& State, double Now) const;

	// Deceleration planned with at Speed (the train's own speed if negative). [cm/s^2]
	static float GetPlanningDeceleration(const FATTrafficTrain& State, float Speed = -1.f);

	// Distance State needs to stop from Speed: the brakes building up, then each band's planned deceleration. [cm]
	static float GetStoppingDistance(const FATTrafficTrain& State, float Speed);

	// Highest speed from which State stops within Distance, braking at Share of its planned deceleration. [cm/s]
	static float GetAllowedSpeed(const FATTrafficTrain& State, float Distance, float Share = 1.f);

	// Acceleration estimate from the consist's tractive effort and mass, times Share. [cm/s^2]
	static float GetAcceleration(const FATTrafficTrain& State, float Share);

	// Scales the traction force and power draw of every locomotive of Train by Scale (1 gives them back their own); then
	// has the train recalculate its consist.
	void ApplyLocomotivePower(AFGTrain* Train, float Scale);
	static void SetVehicleScale(AFGRailroadVehicle& Vehicle, FATVehicleBase& Base, float Scale);
	// Gives every changed locomotive its own traction and power back.
	void RestoreLocomotivePower();

	// Space-time planner (ATPlanner.cpp). A resource is a track (conflicting with the tracks crossing it) or a switch
	// joint's fouling zone; a booking holds it for a train from Enter to Clear (world seconds).
	struct FResourceKey
	{
		const AFGBuildableRailroadTrack* Track = nullptr;
		int32 Joint = INDEX_NONE;
		int32 Crossing = INDEX_NONE;
		bool operator==(const FResourceKey& Other) const { return Track == Other.Track && Joint == Other.Joint && Crossing == Other.Crossing; }
		friend uint32 GetTypeHash(const FResourceKey& Key) { return HashCombine(HashCombine(::GetTypeHash(Key.Track), ::GetTypeHash(Key.Joint)), ::GetTypeHash(Key.Crossing)); }
	};
	enum class EBookingKind : uint8
	{
		// A self-driving train's plan.
		Moving,
		// A train this mod doesn't drive, where it stands.
		Standing,
		// A docked train's stay and its next leg.
		Predicted,
	};
	struct FBooking
	{
		// Compared only, never followed: the train may be gone.
		const AFGTrain* Owner = nullptr;
		double Enter = 0.0;
		double Clear = 0.0;
		// A track's exit connection; for a switch, the exit of the track after it and the connection it is entered from.
		// Null if unknown.
		const UFGRailroadTrackConnectionComponent* Exit = nullptr;
		const UFGRailroadTrackConnectionComponent* Via = nullptr;
		EBookingKind Kind = EBookingKind::Moving;
		// Locked: the owner stands on it, or was granted it and is moving; nobody books ahead of it. Held: a standing
		// owner was granted it; its plan may still give it up, so others may fit in ahead of it.
		bool bLocked = false;
		bool bHeld = false;
		// Committed: on the owner's way from what it owns to the next place it can stand without
		// holding up a train planned before it; it can't give way inside that stretch.
		bool bCommitted = false;
	};
	// One resource a train passes on its route: the front position at which it enters it, the one at which its tail
	// has cleared it [cm along the route from the front], and the route step it belongs to (INDEX_NONE for what the tail
	// holds behind the route).
	struct FPass
	{
		FResourceKey Key;
		const UFGRailroadTrackConnectionComponent* Exit = nullptr;
		const UFGRailroadTrackConnectionComponent* Via = nullptr;
		float EnterAt = 0.f;
		float ClearAt = 0.f;
		int32 RouteIndex = INDEX_NONE;
	};
	// The resources an owner has bookings on, to remove them again.
	struct FOwnerBookings
	{
		const AFGTrain* Owner = nullptr;
		TSet<FResourceKey> Keys;
	};

	static float GetSafetyMarginSeconds();
	// Applies a finished planning cycle, gives each self-driving train its movement authority from the bookings, and
	// starts the next cycle.
	void UpdatePlannedTraffic(float DeltaSeconds);
	// Lists the resources along State's route with the front positions at which it enters and clears them, plus those
	// its tail still holds behind the front (entered already).
	void CollectPasses(const FATTrafficTrain& State, TArray<FPass>& Out) const;
	// Starts a planning cycle (ATSipp) on worker threads: every train in turn, with the bookings as they are now;
	// bWait runs it on this thread and applies it at once.
	void StartPlanCycle(double Now, float DeltaSeconds, bool bWait);
	// Takes the finished cycle's bookings and plans.
	void ApplyPlanCycle();
	// Fills a cycle train from State's route: motion, the resources it holds, can't stop short of or has behind it, and
	// which trains go first or come after it on its line.
	void FillSippTrain(const FATTrafficTrain& State, const FATSippGraph& Graph, const TMap<const AFGTrain*, int32>& SlotOf, FATSippTrain& Out) const;
	// Keeps a self-driving train's plan from a cycle for its grants, and takes its new route if the cycle rerouted it.
	void ApplyPlan(FATTrafficTrain& State, const FATSippCycle& Cycle, int32 Slot);
	void ApplyReroute(FATTrafficTrain& State, const FATSippCycle& Cycle, int32 Slot);
	// Returns true when State's route is due for a search for a faster one.
	bool IsSearchDue(FATTrafficTrain& State, float DeltaSeconds);
	// Indexes State's route: the route step of each track (first time on the route) and of the switch before it.
	void IndexRoute(FATTrafficTrain& State) const;
	// Builds the holder and vehicle indexes from every train's holdings (mHoldersValid until the update ends).
	void IndexHolders();
	// Adds what State holds now to the holder index.
	void AddHolders(FATTrafficTrain& State);
	// The trains that may hold Key, in mTrains order; every train when the index isn't built.
	void GetHolders(const FResourceKey& Key, TArray<FATTrafficTrain*, TInlineAllocator<8>>& Out) const;
	// The overlap checks after the grants: CHECK FAILED (two trains hold one track or crossing zone) and CROSSING (a train
	// stands on a crossing zone another holds).
	void CheckConflicts(const TArray<FATTrafficTrain*>& Driving, double Now);
	// Whether a conflict line of Kind for the pair at Key is due: the first time, then at most once a minute while it
	// lasts; OutSince is how many updates it was seen since it was last logged.
	bool IsConflictLogDue(uint8 Kind, const FATTrafficTrain& State, const FATTrafficTrain& Other, const FResourceKey& Key, double Now, int32& OutSince);
	// Returns the step of Of's route at which Other's front stands, the same way and ahead of Of's front, or INDEX_NONE.
	int32 FrontIndexOn(const FATTrafficTrain& Of, const FATTrafficTrain& Other) const;
	// Sets PlanRank of the self-driving trains in Trains and sorts them by it: a train ahead of another on that one's
	// route first, else the one that set off on its leg first.
	void RankTrains(TArray<FATTrafficTrain*>& Trains) const;
	// Returns true if Other has to pass Self before it gets to Key: Self's front stands on Other's route, the same way,
	// before Key, and both routes run over the same tracks from there up to Key.
	bool IsBehind(const FATTrafficTrain& Other, const FATTrafficTrain& Self, const FResourceKey& Key) const;
	void RemoveBookings(const AFGTrain* Owner);
	// Works out State's next leg from the station it is docked at, from its timetable and the game's pathfinder.
	void PredictDeparture(FATTrafficTrain& State, double Now);
	// The game's path for the train from where it stands to To, from the locomotive with the shortest one (bOutLead: the
	// lead one); false if there is none.
	bool FindLeg(const FATTrafficTrain& State, AFGBuildableRailroadStation* To, TArray<FATRouteStep>& OutRoute, float& OutLength, bool& bOutLead) const;
	// The first train with a vehicle on State's route ahead of its body, or on a switch there; OutWhere names the track.
	const FATTrafficTrain* FindTrainInWay(const FATTrafficTrain& State, FString& OutWhere) const;

	// A leg another mod asked about with ExternalCheckLeg, planned by the next cycle after every other train.
	struct FLegCheck
	{
		TWeakObjectPtr<AFGBuildableRailroadStation> To;
		TArray<FATRouteStep> Route;
		float FrontAhead = 0.f;
		double AskedAt = 0.0;
		// Whether a cycle planned it; when the plan gets it there (ATSippNever if not, world s) and why not.
		bool bDone = false;
		double Arrival = 0.0;
		FString Reason;
	};
	TMap<TWeakObjectPtr<AFGTrain>, FLegCheck> mLegChecks;
	// Notes docking and departure; a dock seen from its start teaches the dwell.
	void TrackDocking(FATTrafficTrain& State, AFGTrain* Train, double Now);
	// Expected stay of Train at Station under the stop's Rules (null if unknown), with Transfer as in DockTransfer: at a
	// station without freight platforms, the train's last stay there, else none; a load or unload once is the freight
	// platforms' transfer if there is cargo to move (as at the train's last stay there while not known), else the stop's
	// duration; a full load or unload, or unknown rules, as long as the train's last such stay there, else the default. [s]
	float GetExpectedStay(const AFGTrain* Train, const AFGBuildableRailroadStation* Station, const FTrainDockingRuleSet* Rules, int32 Transfer) const;
	// The stay of a load or unload once that moves cargo: as measured, else the platforms' transfer time plus the
	// docking itself, else the default. [s]
	float GetTransferStay() const;
	// Whether a freight or fluid platform is in the platform chain on either side of Station, up to the next station.
	bool HasCargoPlatforms(const AFGBuildableRailroadStation* Station) const;
	// The docking rules of the stop at Index of Train's timetable if it is at Station, else null.
	static const FTrainDockingRuleSet* GetStopRules(const AFGTrain* Train, int32 Index, const AFGBuildableRailroadStation* Station, FTrainDockingRuleSet& Storage);
	// How far State's front is ahead of the start of Route, from its vehicles. [cm]
	float ComputeFrontAhead(const FATTrafficTrain& State, const TArray<FATRouteStep>& Route) const;
	// Sets State's claims: the route resources from its front up to its stopping distance plus lookahead that it may
	// enter now: booked for it, no other train booked there first or standing there, except one it follows the same way.
	void GrantFromPlan(FATTrafficTrain& State, double Now);
	// Returns true if Self may enter Key, at its route step Index, At [cm] ahead of its front, with its booking entering
	// at Enter (bHeldBefore: it was granted it last time; bCommitted: it can't stop short of it any more): nobody else
	// owns it or one that does is sure to be out of it in time, and it kept it or no train that doesn't own it goes first
	// by the plan (inside a junction group given whole, bOrder false: by the plan unless that train waits on this one);
	// otherwise sets the train in the way and why. A train it follows the same way is added to its followed trains, one
	// it goes in behind as it clears in time to its clearing trains.
	// Where the front is when the whole body is clear of every switch and crossing zone of the junction group whose
	// first zone is on route step Index from JunctionAt [cm from the front] on: zones starting before the body has
	// cleared the last join the group (Docs/Debugging.md, "1.17.0"). The route's end if that is sooner. [cm]
	float GetGroupEnd(const FATTrafficTrain& State, int32 Index, float JunctionAt) const;

	// The train with a vehicle nearest ahead of the front on this train's path within Until [cm], nullptr if none; trains
	// in Skip don't count.
	const FATTrafficTrain* FindVehicleWithin(const FATTrafficTrain& State, float Until, const TArray<const FATTrafficTrain*>* Skip = nullptr) const;
	// The train that keeps State out of a junction group it stands clear of at GroupEnd [cm from the front]: the nearest
	// with a vehicle on its path up to there and its stop distance, except trains ahead going the same way through it
	// (IsLeaderThrough) and trains leaving its path in time (LeavesWayInTime), which it follows; those go into
	// OutFollowed. Nullptr if none. With OutStandAt, a standing train it
	// may queue behind inside the group (GetQueueStand) is no blocker either: OutStandAt is where its front stands then
	// [cm], else -1.
	const FATTrafficTrain* FindJunctionBlocker(const FATTrafficTrain& State, float GroupEnd, TArray<const FATTrafficTrain*>* OutFollowed = nullptr,
		float* OutStandAt = nullptr) const;
	// Where State's front stands queued behind Leader, a train standing (or docked) ahead on its route [cm], if no other
	// train has a switch or crossing zone booked that its body would stand on there; -1 if not (Docs/Debugging.md, "3.2.0").
	float GetQueueStand(const FATTrafficTrain& State, const FATTrafficTrain& Leader) const;
	// Other is a managed train ahead of State on its route going the same way, moving, sure to travel far enough that its
	// rear clears GroupEnd (GetSureTravel), and any vehicle still on another track is out of the switch it comes onto
	// State's route by in time (ClearsInTime) (Docs/Debugging.md, "3.1.0", "3.4.0").
	bool IsLeaderThrough(const FATTrafficTrain& State, const FATTrafficTrain& Other, float GroupEnd) const;

	// How far ahead a plan of this train books for the others (FATSippTrain::Horizon): to the first place at least its
	// stopping distance from its cruise, its length and the look-ahead ahead where its front stops at a track end with
	// its whole body clear of every switch and crossing zone and on no track another train's route (mRouteExits) runs the
	// other way. MAX_flt if its route has none. [cm from the front]
	float GetBookingHorizon(const FATTrafficTrain& State) const;

	// Per track, the connections the routes of all trains (and docked trains' next legs) leave it through, as the last
	// planning cycle began: which way trains are headed on it.
	TMap<const AFGBuildableRailroadTrack*, TArray<const UFGRailroadTrackConnectionComponent*>> mRouteExits;

	// What holds a standing self-driving train where it is, whatever any plan says: a vehicle of another train on its way
	// on up to where it would stand clear of the junction it waits at (FindJunctionBlocker), or close ahead of it on plain
	// track and not moving on ahead of it the same way. nullptr if nothing does.
	const FATTrafficTrain* FindPhysicalHold(const FATTrafficTrain& State) const;
	// FindVehicleWithin, passing over trains ahead on State's route the same way that are moving.
	const FATTrafficTrain* FindStandingWithin(const FATTrafficTrain& State, float Until) const;

	// Clear in time (Docs/Debugging.md, "3.4.0").
	// How far Holder's front travels until its rear is out of Key, which its front has entered already; -1 if its front
	// hasn't entered Key yet, or Key isn't under it. [cm]
	float GetLeaveDistance(const FATTrafficTrain& Holder, const FResourceKey& Key) const;
	// How far Holder is sure to travel on from where it is: up to the end of its authority (its goal when that is where
	// its authority ends), and no further than its own leaders let it with their strongest braking; 0 for a train this
	// mod doesn't drive. [cm]
	float GetSureTravel(const FATTrafficTrain& Holder) const;
	// The soonest State's front can be Distance ahead, at the full traction of its locomotives from its speed now. [s]
	float GetEarliestArrival(const FATTrafficTrain& State, float Distance) const;
	// Whether Holder, moving, is sure to have its rear Clear [cm] on (GetLeaveDistance) before State's front can be At [cm]
	// ahead, by ClearMarginSeconds with bMargin (a new grant; one kept needs no margin): within the travel it is sure of,
	// braking no harder than evenly to a stop at its end.
	bool ClearsInTime(const FATTrafficTrain& State, const FATTrafficTrain& Holder, float Clear, float At, bool bMargin = true) const;
	// Whether Other, with a vehicle on State's route up to Until [cm from the front], is leaving that stretch for good and
	// clears it in time (ClearsInTime) before State's front reaches its nearest vehicle.
	bool LeavesWayInTime(const FATTrafficTrain& State, const FATTrafficTrain& Other, float Until) const;
	// Whether a booking of Booker on Key no longer counts: Booker is driven, not docked, doesn't hold Key and Key isn't on
	// its route ahead any more.
	bool HasPassed(const FATTrafficTrain& Booker, const FResourceKey& Key) const;
	// Whether Waiter waits for Target, directly or through up to JunctionWaitChain trains each waiting for the next.
	bool WaitsOn(const FATTrafficTrain& Waiter, const FATTrafficTrain& Target) const;
	// Counts the switches and crossing zones State has just come onto that another train left a moment before, and notes
	// the ones it has just left. WasOnJoints, WasOnCrossings: the ones it was on before.
	void NoteHandovers(FATTrafficTrain& State, const TSet<int32>& WasOnJoints, const TSet<int32>& WasOnCrossings, double Now);

	bool CanEnter(FATTrafficTrain& Self, const FResourceKey& Key, int32 Index, float At, double Enter, bool bHeldBefore, bool bCommitted,
		const UFGRailroadTrackConnectionComponent* Via, const UFGRailroadTrackConnectionComponent* Exit, double Now, const FATTrafficTrain*& OutBlocker,
		FString& OutWhy, bool bOrder = true) const;
	// Returns true if Other has a vehicle on the switch's fouling zone or crossing zone Key on a track that isn't on
	// Self's route or under Self.
	bool HasVehicleOffRoute(const FATTrafficTrain& Other, const FATTrafficTrain& Self, const FResourceKey& Key) const;
	// Returns the last route step the train can no longer change: what it holds and what it can't stop short of.
	int32 GetRouteCommit(const FATTrafficTrain& State) const;
	// Rebuilds the network copy the planner runs on.
	void BuildSearchGraph(const TArray<AFGBuildableRailroadTrack*>& Tracks, int32 JointCount);

	TMap<FResourceKey, TArray<FBooking>> mBookings;
	TMap<FObjectKey, FOwnerBookings> mOwnerBookings;
	// The network as the route searches see it, from the last conflict model rebuild.
	TSharedPtr<const FATSippGraph, ESPMode::ThreadSafe> mSearchGraph;
	// The planning cycle running on a worker, if any, and the time since the last one started. [s]
	TSharedPtr<FATSippCycle, ESPMode::ThreadSafe> mCycle;
	float mSinceCycle = 0.f;
	// Whether the first cycle since traffic control started has been planned.
	bool mPlannedOnce = false;
	// The traffic state of each train by its pointer, for the current update.
	TMap<const AFGTrain*, FATTrafficTrain*> mStateOf;
	// Last full load or unload stay, or stay at a station without freight platforms, of each train at each station [s],
	// and whether its last stay there moved cargo.
	TMap<TPair<FObjectKey, FObjectKey>, float> mDwell;
	// Stations without freight platforms already logged.
	mutable TSet<FObjectKey> mNoCargoLogged;
	TMap<TPair<FObjectKey, FObjectKey>, bool> mLastTransfer;
	// Stay of a load or unload once that moves cargo, as measured, and the freight platforms' transfer time (-1 until
	// known). [s]
	float mTransferStay = -1.f;
	float mPlatformSeconds = -1.f;
	// Planner counters since the last summary.
	int32 mPlans = 0;
	int32 mPlanWaits = 0;
	int32 mPlanFailures = 0;
	// Failed plans that named no train, and those of them whose search stopped at the state limit.
	int32 mPlanUnnamed = 0;
	int32 mPlanOutOfRoom = 0;
	// Failed plans of moving trains whose new next stop was too close to stop at with normal braking.
	int32 mPlanTooClose = 0;
	// Failed plans that left the train standing on another train's way, with no stop in nobody's way in reach.
	int32 mPlanStoodInWay = 0;
	// Failed plans that left the train standing on the route of a train that goes elsewhere, with no stop off such routes in
	// reach (Docs/Debugging.md, "2.2.0").
	int32 mPlanStoodOnRoute = 0;
	int32 mPlanCommitted = 0;
	int32 mPlanReroutes = 0;
	int32 mPlanPredictions = 0;
	int32 mPlanUpdates = 0;
	int32 mCycles = 0;
	int32 mPlanReorders = 0;
	int32 mCyclesLate = 0;
	double mCycleMilliseconds = 0.0;
	// The last planner round on a worker. [ms]
	double mLastCycleMs = 0.0;
	// Deadlocks passed through since the world loaded.
	int32 mPassThroughs = 0;
	double mPlanSeconds = 0.0;
	double mPlanSummaryAt = 0.0;
	double mPlanSlowLoggedAt = -1e9;
	// The trains described by the last wait dump: what they waited for then and when. [world seconds]
	TMap<FObjectKey, TPair<FString, double>> mWaitDumped;
	double mWaitDumpAt = 0.0;
	// CHECK FAILED and CROSSING lines by kind, train pair and place: when each was last logged (world seconds) and how many
	// updates it was seen since, so each is logged once and then at most once a minute while it lasts.
	struct FATLogged
	{
		double At = 0.0;
		int32 Since = 0;
	};
	TMap<TTuple<uint8, FObjectKey, FObjectKey, FResourceKey>, FATLogged> mLoggedConflicts;
	// Trains that may hold each track, switch and crossing zone (more than do: HoldsTrack, HoldsJoint and HoldsCrossing
	// decide), and the trains with a vehicle on each track, while an update grants and checks (mHoldersValid): the checks
	// look at those trains only, in mTrains order.
	using FATHolders = TArray<FATTrafficTrain*, TInlineAllocator<2>>;
	TMap<const AFGBuildableRailroadTrack*, FATHolders> mTrackHolders;
	TMap<int32, FATHolders> mJointHolders;
	TMap<int32, FATHolders> mCrossingHolders;
	TMap<const AFGBuildableRailroadTrack*, FATHolders> mVehicleTrains;
	bool mHoldersValid = false;
	// Switches set for a train while the game wouldn't have (another train within 12 m), for a derailment's report: when
	// (world seconds), for which train, and the track before the switch.
	struct FATSwitchSet
	{
		double At = 0.0;
		FString Train;
		FString Track;
	};
	TArray<FATSwitchSet> mForcedSwitches;
	// Game-thread time by part since the last summary: reading trains, applying a cycle's plans, starting a cycle, the
	// grants, the checks, and what follows the planner (pass-through, deadlocks). [s]
	double mTimeRead = 0.0;
	double mTimeApply = 0.0;
	double mTimeStart = 0.0;
	double mTimeGrant = 0.0;
	double mTimeChecks = 0.0;
	double mTimeAfter = 0.0;
	// Handovers since the last summary: who left each switch and crossing zone last and when (world seconds), the gaps
	// from one train's rear out to the next train's front in [s], the speeds trains came onto them at [cm/s], and how
	// many of those trains had stood within HandoverStoodSeconds before.
	struct FATLeft
	{
		TWeakObjectPtr<AFGTrain> Train;
		double At = 0.0;
	};
	TMap<int32, FATLeft> mJointLeft;
	TMap<int32, FATLeft> mCrossingLeft;
	TArray<float> mHandoverGaps;
	TArray<float> mHandoverSpeeds;
	int32 mHandoverStood = 0;
	// Held-in-place spells that ended since the last summary, in [s]; bookings passed over as their owner had passed
	// the place; plan orders kept inside junction groups and ones given up for a train that waits on this one; grants
	// past a train clearing in time, and misses.
	TArray<float> mHeldSpells;
	// How long each train that pulled out since the last summary stood after undocking. [s]
	TArray<float> mPullOuts;
	mutable int32 mPassedBookings = 0;
	mutable int32 mGroupOrderWaits = 0;
	mutable int32 mGroupOrderYields = 0;
	mutable int32 mClearInTimeGrants = 0;
	int32 mClearMisses = 0;
	// Pairs of tracks the game counts as overlapping that were logged as not crossing.
	TSet<FString> mLoggedClearPairs;

	// Locomotives hill help has changed.
	TMap<TWeakObjectPtr<AFGRailroadVehicle>, FATVehicleBase> mVehicleBase;

	bool mEnabled = false;
	bool mRerouteEnabled = true;
	float mUpdateTimer = 0.f;
	// Seconds since the last traffic update.
	float mSinceUpdate = 0.f;
	float mSettingsTimer = 0.f;
	float mPhaseReportTimer = 0.f;
	// Settings as last read, to notice changes; unset until first read.
	TOptional<bool> mConfigTraffic;
	TOptional<bool> mConfigRerouting;
	TOptional<bool> mConfigDetailedLog;
	// The Mods menu settings as last read.
	FATSettings mSettings;
	TMap<TWeakObjectPtr<AFGTrain>, FATTrafficTrain> mTrains;

	// Crossing zones by track, and how many crossings there are.
	TMap<const AFGBuildableRailroadTrack*, TArray<FATZone>> mZonesOf;
	int32 mCrossingCount = 0;
	TMap<const UFGRailroadTrackConnectionComponent*, int32> mJointOf;
	TMap<const UFGRailroadTrackConnectionComponent*, float> mFoulOf;
	TMap<int32, float> mJointFoul;
	double mConflictsBuiltAt = -1e9;
	// The network fingerprint the conflict model was built from, and when it was last compared. [platform seconds]
	uint32 mNetworkFingerprint = 0;
	double mNetworkCheckedAt = -1e9;
	// mConflictsBuiltAt as of the last traffic update.
	double mConflictsSeenAt = -1e9;
	// Set when a route ran onto a track missing from the conflict model, or the track clearance changed.
	mutable bool mConflictsStale = false;
	// Deadlocks going on, by their trains' names: when each was first and last seen (world seconds).
	// When a stall was first and last seen, and when its first train's plan moved off as seen at DepartAt (-1 none).
	// [world seconds]
	struct FDeadlockSeen
	{
		double First = 0.0;
		double Last = 0.0;
		double Depart = -1.0;
		double DepartAt = 0.0;
	};
	TMap<FString, FDeadlockSeen> mDeadlocks;
};
