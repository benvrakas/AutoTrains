#pragma once

#include "CoreMinimal.h"
#include <atomic>

class AFGBuildableRailroadTrack;
class AFGTrain;
class UFGRailroadTrackConnectionComponent;

// An open-ended time: a stay nobody knows the end of, or a resource held for good. [world s]
constexpr double ATSippNever = 1e12;
// A train's traction when not known: no climb is too steep for it. [cm/s^2]
constexpr float ATSippNoClimbLimit = 1e6f;

// A crossing zone on a track: its resource and the stretch of the track it covers, from the end of the track's
// connection 0. [cm]
struct FATSippZone
{
	int32 Resource = INDEX_NONE;
	float From = 0.f;
	float To = 0.f;
};

// The track network as plain data, so planning runs off the game thread without touching a UObject. Built on the game
// thread with the conflict model; never changed after. A resource is a track (0 .. tracks - 1), a switch joint's
// fouling zone (tracks + joint) or a crossing zone (tracks + joints + crossing).
struct FATSippGraph
{
	// Per connection (a track end; as a search node: the front at that end, about to leave the track through it): its
	// track, the connection at the track's other end, its switch joint (INDEX_NONE if none) and how far the joint's
	// fouling zone reaches along the track, how far short of it a train stops [cm], whether the game's one-way rule
	// forbids passing it (a signal seen from behind), and the connections of the tracks attached to it.
	TArray<int32> TrackOf;
	TArray<int32> OppositeOf;
	TArray<int32> JointOf;
	TArray<float> FoulOf;
	TArray<float> StopMarginOf;
	TArray<bool> OneWay;
	TArray<TArray<int32>> Attached;
	// Per connection: the next one when nothing is decided there (one track attached, no switch joint, no one-way
	// signal, neither track a platform, the next one without crossings), else INDEX_NONE.
	TArray<int32> Through;
	// Per connection: its height [cm], and whether a train leaving its track through it runs from the end of the
	// track's connection 0.
	TArray<float> ZOf;
	TArray<bool> AtEnd;
	// Per track: its length [cm] and its crossing zones.
	TArray<float> Length;
	TArray<TArray<FATSippZone>> ZonesOf;
	// Number of crossing zones, and how far a waiting train stops short of one. [cm]
	int32 NumCrossings = 0;
	float StopDistance = 1000.f;
	// Per joint: the longest fouling zone of its tracks, and the longest of all. [cm]
	TArray<float> JointFoul;
	float MaxJointFoul = 0.f;
	// Game thread only: the objects behind the indices.
	TArray<TWeakObjectPtr<UFGRailroadTrackConnectionComponent>> Connections;
	TArray<const AFGBuildableRailroadTrack*> Tracks;
	TMap<const UFGRailroadTrackConnectionComponent*, int32> ConnectionIndex;
	TMap<const AFGBuildableRailroadTrack*, int32> TrackIndex;

	int32 NumResources() const { return Length.Num() + JointFoul.Num() + NumCrossings; }
	int32 JointResource(int32 Joint) const { return Length.Num() + Joint; }
	int32 CrossingResource(int32 Crossing) const { return Length.Num() + JointFoul.Num() + Crossing; }
	bool IsJoint(int32 Resource) const { return Resource >= Length.Num() && Resource < Length.Num() + JointFoul.Num(); }
};

enum class EATSippKind : uint8
{
	// A self-driving train's plan.
	Moving,
	// A train this mod doesn't drive, where it stands.
	Standing,
	// A docked train's stay and its next leg.
	Predicted,
};

// A booking as the planner holds it: the owner's slot in the cycle, when it holds the resource (world seconds), the
// connection it leaves a track through and, at a joint, the one it comes from (INDEX_NONE if unknown). Locked: nobody
// books ahead of it (owned and not given up). Held: granted to a standing owner, which may give it up. Committed:
// the owner can't give way there.
struct FATSippBooking
{
	int32 Owner = INDEX_NONE;
	double Enter = 0.0;
	double Clear = 0.0;
	int32 Exit = INDEX_NONE;
	int32 Via = INDEX_NONE;
	EATSippKind Kind = EATSippKind::Moving;
	bool bLocked = false;
	bool bHeld = false;
	bool bCommitted = false;
};

// Every booking by resource, and the resources each owner has bookings on.
struct FATSippTable
{
	TArray<TArray<FATSippBooking>> ByResource;
	TArray<TArray<int32>> OwnerResources;

	void Init(int32 Resources, int32 Owners);
	void Add(int32 Resource, const FATSippBooking& Booking);
	void Remove(int32 Owner);
};

// One resource a plan passes: the front positions at which it enters it (<= 0: entered already) and its tail has
// cleared it [cm from where the front is now], the times [world s], the route step it belongs to (INDEX_NONE for what
// the tail holds behind the route), and its connections as in a booking.
struct FATSippPass
{
	int32 Resource = INDEX_NONE;
	int32 Exit = INDEX_NONE;
	int32 Via = INDEX_NONE;
	float EnterAt = 0.f;
	float ClearAt = 0.f;
	double Enter = 0.0;
	double Clear = 0.0;
	int32 Step = INDEX_NONE;
	bool bLocked = false;
	bool bHeld = false;
	bool bCommitted = false;
};

enum class EATSippTurn : uint8
{
	// Books what it stands on until StandUntil.
	Standing,
	// Plans and books its route.
	Plan,
};

// One train's turn in a planning cycle.
struct FATSippTrain
{
	EATSippTurn Turn = EATSippTurn::Standing;
	EATSippKind Kind = EATSippKind::Standing;
	// Place in the planning order of self-driving trains (INDEX_NONE for others), and whether its plan keeps clear of
	// the uncommitted bookings of self-driving trains planned before it only (else of none of them).
	int32 Rank = INDEX_NONE;
	bool bRanked = true;
	// Standing: the resources it stands on, booked locked until StandUntil.
	TArray<int32> Standing;
	double StandUntil = ATSippNever;
	// Plan: the connection it leaves each route track through, from the track its front is on, and how far its front
	// is from the end of that first track [cm]; whether the last step is its goal (else the route was cut short where
	// the network copy ends).
	TArray<int32> Route;
	float FirstEnd = 0.f;
	bool bGoal = true;
	// Where its front stops behind the nearest vehicle of a standing train ahead on its route, -1 if none. [cm from the
	// front now]
	float BehindAt = -1.f;
	// The furthest its front gets along its route, behind a train ahead there that stands for good (the gap to it and
	// the room that train has left), and that train's slot; -1 and INDEX_NONE if none. [cm from the front now]
	float HeldAt = -1.f;
	int32 HeldBy = INDEX_NONE;
	// What its tail holds behind the route (entered, locked), and which route resources are locked or held.
	TArray<FATSippPass> Tail;
	TSet<int32> Locked;
	TSet<int32> Held;
	// Slots whose bookings go first wherever they meet this train's way (trains ahead of it on its route), and, per slot,
	// the resources that train only gets to after this one (it is behind this one on the same line).
	TSet<int32> First;
	TMap<int32, TSet<int32>> Behind;
	// Slots this train was put before on this leg after its plan failed; they don't go back before it.
	TSet<int32> MovedAheadOf;
	// Its length [cm], cruising speed [cm/s], planned acceleration and service braking [cm/s^2], speed now [cm/s],
	// whether it stands, the earliest it may move off and its stay at the goal (world s, ATSippNever if unknown).
	float Length = 0.f;
	float Cruise = 500.f;
	float Accel = 100.f;
	float Brake = 100.f;
	float Speed = 0.f;
	// Full traction at low speed as acceleration on level track, on its own and from where it is now (with the hill
	// help if that's on). [cm/s^2]
	float Climb = ATSippNoClimbLimit;
	float StartClimb = ATSippNoClimbLimit;
	// Heights of its front and rear cars' centres, and how far ahead of its front they are (negative). [cm]
	float FrontZ = 0.f;
	float RearZ = 0.f;
	float FrontZAt = 0.f;
	float RearZAt = 0.f;
	bool bStanding = false;
	// Standing with the body ahead of its rear on a switch's fouling zone or a crossing zone (the tail's part is in Tail).
	bool bFrontOnJunction = false;
	double MinDepart = 0.0;
	double GoalDwell = 0.0;
	// Only asked about: planned after every other train, never moved up before one.
	bool bProbe = false;
	// Tests only: the search notes why it left moves out (FATSippResult::Trace).
	bool bTrace = false;
	// The slots it waited for at the end of the last cycle (its plan's wait, what held up its failed plan, the train it
	// queues behind or that holds it where it stands), for the wait chains (FATSippCycle::WaitsFor).
	TArray<int32> WaitsFor;
	// What its plan books for the other trains: what its front enters up to here, past which its route is a plan, not a
	// promise (Docs/Debugging.md, "2.0.0"); locked, held and committed passes always. [cm from the front now]
	float Horizon = MAX_flt;
	// Route search: whether to look for a faster route beyond route step Commit, and the gain a new one needs. [s] [%]
	bool bSearch = false;
	int32 Commit = 0;
	float MinGainSeconds = 0.f;
	float MinGainPercent = 0.f;
};

// A train's plan from a cycle.
struct FATSippResult
{
	bool bPlanned = false;
	// The route planned (connections, from the track the front is on) and what it passes, timed.
	TArray<int32> Route;
	TArray<FATSippPass> Passes;
	// When the front reaches the goal's track end (ATSippNever if not).
	double Arrival = ATSippNever;
	// The first wait still ahead (bWaits): at which route step's end it stands (-1 where it is now), until when, and for
	// whose booking (slot). bWaits because -1 is also INDEX_NONE: until 3.3.0 a wait where the train stood read as none
	// (Docs/Debugging.md, "3.3.0").
	bool bWaits = false;
	int32 WaitStep = INDEX_NONE;
	double WaitUntil = 0.0;
	int32 WaitFor = INDEX_NONE;
	// How far short of that step's track end the front stands for the wait. [cm]
	float WaitShort = 0.f;
	// Failed: no way to the goal; it stands for good at the end of route step StandStep (-1 where it is now), held up by
	// BlockedBy's booking on BlockedAt (INDEX_NONE if unknown).
	bool bFailed = false;
	int32 StandStep = -1;
	// Where a failed plan stands (Docs/Debugging.md, "3.0.0"); 0 for a plan that reaches its goal. Where it may stop:
	// 1 its furthest such place off the route of every train that goes elsewhere, 2 its furthest such place, on the route
	// of a train that goes elsewhere (StandOnRouteOf). With none in reach: 3 its furthest stop clear of switches,
	// crossings and later bookings, 4 where it is, clear of switches and crossings, 5 its furthest stop, 6 its furthest
	// state; on the route of a train it waits for (StandOnRouteOf) if any.
	int32 StandKind = 0;
	int32 StandOnRouteOf = INDEX_NONE;
	int32 BlockedBy = INDEX_NONE;
	int32 BlockedAt = INDEX_NONE;
	// Whether BlockedBy's booking counted only because that train plans first.
	bool bBlockedByRank = false;
	// Failed with no booking named and the search stopped at its state limit: a planner fault to report.
	bool bOutOfRoom = false;
	// A train booked first on a resource this one can't stop short of any more, and that resource.
	int32 CommittedWith = INDEX_NONE;
	int32 CommittedAt = INDEX_NONE;
	// Its pass's times there and the gap the bookings leave, for the log.
	FString CommittedDetail;
	// Rerouted: the arrival on the route it had, and the route search's effort.
	bool bRerouted = false;
	double OldArrival = ATSippNever;
	int32 SearchStates = 0;
	double SearchMilliseconds = 0.0;
	// A route search that found nothing: the booking that ended the attempt that got furthest (its train's slot and the
	// resource), whether it stopped at its state limit, and the waits it needed but may not make there (CanStandAt): on a
	// junction, where another train is booked.
	int32 SearchBlockedBy = INDEX_NONE;
	int32 SearchBlockedAt = INDEX_NONE;
	bool bSearchOutOfRoom = false;
	int32 SearchRefusedJunction = 0;
	int32 SearchRefusedBooked = 0;
	// The plan's search: its states, and the moves it left out because the train couldn't reach the speed, its tail
	// couldn't keep to a window, the stay at the goal didn't fit, it would have stalled on a climb, or it would have
	// waited long across a junction.
	int32 States = 0;
	int32 RejectedMotion = 0;
	int32 RejectedTail = 0;
	int32 RejectedStay = 0;
	int32 RejectedClimb = 0;
	int32 RejectedJunction = 0;
	// With FATSippTrain::bTrace: the moves the search left out, and why.
	TArray<FString> Trace;
};

// One planning cycle: every train in turn (Order, slot order unless a failure moved a train up) removes its own
// bookings and books its new plan around the others' in its scope. Filled on the game thread, run on a worker, read
// back on the game thread once bDone.
struct FATSippCycle
{
	TSharedPtr<const FATSippGraph, ESPMode::ThreadSafe> Graph;
	double Now = 0.0;
	double Headway = 0.0;
	// Most search states one plan may use.
	int32 MaxStates = 200000;
	TArray<FATSippTrain> Trains;
	FATSippTable Table;
	// Per track, the slots whose route runs over it, from their front on (a docked train's: its next leg). Filled by Run.
	TMap<int32, TArray<int32>> RouteOn;
	// Per slot, the slots it waits for: each train's FATSippTrain::WaitsFor, replaced by its new plan's at its turn. A
	// train's wait chain is everything reachable from it here. Filled by Run.
	TArray<TArray<int32>> WaitsFor;
	TArray<FATSippResult> Results;
	// The order the turns were planned in, and the (train, train it goes before from the next cycle on) move.
	TArray<int32> Order;
	TArray<TPair<int32, int32>> Reordered;
	double Milliseconds = 0.0;
	std::atomic<bool> bDone{false};
	// Game thread only: the train of each slot.
	TArray<TWeakObjectPtr<AFGTrain>> Owners;
};

namespace ATSipp
{
	// Plans every train of the cycle on worker threads (route searches in parallel first, then the turns in order) and
	// sets bDone when finished.
	void Launch(const TSharedRef<FATSippCycle, ESPMode::ThreadSafe>& Cycle);

	// The cycle itself, on the calling thread.
	void Run(FATSippCycle& Cycle);
}
