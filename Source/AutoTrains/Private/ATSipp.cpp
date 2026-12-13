#include "ATSipp.h"
#include "Algo/Reverse.h"
#include "Async/Async.h"
#include "Async/ParallelFor.h"
#include "HAL/PlatformTime.h"

void FATSippTable::Init(int32 Resources, int32 Owners)
{
	ByResource.Reset();
	ByResource.SetNum(Resources);
	OwnerResources.Reset();
	OwnerResources.SetNum(Owners);
}

void FATSippTable::Add(int32 Resource, const FATSippBooking& Booking)
{
	if (ByResource.IsValidIndex(Resource) && OwnerResources.IsValidIndex(Booking.Owner))
	{
		ByResource[Resource].Add(Booking);
		OwnerResources[Booking.Owner].Add(Resource);
	}
}

void FATSippTable::Remove(int32 Owner)
{
	if (!OwnerResources.IsValidIndex(Owner))
	{
		return;
	}
	for (const int32 Resource : OwnerResources[Owner])
	{
		ByResource[Resource].RemoveAll([Owner](const FATSippBooking& Booking) { return Booking.Owner == Owner; });
	}
	OwnerResources[Owner].Reset();
}

namespace
{
	// A train standing at a track end tries at most MaxWindows windows of the way on, each found within MaxShifts
	// moves of its departure.
	constexpr int32 MaxWindows = 4;
	constexpr int32 MaxShifts = 24;
	// A wait shorter than this isn't one. [s]
	constexpr double MinWaitSeconds = 0.5;
	// A standing train tries this many departures from where it stands, each with an equal share of the state limit
	// (Docs/Debugging.md, "1.9.0", "1.14.0").
	constexpr int32 DepartPasses = 4;
	// A search for another route over the whole network gets this share of the state limit.
	constexpr int32 RouteSearchShare = 4;
	// A move shorter than this is none, and a train slower than this at a track end stops there instead. [cm] [cm/s]
	constexpr float MinMove = 1.f;
	// A failed plan looks at most this many stops for where it may stand for good, once it has found one.
	constexpr int32 MaxStandChecks = 20000;
	constexpr float MinPassSpeed = 50.f;
	// Speeds a train may pass a track end at besides the fastest and slowest it can reach there, as shares of its
	// cruising speed, and the number of speed bands its states there are told apart by.
	constexpr float PassShares[] = {0.25f, 0.5f, 0.75f};
	// Gravity, and the least speeding up and braking a train plans with on a slope. [cm/s^2]
	constexpr float Gravity = 980.f;
	constexpr float MinSlopeAccel = 5.f;
	constexpr float MinSlopeBrake = 20.f;
	constexpr float SpeedBands = 32.f;

	bool IsNever(double Time)
	{
		return Time >= ATSippNever * 0.5;
	}

	// Time from standstill over Distance, speeding up at Accel to Top. [s]
	double RestTime(float Distance, float Top, float Accel)
	{
		if (Distance <= 0.f)
		{
			return 0.0;
		}
		const float ToTop = FMath::Square(Top) / (2.f * Accel);
		return Distance <= ToTop ? FMath::Sqrt(2.f * Distance / Accel) : Top / Accel + (Distance - ToTop) / Top;
	}

	// Time over Distance from speed From, speeding up at Accel towards Top. [s]
	double TimeFrom(float From, float Distance, float Top, float Accel)
	{
		if (Distance <= 0.f)
		{
			return 0.0;
		}
		if (From >= Top)
		{
			return Distance / Top;
		}
		const float ToTop = (FMath::Square(Top) - FMath::Square(From)) / (2.f * Accel);
		return Distance <= ToTop ? (FMath::Sqrt(FMath::Square(From) + 2.f * Accel * Distance) - From) / Accel : (Top - From) / Accel + (Distance - ToTop) / Top;
	}

	// The fastest motion over Length from speed From to speed To: speeding up at Accel towards Top, then braking at
	// Brake. [cm] [cm/s] [cm/s^2]
	struct FEdge
	{
		float Length = 0.f;
		float From = 0.f;
		float To = 0.f;
		float Peak = 0.f;
		float SpeedUp = 0.f;
		float SlowDown = 0.f;
		float Accel = 1.f;
		float Brake = 1.f;

		// Returns false if To can't be reached from From over Length; bHarder: braking harder than Brake where it must.
		bool Make(float InLength, float InFrom, float InTo, float Top, float InAccel, float InBrake, bool bHarder)
		{
			Length = InLength;
			From = InFrom;
			To = InTo;
			Accel = InAccel;
			Brake = InBrake;
			const float FromSquared = FMath::Square(From);
			const float ToSquared = FMath::Square(To);
			if (bHarder && Length > 0.f)
			{
				Brake = FMath::Max(Brake, (FromSquared - ToSquared) / (2.f * Length));
			}
			if (ToSquared > FromSquared + 2.f * Accel * Length + 1.f || ToSquared < FromSquared - 2.f * Brake * Length - 1.f)
			{
				return false;
			}
			// The highest speed reachable between speeding up from From and braking to To.
			const float PeakSquared = (Length + FromSquared / (2.f * Accel) + ToSquared / (2.f * Brake)) / (1.f / (2.f * Accel) + 1.f / (2.f * Brake));
			Peak = FMath::Clamp(FMath::Sqrt(FMath::Max(PeakSquared, 0.f)), FMath::Max(From, To), FMath::Max3(Top, From, To));
			SpeedUp = FMath::Max((FMath::Square(Peak) - FromSquared) / (2.f * Accel), 0.f);
			SlowDown = FMath::Max((FMath::Square(Peak) - ToSquared) / (2.f * Brake), 0.f);
			const float Over = SpeedUp + SlowDown - Length;
			if (Over > 0.f)
			{
				SpeedUp = FMath::Max(SpeedUp - Over * 0.5f, 0.f);
				SlowDown = FMath::Max(Length - SpeedUp, 0.f);
			}
			return true;
		}

		// Seconds from the start to Distance along it.
		double TimeTo(float Distance) const
		{
			Distance = FMath::Clamp(Distance, 0.f, Length);
			double Seconds = 0.0;
			const float InSpeedUp = FMath::Min(Distance, SpeedUp);
			Seconds += InSpeedUp > 0.f ? (FMath::Sqrt(FMath::Square(From) + 2.f * Accel * InSpeedUp) - From) / Accel : 0.0;
			if (Distance <= SpeedUp)
			{
				return Seconds;
			}
			const float Cruising = FMath::Max(Length - SpeedUp - SlowDown, 0.f);
			const float InCruise = FMath::Min(Distance - SpeedUp, Cruising);
			Seconds += Peak > 0.f ? InCruise / Peak : 0.0;
			if (Distance <= SpeedUp + Cruising)
			{
				return Seconds;
			}
			const float InSlowDown = Distance - SpeedUp - Cruising;
			const float Speed = FMath::Sqrt(FMath::Max(FMath::Square(Peak) - 2.f * Brake * InSlowDown, 0.f));
			return Seconds + (Peak - Speed) / Brake;
		}
	};

	// What entering a resource at a time commits the train to: its tail clears it no earlier than ClearLo (a train
	// ahead the same way, LoBy) and no later than ClearHi (the next booking, HiBy's, counting only because its train
	// plans first if bHiByRank); Key tells the windows apart.
	struct FGap
	{
		double ClearLo = -ATSippNever;
		double ClearHi = ATSippNever;
		int32 LoBy = INDEX_NONE;
		int32 HiBy = INDEX_NONE;
		bool bHiByRank = false;
		uint32 Key = 0;
	};

	// A resource the train has entered and not yet cleared: where its tail clears it [cm] and within which times, and
	// where it begins [cm].
	struct FOpenResource
	{
		int32 Resource = INDEX_NONE;
		float ClearAt = 0.f;
		FGap Gap;
		float StartAt = 0.f;
	};

	// The front at Pos [cm from where it is now] at Arrive with Speed, at the end of route step Step's track (Node, the
	// connection at NodePos), stopped short of it or passing it; it got there over a run of track starting with
	// connection First, leaving the parent at Leave over Edge, later than it got there for Cause's booking. Opens
	// [OpenFirst, +NumOpen): what the move here started on. BlockedBy/BlockedAt: the booking that kept a move on from here,
	// one that never clears before any other, else the last; whether it counted only because its train plans first, and
	// whether it never clears. OffRoute: the way here left the train's route. HasStood: the train stood still at an
	// earlier state of the plan, so it can't wait here (it waits only where it first stands). GroupFrom/GroupUntil: the
	// junction group it is in (Move). Braking: it passed here at the least speed its brakes allow, the one pass that keeps
	// every stop in braking reach, so it isn't merged with faster passes (KeyOf).
	struct FState
	{
		bool bOffRoute = false;
		bool bHasStood = false;
		bool bBraking = false;
		int32 Node = INDEX_NONE;
		int32 Step = -1;
		int32 Parent = INDEX_NONE;
		float NodePos = 0.f;
		float Pos = 0.f;
		float Speed = 0.f;
		double Leave = 0.0;
		double Arrive = 0.0;
		FEdge Edge;
		bool bStopped = false;
		uint32 Key = 0;
		int32 Cause = INDEX_NONE;
		int32 First = INDEX_NONE;
		int32 OpenFirst = 0;
		int32 NumOpen = 0;
		int32 BlockedBy = INDEX_NONE;
		int32 BlockedAt = INDEX_NONE;
		bool bBlockedByRank = false;
		bool bBlockedForGood = false;
		// In a junction group: when the front entered its first switch or crossing zone (world s), and where the front is
		// when the whole body is clear of every zone of the group [cm]; GroupFrom < 0: in none it entered on this plan.
		double GroupFrom = -1.0;
		float GroupUntil = 0.f;
	};

	// The connections of a run of track.
	using FRun = TArray<int32, TInlineAllocator<16>>;

	// A state in the search queue, by its arrival plus the least time left to the end of the route (A*).
	struct FQueued
	{
		double Key = 0.0;
		int32 State = INDEX_NONE;
		bool operator<(const FQueued& Other) const { return Key < Other.Key; }
	};

	// One train's safe-interval search over (track end, speed, window) states with the train's own motion, body and
	// stops, against the bookings of the table in its scope. A move runs from one place anything is decided (a switch,
	// a crossing, a platform, a one-way signal, the goal, the end of the fixed part of the route) to the next; the
	// tracks in between are each booked, but nothing is decided on them.
	class FPlanner
	{
	public:
		FPlanner(const FATSippCycle& InCycle, const FATSippTable& InTable, int32 InSlot)
			: Cycle(InCycle), Graph(*InCycle.Graph), Table(InTable), Train(InCycle.Trains[InSlot]), Slot(InSlot), Headway(InCycle.Headway)
		{
			Accel = FMath::Max(Train.Accel, 1.f);
			Brake = FMath::Max(Train.Brake, 1.f);
			Top = FMath::Max3(Train.Cruise, Train.Speed, MinPassSpeed * 2.f);
			ForcedReach = FMath::Square(Train.Speed) / (2.f * Brake);
			// Trains standing on or holding part of its route, its goal included: they have to leave first, so their plans,
			// moves not yet committed included, go first wherever they meet this train's way (Docs/Debugging.md, "3.3.0").
			for (int32 Step = 0; Step < Train.Route.Num(); ++Step)
			{
				const int32 Node = Train.Route[Step];
				if (!Graph.TrackOf.IsValidIndex(Node))
				{
					break;
				}
				const int32 Track = Graph.TrackOf[Node];
				auto AddHolders = [this](int32 Resource)
				{
					if (!Table.ByResource.IsValidIndex(Resource))
					{
						return;
					}
					for (const FATSippBooking& Booking : Table.ByResource[Resource])
					{
						if (Booking.Owner != Slot && Booking.bLocked)
						{
							RouteHolders.Add(Booking.Owner);
						}
					}
				};
				AddHolders(Track);
				if (Step + 1 < Train.Route.Num() && Graph.JointOf[Node] != INDEX_NONE)
				{
					AddHolders(Graph.JointResource(Graph.JointOf[Node]));
				}
				for (const FATSippZone& Zone : Graph.ZonesOf[Track])
				{
					AddHolders(Zone.Resource);
				}
			}
		}

		// Plans the train along Route (bLastIsGoal: its last step is the goal). With no way there it stands for good at the
		// furthest place it may stop (Docs/Debugging.md, "3.0.0"): CanStandAt lets it, and its body is on the route of no
		// train it waits for, directly or through others (WaitChain). Standing anywhere else could close a ring. Of those
		// places it takes the furthest off the route of every train that goes elsewhere, if one is in reach (2.2.0).
		void Plan(const TArray<int32>& InRoute, bool bLastIsGoal, FATSippResult& Out)
		{
			const int32 Final = SearchLeavingLater(InRoute, false, bLastIsGoal);
			int32 Stand = Final;
			int32 StandKind = 0;
			int32 StandOnRouteOf = INDEX_NONE;
			if (Final == INDEX_NONE)
			{
				const TSet<int32> Chain = WaitChain();
				int32 Allowed = INDEX_NONE;
				int32 Free = INDEX_NONE;
				FindStand(Chain, Allowed, Free);
				const bool bHereClear = StandsClear();
				if (Free != INDEX_NONE)
				{
					Stand = Free;
					StandKind = 1;
				}
				else if (Allowed != INDEX_NONE)
				{
					Stand = Allowed;
					StandKind = 2;
					StandOnRouteOf = OnRouteOf(Stand);
				}
				else
				{
					// No place it may stop in reach: the layout leaves it on the way of a train it waits for.
					Stand = FurthestClear != INDEX_NONE ? FurthestClear : bHereClear ? 0 : FurthestStopped != INDEX_NONE ? FurthestStopped : FurthestAny;
					StandKind = Stand == FurthestClear ? 3 : Stand == 0 && bHereClear ? 4 : Stand == FurthestStopped ? 5 : 6;
					StandOnRouteOf = OnRouteOfAny(Stand, Chain);
				}
			}
			Build(Stand, Final != INDEX_NONE, Out);
			Out.StandKind = StandKind;
			Out.StandOnRouteOf = StandOnRouteOf;
			// No way: held up by the booking that ended the attempt that got furthest; with none named and the state limit
			// reached, the search ran out of room.
			if (Final == INDEX_NONE && BestBlockedBy != INDEX_NONE)
			{
				Out.BlockedBy = BestBlockedBy;
				Out.BlockedAt = BestBlockedAt;
				Out.bBlockedByRank = bBestBlockedByRank;
			}
			Out.bOutOfRoom = Final == INDEX_NONE && Out.BlockedBy == INDEX_NONE && bHitBudget;
			Out.States = SearchedStates;
			Out.RejectedMotion = RejectedMotion;
			Out.RejectedTail = RejectedTail;
			Out.RejectedStay = RejectedStay;
			Out.RejectedClimb = RejectedClimb;
			Out.RejectedJunction = RejectedJunction;
			Out.Trace = Trace;
		}

		// The fastest way from where the train is, along its route up to step Commit, then over the whole network to the
		// goal of its route; returns the route found (empty if none) and its arrival.
		TArray<int32> FindRoute(const TArray<int32>& InRoute, double& OutArrival, FATSippResult& OutWhy)
		{
			const int32 Final = SearchLeavingLater(InRoute, true, true);
			OutArrival = Final != INDEX_NONE ? States[Final].Arrive : ATSippNever;
			OutWhy.SearchBlockedBy = BestBlockedBy;
			OutWhy.SearchBlockedAt = BestBlockedAt;
			OutWhy.bSearchOutOfRoom = Final == INDEX_NONE && bHitBudget;
			OutWhy.SearchRefusedJunction = RefusedJunction;
			OutWhy.SearchRefusedBooked = RefusedBooked;
			return Final != INDEX_NONE ? RouteTo(Final) : TArray<int32>();
		}

		int32 NumStates() const { return States.Num(); }

	private:
		// Search, and for a standing train whose way on is taken further along (where it may not wait), the same search
		// leaving at the first later time that a move found could fit, up to DepartPasses times.
		int32 SearchLeavingLater(const TArray<int32>& InRoute, bool bInFree, bool bInGoalAtEnd)
		{
			DepartFloor = 0.0;
			DepartBy = INDEX_NONE;
			SearchedStates = 0;
			bHitBudget = false;
			BestBlockedBy = INDEX_NONE;
			BestBlockedAt = INDEX_NONE;
			bBestBlockedByRank = false;
			RefusedJunction = RefusedBooked = 0;
			int32 BestStep = -2;
			StateBudget = bInFree ? FMath::Max(Cycle.MaxStates / RouteSearchShare, 1) : Train.bStanding ? FMath::Max(Cycle.MaxStates / DepartPasses, 1) : Cycle.MaxStates;
			int32 Final = INDEX_NONE;
			for (int32 Pass = 0; Pass < DepartPasses; ++Pass)
			{
				LaterDepart = ATSippNever;
				LaterBy = INDEX_NONE;
				Final = Search(InRoute, bInFree, bInGoalAtEnd);
				SearchedStates += States.Num();
				if (Final != INDEX_NONE)
				{
					break;
				}
				// The booking that ended this attempt furthest along.
				for (const FState& State : States)
				{
					if (State.BlockedBy != INDEX_NONE && State.Step > BestStep)
					{
						BestStep = State.Step;
						BestBlockedBy = State.BlockedBy;
						BestBlockedAt = State.BlockedAt;
						bBestBlockedByRank = State.bBlockedByRank;
					}
				}
				if (!Train.bStanding || IsNever(LaterDepart) || LaterDepart <= DepartFloor)
				{
					break;
				}
				DepartFloor = LaterDepart;
				DepartBy = LaterBy;
			}
			return Final;
		}

		// The least time from State to the end of the route at the train's top speed (0 searching the whole network).
		double TimeLeft(const FState& State) const
		{
			return bFree || RouteEnd <= 0.f ? 0.0 : FMath::Max(RouteEnd - State.Pos, 0.f) / Top;
		}

		// The departure from where the train is of the plan leading to state Index (its first move's Leave).
		double DepartOf(int32 Index, double LeaveHere) const
		{
			int32 At = Index;
			if (States[At].Step < 0)
			{
				return LeaveHere;
			}
			while (States[At].Parent != INDEX_NONE && States[States[At].Parent].Step >= 0)
			{
				At = States[At].Parent;
			}
			return States[At].Leave;
		}

		// A resource entered on the plan that the tail can't clear before the booking ending its window: a standing train may
		// leave so much later that it enters it after that booking (Docs/Debugging.md, "3.3.0"). The move that entered it
		// counted on clearing it at top speed, so the window is found too late to wait for it there.
		void NoteWindowAfter(int32 Index, double Leave, const FOpenResource& Open)
		{
			TraceNote(Train.bStanding ? TEXT("window after: start/hi") : TEXT("window after, not standing: start/hi"), Index, Open.Resource, Cycle.Now + Open.StartAt / 100.f,
				Open.Gap.ClearHi);
			if (!Train.bStanding || Open.StartAt <= 0.f || IsNever(Open.Gap.ClearHi) || Open.Gap.HiBy == INDEX_NONE)
			{
				return;
			}
			double Retry = ATSippNever;
			for (const FATSippBooking& Booking : Table.ByResource[Open.Resource])
			{
				if (Booking.Owner == Open.Gap.HiBy && !IsNever(Booking.Clear) && Booking.Clear + Headway > Open.Gap.ClearHi)
				{
					Retry = FMath::Min(Retry, Booking.Clear + Headway);
				}
			}
			if (IsNever(Retry))
			{
				return;
			}
			const double Entered = Open.StartAt <= States[Index].Pos ? TimeAtState(Index, Open.StartAt) : Leave;
			TraceNote(TEXT("window after: entered/retry"), Index, Open.Resource, Entered, Retry);
			if (Retry > Entered)
			{
				NoteLater(Index, Leave, Retry - Entered + 1e-3, Open.Gap.HiBy);
			}
		}

		// A move from state Index leaving at Leave would fit only Delta seconds later, for By's booking, and the train may not
		// wait there: the plan may leave that much later from where the train stands.
		void NoteLater(int32 Index, double Leave, double Delta, int32 By)
		{
			if (Train.bStanding && Delta > 0.0 && !IsNever(Delta) && DepartOf(Index, Leave) + Delta < LaterDepart)
			{
				LaterDepart = DepartOf(Index, Leave) + Delta;
				LaterBy = By;
			}
		}

		int32 Search(const TArray<int32>& InRoute, bool bInFree, bool bInGoalAtEnd)
		{
			Route = &InRoute;
			bFree = bInFree;
			bGoalAtEnd = bInGoalAtEnd;
			Goal = InRoute.Num() > 0 ? InRoute.Last() : INDEX_NONE;
			States.Reset();
			Opens.Reset();
			Best.Reset();
			ReachedTracks.Reset();
			RejectedMotion = RejectedTail = RejectedStay = RejectedClimb = RejectedJunction = 0;
			FState Start;
			Start.bStopped = Train.bStanding;
			Start.Speed = Train.bStanding ? 0.f : Train.Speed;
			Start.Arrive = Cycle.Now;
			Start.Leave = Cycle.Now;
			States.Add(Start);
			RouteEnd = 0.f;
			for (int32 Step = 0; !bFree && Step < InRoute.Num(); ++Step)
			{
				RouteEnd = Step == 0 ? FMath::Max(Train.FirstEnd, MinMove) : RouteEnd + Graph.Length[Graph.TrackOf[InRoute[Step]]];
			}
			FurthestStopped = Train.bStanding ? 0 : INDEX_NONE;
			FurthestClear = FurthestStopped;
			FurthestAny = 0;
			if (InRoute.Num() == 0)
			{
				return INDEX_NONE;
			}
			TArray<FQueued> Queue;
			Queue.HeapPush({Cycle.Now, 0});
			while (Queue.Num() > 0)
			{
				FQueued Item;
				Queue.HeapPop(Item);
				const FState& State = States[Item.State];
				if (Item.State != 0)
				{
					const double* Known = Best.Find(KeyOf(State));
					if (Known && *Known < State.Arrive - 1e-6)
					{
						continue;
					}
				}
				Note(Item.State);
				if (State.Step >= 0 && IsGoal(State.Step, State.Node) && State.Pos >= State.NodePos - MinMove)
				{
					if (State.bStopped && StayFits(Item.State))
					{
						return Item.State;
					}
					RejectedStay += State.bStopped ? 1 : 0;
					continue;
				}
				if (States.Num() >= StateBudget)
				{
					bHitBudget = true;
					break;
				}
				const int32 Before = States.Num();
				Expand(Item.State);
				for (int32 Index = Before; Index < States.Num(); ++Index)
				{
					const FState& Reached = States[Index];
					double& Stored = Best.FindOrAdd(KeyOf(Reached), ATSippNever);
					if (Reached.Arrive < Stored)
					{
						Stored = Reached.Arrive;
						Queue.HeapPush({Reached.Arrive + TimeLeft(Reached), Index});
					}
				}
			}
			return INDEX_NONE;
		}

		// Keeps the furthest stop reached, the furthest where the train may stand (CanStandAt) and the furthest state of any
		// kind, for a plan that can't reach the goal and has no place to stop in reach (FindStand).
		void Note(int32 Index)
		{
			const FState& State = States[Index];
			auto Better = [&](int32 Known) { return Known == INDEX_NONE || State.Step > States[Known].Step || (State.Step == States[Known].Step && State.Arrive < States[Known].Arrive); };
			if (State.bStopped && Better(FurthestStopped))
			{
				FurthestStopped = Index;
			}
			if (State.bStopped && Better(FurthestClear) && CanStandAt(Index))
			{
				FurthestClear = Index;
			}
			if (Better(FurthestAny))
			{
				FurthestAny = Index;
			}
		}

		// The trains this one waits for, directly or through others (FATSippCycle::WaitsFor): from what held up this plan,
		// the train it stands behind, and what it waited for last.
		TSet<int32> WaitChain() const
		{
			TSet<int32> Chain;
			TArray<int32> Open;
			auto Add = [&](int32 Each)
			{
				if (Each != Slot && Cycle.Trains.IsValidIndex(Each) && !Chain.Contains(Each))
				{
					Chain.Add(Each);
					Open.Add(Each);
				}
			};
			Add(BestBlockedBy);
			Add(Train.HeldBy);
			if (Cycle.WaitsFor.IsValidIndex(Slot))
			{
				for (const int32 Each : Cycle.WaitsFor[Slot])
				{
					Add(Each);
				}
			}
			while (Open.Num() > 0)
			{
				const int32 Each = Open.Pop(EAllowShrinking::No);
				if (Cycle.WaitsFor.IsValidIndex(Each))
				{
					for (const int32 Next : Cycle.WaitsFor[Each])
					{
						Add(Next);
					}
				}
			}
			return Chain;
		}

		// For a plan that can't reach the goal, the furthest stopped states where the train may stand for good: CanStandAt
		// lets it (and at state 0 its body is clear, StandsClear), and its body is on the route of no train in Chain
		// (OnRouteOfAny); and the furthest of those also off the route of every train that goes elsewhere (OnRouteOf).
		// INDEX_NONE for none.
		void FindStand(const TSet<int32>& Chain, int32& OutAllowed, int32& OutFree) const
		{
			OutAllowed = INDEX_NONE;
			OutFree = INDEX_NONE;
			TArray<int32> Stops;
			for (int32 Index = 0; Index < States.Num(); ++Index)
			{
				if (States[Index].bStopped)
				{
					Stops.Add(Index);
				}
			}
			Stops.Sort([this](int32 A, int32 B)
			{
				const FState& X = States[A];
				const FState& Y = States[B];
				return X.Step != Y.Step ? X.Step > Y.Step : X.Pos != Y.Pos ? X.Pos > Y.Pos : X.Arrive < Y.Arrive;
			});
			// Whether a place (route step and front position) is off the chain's routes, and off those going elsewhere.
			TMap<uint64, TPair<bool, bool>> Places;
			int32 Checked = 0;
			for (const int32 Index : Stops)
			{
				if (OutAllowed != INDEX_NONE && ++Checked > MaxStandChecks)
				{
					break;
				}
				const FState& State = States[Index];
				const uint64 Place = (static_cast<uint64>(static_cast<uint32>(State.Step)) << 32) | static_cast<uint32>(FMath::RoundToInt(State.Pos));
				TPair<bool, bool>* Known = Places.Find(Place);
				if (!Known)
				{
					const bool bOffChain = OnRouteOfAny(Index, Chain) == INDEX_NONE;
					Known = &Places.Add(Place, TPair<bool, bool>(bOffChain, bOffChain && OnRouteOf(Index) == INDEX_NONE));
				}
				if (!Known->Key || (OutAllowed != INDEX_NONE && !Known->Value) || (Index == 0 && !StandsClear()) || !CanStandAt(Index))
				{
					continue;
				}
				if (OutAllowed == INDEX_NONE)
				{
					OutAllowed = Index;
				}
				if (Known->Value)
				{
					OutFree = Index;
					return;
				}
			}
		}

		// Where crossing zone Zone on the track left through Exit lies, from the track's start the way it is driven. [cm]
		void ZoneSpan(int32 Exit, const FATSippZone& Zone, float& OutFrom, float& OutTo) const
		{
			const float Length = Graph.Length[Graph.TrackOf[Exit]];
			OutFrom = Graph.AtEnd[Exit] ? Zone.From : Length - Zone.To;
			OutTo = Graph.AtEnd[Exit] ? Zone.To : Length - Zone.From;
		}

		bool IsGoal(int32 Step, int32 Node) const
		{
			return bFree ? Step > Train.Commit && Node == Goal : bGoalAtEnd && Step == Route->Num() - 1;
		}

		uint64 KeyOf(const FState& State) const
		{
			const int32 Where = bFree ? State.Node : State.Step;
			const uint32 Band = State.bStopped ? 0x80000000u ^ GetTypeHash(FMath::RoundToInt(State.Pos)) : 1u + static_cast<uint32>(FMath::Min(State.Speed / Top * SpeedBands, SpeedBands));
			return (static_cast<uint64>(static_cast<uint32>(Where)) << 32) | HashCombine(HashCombine(State.Key, Band), (State.bHasStood ? 1u : 0u) | (State.bBraking ? 2u : 0u));
		}

		bool InScope(const FATSippBooking& Booking, bool bFirst) const
		{
			if (bFirst || Booking.Kind != EATSippKind::Moving || Booking.bHeld || Booking.bCommitted)
			{
				return true;
			}
			return Train.bRanked && !PlansAfter(Booking.Owner);
		}

		bool PlansBefore(int32 Owner) const
		{
			const int32 Rank = Cycle.Trains.IsValidIndex(Owner) ? Cycle.Trains[Owner].Rank : INDEX_NONE;
			return Rank != INDEX_NONE && Train.Rank != INDEX_NONE && Rank < Train.Rank;
		}

		bool PlansAfter(int32 Owner) const
		{
			const int32 Rank = Cycle.Trains.IsValidIndex(Owner) ? Cycle.Trains[Owner].Rank : INDEX_NONE;
			return Rank != INDEX_NONE && Train.Rank != INDEX_NONE && Rank > Train.Rank;
		}

		bool IsBehind(int32 Owner, int32 Resource) const
		{
			const TSet<int32>* Resources = Train.Behind.Find(Owner);
			return Resources && Resources->Contains(Resource);
		}

		// Whether the train may enter Resource (leaving its track through Exit, coming from Via) at Enter: no booking in
		// its scope there is in the way, and a train the same way is a headway ahead or
		// behind at both ends. Sets the gap it then has to clear the resource in, else the earliest later entry that might
		// work, the train in the way longest and whether its booking counts only because that train plans first.
		// bInReach: the train can't stop short of it, so it is the train's own (as the grants have it since 1.10.0): only
		// a train that stands, holds it, is locked or committed there, or goes the same way, is in its way. bStrict: in a
		// junction group (Move), a train the same way is followed there only while it is already on its way through (its
		// booking held, committed or locked, and it isn't standing); else it has to be gone by Enter like any other.
		bool GapAt(int32 Resource, int32 Exit, int32 Via, double Enter, FGap& Out, double& OutRetry, int32& OutBy, bool& bOutByRank, bool bInReach = false, bool bStrict = false) const
		{
			Out = FGap();
			OutRetry = Enter;
			OutBy = INDEX_NONE;
			bOutByRank = false;
			double After = -ATSippNever;
			bool bClash = false;
			const bool bHeld = Train.Held.Contains(Resource);
			const bool bLocked = Train.Locked.Contains(Resource);
			for (const FATSippBooking& Booking : Table.ByResource[Resource])
			{
				if (Booking.Owner == Slot || IsBehind(Booking.Owner, Resource))
				{
					continue;
				}
				// What it owns it may enter: nobody else has it, except a train ahead sharing it the same way. One standing there
				// leaves it first, when it is known when; one moving ahead is kept apart by following it.
				if (bLocked)
				{
					const bool bStandsAhead = Cycle.Trains.IsValidIndex(Booking.Owner) && Cycle.Trains[Booking.Owner].bStanding;
					if (Booking.bLocked && bStandsAhead && Exit != INDEX_NONE && Booking.Exit == Exit && Booking.Via == Via && !IsNever(Booking.Clear)
						&& Booking.Clear + Headway > Out.ClearLo)
					{
						Out.ClearLo = Booking.Clear + Headway;
						Out.LoBy = Booking.Owner;
					}
					continue;
				}
				const bool bFirst = Booking.bLocked || Train.First.Contains(Booking.Owner) || RouteHolders.Contains(Booking.Owner);
				// Held from its last grant: kept unless a train that goes first needs it.
				if ((bHeld && !bFirst) || !InScope(Booking, bFirst))
				{
					continue;
				}
				const bool bOwnerStands = Cycle.Trains.IsValidIndex(Booking.Owner) && Cycle.Trains[Booking.Owner].bStanding;
				const bool bThrough = (Booking.bHeld || Booking.bCommitted || Booking.bLocked) && !bOwnerStands;
				const bool bSameWay = (!bStrict || bThrough) && Exit != INDEX_NONE && Booking.Exit == Exit && Booking.Via == Via;
				// Not a train planned before this one in this cycle: it planned round this train's last plan, which may have
				// stopped this one short of here by braking harder (Docs/Debugging.md, "3.3.0").
				if (bInReach && !bSameWay && !bFirst && !Booking.bHeld && !Booking.bCommitted && !bOwnerStands && Booking.Kind != EATSippKind::Standing
					&& !PlansBefore(Booking.Owner))
				{
					continue;
				}
				const bool bOpen = IsNever(Booking.Clear);
				const bool bByRank = !bFirst && Booking.Kind == EATSippKind::Moving && !Booking.bHeld && !Booking.bCommitted;
				auto LowerHi = [&](double Hi)
				{
					if (Hi < Out.ClearHi)
					{
						Out.ClearHi = Hi;
						Out.HiBy = Booking.Owner;
						Out.bHiByRank = bByRank;
					}
				};
				if (bSameWay)
				{
					// The same way: behind it, or ahead of it at both ends unless it goes first.
					if (Enter >= Booking.Enter + Headway)
					{
						After = FMath::Max(After, Booking.Enter + Headway);
						const double Lo = bOpen ? ATSippNever : Booking.Clear + Headway;
						if (Lo > Out.ClearLo)
						{
							Out.ClearLo = Lo;
							Out.LoBy = Booking.Owner;
						}
					}
					else if (!bFirst && Enter <= Booking.Enter - Headway)
					{
						LowerHi(bOpen ? ATSippNever : Booking.Clear - Headway);
					}
					else
					{
						bClash = true;
						if (Booking.Enter + Headway >= OutRetry)
						{
							OutBy = Booking.Owner;
							bOutByRank = bByRank;
						}
						OutRetry = FMath::Max(OutRetry, Booking.Enter + Headway);
					}
					continue;
				}
				const double Lo = bFirst ? -ATSippNever : Booking.Enter - Headway;
				const double Hi = bOpen ? ATSippNever : Booking.Clear + Headway;
				if (Enter >= Hi)
				{
					After = FMath::Max(After, Hi);
				}
				else if (Enter < Lo)
				{
					LowerHi(Lo);
				}
				else
				{
					bClash = true;
					if (Hi >= OutRetry)
					{
						OutBy = Booking.Owner;
						bOutByRank = bByRank;
					}
					OutRetry = FMath::Max(OutRetry, Hi);
				}
			}
			if (bClash)
			{
				return false;
			}
			Out.Key = HashCombine(HashCombine(GetTypeHash(After), GetTypeHash(Out.ClearHi)), GetTypeHash(Out.ClearLo));
			return true;
		}

		// When the front passes Pos on the way to state Index (at a stop, when it got there). [world s]
		double TimeAtState(int32 Index, float Pos) const
		{
			for (int32 At = Index; At != INDEX_NONE && States[At].Parent != INDEX_NONE; At = States[At].Parent)
			{
				const FState& State = States[At];
				const float From = States[State.Parent].Pos;
				if (Pos > From && Pos <= State.Pos)
				{
					return State.Leave + State.Edge.TimeTo(Pos - From);
				}
				if (Pos > State.Pos)
				{
					return State.Arrive;
				}
			}
			return Cycle.Now;
		}

		// Calls Func for every resource the train has entered by state Index and whose tail-clear point is past MinPos.
		template <typename TFunc>
		void ForEachOpen(int32 Index, float MinPos, TFunc&& Func) const
		{
			const float Reach = Train.Length + Graph.MaxJointFoul;
			for (int32 At = Index; At != INDEX_NONE; At = States[At].Parent)
			{
				const FState& State = States[At];
				if (State.NodePos + Reach < MinPos && State.Step >= 0)
				{
					break;
				}
				for (int32 Open = State.OpenFirst; Open < State.OpenFirst + State.NumOpen; ++Open)
				{
					if (Opens[Open].ClearAt > MinPos)
					{
						Func(Opens[Open]);
					}
				}
			}
		}

		// Calls Func for every track the body standing at stopped state Index is on: the tracks entered on the plan, and at
		// the start the track its front is on (state 0 enters nothing), plus what its tail holds behind the route.
		template <typename TFunc>
		void ForEachBodyTrack(int32 Index, TFunc&& Func) const
		{
			const float Pos = States[Index].Pos;
			ForEachOpen(Index, Pos, [&](const FOpenResource& Open)
			{
				if (Open.Resource < Graph.Length.Num())
				{
					Func(Open.Resource);
				}
			});
			if (Index == 0 && Route && Route->Num() > 0 && Graph.TrackOf.IsValidIndex((*Route)[0]))
			{
				Func(Graph.TrackOf[(*Route)[0]]);
			}
			for (const FATSippPass& Pass : Train.Tail)
			{
				if (Pass.Resource < Graph.Length.Num() && Pass.ClearAt > Pos)
				{
					Func(Pass.Resource);
				}
			}
		}

		// Whether the train stands now with its whole body clear of every switch's fouling zone and crossing zone.
		bool StandsClear() const
		{
			if (!Train.bStanding || Train.bFrontOnJunction)
			{
				return false;
			}
			for (const FATSippPass& Pass : Train.Tail)
			{
				if (Pass.Resource >= Graph.Length.Num())
				{
					return false;
				}
			}
			return true;
		}

		// Whether the train may stand (wait, or stand for good) at stopped state Index: its body is clear of every switch and
		// crossing, and no other train is booked on what it stands on after it gets there. Trains following it, and trains
		// ahead of it the same way, don't count (Docs/Debugging.md, "1.16.0").
		bool CanStandAt(int32 Index) const
		{
			int32 Owner = INDEX_NONE;
			return StandRefusal(Index, Owner) == EStandRefusal::None;
		}

		// A train whose route runs over a track the body standing at state Index is on, and that doesn't go where this train
		// goes (its route doesn't pass this one's goal), for a train that stands for good; INDEX_NONE if none. Standing there
		// would hold it up for something it doesn't need: a train waiting on a main line for a busy station traps the
		// through trains behind it, and two such queues, each on the other station's way out, made a ring
		// (Docs/Debugging.md, "2.2.0"). Trains ahead on its route have passed by then.
		int32 OnRouteOf(int32 Index) const
		{
			const int32 Last = Route && Route->Num() > 0 ? Route->Last() : INDEX_NONE;
			int32 Owner = INDEX_NONE;
			ForEachBodyTrack(Index, [&](int32 Track)
			{
				const TArray<int32>* Owners = Owner == INDEX_NONE ? Cycle.RouteOn.Find(Track) : nullptr;
				if (!Owners)
				{
					return;
				}
				for (const int32 Each : *Owners)
				{
					if (Each != Slot && !Train.First.Contains(Each) && (Last == INDEX_NONE || !Cycle.Trains[Each].Route.Contains(Last)))
					{
						Owner = Each;
						return;
					}
				}
			});
			return Owner;
		}

		// A train in Owners whose route runs over a track the body standing at state Index is on; INDEX_NONE if none. A train
		// ahead of this one on its route is on its own front track ahead of this one, so that track doesn't count for it
		// (queuing behind it is allowed); the rest of its route does (it may come round to here).
		int32 OnRouteOfAny(int32 Index, const TSet<int32>& Owners) const
		{
			int32 Owner = INDEX_NONE;
			if (Owners.Num() == 0)
			{
				return Owner;
			}
			ForEachBodyTrack(Index, [&](int32 Track)
			{
				const TArray<int32>* OnIt = Owner == INDEX_NONE ? Cycle.RouteOn.Find(Track) : nullptr;
				if (!OnIt)
				{
					return;
				}
				for (const int32 Each : *OnIt)
				{
					const TArray<int32>& Its = Cycle.Trains[Each].Route;
					const bool bItsFront = Train.First.Contains(Each) && Its.Num() > 0 && Graph.TrackOf.IsValidIndex(Its[0]) && Graph.TrackOf[Its[0]] == Track;
					if (Each != Slot && Owners.Contains(Each) && !bItsFront)
					{
						Owner = Each;
						return;
					}
				}
			});
			return Owner;
		}

		// Why the train may not stand at state Index (None: it may), and for a booking, whose.
		enum class EStandRefusal : uint8 { None, Junction, Booked };
		EStandRefusal StandRefusal(int32 Index, int32& OutOwner) const
		{
			const FState& State = States[Index];
			// Never on a crossing zone; on a switch only in nobody's way: no other train's route over the tracks its body
			// stands on, and nobody booked there (below) (Docs/Debugging.md, "3.2.0").
			bool bOnJoint = false;
			bool bOnCrossing = false;
			ForEachOpen(Index, State.Pos, [&](const FOpenResource& Open)
			{
				bOnJoint = bOnJoint || Graph.IsJoint(Open.Resource);
				bOnCrossing = bOnCrossing || (Open.Resource >= Graph.Length.Num() && !Graph.IsJoint(Open.Resource));
			});
			if (bOnCrossing || (bOnJoint && OnRouteOf(Index) != INDEX_NONE))
			{
				return EStandRefusal::Junction;
			}
			auto IsOther = [this](int32 Owner, int32 Resource) { return Owner != Slot && !IsBehind(Owner, Resource) && !Train.First.Contains(Owner); };
			EStandRefusal Why = EStandRefusal::None;
			ForEachOpen(Index, State.Pos, [&](const FOpenResource& Open)
			{
				if (Why != EStandRefusal::None)
				{
					return;
				}
				for (const FATSippBooking& Booking : Table.ByResource[Open.Resource])
				{
					if (IsOther(Booking.Owner, Open.Resource) && (IsNever(Booking.Clear) || Booking.Clear > State.Arrive))
					{
						Why = EStandRefusal::Booked;
						OutOwner = Booking.Owner;
						return;
					}
				}
			});
			return Why;
		}

		// A move from state Index left out because the train would have to wait there and may not stand there: counted by
		// the rule that refused it, for a route search's log.
		void NoteRefusedWait(int32 Index)
		{
			const FState& State = States[Index];
			if (!bFree || !State.bStopped || !State.bHasStood || State.Step < 0)
			{
				return;
			}
			int32 Owner = INDEX_NONE;
			switch (StandRefusal(Index, Owner))
			{
			case EStandRefusal::Junction: ++RefusedJunction; break;
			case EStandRefusal::Booked: ++RefusedBooked; break;
			default: break;
			}
		}

		// Whether the body standing at state Index is on a switch's fouling zone or a crossing zone.
		bool IsOnJunction(int32 Index) const
		{
			bool bOn = false;
			ForEachOpen(Index, States[Index].Pos, [&](const FOpenResource& Open) { bOn = bOn || Open.Resource >= Graph.Length.Num(); });
			return bOn;
		}

		bool OnPath(int32 Index, int32 Track) const
		{
			for (int32 At = Index; At != INDEX_NONE && States[At].Step >= 0; At = States[At].Parent)
			{
				if (Graph.TrackOf[States[At].Node] == Track)
				{
					return true;
				}
			}
			return false;
		}

		// Whether the way on past connection Node ends without a switch or is closed by a one-way signal: a train stopping
		// there leaves backwards.
		bool IsDeadEnd(int32 Node) const
		{
			for (int32 Count = 0; Node != INDEX_NONE && Count < Graph.Length.Num(); ++Count)
			{
				if (Graph.OneWay[Node] || Graph.Attached[Node].Num() == 0)
				{
					return true;
				}
				if (Graph.Attached[Node].Num() > 1 || Graph.JointOf[Node] != INDEX_NONE)
				{
					return false;
				}
				Node = Graph.OppositeOf[Graph.Attached[Node][0]];
			}
			return Node == INDEX_NONE;
		}

		// Where the last switch the way to state Index passes begins [cm]; lowest if it passes none.
		float LastSwitchAt(int32 Index) const
		{
			float At = -MAX_flt;
			for (int32 Link = Index; Link != INDEX_NONE; Link = States[Link].Parent)
			{
				const FState& State = States[Link];
				for (int32 Open = State.OpenFirst; Open < State.OpenFirst + State.NumOpen; ++Open)
				{
					if (Graph.IsJoint(Opens[Open].Resource) && Opens[Open].StartAt < States[Index].Pos)
					{
						At = FMath::Max(At, Opens[Open].StartAt);
					}
				}
			}
			return At;
		}

		// At the goal: everything under the body stays free through the stay and while it pulls out; at a dead end it
		// backs out, so everything from the last switch on its way stays free until it has backed out past that. Else the
		// booking in the way is noted.
		bool StayFits(int32 Index)
		{
			const FState State = States[Index];
			const bool bDeadEnd = IsDeadEnd(State.Node);
			const float SwitchAt = bDeadEnd ? LastSwitchAt(Index) : MAX_flt;
			bool bFits = true;
			ForEachOpen(Index, FMath::Min(State.Pos, SwitchAt), [&](const FOpenResource& Open)
			{
				if (Open.ClearAt <= State.Pos && Open.StartAt < SwitchAt)
				{
					return;
				}
				const float Out = bDeadEnd ? FMath::Max(State.Pos - Open.StartAt, 0.f) : Open.ClearAt - State.Pos;
				const double Clear = IsNever(Train.GoalDwell) ? ATSippNever : State.Arrive + Train.GoalDwell + RestTime(Out, Top, Accel);
				if (bFits && Clear > Open.Gap.ClearHi)
				{
					NoteBlock(Index, Open.Gap.HiBy, Open.Resource, Open.Gap.bHiByRank);
				}
				// A train ahead the same way that is there longer than this one could stay (one standing at the goal for good).
				else if (bFits && Clear < Open.Gap.ClearLo)
				{
					NoteBlock(Index, Open.Gap.LoBy, Open.Resource, false);
					// Arriving that much later, the stay would fit: a standing train may leave later (it can't wait on the way).
					NoteLater(Index, State.Leave, Open.Gap.ClearLo - Clear + 1e-3, Open.Gap.LoBy);
				}
				bFits = bFits && Clear <= Open.Gap.ClearHi && Clear >= Open.Gap.ClearLo;
			});
			return bFits;
		}

		void Expand(int32 Index)
		{
			const FState State = States[Index];
			TArray<int32, TInlineAllocator<8>> Nexts;
			if (!bFree || State.Step < Train.Commit)
			{
				if (Route->IsValidIndex(State.Step + 1))
				{
					Nexts.Add((*Route)[State.Step + 1]);
				}
			}
			else if (!Graph.OneWay[State.Node])
			{
				for (const int32 Entry : Graph.Attached[State.Node])
				{
					if (Graph.OppositeOf.IsValidIndex(Entry) && Graph.OppositeOf[Entry] != INDEX_NONE)
					{
						Nexts.Add(Graph.OppositeOf[Entry]);
					}
				}
			}
			FRun Run;
			for (const int32 Next : Nexts)
			{
				RunFrom(State, Next, Run);
				const int32 End = Run.Last();
				const int32 Track = Graph.TrackOf[End];
				if (bFree && State.Step >= Train.Commit && ReachedTracks.Contains(Track) && OnPath(Index, Track))
				{
					continue;
				}
				ReachedTracks.Add(Track);
				float NodePos = State.Step < 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : State.NodePos + Graph.Length[Graph.TrackOf[Run[0]]];
				for (int32 Link = 1; Link < Run.Num(); ++Link)
				{
					NodePos += Graph.Length[Graph.TrackOf[Run[Link]]];
				}
				const bool bGoalNode = IsGoal(State.Step + Run.Num(), End);
				const float SpeedSquared = FMath::Square(State.Speed);
				// Gravity on the body over the move: uphill slows speeding up and helps braking, downhill the other way.
				const float Grade = BodyGrade(Index, Run, NodePos);
				const float RunAccel = FMath::Max(Accel - Gravity * Grade, MinSlopeAccel);
				const float RunBrake = FMath::Max(Brake + Gravity * Grade, MinSlopeBrake);
				// The most it gains over the move at full traction (from where it is now, with the hill help); below zero it
				// loses speed even so, and a move it would stall on is left out.
				const float Climb = (State.Step < 0 && State.Pos < MinMove ? Train.StartClimb : Train.Climb) - Gravity * Grade;
				auto Reaches = [&](float Distance, float EndSpeed)
				{
					return Climb >= 0.f || SpeedSquared + 2.f * Climb * Distance >= FMath::Square(EndSpeed);
				};
				const float StopAt = NodePos - (bGoalNode ? 0.f : Graph.StopMarginOf[End]);
				if (!Reaches(FMath::Max(StopAt - State.Pos, 0.f), 0.f))
				{
					++RejectedClimb;
				}
				else if (StopAt - State.Pos >= MinMove && (StopAt <= ForcedReach || SpeedSquared <= 2.f * RunBrake * (StopAt - State.Pos) + 1.f))
				{
					Move(Index, Run, NodePos, StopAt, 0.f, true, RunAccel, RunBrake);
				}
				else
				{
					TraceNote(TEXT("stop out of reach: at/reach"), Index, Run.Last(), Cycle.Now + StopAt / 100.0, Cycle.Now + ForcedReach / 100.0);
				}
				// Rolling at its start and already past the stop short of this run's end (it pulled off just before its plan
				// changed): a stop as soon as its brakes allow, short of the first track or switch zone it hasn't entered
				// (Docs/Debugging.md, "3.3.0").
				if (State.Step < 0 && !State.bStopped && StopAt - State.Pos < MinMove)
				{
					const float SoonStop = State.Pos + FMath::Max(ForcedReach, MinMove);
					float SoonEnd = 0.f;
					for (int32 Link = 0; Link < Run.Num(); ++Link)
					{
						SoonEnd = Link == 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : SoonEnd + Graph.Length[Graph.TrackOf[Run[Link]]];
						// Where the next switch's zone or a crossing zone on this track begins: the stop has to be short of it.
						const int32 SoonJoint = Link + 1 < Run.Num() || !bGoalNode ? Graph.JointOf[Run[Link]] : INDEX_NONE;
						float Enters = SoonEnd - (SoonJoint != INDEX_NONE ? Graph.JointFoul[SoonJoint] : 0.f);
						const int32 LinkTrack = Graph.TrackOf[Run[Link]];
						for (const FATSippZone& Zone : Graph.ZonesOf[LinkTrack])
						{
							float From = 0.f;
							float To = 0.f;
							ZoneSpan(Run[Link], Zone, From, To);
							const float ZoneAt = SoonEnd - Graph.Length[LinkTrack] + From;
							if (ZoneAt > State.Pos)
							{
								Enters = FMath::Min(Enters, ZoneAt);
							}
						}
						if (SoonStop < Enters)
						{
							if (SoonStop <= SoonEnd && Reaches(SoonStop - State.Pos, 0.f))
							{
								Move(Index, FRun(Run.GetData(), Link + 1), SoonEnd, SoonStop, 0.f, true, RunAccel, RunBrake);
								break;
							}
							continue;
						}
						break;
					}
				}
				// Short of a crossing zone on the run (not on the goal's track), holding nothing past it.
				float LinkEnd = State.Step >= 0 ? State.NodePos : 0.f;
				for (int32 Link = 0; Link < Run.Num(); ++Link)
				{
					const int32 LinkTrack = Graph.TrackOf[Run[Link]];
					LinkEnd = State.Step < 0 && Link == 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : LinkEnd + Graph.Length[LinkTrack];
					if (IsGoal(State.Step + Link + 1, Run[Link]))
					{
						break;
					}
					for (const FATSippZone& Zone : Graph.ZonesOf[LinkTrack])
					{
						float From = 0.f;
						float To = 0.f;
						ZoneSpan(Run[Link], Zone, From, To);
						const float ZoneStop = LinkEnd - Graph.Length[LinkTrack] + From - Graph.StopDistance;
						if (ZoneStop - State.Pos >= MinMove && ZoneStop < StopAt && Reaches(ZoneStop - State.Pos, 0.f) && (ZoneStop <= ForcedReach || SpeedSquared <= 2.f * RunBrake * (ZoneStop - State.Pos) + 1.f))
						{
							Move(Index, FRun(Run.GetData(), Link + 1), LinkEnd, ZoneStop, 0.f, true, RunAccel, RunBrake);
						}
					}
				}
				// Behind a standing train ahead on its route (measured along that route, so not on a searched way).
				const float Behind = Train.BehindAt;
				if ((!bFree || State.Step + static_cast<int32>(Run.Num()) <= Train.Commit) && Behind - State.Pos >= MinMove && Behind < StopAt
					&& Reaches(Behind - State.Pos, 0.f) && (Behind <= ForcedReach || SpeedSquared <= 2.f * RunBrake * (Behind - State.Pos) + 1.f))
				{
					float BehindEnd = State.Step >= 0 ? State.NodePos : 0.f;
					for (int32 Link = 0; Link < Run.Num(); ++Link)
					{
						BehindEnd = State.Step < 0 && Link == 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : BehindEnd + Graph.Length[Graph.TrackOf[Run[Link]]];
						if (Behind <= BehindEnd)
						{
							Move(Index, FRun(Run.GetData(), Link + 1), BehindEnd, Behind, 0.f, true, RunAccel, RunBrake);
							break;
						}
					}
				}
				const float Pass = NodePos - State.Pos;
				if (bGoalNode || Pass < MinMove)
				{
					continue;
				}
				if (!Reaches(Pass, MinPassSpeed))
				{
					++RejectedClimb;
					continue;
				}
				const float Fastest = FMath::Min3(Top, FMath::Sqrt(SpeedSquared + 2.f * RunAccel * Pass), Climb >= 0.f ? Top : FMath::Sqrt(SpeedSquared + 2.f * Climb * Pass));
				const float Slowest = FMath::Max(FMath::Sqrt(FMath::Max(SpeedSquared - 2.f * RunBrake * Pass, 0.f)), MinPassSpeed);
				TArray<float, TInlineAllocator<6>> Speeds;
				// However slow: a train standing at a track end gets past it only creeping.
				if (Fastest > 0.f)
				{
					Speeds.Add(Fastest);
				}
				for (const float Share : PassShares)
				{
					const float Speed = Train.Cruise * Share;
					if (Speed > Slowest + 1.f && Speed < Fastest - 1.f && Speed >= MinPassSpeed)
					{
						Speeds.Add(Speed);
					}
				}
				if (Slowest >= MinPassSpeed && Slowest < Fastest - 1.f)
				{
					Speeds.Add(Slowest);
				}
				for (const float Speed : Speeds)
				{
					const int32 Made = States.Num();
					Move(Index, Run, NodePos, NodePos, Speed, false, RunAccel, RunBrake);
					for (int32 Each = Made; Speed == Slowest && Slowest > MinPassSpeed && Each < States.Num(); ++Each)
					{
						States[Each].bBraking = true;
					}
				}
			}
		}

		// The connections of the run of track from state State's track end on through First, up to the next place anything
		// is decided.
		void RunFrom(const FState& State, int32 First, FRun& Out) const
		{
			Out.Reset();
			Out.Add(First);
			while (Out.Num() <= Graph.Length.Num())
			{
				const int32 Step = State.Step + Out.Num();
				const int32 Node = Out.Last();
				if (IsGoal(Step, Node) || (bFree && Step == Train.Commit))
				{
					return;
				}
				const int32 Through = Graph.Through[Node];
				if (!bFree || Step < Train.Commit)
				{
					if (!Route->IsValidIndex(Step + 1) || Through != (*Route)[Step + 1])
					{
						return;
					}
				}
				else if (Through == INDEX_NONE)
				{
					return;
				}
				Out.Add(Through);
			}
		}


		// Mean slope under the body over the move from state Index over Run to NodePos: half the front's rise and half the
		// tail's over the distance, from the heights of the track ends on the way and of the train's cars at the start.
		// [cm/cm]
		float BodyGrade(int32 Index, const FRun& Run, float NodePos) const
		{
			const float From = States[Index].Pos;
			const float Distance = NodePos - From;
			if (Distance < MinMove)
			{
				return 0.f;
			}
			TArray<FVector2f, TInlineAllocator<64>> Points;
			float Pos = NodePos;
			for (int32 Link = Run.Num() - 1; Link >= 0; --Link)
			{
				Points.Add({Pos, Graph.ZOf[Run[Link]]});
				Pos -= Graph.Length[Graph.TrackOf[Run[Link]]];
			}
			for (int32 At = Index; At != INDEX_NONE && States[At].Step >= 0; At = States[At].Parent)
			{
				Points.Add({States[At].NodePos, Graph.ZOf[States[At].Node]});
				if (States[At].NodePos < From - Train.Length)
				{
					break;
				}
			}
			Points.Add({Train.FrontZAt, Train.FrontZ});
			Points.Add({Train.RearZAt, Train.RearZ});
			Points.Sort([](const FVector2f& A, const FVector2f& B) { return A.X < B.X; });
			auto ZAt = [&Points](float X)
			{
				if (X <= Points[0].X)
				{
					return Points[0].Y;
				}
				for (int32 Point = 1; Point < Points.Num(); ++Point)
				{
					if (X <= Points[Point].X)
					{
						const float Span = Points[Point].X - Points[Point - 1].X;
						return Span > 0.f ? FMath::Lerp(Points[Point - 1].Y, Points[Point].Y, (X - Points[Point - 1].X) / Span) : Points[Point].Y;
					}
				}
				return Points.Last().Y;
			};
			return (ZAt(NodePos) - ZAt(From) + ZAt(NodePos - Train.Length) - ZAt(From - Train.Length)) * 0.5f / Distance;
		}

		// Where a move from state Index over Run turns off the route: the front at the track end it turns off at, -1 if it
		// stays on the route. [cm]
		float LeavesRouteAt(int32 Index, const FRun& Run) const
		{
			const FState& State = States[Index];
			float LinkEnd = State.Step >= 0 ? State.NodePos : 0.f;
			for (int32 Link = 0; Link < Run.Num(); ++Link)
			{
				const int32 Step = State.Step + 1 + Link;
				if (!Route->IsValidIndex(Step) || (*Route)[Step] != Run[Link])
				{
					return LinkEnd;
				}
				LinkEnd = State.Step < 0 && Link == 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : LinkEnd + Graph.Length[Graph.TrackOf[Run[Link]]];
			}
			return -1.f;
		}

		// The track of a move from state Index over Run that its front gets onto past At [cm], else the run's last.
		int32 TrackPast(int32 Index, const FRun& Run, float At) const
		{
			const FState& State = States[Index];
			float LinkEnd = State.Step >= 0 ? State.NodePos : 0.f;
			for (int32 Link = 0; Link < Run.Num(); ++Link)
			{
				LinkEnd = State.Step < 0 && Link == 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : LinkEnd + Graph.Length[Graph.TrackOf[Run[Link]]];
				if (LinkEnd > At)
				{
					return Graph.TrackOf[Run[Link]];
				}
			}
			return Graph.TrackOf[Run.Last()];
		}

		void NoteBlock(int32 Index, int32 By, int32 Resource, bool bByRank, bool bForGood = false)
		{
			FState& State = States[Index];
			if (By != INDEX_NONE && (bForGood || !State.bBlockedForGood))
			{
				State.BlockedBy = By;
				State.BlockedAt = Resource;
				State.bBlockedByRank = bByRank;
				State.bBlockedForGood = bForGood;
			}
		}

		// Adds the states of the move from state Index over Run to the end of its last track (at NodePos), arriving at To
		// [cm] with Speed, speeding up at RunAccel and braking at RunBrake [cm/s^2]: leaving at once, or, standing, at the
		// first time it fits in each of the next windows of the way on.
		void Move(int32 Index, const FRun& Run, float NodePos, float To, float Speed, bool bStop, float RunAccel, float RunBrake)
		{
			const FState State = States[Index];
			// Along its route it gets no further than the train ahead that stands there for good lets it; it may turn off
			// before that.
			const float LeavesAt = Train.HeldAt >= 0.f && !State.bOffRoute ? LeavesRouteAt(Index, Run) : -1.f;
			if (Train.HeldAt >= 0.f && !State.bOffRoute)
			{
				const float Reach = FMath::Max(Train.HeldAt, ForcedReach);
				if ((LeavesAt >= 0.f ? LeavesAt : To) > Reach)
				{
					NoteBlock(Index, Train.HeldBy, TrackPast(Index, Run, Reach), false, true);
					return;
				}
			}
			const float Distance = To - State.Pos;
			FEdge Edge;
			if (!Edge.Make(Distance, State.Speed, Speed, Top, RunAccel, RunBrake, To <= ForcedReach))
			{
				TraceNote(TEXT("motion rejected: to/speed"), Index, Run.Last(), Cycle.Now + To / 100.0, Cycle.Now + Speed / 100.0);
				++RejectedMotion;
				return;
			}
			// What the move starts on: the switch joint at the track end it comes from, then each track of the run.
			struct FNew
			{
				int32 Resource;
				int32 Exit;
				int32 Via;
				float EnterAt;
				float ClearAt;
			};
			TArray<FNew, TInlineAllocator<16>> News;
			if (State.Step >= 0)
			{
				const int32 Joint = Graph.JointOf[State.Node];
				if (Joint != INDEX_NONE)
				{
					// Standing in the zone short of the switch point at the start: it enters at the switch point.
					const float ZoneAt = State.NodePos - Graph.FoulOf[State.Node];
					News.Add({Graph.JointResource(Joint), Run[0], State.Node, ZoneAt > 0.f || !Train.bStanding ? ZoneAt : State.NodePos, State.NodePos + Train.Length + Graph.JointFoul[Joint]});
				}
			}
			// The crossing zones on the track left through Exit (starting at Start) that the front reaches on this move.
			auto AddZones = [&](int32 Exit, float Start)
			{
				for (const FATSippZone& Zone : Graph.ZonesOf[Graph.TrackOf[Exit]])
				{
					float From = 0.f;
					float Until = 0.f;
					ZoneSpan(Exit, Zone, From, Until);
					const float EnterAt = Start + From;
					const float ClearAt = Start + Until + Train.Length;
					if (ClearAt > State.Pos && EnterAt <= To && (EnterAt > State.Pos || State.Step < 0))
					{
						News.Add({Zone.Resource, Exit, INDEX_NONE, EnterAt, ClearAt});
					}
				}
			};
			if (State.Step >= 0)
			{
				AddZones(State.Node, State.NodePos - Graph.Length[Graph.TrackOf[State.Node]]);
			}
			float TrackStart = State.Step >= 0 ? State.NodePos : 0.f;
			for (int32 Link = 0; Link < Run.Num(); ++Link)
			{
				const int32 Track = Graph.TrackOf[Run[Link]];
				const float TrackEnd = Link == Run.Num() - 1 ? NodePos : State.Step < 0 && Link == 0 ? FMath::Max(Train.FirstEnd, State.Pos + MinMove) : TrackStart + Graph.Length[Track];
				News.Add({Track, Run[Link], INDEX_NONE, TrackStart, TrackEnd + Train.Length});
				AddZones(Run[Link], TrackEnd - Graph.Length[Track]);
				TrackStart = TrackEnd;
			}
			// Junction groups (Docs/Debugging.md, "1.17.0"): the first switch or crossing zone the front enters on this move
			// begins one, unless the train is in one already; it lasts until the whole body is clear of every zone entered on
			// the way. The train never waits inside a group, and what the front enters there must be free when it gets there,
			// of trains the same way too unless they are on their way through: it enters a junction only when it can drive on
			// to where it stands clear of it. Free from when it gets there, not from when it entered the group: a train still
			// leaving a zone further in is out by then, as the grant gives it (clear in time, "3.4.0").
			struct FGroup
			{
				float StartAt = 0.f;
				float Until = 0.f;
				// The new resource whose entry began it; INDEX_NONE: entered before this move.
				int32 First = INDEX_NONE;
			};
			TArray<FGroup, TInlineAllocator<4>> Groups;
			if (State.GroupFrom >= 0.0)
			{
				Groups.Add({-MAX_flt, State.GroupUntil, INDEX_NONE});
			}
			{
				TArray<int32, TInlineAllocator<16>> ByEntry;
				for (int32 New = 0; New < News.Num(); ++New)
				{
					ByEntry.Add(New);
				}
				ByEntry.Sort([&News](int32 A, int32 B) { return News[A].EnterAt < News[B].EnterAt; });
				for (const int32 New : ByEntry)
				{
					if (News[New].Resource < Graph.Length.Num() || News[New].EnterAt <= State.Pos)
					{
						continue;
					}
					if (Groups.Num() > 0 && News[New].EnterAt < Groups.Last().Until)
					{
						Groups.Last().Until = FMath::Max(Groups.Last().Until, News[New].ClearAt);
					}
					else
					{
						Groups.Add({News[New].EnterAt, News[New].ClearAt, New});
					}
				}
			}
			// The group each new resource is entered in, INDEX_NONE for none.
			TArray<int32, TInlineAllocator<16>> GroupOf;
			GroupOf.Init(INDEX_NONE, News.Num());
			for (int32 New = 0; New < News.Num(); ++New)
			{
				for (int32 Group = 0; Group < Groups.Num(); ++Group)
				{
					if (News[New].EnterAt > State.Pos && News[New].EnterAt >= Groups[Group].StartAt && News[New].EnterAt < Groups[Group].Until)
					{
						GroupOf[New] = Group;
					}
				}
			}
			TArray<double, TInlineAllocator<4>> GroupTime;
			GroupTime.Init(State.GroupFrom, Groups.Num());
			// It waits where it first stands (Docs/Debugging.md, "1.9.0"), and further on only where the wait is in nobody's
			// way ("1.15.0", WaitsClear); elsewhere its plan drives through, and a standing train leaves later instead
			// (SearchLeavingLater).
			const bool bCanWait = State.bStopped && (!State.bHasStood || (State.Step >= 0 && CanStandAt(Index)));
			// Where it stands, the floor of a later search is a wait for the train whose booking set it.
			const double Ready = State.Step < 0 ? FMath::Max(State.Arrive, Train.MinDepart) : State.Arrive;
			const double Earliest = State.Step < 0 ? FMath::Max(Ready, DepartFloor) : Ready;
			// Not moving off at all: it stands where it is.
			if (IsNever(Earliest))
			{
				return;
			}
			double Leave = Earliest;
			int32 Cause = Earliest > Ready ? DepartBy : INDEX_NONE;
			int32 Windows = 0;
			for (int32 Shift = 0; Shift < MaxShifts && Windows < (bCanWait ? MaxWindows : 1); ++Shift)
			{
				double Later = Leave;
				bool bFits = true;
				TArray<FGap, TInlineAllocator<16>> Gaps;
				TArray<double, TInlineAllocator<16>> Enters;
				Gaps.SetNum(News.Num());
				Enters.SetNum(News.Num());
				for (int32 New = 0; New < News.Num(); ++New)
				{
					const bool bOnMove = News[New].EnterAt > State.Pos;
					Enters[New] = bOnMove ? Leave + Edge.TimeTo(News[New].EnterAt - State.Pos) : TimeAtState(Index, News[New].EnterAt);
				}
				for (int32 Group = 0; Group < Groups.Num(); ++Group)
				{
					if (Groups[Group].First != INDEX_NONE)
					{
						GroupTime[Group] = Enters[Groups[Group].First];
					}
				}
				for (int32 New = 0; New < News.Num(); ++New)
				{
					const bool bOnMove = News[New].EnterAt > State.Pos;
					// In a group entered before this move, a later departure doesn't help: it doesn't wait inside one.
					const int32 Group = GroupOf[New];
					const double From = Enters[New];
					const bool bFixed = Group != INDEX_NONE && Groups[Group].First == INDEX_NONE;
					double Retry = 0.0;
					int32 By = INDEX_NONE;
					bool bByRank = false;
					if (!GapAt(News[New].Resource, News[New].Exit, News[New].Via, From, Gaps[New], Retry, By, bByRank, News[New].EnterAt <= ForcedReach, Group != INDEX_NONE))
					{
						NoteBlock(Index, By, News[New].Resource, bByRank, IsNever(Retry));
						TraceNote(bOnMove ? (bCanWait ? TEXT("busy, wait: enter/retry") : TEXT("busy, no wait here: enter/retry")) : TEXT("busy, entered before the move: enter/retry"), Index,
							News[New].Resource, From, Retry);
						// Entered before the stop, or no waiting: no later departure helps here (a standing train may leave later).
						if (!bOnMove || !bCanWait || IsNever(Retry) || bFixed)
						{
							if (bOnMove && !bCanWait && !IsNever(Retry) && !bFixed)
							{
								NoteLater(Index, Leave, Retry - From + 1e-3, By);
								NoteRefusedWait(Index);
							}
							// A switch's fouling zone begins before the switch, so the move before this one entered it: leaving so
							// much later enters it after the booking in the way (Docs/Debugging.md, "3.3.0").
							else if (!bOnMove && !IsNever(Retry) && !bFixed && From > Cycle.Now)
							{
								NoteLater(Index, Leave, Retry - From + 1e-3, By);
							}
							return;
						}
						bFits = false;
						Later = FMath::Max(Later, Leave + (Retry - From) + 1e-3);
						Cause = By;
					}
				}
				if (bFits)
				{
					// Tails clearing on this move keep to their windows; ones clearing later still can, at the soonest it could
					// get there speeding up from the speed the move ends at (until 3.3.0 at top speed: a train pulling out of a
					// platform was planned through a switch it couldn't clear in time, and found out only once moving). The
					// booking in the way is noted.
					bool bHopeless = false;
					auto Check = [&](const FOpenResource& Open)
					{
						const double Clear = Open.ClearAt <= To ? Leave + Edge.TimeTo(Open.ClearAt - State.Pos)
							: Leave + Edge.TimeTo(Distance) + TimeFrom(Edge.To, Open.ClearAt - To, Top, Accel);
						if (Clear > Open.Gap.ClearHi)
						{
							TraceNote(TEXT("tail clears too late: clear/latest"), Index, Open.Resource, Clear, Open.Gap.ClearHi);
							NoteWindowAfter(Index, Leave, Open);
							bHopeless = true;
							NoteBlock(Index, Open.Gap.HiBy, Open.Resource, Open.Gap.bHiByRank);
						}
						else if (Open.ClearAt <= To && Clear < Open.Gap.ClearLo)
						{
							bFits = false;
							Later = FMath::Max(Later, Leave + (Open.Gap.ClearLo - Clear) + 1e-3);
							Cause = Open.Gap.LoBy;
							NoteBlock(Index, Open.Gap.LoBy, Open.Resource, false);
						}
					};
					ForEachOpen(Index, State.Pos, Check);
					// A resource this move enters that it can't clear before the next booking there: the window after that
					// booking may fit, by leaving later (Docs/Debugging.md, "3.3.0"). Resources entered before this move
					// only clear later by waiting, so those stay hopeless.
					const bool bOpenHopeless = bHopeless;
					double NextWindow = -ATSippNever;
					int32 NextBy = INDEX_NONE;
					bool bNoWindow = false;
					for (int32 New = 0; New < News.Num(); ++New)
					{
						const bool bBefore = bHopeless;
						bHopeless = false;
						Check({News[New].Resource, News[New].ClearAt, Gaps[New]});
						if (bHopeless)
						{
							const int32 Group = GroupOf[New];
							const bool bFixed = Group != INDEX_NONE && Groups[Group].First == INDEX_NONE;
							const double From = Enters[New];
							FGap After;
							double Retry = 0.0;
							int32 By = INDEX_NONE;
							bool bByRank = false;
							if (News[New].EnterAt > State.Pos && !bFixed && !IsNever(Gaps[New].ClearHi)
								&& !GapAt(News[New].Resource, News[New].Exit, News[New].Via, Gaps[New].ClearHi, After, Retry, By, bByRank, News[New].EnterAt <= ForcedReach, Group != INDEX_NONE)
								&& !IsNever(Retry) && Retry > From)
							{
								if (Leave + (Retry - From) + 1e-3 > NextWindow)
								{
									NextWindow = Leave + (Retry - From) + 1e-3;
									NextBy = Gaps[New].HiBy;
								}
							}
							else
							{
								bNoWindow = true;
							}
						}
						bHopeless = bHopeless || bBefore;
					}
					if (bHopeless)
					{
						if (bOpenHopeless || bNoWindow || NextWindow <= Leave)
						{
							++RejectedTail;
							return;
						}
						if (!bCanWait)
						{
							NoteLater(Index, Leave, NextWindow - Leave, NextBy);
							NoteRefusedWait(Index);
							++RejectedTail;
							return;
						}
						bFits = false;
						if (NextWindow > Later)
						{
							Later = NextWindow;
							Cause = NextBy;
						}
					}
				}
				if (!bFits)
				{
					if (!bCanWait || Later <= Leave || IsNever(Later))
					{
						TraceNote(bCanWait ? TEXT("no later window: leave/later") : TEXT("may not wait here: leave/later"), Index, INDEX_NONE, Leave, Later);
						if (!bCanWait && Later > Leave && !IsNever(Later))
						{
							NoteLater(Index, Leave, Later - Leave, Cause);
							NoteRefusedWait(Index);
						}
						RejectedTail += Cause == INDEX_NONE ? 1 : 0;
						return;
					}
					Leave = Later;
					continue;
				}
				// No wait with the body across a junction, holding up the other line: it waits before the junction.
				if (State.Step >= 0 && Leave > Earliest && IsOnJunction(Index))
				{
					TraceNote(TEXT("would wait on a junction: earliest/leave"), Index, INDEX_NONE, Earliest, Leave);
					++RejectedJunction;
					return;
				}
				FState Next;
				Next.bOffRoute = State.bOffRoute || LeavesAt >= 0.f;
				Next.bHasStood = State.bHasStood || State.bStopped;
				Next.Node = Run.Last();
				Next.First = Run[0];
				Next.Step = State.Step + Run.Num();
				Next.Parent = Index;
				Next.NodePos = NodePos;
				Next.Pos = To;
				Next.Speed = Speed;
				Next.Leave = Leave;
				Next.Arrive = Leave + Edge.TimeTo(Distance);
				Next.Edge = Edge;
				Next.bStopped = bStop;
				Next.Cause = Leave > Ready + MinWaitSeconds ? Cause : INDEX_NONE;
				Next.OpenFirst = Opens.Num();
				Next.NumOpen = News.Num();
				uint32 Key = 0;
				double Ends = ATSippNever;
				double EndEnter = 0.0;
				for (int32 New = 0; New < News.Num(); ++New)
				{
					const float StartAt = News[New].Resource < Graph.Length.Num() ? News[New].ClearAt - Train.Length - Graph.Length[News[New].Resource] : News[New].EnterAt;
					Opens.Add({News[New].Resource, News[New].ClearAt, Gaps[New], StartAt});
					Key = HashCombine(Key, Gaps[New].Key);
					if (Gaps[New].ClearHi < Ends)
					{
						Ends = Gaps[New].ClearHi;
						EndEnter = Enters[New];
					}
				}
				Next.GroupFrom = -1.0;
				for (int32 Group = 0; Group < Groups.Num(); ++Group)
				{
					if (Groups[Group].Until > To + MinMove)
					{
						Next.GroupFrom = GroupTime[Group];
						Next.GroupUntil = Groups[Group].Until;
					}
				}
				Next.Key = Next.GroupFrom >= 0.0 ? HashCombine(Key, GetTypeHash(FMath::RoundToInt64(Next.GroupFrom * 10.0))) : Key;
				TraceNote(bStop ? TEXT("made stop: pos/leave") : TEXT("made pass: pos/leave"), Index, States.Num(), Cycle.Now + To / 100.0, Leave);
				States.Add(Next);
				++Windows;
				if (!bCanWait || IsNever(Ends))
				{
					return;
				}
				// The next window: entering once the booking that ends this one has gone by.
				Leave += Ends - EndEnter + 1e-3;
			}
		}

		// The connections of the way to state Index, every track of each run.
		TArray<int32> RouteTo(int32 Index) const
		{
			TArray<int32> Chain;
			for (int32 At = Index; At != INDEX_NONE && States[At].Step >= 0; At = States[At].Parent)
			{
				Chain.Add(At);
			}
			Algo::Reverse(Chain);
			TArray<int32> Nodes;
			for (const int32 At : Chain)
			{
				const FState& State = States[At];
				int32 Node = State.First;
				Nodes.Add(Node);
				for (int32 Link = States[State.Parent].Step + 2; Link <= State.Step; ++Link)
				{
					Node = Graph.Through[Node];
					Nodes.Add(Node);
				}
			}
			return Nodes;
		}

		// The plan from the way to state Final: its route, passes timed and flagged, waits, and the committed stretch.
		void Build(int32 Final, bool bReached, FATSippResult& Out) const
		{
			Out = FATSippResult();
			Out.bPlanned = true;
			TArray<int32> Chain;
			for (int32 At = Final; At != INDEX_NONE; At = States[At].Parent)
			{
				Chain.Add(At);
			}
			Algo::Reverse(Chain);
			const FState& Last = States[Final];
			auto TimeAt = [&](float Pos) -> double
			{
				if (Pos <= Last.Pos)
				{
					return TimeAtState(Final, Pos);
				}
				// Past the goal: after the stay, pulling away from standstill; past a stand for good: never.
				return bReached && !IsNever(Train.GoalDwell) ? Last.Arrive + Train.GoalDwell + RestTime(Pos - Last.Pos, Top, Accel) : ATSippNever;
			};
			Out.Route = RouteTo(Final);
			// The steps passes are made for: the plan's route, and past where a plan that fails stands, the route steps
			// on whose switch or track the train is locked (its body in a switch's zone ahead of its front, or what it
			// owns while moving), from the first on without a break.
			TArray<int32> PassRoute = Out.Route;
			const int32 Planned = PassRoute.Num();
			bool bOnRoute = Route && Route->Num() > Planned;
			for (int32 Step = 0; bOnRoute && Step < Planned; ++Step)
			{
				bOnRoute = (*Route)[Step] == PassRoute[Step];
			}
			for (int32 Step = Planned; !bReached && bOnRoute && Step < Route->Num(); ++Step)
			{
				const int32 Node = (*Route)[Step];
				const int32 Joint = Step > 0 ? Graph.JointOf[(*Route)[Step - 1]] : INDEX_NONE;
				const bool bJointLocked = Joint != INDEX_NONE && Train.Locked.Contains(Graph.JointResource(Joint));
				if (!bJointLocked && !Train.Locked.Contains(Graph.TrackOf[Node]))
				{
					break;
				}
				PassRoute.Add(Node);
			}
			// Where the front is at the end of each step.
			TArray<float> StepEnd;
			for (int32 Step = 0; Step < PassRoute.Num(); ++Step)
			{
				StepEnd.Add(Step == 0 ? FMath::Max(Train.FirstEnd, MinMove) : StepEnd.Last() + Graph.Length[Graph.TrackOf[PassRoute[Step]]]);
			}
			// Past the plan's route only what the train is locked on.
			auto AddPass = [&](const FATSippPass& Pass)
			{
				if (Pass.Step < Planned || Train.Locked.Contains(Pass.Resource))
				{
					Out.Passes.Add(Pass);
				}
			};
			for (const FATSippPass& Tail : Train.Tail)
			{
				FATSippPass Pass = Tail;
				Pass.bLocked = true;
				Out.Passes.Add(Pass);
			}
			for (int32 Step = 0; Step < PassRoute.Num(); ++Step)
			{
				const int32 Node = PassRoute[Step];
				const float From = Step > 0 ? StepEnd[Step - 1] : 0.f;
				if (Step > 0)
				{
					const int32 Previous = PassRoute[Step - 1];
					const int32 Joint = Graph.JointOf[Previous];
					if (Joint != INDEX_NONE)
					{
						FATSippPass Pass;
						Pass.Resource = Graph.JointResource(Joint);
						Pass.Exit = Node;
						Pass.Via = Previous;
						// The front already in the zone: entering now, unless it stands short of the switch point and no
						// vehicle counts as on the switch (not locked there).
						const float ZoneAt = From - Graph.FoulOf[Previous];
						const bool bWaitsShort = Train.bStanding && From > 0.f && !Train.Locked.Contains(Pass.Resource);
						Pass.EnterAt = ZoneAt > 0.f ? ZoneAt : bWaitsShort ? From : 0.f;
						Pass.ClearAt = From + Train.Length + Graph.JointFoul[Joint];
						Pass.Step = Step;
						AddPass(Pass);
					}
				}
				FATSippPass Pass;
				Pass.Resource = Graph.TrackOf[Node];
				Pass.Exit = Node;
				Pass.EnterAt = Step == 0 ? -1.f : From;
				Pass.ClearAt = StepEnd[Step] + Train.Length;
				Pass.Step = Step;
				AddPass(Pass);
				for (const FATSippZone& Zone : Graph.ZonesOf[Graph.TrackOf[Node]])
				{
					float ZoneFrom = 0.f;
					float ZoneTo = 0.f;
					ZoneSpan(Node, Zone, ZoneFrom, ZoneTo);
					const float Start = StepEnd[Step] - Graph.Length[Graph.TrackOf[Node]];
					FATSippPass Crossing;
					Crossing.Resource = Zone.Resource;
					Crossing.Exit = Node;
					Crossing.EnterAt = Start + ZoneFrom > 0.f ? Start + ZoneFrom : -1.f;
					Crossing.ClearAt = Start + ZoneTo + Train.Length;
					Crossing.Step = Step;
					if (Crossing.ClearAt > 0.f)
					{
						AddPass(Crossing);
					}
				}
			}
			for (FATSippPass& Pass : Out.Passes)
			{
				if (Pass.Step != INDEX_NONE)
				{
					Pass.bLocked = Train.Locked.Contains(Pass.Resource);
					Pass.bHeld = !Pass.bLocked && Train.Held.Contains(Pass.Resource);
				}
				// Past the plan's route: from now on, as it is locked there.
				Pass.Enter = Pass.EnterAt <= 0.f || Pass.Step >= Planned ? Cycle.Now : TimeAt(Pass.EnterAt);
				Pass.Clear = TimeAt(Pass.ClearAt);
			}
			// At a dead end: held from the last switch on until it has backed out past that.
			if (bReached && !IsNever(Train.GoalDwell) && IsDeadEnd(Last.Node))
			{
				auto StartOf = [&](const FATSippPass& Pass)
				{
					const bool bTrack = Pass.Resource < Graph.Length.Num();
					if (Pass.Step == INDEX_NONE)
					{
						return Pass.ClearAt - Train.Length - (bTrack ? Graph.Length[Pass.Resource] : Graph.IsJoint(Pass.Resource) ? Graph.JointFoul[Pass.Resource - Graph.Length.Num()] : 0.f);
					}
					return bTrack && Pass.Step == 0 ? StepEnd[0] - Graph.Length[Pass.Resource] : Pass.EnterAt;
				};
				float SwitchAt = -MAX_flt;
				for (const FATSippPass& Pass : Out.Passes)
				{
					const float Start = StartOf(Pass);
					if (Graph.IsJoint(Pass.Resource) && Start < Last.Pos)
					{
						SwitchAt = FMath::Max(SwitchAt, Start);
					}
				}
				for (FATSippPass& Pass : Out.Passes)
				{
					const float Start = StartOf(Pass);
					if (Pass.ClearAt > Last.Pos || Start >= SwitchAt)
					{
						Pass.Clear = FMath::Max(Pass.Clear, Last.Arrive + Train.GoalDwell + RestTime(FMath::Max(Last.Pos - Start, 0.f), Top, Accel));
					}
				}
			}
			// Waits: where the plan stands longer than a moment, and for good at the end of a plan that can't reach the goal.
			for (int32 Link = 0; Link < Chain.Num(); ++Link)
			{
				const FState& Here = States[Chain[Link]];
				double Until = -1.0;
				int32 For = INDEX_NONE;
				if (Link + 1 < Chain.Num())
				{
					const FState& Next = States[Chain[Link + 1]];
					if (Next.Leave > Here.Arrive + MinWaitSeconds)
					{
						Until = Next.Leave;
						For = Next.Cause;
					}
				}
				else if (!bReached)
				{
					Until = ATSippNever;
					For = Here.BlockedBy;
				}
				if (Until > Cycle.Now && !Out.bWaits)
				{
					Out.bWaits = true;
					Out.WaitStep = Here.Step;
					Out.WaitUntil = Until;
					Out.WaitFor = For;
					Out.WaitShort = Here.NodePos - Here.Pos;
				}
			}
			Out.Arrival = bReached ? Last.Arrive : ATSippNever;
			Out.bFailed = !bReached;
			Out.StandStep = Last.Step;
			Out.BlockedBy = Last.BlockedBy;
			Out.BlockedAt = Last.BlockedAt;
			Out.bBlockedByRank = Last.bBlockedByRank;
			MarkCommitted(Chain, Final, Out);
			FindCommittedConflict(Out);
		}

		// Committed: from the furthest pass the train owns (else from where it is) up to the first
		// place it can stand where its whole body is on nothing a train planned before it has booked from its arrival on.
		void MarkCommitted(const TArray<int32>& Chain, int32 Final, FATSippResult& Out) const
		{
			float From = 0.f;
			for (const FATSippPass& Pass : Out.Passes)
			{
				if (Pass.Step != INDEX_NONE && (Pass.bLocked || Pass.bHeld))
				{
					From = FMath::Max(From, Pass.EnterAt);
				}
			}
			TArray<float, TInlineAllocator<64>> Places;
			if (From <= 0.f)
			{
				Places.Add(0.f);
			}
			for (int32 Link = 1; Link < Chain.Num(); ++Link)
			{
				const FState& State = States[Chain[Link]];
				const bool bGoal = Link == Chain.Num() - 1 && !Out.bFailed;
				const float StopAt = State.bStopped ? State.Pos : State.NodePos - (bGoal ? 0.f : Graph.StopMarginOf[State.Node]);
				if (StopAt >= From)
				{
					Places.Add(StopAt);
				}
			}
			auto HoldsUp = [&](float At, double Arrive)
			{
				for (const FATSippPass& Pass : Out.Passes)
				{
					if (Pass.EnterAt > At || Pass.ClearAt <= At)
					{
						continue;
					}
					bool bHolds = false;
					for (const FATSippBooking& Booking : Table.ByResource[Pass.Resource])
					{
						// Trains not driven plan nothing, ones planned after this one keep clear of it, and ones the same
						// way queue behind it.
						if (bHolds || Booking.Owner == Slot || Booking.Kind == EATSippKind::Standing || Booking.Clear + Headway <= Arrive
							|| (Booking.Kind == EATSippKind::Moving && PlansAfter(Booking.Owner))
							|| (Pass.Exit != INDEX_NONE && Booking.Exit == Pass.Exit && Booking.Via == Pass.Via)
							|| IsBehind(Booking.Owner, Pass.Resource))
						{
							continue;
						}
						bHolds = true;
					}
					if (bHolds)
					{
						return true;
					}
				}
				return false;
			};
			float Reach = From;
			for (const float At : Places)
			{
				Reach = At;
				const double Arrive = At <= 0.f ? Cycle.Now : TimeAtState(Final, At - 1.f);
				if (IsNever(Arrive) || !HoldsUp(At, Arrive))
				{
					break;
				}
			}
			for (FATSippPass& Pass : Out.Passes)
			{
				Pass.bCommitted = !IsNever(Pass.Enter) && Pass.EnterAt <= Reach;
			}
		}

		// Check, on what the plan's route enters that the train owns: it clears it after a train ahead sharing it the same
		// way (as its moves are planned), and no other train is given it another way at the same time (which the grant
		// rules out, except for a train ahead on its route that it follows through it).
		void FindCommittedConflict(FATSippResult& Out) const
		{
			auto Time = [this](double T)
			{
				return IsNever(T) ? FString(TEXT("never")) : T <= -ATSippNever ? FString(TEXT("any")) : FString::Printf(TEXT("%.1f"), T - Cycle.Now);
			};
			for (const FATSippPass& Pass : Out.Passes)
			{
				if (!Pass.bLocked || Pass.EnterAt <= 0.f || IsNever(Pass.Enter) || Pass.Step == INDEX_NONE || Pass.Step >= Out.Route.Num())
				{
					continue;
				}
				FGap Gap;
				double Retry = 0.0;
				int32 By = INDEX_NONE;
				bool bByRank = false;
				GapAt(Pass.Resource, Pass.Exit, Pass.Via, Pass.Enter, Gap, Retry, By, bByRank);
				FString Why;
				int32 With = INDEX_NONE;
				if (Pass.Clear < Gap.ClearLo - 1e-3)
				{
					With = Gap.LoBy;
					Why = FString::Printf(TEXT("the same way ahead of it, it has to clear after %s s"), *Time(Gap.ClearLo));
				}
				for (const FATSippBooking& Booking : Table.ByResource[Pass.Resource])
				{
					if (With != INDEX_NONE)
					{
						break;
					}
					const bool bSameWay = Pass.Exit != INDEX_NONE && Booking.Exit == Pass.Exit && Booking.Via == Pass.Via;
					if (Booking.Owner != Slot && Booking.bLocked && !bSameWay && !IsBehind(Booking.Owner, Pass.Resource) && !Train.First.Contains(Booking.Owner)
						&& Pass.Enter < Booking.Clear && Booking.Enter < Pass.Clear)
					{
						With = Booking.Owner;
						Why = FString::Printf(TEXT("given to it too, another way, %s-%s s"), *Time(Booking.Enter), *Time(Booking.Clear));
					}
				}
				if (With == INDEX_NONE)
				{
					continue;
				}
				Out.CommittedWith = With;
				Out.CommittedAt = Pass.Resource;
				Out.CommittedDetail = FString::Printf(TEXT("this one %s-%s s (enters %.0f m ahead, plan %s); %s"), *Time(Pass.Enter), *Time(Pass.Clear), Pass.EnterAt / 100.f,
					Out.bFailed ? TEXT("failed") : TEXT("reaches its goal"), *Why);
				return;
			}
		}

		const FATSippCycle& Cycle;
		const FATSippGraph& Graph;
		const FATSippTable& Table;
		const FATSippTrain& Train;
		const int32 Slot;
		// Trains on its route now (see the constructor).
		TSet<int32> RouteHolders;
		const double Headway;
		float Accel = 1.f;
		float Brake = 1.f;
		float Top = 1.f;
		// How far the front gets before service braking from the speed now could stop it: moves ending within it may
		// brake harder, as the train has to. [cm]
		float ForcedReach = 0.f;
		const TArray<int32>* Route = nullptr;
		bool bFree = false;
		bool bGoalAtEnd = true;
		int32 Goal = INDEX_NONE;
		TArray<FState> States;
		TArray<FOpenResource> Opens;
		TMap<uint64, double> Best;
		TSet<int32> ReachedTracks;
		int32 FurthestStopped = INDEX_NONE;
		int32 FurthestClear = INDEX_NONE;
		int32 FurthestAny = 0;
		// Moves left out because the train can't reach the speed, its tail can't keep to a window, the stay at the goal
		// doesn't fit, or it would stall on a climb, for the log.
		int32 RejectedMotion = 0;
		int32 RejectedTail = 0;
		// With Train.bTrace: why moves were left out, at most TraceLines.
		TArray<FString> Trace;
		static constexpr int32 TraceLines = 400;
		void TraceNote(const TCHAR* What, int32 Index, int32 Resource, double A, double B)
		{
			if (Train.bTrace && Trace.Num() < TraceLines)
			{
				const FState& At = States[Index];
				Trace.Add(FString::Printf(TEXT("state %d (step %d, pos %.0f m, arrive %+.1f s%s): %s resource %d, %.1f / %.1f"), Index, At.Step, At.Pos / 100.f,
					At.Arrive - Cycle.Now, At.bStopped ? TEXT(", stopped") : TEXT(""), What, Resource, A - Cycle.Now, B - Cycle.Now));
			}
		}
		int32 RejectedStay = 0;
		int32 RejectedClimb = 0;
		int32 RejectedJunction = 0;
		// A route search's waits refused by CanStandAt (on a junction, where another train is booked), for the log.
		int32 RefusedJunction = 0;
		int32 RefusedBooked = 0;
		// SearchLeavingLater: the earliest the train may leave from where it stands in this search, and the first later
		// departure a move found would fit at. [world s]
		double DepartFloor = 0.0;
		double LaterDepart = ATSippNever;
		// The train whose booking set LaterDepart, and DepartFloor (INDEX_NONE: none known).
		int32 LaterBy = INDEX_NONE;
		int32 DepartBy = INDEX_NONE;
		// SearchLeavingLater: states one search may make, states made over all its departures, whether one stopped at
		// that limit, and the booking that ended the attempt that got furthest (its train, resource, by rank).
		int32 StateBudget = 0;
		int32 SearchedStates = 0;
		bool bHitBudget = false;
		int32 BestBlockedBy = INDEX_NONE;
		int32 BestBlockedAt = INDEX_NONE;
		bool bBestBlockedByRank = false;
		// Where the front is at the end of the route's last step. [cm]
		float RouteEnd = 0.f;
	};
}

void ATSipp::Launch(const TSharedRef<FATSippCycle, ESPMode::ThreadSafe>& Cycle)
{
	AsyncTask(ENamedThreads::AnyBackgroundThreadNormalTask, [Cycle]()
	{
		Run(*Cycle);
		Cycle->bDone.store(true, std::memory_order_release);
	});
}

void ATSipp::Run(FATSippCycle& Cycle)
{
	const double Begin = FPlatformTime::Seconds();
	const int32 Count = Cycle.Trains.Num();
	Cycle.Results.Reset();
	Cycle.Results.SetNum(Count);
	if (!Cycle.Graph.IsValid())
	{
		return;
	}
	const FATSippGraph& Network = *Cycle.Graph;
	// Every train's route, by track (OnRouteOf, OnRouteOfAny), and who waits for whom as the cycle starts (WaitChain).
	Cycle.RouteOn.Reset();
	for (int32 Slot = 0; Slot < Count; ++Slot)
	{
		for (const int32 Exit : Cycle.Trains[Slot].Route)
		{
			if (Network.TrackOf.IsValidIndex(Exit))
			{
				Cycle.RouteOn.FindOrAdd(Network.TrackOf[Exit]).AddUnique(Slot);
			}
		}
	}
	Cycle.WaitsFor.Reset();
	Cycle.WaitsFor.SetNum(Count);
	for (int32 Slot = 0; Slot < Count; ++Slot)
	{
		Cycle.WaitsFor[Slot] = Cycle.Trains[Slot].WaitsFor;
	}
	// Route searches first, side by side, against the bookings as the cycle starts; each new route is then planned
	// exactly at its train's turn.
	TArray<int32> Searching;
	for (int32 Slot = 0; Slot < Count; ++Slot)
	{
		const FATSippTrain& Train = Cycle.Trains[Slot];
		if (Train.Turn == EATSippTurn::Plan && Train.bSearch && Train.bGoal && Train.Route.Num() > Train.Commit + 2)
		{
			Searching.Add(Slot);
		}
	}
	TArray<TArray<int32>> Found;
	Found.SetNum(Count);
	TArray<double> FoundArrival;
	FoundArrival.Init(ATSippNever, Count);
	TArray<int32> FoundStates;
	FoundStates.Init(0, Count);
	TArray<double> FoundMilliseconds;
	FoundMilliseconds.Init(0.0, Count);
	TArray<FATSippResult> FoundWhy;
	FoundWhy.SetNum(Count);
	ParallelFor(Searching.Num(), [&](int32 Index)
	{
		const int32 Slot = Searching[Index];
		const double Start = FPlatformTime::Seconds();
		FPlanner Planner(Cycle, Cycle.Table, Slot);
		Found[Slot] = Planner.FindRoute(Cycle.Trains[Slot].Route, FoundArrival[Slot], FoundWhy[Slot]);
		FoundStates[Slot] = Planner.NumStates();
		FoundMilliseconds[Slot] = (FPlatformTime::Seconds() - Start) * 1000.0;
	});

	auto PlanTurn = [&](int32 Slot)
	{
		const FATSippTrain& Train = Cycle.Trains[Slot];
		FATSippResult& Result = Cycle.Results[Slot];
		Result = FATSippResult();
		Cycle.Table.Remove(Slot);
		if (Train.Turn == EATSippTurn::Standing)
		{
			Result.bPlanned = true;
			for (const int32 Resource : Train.Standing)
			{
				FATSippBooking Booking;
				Booking.Owner = Slot;
				Booking.Enter = Cycle.Now;
				Booking.Clear = Train.StandUntil;
				Booking.Kind = Train.Kind;
				Booking.bLocked = true;
				Cycle.Table.Add(Resource, Booking);
			}
			return;
		}
		FPlanner Planner(Cycle, Cycle.Table, Slot);
		Planner.Plan(Train.Route, Train.bGoal, Result);
		const TArray<int32>& Route = Found[Slot];
		if (Route.Num() > 0 && Route != Train.Route)
		{
			// Taken only if clearly faster, or if the route it has leads nowhere.
			const double Current = Result.bFailed ? ATSippNever : Result.Arrival - Cycle.Now;
			const double Gain = IsNever(Current) ? 0.0 : FMath::Max<double>(Train.MinGainSeconds, Current * Train.MinGainPercent / 100.0);
			if (IsNever(Current) || FoundArrival[Slot] - Cycle.Now <= Current - Gain)
			{
				FATSippResult Other;
				Planner.Plan(Route, true, Other);
				if (!Other.bFailed && (IsNever(Current) || Other.Arrival - Cycle.Now <= Current - Gain))
				{
					Other.bRerouted = true;
					Other.OldArrival = Result.Arrival;
					Result = MoveTemp(Other);
				}
			}
		}
		Result.SearchStates = FoundStates[Slot];
		Result.SearchMilliseconds = FoundMilliseconds[Slot];
		if (!Result.bRerouted)
		{
			const FATSippResult& Why = FoundWhy[Slot];
			Result.SearchBlockedBy = Why.SearchBlockedBy;
			Result.SearchBlockedAt = Why.SearchBlockedAt;
			Result.bSearchOutOfRoom = Why.bSearchOutOfRoom;
			Result.SearchRefusedJunction = Why.SearchRefusedJunction;
			Result.SearchRefusedBooked = Why.SearchRefusedBooked;
		}
		for (const FATSippPass& Pass : Result.Passes)
		{
			// Booked up to the train's horizon: past it the plan is the train's own guide, which the others don't plan
			// around (it is planned again every cycle).
			if (IsNever(Pass.Enter) || (Pass.EnterAt > Train.Horizon && !Pass.bLocked && !Pass.bHeld && !Pass.bCommitted))
			{
				continue;
			}
			FATSippBooking Booking;
			Booking.Owner = Slot;
			Booking.Enter = Pass.Enter;
			Booking.Clear = Pass.Clear;
			Booking.Exit = Pass.Exit;
			Booking.Via = Pass.Via;
			Booking.Kind = Train.Kind;
			Booking.bLocked = Pass.bLocked;
			Booking.bHeld = Pass.bHeld;
			Booking.bCommitted = Pass.bCommitted;
			Cycle.Table.Add(Pass.Resource, Booking);
		}
		// Whom it waits for now: its plan's wait, what held up a failed plan, the train it stands behind. A failed plan
		// that names no train keeps what it waited for before. Questions asked about a leg change nothing.
		if (!Train.bProbe)
		{
			TArray<int32> Waits;
			for (const int32 Each : {Result.WaitFor, Result.bFailed ? Result.BlockedBy : INDEX_NONE, Train.HeldBy})
			{
				if (Each != Slot && Cycle.Trains.IsValidIndex(Each))
				{
					Waits.AddUnique(Each);
				}
			}
			if (Waits.Num() > 0 || !Result.bFailed)
			{
				Cycle.WaitsFor[Slot] = MoveTemp(Waits);
			}
		}
	};

	// The turns in order. A self-driving train whose plan fails on the booking of one planned before it, which counts
	// only because that one plans first, is put before it from the next cycle on (paper sec. 6, priority adjustment,
	// one move per cycle; Docs/Debugging.md, "1.8.0"). A train is never put before one ahead of it on its route, nor
	// back before one that went before it this leg.
	Cycle.Order.Reset();
	for (int32 Slot = 0; Slot < Count; ++Slot)
	{
		Cycle.Order.Add(Slot);
	}
	{
		int32 Rank = 0;
		for (const int32 Slot : Cycle.Order)
		{
			FATSippTrain& Train = Cycle.Trains[Slot];
			Train.Rank = Train.Turn == EATSippTurn::Plan && Train.Kind == EATSippKind::Moving ? Rank++ : INDEX_NONE;
		}
		for (const int32 Slot : Cycle.Order)
		{
			PlanTurn(Slot);
		}
		int32 Failed = INDEX_NONE;
		int32 Before = INDEX_NONE;
		for (int32 Position = 0; Position < Cycle.Order.Num() && Failed == INDEX_NONE; ++Position)
		{
			const int32 Slot = Cycle.Order[Position];
			const FATSippTrain& Train = Cycle.Trains[Slot];
			const FATSippResult& Result = Cycle.Results[Slot];
			const int32 By = Result.BlockedBy;
			if (Train.Kind != EATSippKind::Moving || Train.bProbe || !Result.bFailed || !Result.bBlockedByRank || !Cycle.Trains.IsValidIndex(By)
				|| Cycle.Trains[By].Kind != EATSippKind::Moving || Train.First.Contains(By) || Cycle.Trains[By].MovedAheadOf.Contains(Slot))
			{
				continue;
			}
			const int32 ByPosition = Cycle.Order.IndexOfByKey(By);
			bool bAllowed = ByPosition < Position && !Cycle.Reordered.Contains(TPair<int32, int32>(By, Slot));
			for (int32 Between = ByPosition; bAllowed && Between < Position; ++Between)
			{
				bAllowed = !Train.First.Contains(Cycle.Order[Between]);
			}
			if (bAllowed)
			{
				Failed = Slot;
				Before = ByPosition;
			}
		}
		if (Failed != INDEX_NONE)
		{
			Cycle.Reordered.Add(TPair<int32, int32>(Failed, Cycle.Order[Before]));
		}
	}
	Cycle.Milliseconds = (FPlatformTime::Seconds() - Begin) * 1000.0;
}
