// Automation tests for the planner's stand rule (Docs/Debugging.md, "3.0.0"), on small track networks built as plain data.
// Run in the editor: sfmod test AutoTrains, or "Automation RunTests AutoTrains" in its console.

#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "ATSipp.h"
#include "Misc/AutomationTest.h"

namespace
{
	constexpr EAutomationTestFlags SippTestFlags = EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter;
	constexpr double TestNow = 1000.0;

	// A track network: track T has connection 2T at its start and 2T+1 at its end.
	struct FTestNet
	{
		TSharedRef<FATSippGraph, ESPMode::ThreadSafe> Graph = MakeShared<FATSippGraph, ESPMode::ThreadSafe>();

		static int32 Start(int32 Track) { return 2 * Track; }
		static int32 End(int32 Track) { return 2 * Track + 1; }

		int32 AddTrack(float Metres)
		{
			FATSippGraph& G = *Graph;
			const int32 Track = G.Length.Add(Metres * 100.f);
			G.ZonesOf.AddDefaulted();
			for (int32 End = 0; End < 2; ++End)
			{
				G.TrackOf.Add(Track);
				G.OppositeOf.Add(2 * Track + 1 - End);
				G.JointOf.Add(INDEX_NONE);
				G.FoulOf.Add(0.f);
				G.StopMarginOf.Add(0.f);
				G.OneWay.Add(false);
				G.Attached.AddDefaulted();
				G.Through.Add(INDEX_NONE);
				G.ZOf.Add(0.f);
				G.AtEnd.Add(End == 1);
			}
			return Track;
		}

		// Two track ends joined without a switch.
		void Join(int32 A, int32 B)
		{
			Graph->Attached[A].Add(B);
			Graph->Attached[B].Add(A);
		}

		// Tracks joined end to start in a row; returns them.
		TArray<int32> Line(int32 Count, float Metres)
		{
			TArray<int32> Tracks;
			for (int32 Index = 0; Index < Count; ++Index)
			{
				Tracks.Add(AddTrack(Metres));
				if (Index > 0)
				{
					Join(End(Tracks[Index - 1]), Start(Tracks[Index]));
				}
			}
			return Tracks;
		}
	};

	// A self-driving train standing with its front FrontToEnd metres short of the end of the first route track, its body
	// on that track alone, about to drive Route (the connections it leaves each track through).
	FATSippTrain StandingTrain(const FTestNet& Net, const TArray<int32>& Route, float FrontToEnd = 1.f)
	{
		FATSippTrain Train;
		Train.Turn = EATSippTurn::Plan;
		Train.Kind = EATSippKind::Moving;
		Train.Route = Route;
		Train.FirstEnd = FrontToEnd * 100.f;
		Train.bGoal = true;
		Train.Length = 8000.f;
		Train.Cruise = 2000.f;
		Train.Accel = 50.f;
		Train.Brake = 100.f;
		Train.Speed = 0.f;
		Train.bStanding = true;
		Train.MinDepart = TestNow;
		Train.GoalDwell = 30.0;
		Train.Locked.Add(Net.Graph->TrackOf[Route[0]]);
		return Train;
	}

	// A train nobody drives, standing on Tracks for good.
	FATSippTrain ParkedTrain(const TArray<int32>& Tracks)
	{
		FATSippTrain Train;
		Train.Turn = EATSippTurn::Standing;
		Train.Kind = EATSippKind::Standing;
		Train.Standing = Tracks;
		Train.StandUntil = ATSippNever;
		return Train;
	}

	// A booking for good on Track by Owner, as a failed plan from the last cycle leaves it.
	void BookForGood(FATSippCycle& Cycle, int32 Owner, int32 Track)
	{
		FATSippBooking Booking;
		Booking.Owner = Owner;
		Booking.Enter = TestNow - 60.0;
		Booking.Clear = ATSippNever;
		Booking.bLocked = true;
		Cycle.Table.Add(Track, Booking);
	}

	void InitCycle(FATSippCycle& Cycle, const FTestNet& Net, TArray<FATSippTrain>&& Trains)
	{
		Cycle.Graph = Net.Graph;
		Cycle.Now = TestNow;
		Cycle.Headway = 1.0;
		Cycle.MaxStates = 50000;
		Cycle.Trains = MoveTemp(Trains);
		for (int32 Slot = 0; Slot < Cycle.Trains.Num(); ++Slot)
		{
			Cycle.Trains[Slot].Rank = Slot;
		}
		Cycle.Table.Init(Net.Graph->NumResources(), Cycle.Trains.Num());
	}
}

// The Nitrogen pair of 2026-12-05: two trains on one loop, each standing in the platform it just left, which is the
// other's next stop. Neither may stand there for good: the one planned first drives on and waits short of the other, which
// then (next cycle, held up no longer where it was) has a way to its stop.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSippSwapTest, "AutoTrains.Planner.StationSwap", SippTestFlags)
bool FATSippSwapTest::RunTest(const FString& Parameters)
{
	// A one-way ring: A's platform (T0), line, B's platform (T3), line, back to A.
	FTestNet Net;
	const TArray<int32> T = Net.Line(6, 200.f);
	Net.Join(FTestNet::End(T[5]), FTestNet::Start(T[0]));
	auto Exits = [&](std::initializer_list<int32> Tracks)
	{
		TArray<int32> Route;
		for (const int32 Track : Tracks)
		{
			Route.Add(FTestNet::End(T[Track]));
		}
		return Route;
	};
	// Where the front gets behind a train ahead that stands for good: its rear (80 m train, front 1 m short of its track's
	// end) Metres on from this one's front, less the stop distance.
	auto Held = [](float Metres) { return Metres * 100.f - 1000.f; };
	FATSippTrain Y = StandingTrain(Net, Exits({3, 4, 5, 0}));
	Y.First.Add(0);
	Y.HeldBy = 0;
	Y.WaitsFor.Add(0);
	{
		// Cycle 1: each stands in its platform for good, ahead on the other's route.
		FATSippTrain X = StandingTrain(Net, Exits({0, 1, 2, 3}));
		X.First.Add(1);
		X.HeldBy = 1;
		X.HeldAt = Held(1.f + 400.f + 119.f);
		X.WaitsFor.Add(1);
		Y.HeldAt = Held(1.f + 400.f + 119.f);
		FATSippCycle Cycle;
		InitCycle(Cycle, Net, {X, Y});
		BookForGood(Cycle, 0, T[0]);
		BookForGood(Cycle, 1, T[3]);
		ATSipp::Run(Cycle);
		const FATSippResult& First = Cycle.Results[0];
		TestTrue(TEXT("the first train finds no way while the other stands in its stop"), First.bFailed);
		TestEqual(TEXT("it stands where it may (kind 1: off every route that matters)"), First.StandKind, 1);
		TestEqual(TEXT("it drives on to the end of the track before the other's platform"), First.StandStep, 2);
	}
	{
		// Cycle 2: the first stands at the end of T2; the other is held up only behind it.
		FATSippTrain X = StandingTrain(Net, Exits({2, 3}));
		X.First.Add(1);
		X.HeldBy = 1;
		X.HeldAt = Held(1.f + 119.f);
		X.WaitsFor.Add(1);
		Y.HeldAt = Held(1.f + 800.f + 119.f);
		FATSippCycle Cycle;
		InitCycle(Cycle, Net, {X, Y});
		BookForGood(Cycle, 0, T[2]);
		BookForGood(Cycle, 1, T[3]);
		ATSipp::Run(Cycle);
		TestEqual(TEXT("the first stays where it stands (off the other's route)"), Cycle.Results[0].StandKind, 1);
		TestFalse(TEXT("the other now has a way to its stop"), Cycle.Results[1].bFailed);
	}
	return true;
}

// A train queued behind another going the same way may stand behind it: the leader's route starts at its own front.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSippQueueTest, "AutoTrains.Planner.SameWayQueue", SippTestFlags)
bool FATSippQueueTest::RunTest(const FString& Parameters)
{
	FTestNet Net;
	const TArray<int32> T = Net.Line(5, 200.f);
	auto Exits = [&](std::initializer_list<int32> Tracks)
	{
		TArray<int32> Route;
		for (const int32 Track : Tracks)
		{
			Route.Add(FTestNet::End(T[Track]));
		}
		return Route;
	};
	// Slot 0: a parked train in the station (T3); slot 1: the leader at the end of T2, held up by it; slot 2: the follower
	// on T0. Both want the station.
	FATSippTrain Leader = StandingTrain(Net, Exits({2, 3}));
	Leader.HeldBy = 0;
	Leader.HeldAt = 100.f;
	Leader.WaitsFor.Add(0);
	FATSippTrain Follower = StandingTrain(Net, Exits({0, 1, 2, 3}));
	Follower.First.Add(1);
	Follower.First.Add(0);
	Follower.HeldBy = 1;
	Follower.HeldAt = (1.f + 200.f + 119.f) * 100.f;
	Follower.WaitsFor.Add(1);
	FATSippCycle Cycle;
	InitCycle(Cycle, Net, {ParkedTrain({T[3]}), Leader, Follower});
	BookForGood(Cycle, 1, T[2]);
	ATSipp::Run(Cycle);
	const FATSippResult& Behind = Cycle.Results[2];
	TestTrue(TEXT("the follower finds no way past the leader"), Behind.bFailed);
	TestEqual(TEXT("it stands where it may"), Behind.StandKind, 1);
	TestEqual(TEXT("right behind the leader, at the end of T1"), Behind.StandStep, 1);
	return true;
}

// Two trains facing each other on a single track with no passing place: no stop is off the other's route, which the
// planner says (kind 3 or more) instead of choosing a place as if it were fine.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSippHeadOnTest, "AutoTrains.Planner.HeadOnSingleTrack", SippTestFlags)
bool FATSippHeadOnTest::RunTest(const FString& Parameters)
{
	FTestNet Net;
	const TArray<int32> T = Net.Line(3, 200.f);
	FATSippTrain East = StandingTrain(Net, {FTestNet::End(T[0]), FTestNet::End(T[1]), FTestNet::End(T[2])});
	FATSippTrain West = StandingTrain(Net, {FTestNet::Start(T[2]), FTestNet::Start(T[1]), FTestNet::Start(T[0])});
	East.WaitsFor.Add(1);
	West.WaitsFor.Add(0);
	FATSippCycle Cycle;
	InitCycle(Cycle, Net, {East, West});
	BookForGood(Cycle, 0, T[0]);
	BookForGood(Cycle, 1, T[2]);
	ATSipp::Run(Cycle);
	for (int32 Slot = 0; Slot < 2; ++Slot)
	{
		const FATSippResult& Result = Cycle.Results[Slot];
		TestTrue(FString::Printf(TEXT("train %d finds no way"), Slot), Result.bFailed);
		TestTrue(FString::Printf(TEXT("train %d has no place off the other's route (kind %d)"), Slot, Result.StandKind), Result.StandKind >= 3);
		TestEqual(FString::Printf(TEXT("train %d names the other's route"), Slot), Result.StandOnRouteOf, 1 - Slot);
	}
	return true;
}

#endif
