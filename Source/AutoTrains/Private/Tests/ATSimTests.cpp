// Offline traffic simulations: the real planner (ATSipp::Run) every cycle, on track networks built as plain data, with a
// simplified game side (Docs/Simulations.md): trains follow their plans, dock at stations, push-pull trains leave the
// way their next stop lies. Each scenario runs for a set time and fails on a collision or a train that stops making
// progress. Run in the editor: sfmod test AutoTrains ("AutoTrains.Sim." tests); reports in Saved/Logs/ATSim/.

#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "ATSipp.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace ATSim
{
	constexpr EAutomationTestFlags SimTestFlags = EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter;
	// Sim step, planning cycle and the progress limit. [s]
	constexpr double StepSeconds = 0.5;
	constexpr double CycleSeconds = 1.0;
	constexpr double StallSeconds = 600.0;
	// Real time a scenario may take, and the failed plans logged in full (bookings and trace) per scenario. [s]
	constexpr double WallSeconds = 240.0;
	constexpr int32 DetailedFailureLimit = 100;
	// How far short of a station's end a train stops, and the gap kept behind another train's body. [cm]
	constexpr float StopShort = 100.f;
	constexpr float StopDistance = 1000.f;
	constexpr float StandingSpeed = 50.f;

	// A track network: track T has connection 2T at its start and 2T+1 at its end.
	struct FNet
	{
		TSharedRef<FATSippGraph, ESPMode::ThreadSafe> Graph = MakeShared<FATSippGraph, ESPMode::ThreadSafe>();
		TArray<bool> Platform;
		TArray<FString> Names;
		// Crossing zones at grade, by track: [cm from the track's start], and the crossing.
		struct FZone
		{
			int32 Track = INDEX_NONE;
			float From = 0.f;
			float To = 0.f;
			int32 Crossing = INDEX_NONE;
		};
		TArray<FZone> Zones;
		int32 NumCrossings = 0;

		// Track A crosses track B at grade, AtA and AtB metres from their starts; each zone reaches HalfMetres either way.
		int32 AddCrossing(int32 A, float AtA, int32 B, float AtB, float HalfMetres = 6.f)
		{
			const int32 Crossing = NumCrossings++;
			Zones.Add({A, (AtA - HalfMetres) * 100.f, (AtA + HalfMetres) * 100.f, Crossing});
			Zones.Add({B, (AtB - HalfMetres) * 100.f, (AtB + HalfMetres) * 100.f, Crossing});
			return Crossing;
		}

		static int32 Start(int32 Track) { return 2 * Track; }
		static int32 End(int32 Track) { return 2 * Track + 1; }

		int32 AddTrack(float Metres, const FString& Name = FString(), bool bPlatform = false)
		{
			FATSippGraph& G = *Graph;
			const int32 Track = G.Length.Add(Metres * 100.f);
			G.ZonesOf.AddDefaulted();
			Platform.Add(bPlatform);
			Names.Add(Name.IsEmpty() ? FString::Printf(TEXT("T%d"), Track) : Name);
			for (int32 Side = 0; Side < 2; ++Side)
			{
				G.TrackOf.Add(Track);
				G.OppositeOf.Add(2 * Track + 1 - Side);
				G.JointOf.Add(INDEX_NONE);
				G.FoulOf.Add(0.f);
				G.StopMarginOf.Add(0.f);
				G.OneWay.Add(false);
				G.Attached.AddDefaulted();
				G.Through.Add(INDEX_NONE);
				G.ZOf.Add(0.f);
				G.AtEnd.Add(Side == 1);
			}
			return Track;
		}

		void Join(int32 A, int32 B)
		{
			Graph->Attached[A].AddUnique(B);
			Graph->Attached[B].AddUnique(A);
		}

		// Tracks joined end to start in a row, from connection From on (INDEX_NONE: a free start); returns them.
		TArray<int32> Line(int32 From, int32 Count, float Metres, const FString& Name = FString(), bool bPlatform = false)
		{
			TArray<int32> Tracks;
			for (int32 Index = 0; Index < Count; ++Index)
			{
				Tracks.Add(AddTrack(Metres, Name.IsEmpty() ? FString() : FString::Printf(TEXT("%s.%d"), *Name, Index), bPlatform));
				const int32 Prev = Index > 0 ? End(Tracks[Index - 1]) : From;
				if (Prev != INDEX_NONE)
				{
					Join(Prev, Start(Tracks[Index]));
				}
			}
			return Tracks;
		}

		// Switch joints where three or more tracks meet, as the game finds them; FoulMetres for each.
		void Finalize(float FoulMetres)
		{
			FATSippGraph& G = *Graph;
			const int32 Count = G.TrackOf.Num();
			TArray<int32> Parent;
			Parent.SetNum(Count);
			for (int32 Index = 0; Index < Count; ++Index)
			{
				Parent[Index] = Index;
			}
			TFunction<int32(int32)> Find = [&](int32 X) { return Parent[X] == X ? X : Parent[X] = Find(Parent[X]); };
			TArray<bool> InJoint;
			InJoint.Init(false, Count);
			for (int32 Index = 0; Index < Count; ++Index)
			{
				TSet<int32> Members;
				Members.Add(Index);
				for (const int32 Facing : G.Attached[Index])
				{
					Members.Add(Facing);
					for (const int32 Beside : G.Attached[Facing])
					{
						Members.Add(Beside);
					}
				}
				TSet<int32> Tracks;
				for (const int32 Member : Members)
				{
					Tracks.Add(G.TrackOf[Member]);
				}
				if (Tracks.Num() <= 2)
				{
					continue;
				}
				for (const int32 Member : Members)
				{
					InJoint[Member] = true;
					Parent[Find(Member)] = Find(Index);
				}
			}
			TMap<int32, int32> JointOfRoot;
			G.JointFoul.Reset();
			for (int32 Index = 0; Index < Count; ++Index)
			{
				if (!InJoint[Index])
				{
					G.StopMarginOf[Index] = StopDistance;
					continue;
				}
				int32* Joint = JointOfRoot.Find(Find(Index));
				if (!Joint)
				{
					Joint = &JointOfRoot.Add(Find(Index), G.JointFoul.Add(FoulMetres * 100.f));
				}
				G.JointOf[Index] = *Joint;
				G.FoulOf[Index] = FoulMetres * 100.f;
				G.StopMarginOf[Index] = FoulMetres * 100.f + StopDistance;
			}
			G.MaxJointFoul = FoulMetres * 100.f;
			G.NumCrossings = NumCrossings;
			G.StopDistance = StopDistance;
			for (TArray<FATSippZone>& Each : G.ZonesOf)
			{
				Each.Reset();
			}
			for (const FZone& Zone : Zones)
			{
				FATSippZone Out;
				Out.Resource = G.CrossingResource(Zone.Crossing);
				Out.From = Zone.From;
				Out.To = Zone.To;
				G.ZonesOf[Zone.Track].Add(Out);
			}
		}

		float Len(int32 Track) const { return Graph->Length[Track]; }
		int32 TrackOf(int32 Node) const { return Graph->TrackOf[Node]; }
		int32 Opposite(int32 Node) const { return Graph->OppositeOf[Node]; }
	};

	struct FStation
	{
		FString Name;
		// The connection the front stops at (the station's far end), and the tracks the station stands on.
		int32 StopNode = INDEX_NONE;
		TArray<int32> Tracks;
	};

	// Where a train stands: the connection it leaves each track through, rear track first, and how far its front is from
	// the end of the front track.
	struct FBody
	{
		TArray<int32> Exits;
		float FrontToEnd = 0.f;
	};

	enum class EPhase : uint8
	{
		Docked,
		Moving,
	};

	struct FTrain
	{
		FString Name;
		float Length = 0.f;
		float Cruise = 2000.f;
		float Accel = 60.f;
		float Brake = 100.f;
		bool bPushPull = true;
		FBody Body;
		EPhase Phase = EPhase::Docked;
		float Speed = 0.f;
		double Odometer = 0.0;
		// The leg: its route (exits, from the front track at the leg's start) and the index of the front track in it.
		TArray<int32> Route;
		int32 RouteAt = 0;
		int32 Goal = INDEX_NONE;
		int32 At = INDEX_NONE;
		double DwellEnd = 0.0;
		double LegStart = 0.0;
		// Its plan: when it was made, the odometer then, and the result.
		double PlanAt = -1.0;
		double PlanOdometer = 0.0;
		FATSippResult Plan;
		TArray<int32> PlanRoute;
		TSet<int32> MovedAheadOf;
		TArray<int32> WaitsFor;
		// Timetable (station indices, cyclic), the next stop in it, and the stats.
		TArray<int32> TimeTable;
		int32 NextStop = 0;
		int32 Legs = 0;
		double LastProgress = 0.0;
		double LongestLeg = 0.0;
		double LongestWait = 0.0;
		double DockedAt = 0.0;
		int32 PlanFailures = 0;
		// How far it was let go at the last step [cm], the switches and crossing zones its body was on then, and the ones it
		// was let into while another train was still leaving them.
		float LastLimit = 0.f;
		TSet<int32> OnJunctions;
		TSet<int32> GivenInTime;
	};

	// Picks a docked train's next station (INDEX_NONE: it waits where it is and asks again).
	using FDispatch = TFunction<int32(const struct FWorld&, int32 Train)>;

	struct FWorld
	{
		FNet Net;
		TArray<FStation> Stations;
		TArray<FTrain> Trains;
		FDispatch Dispatch;
		// Kept docked with no next stop while it returns true (as Smart Trains keeps a train at its consumer).
		TFunction<bool(const FWorld&, int32)> Hold;
		double Now = 0.0;
		double Dwell = 30.0;
		// Random stays between these when DwellMax > DwellMin. [s]
		double DwellMin = 0.0;
		double DwellMax = 0.0;
		FRandomStream Rand{1234};
		// Every plan of this train between these times goes into the events, with its passes. [s]
		TSet<int32> DebugTrains;
		double DebugFrom = 0.0;
		double DebugTo = 0.0;
		TArray<FString> Events;
		FString Timeline;
		int32 Collisions = 0;
		int32 Stalls = 0;
		// Junction flow: who left each switch or crossing zone last and when, the gaps to the next train onto it [s], stops
		// harder than the brakes allow, grants past a train clearing in time and misses of those.
		TMap<int32, TPair<int32, double>> LeftAt;
		TArray<float> HandoverGaps;
		int32 HardStops = 0;
		// The grant gives a junction a train is leaving in time (off: only once it is out, as before 3.4.0).
		bool bClearInTime = true;
		int32 ClearGrants = 0;
		int32 ClearMisses = 0;
		int32 Cycles = 0;
		double PlanMs = 0.0;
		double LongestPlanMs = 0.0;
		int32 DetailedFailures = 0;
		bool bOutOfTime = false;
		// The bookings left by the last cycle, by train.
		struct FKept
		{
			int32 Train = INDEX_NONE;
			int32 Resource = INDEX_NONE;
			FATSippBooking Booking;
		};
		TArray<FKept> Kept;

		int32 AddStation(const FString& Name, const TArray<int32>& Tracks, int32 StopNode)
		{
			FStation Station;
			Station.Name = Name;
			Station.Tracks = Tracks;
			Station.StopNode = StopNode;
			return Stations.Add(Station);
		}

		void Log(const FString& Text)
		{
			Events.Add(FString::Printf(TEXT("%7.1f %s"), Now, *Text));
		}

		// Each body track with the distances from the front to its exit end and its entry end. [cm]
		struct FSpan
		{
			int32 Track = INDEX_NONE;
			int32 Exit = INDEX_NONE;
			float ExitAt = 0.f;
			float EntryAt = 0.f;
		};
		TArray<FSpan> Spans(const FTrain& Train) const
		{
			TArray<FSpan> Out;
			float ExitAt = -Train.Body.FrontToEnd;
			for (int32 Index = Train.Body.Exits.Num() - 1; Index >= 0; --Index)
			{
				const int32 Exit = Train.Body.Exits[Index];
				FSpan Span;
				Span.Track = Net.TrackOf(Exit);
				Span.Exit = Exit;
				Span.ExitAt = ExitAt;
				Span.EntryAt = ExitAt + Net.Len(Span.Track);
				Out.Add(Span);
				ExitAt = Span.EntryAt;
			}
			return Out;
		}

		// A track's covered part, from its start connection [cm].
		static void Covered(const FSpan& Span, float Length, float TrackLength, float& OutFrom, float& OutTo)
		{
			// Along the train: front side ExitAt, rear side EntryAt; clipped to the body [0, Length].
			const float A = FMath::Max(Span.ExitAt, 0.f);
			const float B = FMath::Min(Span.EntryAt, Length);
			// Exit at the track's end (odd connection): distance d from the front is TrackLength - (d - ExitAt).
			const bool bExitAtEnd = Span.Exit % 2 == 1;
			const float P = bExitAtEnd ? TrackLength - (A - Span.ExitAt) : A - Span.ExitAt;
			const float Q = bExitAtEnd ? TrackLength - (B - Span.ExitAt) : B - Span.ExitAt;
			OutFrom = FMath::Min(P, Q);
			OutTo = FMath::Max(P, Q);
		}

		void TrimRear(FTrain& Train) const
		{
			const TArray<FSpan> All = Spans(Train);
			int32 Keep = 0;
			for (const FSpan& Span : All)
			{
				++Keep;
				if (Span.EntryAt >= Train.Length)
				{
					break;
				}
			}
			while (Train.Body.Exits.Num() > Keep)
			{
				Train.Body.Exits.RemoveAt(0);
			}
		}

		void Reverse(FTrain& Train) const
		{
			const TArray<FSpan> All = Spans(Train);
			const float NewFrontToEnd = All.Last().EntryAt - Train.Length;
			// Rear first: the old front track, the other way round; the old rear track is now the front track.
			TArray<int32> Exits;
			for (int32 Index = Train.Body.Exits.Num() - 1; Index >= 0; --Index)
			{
				Exits.Add(Net.Opposite(Train.Body.Exits[Index]));
			}
			Train.Body.Exits = Exits;
			Train.Body.FrontToEnd = FMath::Max(NewFrontToEnd, 0.f);
		}

		// Shortest route from the front (its track's exit) to the station's stop: exits from the front track on.
		bool FindRoute(const FBody& Body, int32 StationIndex, TArray<int32>& OutRoute, float& OutLength) const
		{
			const FATSippGraph& G = *Net.Graph;
			const int32 Goal = Stations[StationIndex].StopNode;
			const int32 First = Body.Exits.Last();
			TMap<int32, float> Best;
			TMap<int32, int32> From;
			TArray<TPair<float, int32>> Open;
			Best.Add(First, Body.FrontToEnd);
			Open.Add({Body.FrontToEnd, First});
			while (Open.Num() > 0)
			{
				int32 Pick = 0;
				for (int32 Index = 1; Index < Open.Num(); ++Index)
				{
					if (Open[Index].Key < Open[Pick].Key)
					{
						Pick = Index;
					}
				}
				const TPair<float, int32> Here = Open[Pick];
				Open.RemoveAtSwap(Pick);
				if (Here.Key > Best.FindRef(Here.Value))
				{
					continue;
				}
				if (Here.Value == Goal)
				{
					OutRoute.Reset();
					for (int32 Node = Goal; Node != INDEX_NONE; Node = From.Contains(Node) ? From[Node] : INDEX_NONE)
					{
						OutRoute.Insert(Node, 0);
					}
					OutLength = Here.Key;
					return true;
				}
				if (G.OneWay[Here.Value])
				{
					continue;
				}
				for (const int32 Entry : G.Attached[Here.Value])
				{
					const int32 Exit = G.OppositeOf[Entry];
					const float Cost = Here.Key + G.Length[G.TrackOf[Entry]];
					if (!Best.Contains(Exit) || Cost < Best[Exit])
					{
						Best.Add(Exit, Cost);
						From.Add(Exit, Here.Value);
						Open.Add({Cost, Exit});
					}
				}
			}
			return false;
		}

		// The next leg for a train at a stop: its route, turning round first if it is push-pull and that way is shorter.
		bool StartLeg(int32 Index, int32 StationIndex)
		{
			FTrain& Train = Trains[Index];
			TArray<int32> Ahead;
			float AheadLength = MAX_flt;
			const bool bAhead = FindRoute(Train.Body, StationIndex, Ahead, AheadLength);
			TArray<int32> Back;
			float BackLength = MAX_flt;
			bool bBack = false;
			FTrain Turned = Train;
			if (Train.bPushPull)
			{
				Reverse(Turned);
				bBack = FindRoute(Turned.Body, StationIndex, Back, BackLength);
			}
			if (!bAhead && !bBack)
			{
				Log(FString::Printf(TEXT("%s: no route to %s"), *Train.Name, *Stations[StationIndex].Name));
				return false;
			}
			if (bBack && (!bAhead || BackLength < AheadLength))
			{
				Train.Body = Turned.Body;
				Train.Route = Back;
			}
			else
			{
				Train.Route = Ahead;
			}
			Train.RouteAt = 0;
			Train.Goal = StationIndex;
			return true;
		}

		// Distance from the front now to the end of route step Step (its exit). [cm]
		float EndOfStep(const FTrain& Train, int32 Steps) const
		{
			float Distance = Train.Body.FrontToEnd;
			for (int32 Index = Train.RouteAt + 1; Index <= Train.RouteAt + Steps; ++Index)
			{
				Distance += Net.Len(Net.TrackOf(Train.Route[Index]));
			}
			return Distance;
		}

		float GoalDistance(const FTrain& Train) const
		{
			return EndOfStep(Train, Train.Route.Num() - 1 - Train.RouteAt) - StopShort;
		}

		// What the train's body covers behind its front track, as the planner's tail, and the resources it stands on.
		void FillBody(const FTrain& Train, FATSippTrain& Out) const
		{
			const FATSippGraph& G = *Net.Graph;
			const TArray<FSpan> All = Spans(Train);
			Out.Locked.Add(All[0].Track);
			for (int32 Index = 1; Index < All.Num(); ++Index)
			{
				const FSpan& Span = All[Index];
				FATSippPass Tail;
				Tail.Resource = Span.Track;
				Tail.Exit = Span.Exit;
				Tail.EnterAt = -1.f;
				Tail.ClearAt = Train.Length - Span.ExitAt;
				Out.Tail.Add(Tail);
				Out.Locked.Add(Span.Track);
				// The switch between this track and the one ahead of it, if the body is within its fouling zone.
				const int32 Joint = G.JointOf[Span.Exit];
				if (Joint != INDEX_NONE)
				{
					const float Foul = G.JointFoul[Joint];
					if (Span.ExitAt - Foul < Train.Length)
					{
						FATSippPass JointTail;
						JointTail.Resource = G.JointResource(Joint);
						JointTail.Exit = All[Index - 1].Exit;
						JointTail.Via = Span.Exit;
						JointTail.EnterAt = -1.f;
						JointTail.ClearAt = Train.Length - (Span.ExitAt - Foul);
						Out.Tail.Add(JointTail);
						Out.Locked.Add(JointTail.Resource);
					}
				}
			}
			// The switch ahead of the front, once the front is in its fouling zone.
			const int32 Ahead = G.JointOf[All[0].Exit];
			if (Ahead != INDEX_NONE && Train.Body.FrontToEnd < G.JointFoul[Ahead])
			{
				Out.Locked.Add(G.JointResource(Ahead));
			}
			// Crossing zones under the body: behind the front's track as the tail (the route has the front track's).
			const TMap<int32, FCover> Cover = Covered(Train);
			for (int32 Index = 0; Index < All.Num(); ++Index)
			{
				for (const FATSippZone& Zone : G.ZonesOf[All[Index].Track])
				{
					const FCover* Under = Cover.Find(Zone.Resource);
					if (!Under)
					{
						continue;
					}
					Out.Locked.Add(Zone.Resource);
					if (Index > 0)
					{
						FATSippPass Tail;
						Tail.Resource = Zone.Resource;
						Tail.Exit = All[Index].Exit;
						Tail.EnterAt = -1.f;
						Tail.ClearAt = Under->Clear;
						Out.Tail.Add(Tail);
					}
				}
			}
		}

		bool OnJunction(const FTrain& Train) const
		{
			const FATSippGraph& G = *Net.Graph;
			const TArray<FSpan> All = Spans(Train);
			for (int32 Index = 1; Index < All.Num(); ++Index)
			{
				const int32 Joint = G.JointOf[All[Index].Exit];
				if (Joint != INDEX_NONE && All[Index].ExitAt - G.JointFoul[Joint] < Train.Length && All[Index].ExitAt + G.JointFoul[Joint] > 0.f)
				{
					return true;
				}
			}
			return false;
		}

		// Other's front on Train's route ahead, going the same way: the route index, else INDEX_NONE.
		int32 FrontIndexOn(const FTrain& Train, const FTrain& Other) const
		{
			if (Train.Phase != EPhase::Moving && Train.Phase != EPhase::Docked)
			{
				return INDEX_NONE;
			}
			const int32 OtherFront = Other.Body.Exits.Last();
			for (int32 Index = Train.RouteAt; Index < Train.Route.Num(); ++Index)
			{
				if (Train.Route[Index] == OtherFront)
				{
					return Index > Train.RouteAt || Other.Body.FrontToEnd < Train.Body.FrontToEnd ? Index : INDEX_NONE;
				}
			}
			return INDEX_NONE;
		}

		// Gap from Train's front to the nearest point of another body along its route, else -1. [cm]
		float GapAhead(const FTrain& Train, const FTrain& Other, int32 MaxSteps = 64) const
		{
			const TArray<FSpan> OtherSpans = Spans(Other);
			float Best = -1.f;
			float StepStart = -(Net.Len(Net.TrackOf(Train.Route[Train.RouteAt])) - Train.Body.FrontToEnd);
			for (int32 Index = Train.RouteAt; Index < Train.Route.Num() && Index < Train.RouteAt + MaxSteps; ++Index)
			{
				const int32 Exit = Train.Route[Index];
				const int32 Track = Net.TrackOf(Exit);
				const float TrackLength = Net.Len(Track);
				for (const FSpan& Span : OtherSpans)
				{
					if (Span.Track != Track)
					{
						continue;
					}
					float From = 0.f;
					float To = 0.f;
					Covered(Span, Other.Length, TrackLength, From, To);
					// Along Train's way on this track: distance from its entry end.
					const bool bExitAtEnd = Exit % 2 == 1;
					const float Near = bExitAtEnd ? From : TrackLength - To;
					const float Far = bExitAtEnd ? To : TrackLength - From;
					const float At = StepStart + Near;
					if (StepStart + Far > 0.f)
					{
						const float Gap = FMath::Max(At, 0.f);
						if (Best < 0.f || Gap < Best)
						{
							Best = Gap;
						}
					}
				}
				if (Best >= 0.f)
				{
					return Best;
				}
				StepStart += TrackLength;
			}
			return Best;
		}

		// The switches and crossing zones a body covers, with how far the front still travels until the rear is out [cm],
		// and whether the front is past the switch point or into the crossing zone (leaving it, not on its way in).
		struct FCover
		{
			float Clear = 0.f;
			bool bLeaving = true;
		};
		TMap<int32, FCover> Covered(const FTrain& Train) const
		{
			const FATSippGraph& G = *Net.Graph;
			TMap<int32, FCover> Out;
			auto Add = [&Out](int32 Resource, float Clear, bool bLeaving)
			{
				FCover& Each = Out.FindOrAdd(Resource);
				Each.Clear = FMath::Max(Each.Clear, Clear);
				Each.bLeaving = Each.bLeaving && bLeaving;
			};
			const TArray<FSpan> All = Spans(Train);
			for (int32 Index = 0; Index < All.Num(); ++Index)
			{
				const FSpan& Span = All[Index];
				const float Len = Net.Len(Span.Track);
				const bool bExitAtEnd = Span.Exit % 2 == 1;
				for (const FATSippZone& Zone : G.ZonesOf[Span.Track])
				{
					const float A = bExitAtEnd ? Span.ExitAt + (Len - Zone.From) : Span.ExitAt + Zone.From;
					const float B = bExitAtEnd ? Span.ExitAt + (Len - Zone.To) : Span.ExitAt + Zone.To;
					if (FMath::Min(A, B) < Train.Length && FMath::Max(A, B) > 0.f)
					{
						Add(Zone.Resource, Train.Length - FMath::Min(A, B), true);
					}
				}
				const int32 AtExit = G.JointOf[Span.Exit];
				if (AtExit != INDEX_NONE && Span.ExitAt - G.JointFoul[AtExit] < Train.Length && Span.ExitAt + G.JointFoul[AtExit] > 0.f)
				{
					Add(G.JointResource(AtExit), Train.Length - (Span.ExitAt - G.JointFoul[AtExit]), Span.ExitAt >= 0.f);
				}
				const int32 AtEntry = G.JointOf[Net.Opposite(Span.Exit)];
				if (AtEntry != INDEX_NONE && Span.EntryAt - G.JointFoul[AtEntry] < Train.Length && Span.EntryAt + G.JointFoul[AtEntry] > 0.f)
				{
					Add(G.JointResource(AtEntry), Train.Length - (Span.EntryAt - G.JointFoul[AtEntry]), true);
				}
			}
			return Out;
		}

		// The game's clear-in-time rule: Holder, moving, has its rear Clear [cm] on before Self's front can be At [cm]
		// ahead, by 1.5 s (bMargin) or at all, braking no harder than evenly to a stop where it was let go to.
		bool ClearsInTime(const FTrain& Self, const FTrain& Holder, float Clear, float At, bool bMargin) const
		{
			if (!bClearInTime || Holder.Phase != EPhase::Moving || Holder.Speed < 100.f || At <= 0.f || Holder.LastLimit < Clear || Holder.LastLimit <= 0.f)
			{
				return false;
			}
			const float Sure = Holder.LastLimit;
			const float Latest = 2.f * Sure / Holder.Speed * (1.f - FMath::Sqrt(FMath::Max(0.f, 1.f - Clear / Sure)));
			const float Top = FMath::Max(Self.Speed, Self.Cruise);
			const float ToTop = (Top - Self.Speed) / Self.Accel;
			const float RunUp = Self.Speed * ToTop + 0.5f * Self.Accel * ToTop * ToTop;
			const float Earliest = At <= RunUp ? (FMath::Sqrt(Self.Speed * Self.Speed + 2.f * Self.Accel * At) - Self.Speed) / Self.Accel : ToTop + (At - RunUp) / Top;
			return Latest + (bMargin ? 1.5f : 0.f) <= Earliest;
		}

		// The junction grant (GroupClear with clear in time): for each switch zone or crossing zone ahead within Reach whose
		// start the front hasn't reached, the group up to where the body stands clear of it; it may go in only when no other
		// body is on its way there (except one ahead going the same way) and no other train covers a switch or crossing
		// zone of the group, unless that train is leaving it in time. The start of the first it may not enter, else -1. [cm]
		float JunctionLimit(int32 SelfIndex, float Reach)
		{
			FTrain& Train = Trains[SelfIndex];
			const FATSippGraph& G = *Net.Graph;
			// The junctions ahead: start and end along the route [cm from the front], resource.
			struct FAhead
			{
				float Start = 0.f;
				float End = 0.f;
				int32 Resource = INDEX_NONE;
			};
			TArray<FAhead> Ahead;
			for (int32 Index = Train.RouteAt; Index < Train.Route.Num(); ++Index)
			{
				const int32 Exit = Train.Route[Index];
				const float End = EndOfStep(Train, Index - Train.RouteAt);
				const float Len = Net.Len(Net.TrackOf(Exit));
				const float Entry = End - Len;
				if (Entry > Reach + Train.Length + 30000.f)
				{
					break;
				}
				for (const FATSippZone& Zone : G.ZonesOf[Net.TrackOf(Exit)])
				{
					const bool bExitAtEnd = Exit % 2 == 1;
					const float From = bExitAtEnd ? Zone.From : Len - Zone.To;
					const float To = bExitAtEnd ? Zone.To : Len - Zone.From;
					Ahead.Add({Entry + From, Entry + To, Zone.Resource});
				}
				const int32 Joint = G.JointOf[Exit];
				if (Joint != INDEX_NONE && Index + 1 < Train.Route.Num())
				{
					Ahead.Add({End - G.JointFoul[Joint], End + G.JointFoul[Joint], G.JointResource(Joint)});
				}
			}
			Ahead.Sort([](const FAhead& A, const FAhead& B) { return A.Start < B.Start; });
			TArray<TMap<int32, FCover>> Covers;
			for (const FTrain& Other : Trains)
			{
				Covers.Add(Covered(Other));
			}
			const float Dt = static_cast<float>(StepSeconds);
			const float StopNeed = Train.Speed * Dt + Train.Speed * Train.Speed / (2.f * Train.Brake);
			TSet<int32> Given;
			float Result = -1.f;
			for (int32 First = 0; First < Ahead.Num() && Result < 0.f; ++First)
			{
				if (Ahead[First].Start <= 0.f || Ahead[First].Start > Reach)
				{
					continue;
				}
				float Until = Ahead[First].End + Train.Length;
				int32 Last = First;
				while (Last + 1 < Ahead.Num() && Ahead[Last + 1].Start < Until)
				{
					++Last;
					Until = FMath::Max(Until, Ahead[Last].End + Train.Length);
				}
				Until = FMath::Min(Until, GoalDistance(Train) + StopShort);
				const bool bCommitted = Ahead[First].Start < StopNeed;
				bool bOpen = true;
				for (int32 Other = 0; Other < Trains.Num() && bOpen; ++Other)
				{
					if (Other == SelfIndex || FrontIndexOn(Train, Trains[Other]) != INDEX_NONE)
					{
						continue;
					}
					const FTrain& O = Trains[Other];
					// Its body on this train's way: it has to be leaving the way for good, in time.
					const float Gap = GapAhead(Train, O);
					if (Gap >= 0.f && Gap < Until + StopDistance)
					{
						bOpen = LeavesInTime(SelfIndex, Other, Until, Gap, Covers[Other]);
					}
					// On a switch or crossing zone of the group: leaving it in time.
					for (int32 Each = First; Each <= Last && bOpen; ++Each)
					{
						const FCover* Cover = Covers[Other].Find(Ahead[Each].Resource);
						if (!Cover)
						{
							continue;
						}
						const bool bWasGiven = Train.GivenInTime.Contains(Ahead[Each].Resource);
						if (Cover->bLeaving && ClearsInTime(Train, O, Cover->Clear, Ahead[Each].Start, !bWasGiven))
						{
							ClearGrants += bWasGiven ? 0 : 1;
							Given.Add(Ahead[Each].Resource);
							continue;
						}
						if (bWasGiven && bCommitted)
						{
							++ClearMisses;
							Log(FString::Printf(TEXT("CLEAR IN TIME MISSED %s behind %s at %s"), *Train.Name, *O.Name, *ResourceName(Ahead[Each].Resource)));
							Given.Add(Ahead[Each].Resource);
							continue;
						}
						bOpen = false;
					}
				}
				if (!bOpen)
				{
					Result = Ahead[First].Start;
				}
				First = Last;
			}
			Train.GivenInTime = Given;
			return Result;
		}

		// Other, with its body on Self's way at Gap [cm], leaves it for good within the travel it was let go and in time:
		// its route ahead doesn't come onto Self's route within Until, and its rear is off every track of it by then.
		bool LeavesInTime(int32 SelfIndex, int32 OtherIndex, float Until, float Gap, const TMap<int32, FCover>& Cover) const
		{
			const FTrain& Train = Trains[SelfIndex];
			const FTrain& O = Trains[OtherIndex];
			if (O.Phase != EPhase::Moving)
			{
				return false;
			}
			// Self's route tracks within Until.
			TSet<int32> Way;
			for (int32 Index = Train.RouteAt; Index < Train.Route.Num(); ++Index)
			{
				if (EndOfStep(Train, Index - Train.RouteAt) - Net.Len(Net.TrackOf(Train.Route[Index])) > Until)
				{
					break;
				}
				Way.Add(Net.TrackOf(Train.Route[Index]));
			}
			for (int32 Index = O.RouteAt + 1; Index < O.Route.Num(); ++Index)
			{
				if (Way.Contains(Net.TrackOf(O.Route[Index])))
				{
					return false;
				}
			}
			float Clear = 0.f;
			for (const FSpan& Span : Spans(O))
			{
				if (Way.Contains(Span.Track))
				{
					const int32 Joint = Net.Graph->JointOf[Span.Exit];
					Clear = FMath::Max(Clear, O.Length - Span.ExitAt + (Joint != INDEX_NONE ? Net.Graph->JointFoul[Joint] : 0.f));
				}
			}
			const bool bWasGiven = Train.GivenInTime.Contains(-1 - OtherIndex);
			return ClearsInTime(Train, O, Clear, Gap, !bWasGiven);
		}

		// Counts handovers: a train onto a switch or crossing zone another train left at most 60 s before.
		void NoteHandovers()
		{
			for (int32 Index = 0; Index < Trains.Num(); ++Index)
			{
				FTrain& Train = Trains[Index];
				TSet<int32> On;
				for (const TPair<int32, FCover>& Pair : Covered(Train))
				{
					On.Add(Pair.Key);
				}
				for (const int32 Resource : On)
				{
					const TPair<int32, double>* Last = Train.OnJunctions.Contains(Resource) ? nullptr : LeftAt.Find(Resource);
					if (Last && Last->Key != Index && Now - Last->Value <= 60.0)
					{
						HandoverGaps.Add(static_cast<float>(Now - Last->Value));
					}
				}
				for (const int32 Resource : Train.OnJunctions)
				{
					if (!On.Contains(Resource))
					{
						LeftAt.Add(Resource, {Index, Now});
					}
				}
				Train.OnJunctions = On;
			}
		}

		// One planning cycle: docked trains by departure, then moving trains in leg order.
		void PlanCycle()
		{
			TArray<int32> Docked;
			TArray<int32> Moving;
			for (int32 Index = 0; Index < Trains.Num(); ++Index)
			{
				const FTrain& Train = Trains[Index];
				if (Train.Goal == INDEX_NONE)
				{
					Docked.Add(Index);
				}
				else if (Train.Phase == EPhase::Docked)
				{
					Docked.Add(Index);
				}
				else
				{
					Moving.Add(Index);
				}
			}
			Docked.Sort([this](int32 A, int32 B) { return Trains[A].DwellEnd < Trains[B].DwellEnd; });
			Moving.Sort([this](int32 A, int32 B) { return Trains[A].LegStart != Trains[B].LegStart ? Trains[A].LegStart < Trains[B].LegStart : A < B; });
			// A train with another ahead of it on its route goes after that one.
			{
				TArray<int32> Ranked;
				TArray<int32> Left = Moving;
				while (Left.Num() > 0)
				{
					int32 Pick = INDEX_NONE;
					for (int32 I = 0; I < Left.Num() && Pick == INDEX_NONE; ++I)
					{
						bool bAhead = false;
						for (int32 J = 0; J < Left.Num() && !bAhead; ++J)
						{
							bAhead = I != J && FrontIndexOn(Trains[Left[I]], Trains[Left[J]]) != INDEX_NONE;
						}
						Pick = bAhead ? INDEX_NONE : I;
					}
					Pick = Pick == INDEX_NONE ? 0 : Pick;
					Ranked.Add(Left[Pick]);
					Left.RemoveAt(Pick);
				}
				Moving = Ranked;
			}
			TArray<int32> SlotTrain = Docked;
			SlotTrain.Append(Moving);
			TArray<int32> SlotOf;
			SlotOf.Init(INDEX_NONE, Trains.Num());
			for (int32 Slot = 0; Slot < SlotTrain.Num(); ++Slot)
			{
				SlotOf[SlotTrain[Slot]] = Slot;
			}
			TSharedRef<FATSippCycle, ESPMode::ThreadSafe> Cycle = MakeShared<FATSippCycle, ESPMode::ThreadSafe>();
			Cycle->Graph = Net.Graph;
			Cycle->Now = Now;
			Cycle->Headway = 2.0;
			Cycle->MaxStates = 200000;
			Cycle->Trains.SetNum(SlotTrain.Num());
			for (int32 Slot = 0; Slot < SlotTrain.Num(); ++Slot)
			{
				const int32 Index = SlotTrain[Slot];
				const FTrain& Train = Trains[Index];
				FATSippTrain& Out = Cycle->Trains[Slot];
				if (Train.Goal == INDEX_NONE)
				{
					// Docked with no next stop yet: it stands where it is until it has one.
					Out.Turn = EATSippTurn::Standing;
					Out.Kind = EATSippKind::Predicted;
					Out.StandUntil = ATSippNever;
					for (const FSpan& Span : Spans(Train))
					{
						Out.Standing.AddUnique(Span.Track);
					}
					for (const TPair<int32, FCover>& Pair : Covered(Train))
					{
						Out.Standing.AddUnique(Pair.Key);
					}
					continue;
				}
				Out.Turn = EATSippTurn::Plan;
				Out.Route.Reset();
				for (int32 At = Train.RouteAt; At < Train.Route.Num(); ++At)
				{
					Out.Route.Add(Train.Route[At]);
				}
				Out.FirstEnd = Train.Body.FrontToEnd;
				Out.bGoal = true;
				Out.Length = Train.Length;
				Out.Cruise = Train.Cruise;
				Out.Accel = Train.Accel;
				Out.Brake = Train.Brake;
				Out.Speed = Train.Speed;
				Out.bStanding = Train.Speed < StandingSpeed;
				Out.bFrontOnJunction = Out.bStanding && OnJunction(Train);
				Out.Horizon = MAX_flt;
				Out.GoalDwell = DwellMax > DwellMin ? 0.5 * (DwellMin + DwellMax) : Dwell;
				Out.bTrace = DetailedFailures < DetailedFailureLimit || (DebugTrains.Contains(Index) && Now >= DebugFrom && Now <= DebugTo);
				FillBody(Train, Out);
				for (const int32 Other : Train.WaitsFor)
				{
					if (SlotOf.IsValidIndex(Other) && SlotOf[Other] != INDEX_NONE && Other != Index)
					{
						Out.WaitsFor.AddUnique(SlotOf[Other]);
					}
				}
				for (const int32 Other : Train.MovedAheadOf)
				{
					if (SlotOf[Other] != INDEX_NONE)
					{
						Out.MovedAheadOf.Add(SlotOf[Other]);
					}
				}
				for (int32 Other = 0; Other < Trains.Num(); ++Other)
				{
					if (Other == Index || FrontIndexOn(Train, Trains[Other]) == INDEX_NONE)
					{
						continue;
					}
					Out.First.Add(SlotOf[Other]);
					if (Trains[Other].Speed < StandingSpeed)
					{
						const float Gap = GapAhead(Train, Trains[Other]);
						const float AtStop = Gap - StopDistance;
						if (Gap >= 0.f && AtStop > 0.f && (Out.BehindAt < 0.f || AtStop < Out.BehindAt))
						{
							Out.BehindAt = AtStop;
						}
					}
				}
				if (Train.Phase == EPhase::Docked)
				{
					Out.Kind = EATSippKind::Predicted;
					Out.bRanked = false;
					Out.MinDepart = FMath::Max(Train.DwellEnd, Now + 1.0);
				}
				else
				{
					Out.Kind = EATSippKind::Moving;
					Out.bRanked = true;
					Out.Rank = Slot - Docked.Num();
					Out.MinDepart = Now;
					Out.bSearch = true;
					Out.Commit = 1;
					Out.MinGainSeconds = 10.f;
					Out.MinGainPercent = 5.f;
				}
			}
			Cycle->Table.Init(Net.Graph->NumResources(), SlotTrain.Num());
			for (const FKept& Each : Kept)
			{
				if (SlotOf.IsValidIndex(Each.Train) && SlotOf[Each.Train] != INDEX_NONE)
				{
					FATSippBooking Copy = Each.Booking;
					Copy.Owner = SlotOf[Each.Train];
					const FATSippTrain& Booker = Cycle->Trains[Copy.Owner];
					if (Booker.Turn == EATSippTurn::Plan && Booker.Kind == EATSippKind::Moving)
					{
						Copy.bLocked = Copy.bLocked || Booker.Locked.Contains(Each.Resource);
					}
					Cycle->Table.Add(Each.Resource, Copy);
				}
			}
			if (Now < 3.0)
			{
				Log(TEXT("bookings before the cycle:"));
				LogBookings(*Cycle, SlotTrain);
			}
			const double Begin = FPlatformTime::Seconds();
			ATSipp::Run(*Cycle);
			if (Now < 3.0)
			{
				Log(TEXT("bookings after the cycle:"));
				LogBookings(*Cycle, SlotTrain);
			}
			const double CycleMs = (FPlatformTime::Seconds() - Begin) * 1000.0;
			PlanMs += CycleMs;
			LongestPlanMs = FMath::Max(LongestPlanMs, CycleMs);
			++Cycles;
			Kept.Reset();
			for (int32 Resource = 0; Resource < Cycle->Table.ByResource.Num(); ++Resource)
			{
				for (const FATSippBooking& Booking : Cycle->Table.ByResource[Resource])
				{
					if (SlotTrain.IsValidIndex(Booking.Owner))
					{
						Kept.Add({SlotTrain[Booking.Owner], Resource, Booking});
					}
				}
			}
			for (const TPair<int32, int32>& Move : Cycle->Reordered)
			{
				FTrain& Moved = Trains[SlotTrain[Move.Key]];
				const FTrain& Passed = Trains[SlotTrain[Move.Value]];
				Moved.LegStart = FMath::Min(Moved.LegStart, Passed.LegStart - 0.001);
				Moved.MovedAheadOf.Add(SlotTrain[Move.Value]);
				Log(FString::Printf(TEXT("%s planned before %s"), *Moved.Name, *Passed.Name));
			}
			for (int32 Slot = 0; Slot < SlotTrain.Num(); ++Slot)
			{
				FTrain& Train = Trains[SlotTrain[Slot]];
				if (Cycle->Trains[Slot].Turn != EATSippTurn::Plan || !Cycle->Results.IsValidIndex(Slot))
				{
					continue;
				}
				const FATSippResult& Result = Cycle->Results[Slot];
				Train.WaitsFor.Reset();
				for (const int32 Other : {Result.WaitFor, Result.BlockedBy})
				{
					if (SlotTrain.IsValidIndex(Other))
					{
						Train.WaitsFor.AddUnique(SlotTrain[Other]);
					}
				}
				if (Train.Phase == EPhase::Docked && (Now < 30.0 || (DebugTrains.Contains(SlotTrain[Slot]) && Now >= DebugFrom && Now <= DebugTo)))
				{
					Log(FString::Printf(TEXT("%s docked plan: %s%s, wait step %d until %+.1f s for %s, arrival %+.1f s, blocked by %s at %s, kind %d"), *Train.Name,
						Result.bPlanned ? TEXT("planned") : TEXT("not planned"), Result.bFailed ? TEXT(" FAILED") : TEXT(""), Result.WaitStep, Result.WaitUntil - Now,
						SlotTrain.IsValidIndex(Result.WaitFor) ? *Trains[SlotTrain[Result.WaitFor]].Name : TEXT("-"), Result.Arrival - Now,
						SlotTrain.IsValidIndex(Result.BlockedBy) ? *Trains[SlotTrain[Result.BlockedBy]].Name : TEXT("-"), *ResourceName(Result.BlockedAt), Result.StandKind));
					for (const FString& Line : Result.Trace)
					{
						Log(TEXT("    trace ") + Line);
					}
				}
				if (Train.Phase != EPhase::Moving || !Result.bPlanned)
				{
					continue;
				}
				if (Result.bFailed && !Train.Plan.bFailed)
				{
					++Train.PlanFailures;
					FString Passes;
					for (const FATSippPass& Pass : Result.Passes)
					{
						Passes += FString::Printf(TEXT(" %s[%.0f..%.0f m, %.0f..%s s]"), *ResourceName(Pass.Resource), Pass.EnterAt / 100.f, Pass.ClearAt / 100.f, Pass.Enter - Now,
							Pass.Clear >= ATSippNever ? TEXT("never") : *FString::Printf(TEXT("%.0f"), Pass.Clear - Now));
					}
					Log(FString::Printf(TEXT("%s: plan failed (front %s, %.1f m to its end), stands at step %d (kind %d), blocked by %s at %s; search blocked by %s at %s; passes:%s"),
						*Train.Name, *Net.Names[Net.TrackOf(Train.Body.Exits.Last())], Train.Body.FrontToEnd / 100.f, Result.StandStep, Result.StandKind,
						SlotTrain.IsValidIndex(Result.BlockedBy) ? *Trains[SlotTrain[Result.BlockedBy]].Name : TEXT("?"), *ResourceName(Result.BlockedAt),
						SlotTrain.IsValidIndex(Result.SearchBlockedBy) ? *Trains[SlotTrain[Result.SearchBlockedBy]].Name : TEXT("-"), *ResourceName(Result.SearchBlockedAt), *Passes));
					Log(FString::Printf(TEXT("    search: %d states, rejected motion %d tail %d stay %d climb %d junction %d, refused waits junction %d booked %d, out of room %d"),
						Result.States, Result.RejectedMotion, Result.RejectedTail, Result.RejectedStay, Result.RejectedClimb, Result.RejectedJunction,
						Result.SearchRefusedJunction, Result.SearchRefusedBooked, Result.bOutOfRoom ? 1 : 0));
					if (DetailedFailures++ < DetailedFailureLimit || (DebugTrains.Contains(SlotTrain[Slot]) && Now >= DebugFrom && Now <= DebugTo))
					{
						LogBookings(*Cycle, SlotTrain);
						for (const FString& Line : Result.Trace)
						{
							Log(TEXT("    trace ") + Line);
						}
					}
				}
				const bool bDebug = DebugTrains.Contains(SlotTrain[Slot]) && Now >= DebugFrom && Now <= DebugTo;
				if (Now < 30.0 || bDebug)
				{
					if (bDebug)
					{
						FString Passes;
						for (const FATSippPass& Pass : Result.Passes)
						{
							Passes += FString::Printf(TEXT(" %s[step %d, %.1f..%.1f m, %+.1f..%s s]"), *ResourceName(Pass.Resource), Pass.Step, Pass.EnterAt / 100.f, Pass.ClearAt / 100.f,
								Pass.Enter - Now, Pass.Clear >= ATSippNever ? TEXT("never") : *FString::Printf(TEXT("%+.1f"), Pass.Clear - Now));
						}
						Log(FString::Printf(TEXT("%s debug: front %s %.1f m to end, limit passes:%s"), *Train.Name, *Net.Names[Net.TrackOf(Train.Body.Exits.Last())],
							Train.Body.FrontToEnd / 100.f, *Passes));
					}
					Log(FString::Printf(TEXT("%s plan: speed %.1f m/s%s, %s, wait step %d until %+.1f s (short %.1f m) for %s, arrival %+.1f s"), *Train.Name, Train.Speed / 100.f,
						Cycle->Trains[Slot].bStanding ? TEXT(" standing") : TEXT(""), Result.bFailed ? TEXT("FAILED") : TEXT("ok"), Result.WaitStep, Result.WaitUntil - Now,
						Result.WaitShort / 100.f, SlotTrain.IsValidIndex(Result.WaitFor) ? *Trains[SlotTrain[Result.WaitFor]].Name : TEXT("-"), Result.Arrival - Now));
				}
				Train.Plan = Result;
				Train.PlanAt = Now;
				Train.PlanOdometer = Train.Odometer;
				if (Result.bRerouted && Result.Route.Num() > 0)
				{
					Train.Route.SetNum(Train.RouteAt);
					Train.Route.Append(Result.Route);
					Log(FString::Printf(TEXT("%s rerouted"), *Train.Name));
				}
				Train.PlanRoute = Result.Route.Num() > 0 ? Result.Route : Cycle->Trains[Slot].Route;
			}
		}

		FString ResourceName(int32 Resource) const
		{
			if (Resource == INDEX_NONE)
			{
				return TEXT("-");
			}
			return Net.Graph->Length.IsValidIndex(Resource) ? Net.Names[Resource] : FString::Printf(TEXT("switch%d"), Resource - Net.Graph->Length.Num());
		}

		void LogBookings(const FATSippCycle& Cycle, const TArray<int32>& SlotTrain)
		{
			for (int32 Resource = 0; Resource < Cycle.Table.ByResource.Num(); ++Resource)
			{
				FString Line;
				for (const FATSippBooking& Booking : Cycle.Table.ByResource[Resource])
				{
					Line += FString::Printf(TEXT(" %s %.0f..%s%s%s%s"), SlotTrain.IsValidIndex(Booking.Owner) ? *Trains[SlotTrain[Booking.Owner]].Name : TEXT("?"), Booking.Enter - Now,
						Booking.Clear >= ATSippNever ? TEXT("never") : *FString::Printf(TEXT("%.0f"), Booking.Clear - Now), Booking.bLocked ? TEXT(" locked") : TEXT(""),
						Booking.bHeld ? TEXT(" held") : TEXT(""), Booking.bCommitted ? TEXT(" committed") : TEXT(""));
				}
				if (!Line.IsEmpty())
				{
					Log(FString::Printf(TEXT("    booked %s:%s"), *ResourceName(Resource), *Line));
				}
			}
		}

		// How far the front may be along its route at time T by its plan [cm from the front at the plan's time].
		float PlanTarget(const FTrain& Train, double T) const
		{
			const FATSippResult& Plan = Train.Plan;
			if (Train.PlanAt < 0.0)
			{
				return 0.f;
			}
			TArray<TPair<float, double>> Points;
			Points.Add({0.f, Train.PlanAt});
			for (const FATSippPass& Pass : Plan.Passes)
			{
				if (Pass.EnterAt > 0.f && Pass.Step != INDEX_NONE)
				{
					Points.Add({Pass.EnterAt, Pass.Enter});
				}
			}
			Points.Sort([](const TPair<float, double>& A, const TPair<float, double>& B) { return A.Key < B.Key; });
			// Up to the start of the first resource it isn't due to enter yet.
			for (const TPair<float, double>& Point : Points)
			{
				if (Point.Value > T)
				{
					return FMath::Max(Point.Key - 1.f, 0.f);
				}
			}
			return MAX_flt;
		}

		void Step()
		{
			for (int32 Index = 0; Index < Trains.Num(); ++Index)
			{
				FTrain& Train = Trains[Index];
				if (Train.Phase == EPhase::Docked)
				{
					Train.Speed = 0.f;
					Train.LastProgress = Now;
					if (Train.Goal == INDEX_NONE && Now >= Train.DwellEnd)
					{
						TryDispatch(Index);
					}
					if (Train.Goal != INDEX_NONE && Now >= Train.DwellEnd)
					{
						Train.Phase = EPhase::Moving;
						Train.LegStart = Now;
						Train.PlanAt = -1.0;
						Train.MovedAheadOf.Reset();
						Train.LongestWait = FMath::Max(Train.LongestWait, Now - Train.DwellEnd);
					}
					continue;
				}
				// Moving: as far as its plan has it by now, its waits and failed stands, the bodies and fouled switches
				// ahead, and its speed.
				const float Done = static_cast<float>(Train.Odometer - Train.PlanOdometer);
				const float Target = Train.PlanAt >= 0.0 ? PlanTarget(Train, Now + StepSeconds) - Done : 0.f;
				// Where it must stop (waits, stands, the goal, bodies, switch zones), braked for; Target is only how far the plan
				// has it by the end of this step.
				float Limit = MAX_flt;
				const TCHAR* LimitBy = TEXT("none");
				auto LimitTo = [&Limit, &LimitBy](float Value, const TCHAR* By)
				{
					if (Value < Limit)
					{
						Limit = Value;
						LimitBy = By;
					}
				};
				// A wait still ahead (step -1, which is also INDEX_NONE, is where it stands now).
				if (Train.PlanAt >= 0.0 && Train.Plan.bWaits && Train.Plan.WaitUntil > Now)
				{
					const float WaitAt = Train.Plan.WaitStep < 0 ? 0.f : EndOfStepAtPlan(Train, Train.Plan.WaitStep) - Train.Plan.WaitShort;
					LimitTo(WaitAt - Done, TEXT("its plan's wait"));
				}
				if (Train.PlanAt >= 0.0 && Train.Plan.bFailed)
				{
					const int32 PlanStart = Train.Route.Num() - Train.PlanRoute.Num();
					const float Margin = Train.Route.IsValidIndex(PlanStart + Train.Plan.StandStep) ? Net.Graph->StopMarginOf[Train.Route[PlanStart + Train.Plan.StandStep]] : StopDistance;
					const float StandAt = Train.Plan.StandStep < 0 ? 0.f : EndOfStepAtPlan(Train, Train.Plan.StandStep) - Margin;
					LimitTo(StandAt - Done, TEXT("its failed plan's stand"));
				}
				LimitTo(GoalDistance(Train), TEXT("its goal"));
				for (int32 Other = 0; Other < Trains.Num(); ++Other)
				{
					if (Other != Index)
					{
						const float Gap = GapAhead(Train, Trains[Other]);
						if (Gap >= 0.f)
						{
							LimitTo(Gap - StopDistance, TEXT("a body ahead"));
						}
					}
				}
				// Switch zones matter within the distance the train needs to stop after this step.
				const float Dt = static_cast<float>(StepSeconds);
				const float Faster = FMath::Min(Train.Speed + Train.Accel * Dt, Train.Cruise);
				const float Reach = FMath::Min(FMath::Max(Limit, 0.f), Faster * Dt + Faster * Faster / (2.f * Train.Brake)) + 100.f;
				const float Gate = JunctionLimit(Index, Reach);
				if (Gate >= 0.f)
				{
					LimitTo(Gate - 100.f, TEXT("a junction it isn't given"));
				}
				Train.LastLimit = FMath::Max(Limit, 0.f);
				// Braking: the speed from which the train still stops within Limit after this step (v dt + v^2 / 2b <= Limit).
				const float StopSpeed = Limit > 0.f ? Train.Brake * (FMath::Sqrt(Dt * Dt + 2.f * Limit / Train.Brake) - Dt) : 0.f;
				// Stopping harder than its brakes can: a grant taken back too late.
				if (Train.Speed - StopSpeed > Train.Brake * Dt * 1.5f)
				{
					if (HardStops++ < 30)
					{
						Log(FString::Printf(TEXT("HARD STOP %s at %.1f m/s, %.1f m to stop for %s"), *Train.Name, Train.Speed / 100.f, Limit / 100.f, LimitBy));
					}
				}
				const float Max = FMath::Min3(Train.Speed + Train.Accel * Dt, Train.Cruise, StopSpeed) * Dt;
				const float Move = FMath::Clamp(FMath::Min(Limit, Target), 0.f, Max);
				Train.Speed = Move / StepSeconds;
				if (Move > 1.f)
				{
					Train.LastProgress = Now;
				}
				Advance(Train, Move);
				if (GoalDistance(Train) <= 50.f)
				{
					Arrive(Index);
				}
			}
			CheckCollisions();
			NoteHandovers();
			for (FTrain& Train : Trains)
			{
				if (Train.Phase == EPhase::Moving && Now - Train.LastProgress > StallSeconds)
				{
					++Stalls;
					Log(FString::Printf(TEXT("STALL %s: no progress for %.0f s at %s (plan %s, wait for %s)"), *Train.Name, Now - Train.LastProgress,
						*Net.Names[Net.TrackOf(Train.Body.Exits.Last())], Train.Plan.bFailed ? TEXT("failed") : TEXT("ok"),
						Train.WaitsFor.Num() > 0 ? *Trains[Train.WaitsFor[0]].Name : TEXT("-")));
					Train.LastProgress = Now;
				}
			}
		}

		float EndOfStepAtPlan(const FTrain& Train, int32 Steps) const
		{
			// Route steps of the plan count from the front track at the plan's time.
			float Distance = 0.f;
			if (Train.PlanRoute.Num() == 0)
			{
				return 0.f;
			}
			const int32 PlanStart = Train.Route.Num() - Train.PlanRoute.Num();
			Distance = PlanFirstEnd(Train);
			for (int32 Index = PlanStart + 1; Index <= PlanStart + Steps && Index < Train.Route.Num(); ++Index)
			{
				Distance += Net.Len(Net.TrackOf(Train.Route[Index]));
			}
			return Distance;
		}

		float PlanFirstEnd(const FTrain& Train) const
		{
			// The front track's end at the plan's time, from the odometer: where the front is now plus what it moved since,
			// less the tracks passed since.
			const int32 PlanStart = Train.Route.Num() - Train.PlanRoute.Num();
			float Distance = Train.Body.FrontToEnd + static_cast<float>(Train.Odometer - Train.PlanOdometer);
			for (int32 Index = PlanStart + 1; Index <= Train.RouteAt; ++Index)
			{
				Distance -= Net.Len(Net.TrackOf(Train.Route[Index]));
			}
			return Distance;
		}

		void Advance(FTrain& Train, float Distance)
		{
			Train.Odometer += Distance;
			Train.Body.FrontToEnd -= Distance;
			while (Train.Body.FrontToEnd < 0.f && Train.RouteAt + 1 < Train.Route.Num())
			{
				++Train.RouteAt;
				Train.Body.Exits.Add(Train.Route[Train.RouteAt]);
				Train.Body.FrontToEnd += Net.Len(Net.TrackOf(Train.Route[Train.RouteAt]));
			}
			Train.Body.FrontToEnd = FMath::Max(Train.Body.FrontToEnd, 0.f);
			TrimRear(Train);
		}

		void Arrive(int32 Index)
		{
			FTrain& Train = Trains[Index];
			++Train.Legs;
			Train.LongestLeg = FMath::Max(Train.LongestLeg, Now - Train.LegStart);
			Log(FString::Printf(TEXT("%s docked at %s after %.0f s"), *Train.Name, *Stations[Train.Goal].Name, Now - Train.LegStart));
			Train.At = Train.Goal;
			Train.Goal = INDEX_NONE;
			Train.Phase = EPhase::Docked;
			Train.Speed = 0.f;
			Train.DockedAt = Now;
			Train.DwellEnd = Now + (DwellMax > DwellMin ? Rand.FRandRange(DwellMin, DwellMax) : Dwell);
			Train.PlanAt = -1.0;
			Train.Plan = FATSippResult();
			// Its next stop as soon as it docks, as Auto Trains reads it from the timetable (PredictDeparture).
			TryDispatch(Index);
		}

		void TryDispatch(int32 Index)
		{
			FTrain& Train = Trains[Index];
			if (Hold && Hold(*this, Index))
			{
				return;
			}
			const int32 Next = Dispatch ? Dispatch(*this, Index) : INDEX_NONE;
			if (Next != INDEX_NONE && StartLeg(Index, Next))
			{
				Log(FString::Printf(TEXT("%s at %s: next %s"), *Train.Name, *Stations[Train.At].Name, *Stations[Next].Name));
			}
		}

		void CheckCollisions()
		{
			// Two bodies on one crossing at grade.
			TArray<TMap<int32, FCover>> Covers;
			for (const FTrain& Train : Trains)
			{
				Covers.Add(Covered(Train));
			}
			for (int32 A = 0; A < Trains.Num(); ++A)
			{
				for (int32 B = A + 1; B < Trains.Num(); ++B)
				{
					for (const TPair<int32, FCover>& Pair : Covers[A])
					{
						if (Pair.Key >= Net.Graph->CrossingResource(0) && Covers[B].Contains(Pair.Key))
						{
							++Collisions;
							Log(FString::Printf(TEXT("COLLISION %s and %s on crossing %d"), *Trains[A].Name, *Trains[B].Name, Pair.Key - Net.Graph->CrossingResource(0)));
							return;
						}
					}
				}
			}
			for (int32 A = 0; A < Trains.Num(); ++A)
			{
				for (int32 B = A + 1; B < Trains.Num(); ++B)
				{
					const TArray<FSpan> SA = Spans(Trains[A]);
					const TArray<FSpan> SB = Spans(Trains[B]);
					for (const FSpan& X : SA)
					{
						for (const FSpan& Y : SB)
						{
							if (X.Track != Y.Track)
							{
								continue;
							}
							float A0, A1, B0, B1;
							Covered(X, Trains[A].Length, Net.Len(X.Track), A0, A1);
							Covered(Y, Trains[B].Length, Net.Len(Y.Track), B0, B1);
							if (A0 < B1 - 1.f && B0 < A1 - 1.f)
							{
								++Collisions;
								Log(FString::Printf(TEXT("COLLISION %s and %s on %s"), *Trains[A].Name, *Trains[B].Name, *Net.Names[X.Track]));
								return;
							}
						}
					}
				}
			}
		}

		// Places a train docked at a station, its front at the stop, its body along the station's tracks.
		void PlaceAt(int32 Index, int32 StationIndex, double DwellLeft)
		{
			FTrain& Train = Trains[Index];
			const FStation& Station = Stations[StationIndex];
			Train.Body.Exits.Reset();
			// Walk back from the stop through the station's tracks and beyond as needed.
			int32 Exit = Station.StopNode;
			float Walked = 0.f;
			TArray<int32> Backwards;
			while (true)
			{
				Backwards.Add(Exit);
				Walked += Net.Len(Net.TrackOf(Exit));
				if (Walked >= Train.Length + StopShort)
				{
					break;
				}
				// The track behind: the one attached at this track's entry, left through that attached connection.
				const TArray<int32>& Behind = Net.Graph->Attached[Net.Opposite(Exit)];
				if (Behind.Num() == 0)
				{
					break;
				}
				Exit = Behind[0];
			}
			for (int32 I = Backwards.Num() - 1; I >= 0; --I)
			{
				Train.Body.Exits.Add(Backwards[I]);
			}
			Train.Body.FrontToEnd = StopShort;
			TrimRear(Train);
			Train.Phase = EPhase::Docked;
			Train.At = StationIndex;
			Train.Goal = INDEX_NONE;
			Train.DwellEnd = Now + DwellLeft;
			Train.DockedAt = Now;
		}

		void Run(double Seconds, double TimelineEvery = 10.0)
		{
			const double End = Now + Seconds;
			for (int32 Index = 0; Index < Trains.Num(); ++Index)
			{
				if (Trains[Index].Phase == EPhase::Docked && Trains[Index].Goal == INDEX_NONE)
				{
					TryDispatch(Index);
				}
			}
			double NextCycle = Now;
			double NextLine = Now;
			const double WallEnd = FPlatformTime::Seconds() + WallSeconds;
			while (Now < End)
			{
				if (FPlatformTime::Seconds() > WallEnd)
				{
					bOutOfTime = true;
					Log(FString::Printf(TEXT("out of real time after %.0f simulated seconds"), Now));
					break;
				}
				if (Now >= NextCycle)
				{
					PlanCycle();
					NextCycle = Now + CycleSeconds;
				}
				Step();
				if (Now >= NextLine)
				{
					FString Line = FString::Printf(TEXT("%7.1f"), Now);
					for (const FTrain& Train : Trains)
					{
						Line += FString::Printf(TEXT(" | %s %s %s%s"), *Train.Name, Train.Phase == EPhase::Docked ? TEXT("D") : (Train.Speed > 1.f ? TEXT("M") : TEXT("W")),
							*Net.Names[Net.TrackOf(Train.Body.Exits.Last())], Train.Goal != INDEX_NONE ? *FString::Printf(TEXT(">%s"), *Stations[Train.Goal].Name) : TEXT(""));
					}
					Timeline += Line + TEXT("\n");
					NextLine = Now + TimelineEvery;
				}
				Now += StepSeconds;
			}
		}

		FString Report(const FString& Title) const
		{
			FString Out = FString::Printf(TEXT("%s\nsimulated %.0f s%s, %d cycles, planner %.1f ms per cycle (longest %.0f ms); collisions %d, stalls %d\n"), *Title, Now,
				bOutOfTime ? TEXT(" (OUT OF REAL TIME)") : TEXT(""), Cycles, Cycles > 0 ? PlanMs / Cycles : 0.0, LongestPlanMs, Collisions, Stalls);
			TArray<float> Gaps = HandoverGaps;
			Gaps.Sort();
			auto Quantile = [&Gaps](float Share) { return Gaps.Num() > 0 ? Gaps[FMath::Min(FMath::FloorToInt(Gaps.Num() * Share), Gaps.Num() - 1)] : 0.f; };
			int32 Legs = 0;
			for (const FTrain& Train : Trains)
			{
				Legs += Train.Legs;
			}
			Out += FString::Printf(TEXT("flow: %.1f legs an hour; %d handovers, gap median %.1f s, p90 %.1f s; %d hard stops; %d grants past a train clearing in time, %d missed\n"),
				Now > 0.0 ? Legs * 3600.0 / Now : 0.0, Gaps.Num(), Quantile(0.5f), Quantile(0.9f), HardStops, ClearGrants, ClearMisses);
			for (const FTrain& Train : Trains)
			{
				Out += FString::Printf(TEXT("  %s: %d legs, longest leg %.0f s, longest wait to leave %.0f s, %d failed plans\n"), *Train.Name, Train.Legs, Train.LongestLeg,
					Train.LongestWait, Train.PlanFailures);
			}
			return Out;
		}

		void Save(const FString& Name) const
		{
			const FString Dir = FPaths::ProjectSavedDir() / TEXT("Logs/ATSim");
			FString Text = Report(Name) + TEXT("\nEvents:\n") + FString::Join(Events, TEXT("\n")) + TEXT("\n\nTimeline:\n") + Timeline;
			FFileHelper::SaveStringToFile(Text, *(Dir / Name + TEXT(".txt")));
		}
	};

	// Dispatchers.

	// Each train's timetable, in order, round and round.
	inline int32 TimeTableNext(const FWorld& World, int32 Index)
	{
		const FTrain& Train = World.Trains[Index];
		if (Train.TimeTable.Num() == 0)
		{
			return INDEX_NONE;
		}
		const int32 Pos = Train.TimeTable.IndexOfByKey(Train.At);
		return Train.TimeTable[(Pos + 1) % Train.TimeTable.Num()];
	}

	// Terminus groups: a train goes to a station of the next group that no train stands at or heads for; with none free
	// it waits where it is. The groups take turns (the earliest docked asks first).
	struct FFreeSlot
	{
		TArray<TArray<int32>> Groups;

		int32 operator()(const FWorld& World, int32 Index) const
		{
			const FTrain& Train = World.Trains[Index];
			int32 Group = INDEX_NONE;
			for (int32 G = 0; G < Groups.Num(); ++G)
			{
				Group = Groups[G].Contains(Train.At) ? G : Group;
			}
			if (Group == INDEX_NONE)
			{
				return INDEX_NONE;
			}
			// A train of the same group ready to leave that has waited longer gets its turn first.
			for (int32 Other = 0; Other < World.Trains.Num(); ++Other)
			{
				const FTrain& O = World.Trains[Other];
				if (Other != Index && O.Phase == EPhase::Docked && O.Goal == INDEX_NONE && World.Now >= O.DwellEnd && O.DockedAt < Train.DockedAt
					&& Groups[Group].Contains(O.At))
				{
					return INDEX_NONE;
				}
			}
			for (int32 Step = 1; Step < Groups.Num(); ++Step)
			{
				const TArray<int32>& Target = Groups[(Group + Step) % Groups.Num()];
				for (const int32 Station : Target)
				{
					// Free: no other train heads for it or has any of its body on the station's tracks (a train still pulling out
					// would have to pass the one sent in).
					bool bTaken = false;
					for (const FTrain& Other : World.Trains)
					{
						bool bThere = false;
						for (const FWorld::FSpan& Span : World.Spans(Other))
						{
							bThere = bThere || World.Stations[Station].Tracks.Contains(Span.Track);
						}
						bTaken = bTaken || (&Other != &Train && (bThere || Other.Goal == Station));
					}
					if (!bTaken)
					{
						return Station;
					}
				}
			}
			return INDEX_NONE;
		}
	};

	// Layouts.

	// Dead-end stations of Cars+2 16 m pieces (locomotive at each end), stop at the dead end; returns the station.
	inline int32 AddDeadEnd(FWorld& World, const FString& Name, int32 From, int32 Pieces)
	{
		const TArray<int32> Tracks = World.Net.Line(From, Pieces, 16.f, Name, true);
		return World.AddStation(Name, Tracks, FNet::End(Tracks.Last()));
	}

	// The water line as built on the IB server (2026-12-08 save): In 1 and In 2 side by side, 21 m approaches to a
	// switch, one 100 m track, a switch, 20 m approaches to Out 1 and Out 2; every station 6 pieces (96 m), dead ends.
	inline void WaterLine(FWorld& World, float SingleMetres = 100.f)
	{
		FNet& Net = World.Net;
		const int32 Single = Net.AddTrack(SingleMetres, TEXT("single"));
		const int32 ApIn1 = Net.AddTrack(21.f, TEXT("apIn1"));
		const int32 ApIn2 = Net.AddTrack(21.f, TEXT("apIn2"));
		const int32 ApOut1 = Net.AddTrack(20.f, TEXT("apOut1"));
		const int32 ApOut2 = Net.AddTrack(20.f, TEXT("apOut2"));
		Net.Join(FNet::Start(Single), FNet::Start(ApIn1));
		Net.Join(FNet::Start(Single), FNet::Start(ApIn2));
		Net.Join(FNet::End(Single), FNet::Start(ApOut1));
		Net.Join(FNet::End(Single), FNet::Start(ApOut2));
		AddDeadEnd(World, TEXT("In1"), FNet::End(ApIn1), 6);
		AddDeadEnd(World, TEXT("In2"), FNet::End(ApIn2), 6);
		AddDeadEnd(World, TEXT("Out1"), FNet::End(ApOut1), 6);
		AddDeadEnd(World, TEXT("Out2"), FNet::End(ApOut2), 6);
		Net.Finalize(10.f);
	}

	// A ladder of Count dead-end stations off one end of a line: each rung a switch on the ladder track.
	inline TArray<int32> Ladder(FWorld& World, const FString& Prefix, int32 From, int32 Count, int32 Pieces)
	{
		FNet& Net = World.Net;
		TArray<int32> Stations;
		int32 At = From;
		for (int32 Index = 0; Index < Count; ++Index)
		{
			const bool bLast = Index == Count - 1;
			const int32 Spur = Net.AddTrack(30.f, FString::Printf(TEXT("%sspur%d"), *Prefix, Index));
			Net.Join(At, FNet::Start(Spur));
			Stations.Add(AddDeadEnd(World, FString::Printf(TEXT("%s%d"), *Prefix, Index + 1), FNet::End(Spur), Pieces));
			if (!bLast)
			{
				const int32 Rung = Net.AddTrack(25.f, FString::Printf(TEXT("%sladder%d"), *Prefix, Index));
				Net.Join(At, FNet::Start(Rung));
				At = FNet::End(Rung);
			}
		}
		return Stations;
	}

	inline FTrain MakeTrain(const FString& Name, int32 Pieces = 6, bool bPushPull = true)
	{
		FTrain Train;
		Train.Name = Name;
		Train.Length = Pieces * 1600.f - 150.f;
		Train.bPushPull = bPushPull;
		return Train;
	}

	// Runs a world and reports it; bMustFlow: every train must have done at least MinLegs legs, with no collision or stall.
	inline bool Finish(FAutomationTestBase& Test, FWorld& World, const FString& Name, double Seconds, int32 MinLegs, bool bMustFlow = true)
	{
		World.Run(Seconds);
		World.Save(Name);
		const FString Text = World.Report(Name);
		Test.AddInfo(Text);
		if (!bMustFlow)
		{
			return true;
		}
		Test.TestFalse(TEXT("finished in real time"), World.bOutOfTime);
		Test.TestEqual(TEXT("no collisions"), World.Collisions, 0);
		Test.TestEqual(TEXT("no stalls"), World.Stalls, 0);
		for (const FTrain& Train : World.Trains)
		{
			Test.TestTrue(FString::Printf(TEXT("%s did at least %d legs (%d)"), *Train.Name, MinLegs, Train.Legs), Train.Legs >= MinLegs);
		}
		return true;
	}
}

using namespace ATSim;

// One push-pull train back and forth on the water line.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterOne, "AutoTrains.Sim.Water.OneTrain", SimTestFlags)
bool FATSimWaterOne::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	World.Trains.Add(MakeTrain(TEXT("A")));
	World.Trains[0].TimeTable = {2, 0};
	World.PlaceAt(0, 2, 0.0);
	World.Dispatch = &TimeTableNext;
	return Finish(*this, World, TEXT("Water.OneTrain"), 3600.0, 20);
}

// Two trains, each with its own pair (Out 1 - In 1, Out 2 - In 2): they cross on the single track by waiting in their
// platforms.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterPairs, "AutoTrains.Sim.Water.TwoTrainsOwnPairs", SimTestFlags)
bool FATSimWaterPairs::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	World.Trains.Add(MakeTrain(TEXT("A")));
	World.Trains.Add(MakeTrain(TEXT("B")));
	World.Trains[0].TimeTable = {2, 0};
	World.Trains[1].TimeTable = {1, 3};
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 1, 0.0);
	World.Dispatch = &TimeTableNext;
	return Finish(*this, World, TEXT("Water.TwoTrainsOwnPairs"), 3600.0, 15);
}

// Two trains round all four stations, half a round apart.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterAllFour, "AutoTrains.Sim.Water.TwoTrainsAllFour", SimTestFlags)
bool FATSimWaterAllFour::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	World.Trains.Add(MakeTrain(TEXT("A")));
	World.Trains.Add(MakeTrain(TEXT("B")));
	World.Trains[0].TimeTable = {2, 0, 3, 1};
	World.Trains[1].TimeTable = {2, 0, 3, 1};
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 3, 15.0);
	World.Dispatch = &TimeTableNext;
	return Finish(*this, World, TEXT("Water.TwoTrainsAllFour"), 3600.0, 15);
}

// Three trains on four stations, all with the same round (Out 1, In 1, Out 2, In 2): the free station walks round the
// ring, one train moving into it at a time (the "harmonic drive").
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterRing, "AutoTrains.Sim.Water.ThreeTrainsRing", SimTestFlags)
bool FATSimWaterRing::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	for (const TCHAR* Name : {TEXT("A"), TEXT("B"), TEXT("C")})
	{
		World.Trains.Add(MakeTrain(Name));
		World.Trains.Last().TimeTable = {2, 0, 3, 1};
	}
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 0, 10.0);
	World.PlaceAt(2, 3, 20.0);
	World.Dispatch = &TimeTableNext;
	return Finish(*this, World, TEXT("Water.ThreeTrainsRing"), 3600.0, 8);
}

// Three trains on four stations, each sent to whichever station of the other end is free.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterFree, "AutoTrains.Sim.Water.ThreeTrainsFreeSlot", SimTestFlags)
bool FATSimWaterFree::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	for (const TCHAR* Name : {TEXT("A"), TEXT("B"), TEXT("C")})
	{
		World.Trains.Add(MakeTrain(Name));
	}
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 0, 10.0);
	World.PlaceAt(2, 3, 20.0);
	FFreeSlot Free;
	Free.Groups = {{0, 1}, {2, 3}};
	World.Dispatch = Free;
	return Finish(*this, World, TEXT("Water.ThreeTrainsFreeSlot"), 3600.0, 8);
}

// Two ladders of five dead-end stations, 1 km of single track between; nine trains, free-slot dispatch.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimLadder, "AutoTrains.Sim.Ladder.NineTrains", SimTestFlags)
bool FATSimLadder::RunTest(const FString& Parameters)
{
	FWorld World;
	FNet& Net = World.Net;
	const TArray<int32> Single = Net.Line(INDEX_NONE, 10, 100.f, TEXT("single"));
	const TArray<int32> West = Ladder(World, TEXT("W"), FNet::Start(Single[0]), 5, 6);
	const TArray<int32> East = Ladder(World, TEXT("E"), FNet::End(Single.Last()), 5, 6);
	Net.Finalize(10.f);
	for (int32 Index = 0; Index < 9; ++Index)
	{
		World.Trains.Add(MakeTrain(FString::Printf(TEXT("T%d"), Index)));
		World.PlaceAt(Index, Index < 5 ? West[Index] : East[Index - 5], Index * 7.0);
	}
	FFreeSlot Free;
	Free.Groups = {West, East};
	World.Dispatch = Free;
	return Finish(*this, World, TEXT("Ladder.NineTrains"), 7200.0, 8);
}

// The water ring with stays of 10 to 120 s, four hours.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterRandom, "AutoTrains.Sim.Water.ThreeTrainsRingRandomStays", SimTestFlags)
bool FATSimWaterRandom::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	World.DwellMin = 10.0;
	World.DwellMax = 120.0;
	for (const TCHAR* Name : {TEXT("A"), TEXT("B"), TEXT("C")})
	{
		World.Trains.Add(MakeTrain(Name));
		World.Trains.Last().TimeTable = {2, 0, 3, 1};
	}
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 0, 10.0);
	World.PlaceAt(2, 3, 20.0);
	World.Dispatch = &TimeTableNext;
	return Finish(*this, World, TEXT("Water.ThreeTrainsRingRandomStays"), 14400.0, 40);
}

// Three trains, free-slot dispatch, and B kept at each In station for 400 s with no next stop (a Smart Trains consumer
// wait): the others must never stand on its only way out.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterHold, "AutoTrains.Sim.Water.ThreeTrainsOneHeld", SimTestFlags)
bool FATSimWaterHold::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	for (const TCHAR* Name : {TEXT("A"), TEXT("B"), TEXT("C")})
	{
		World.Trains.Add(MakeTrain(Name));
	}
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 0, 10.0);
	World.PlaceAt(2, 3, 20.0);
	FFreeSlot Free;
	Free.Groups = {{0, 1}, {2, 3}};
	World.Dispatch = Free;
	World.Hold = [](const FWorld& W, int32 Index) { return Index == 1 && W.Trains[1].At <= 1 && W.Now - W.Trains[1].DockedAt < 400.0; };
	return Finish(*this, World, TEXT("Water.ThreeTrainsOneHeld"), 7200.0, 8);
}

// One short train (4 pieces) and two long ones on the water line, free-slot dispatch.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWaterMixed, "AutoTrains.Sim.Water.MixedLengths", SimTestFlags)
bool FATSimWaterMixed::RunTest(const FString& Parameters)
{
	FWorld World;
	WaterLine(World);
	World.Trains.Add(MakeTrain(TEXT("Short"), 4));
	World.Trains.Add(MakeTrain(TEXT("LongA")));
	World.Trains.Add(MakeTrain(TEXT("LongB")));
	World.PlaceAt(0, 2, 0.0);
	World.PlaceAt(1, 0, 10.0);
	World.PlaceAt(2, 3, 20.0);
	FFreeSlot Free;
	Free.Groups = {{0, 1}, {2, 3}};
	World.Dispatch = Free;
	return Finish(*this, World, TEXT("Water.MixedLengths"), 3600.0, 8);
}

// A 1.8 km single line with two passing loops (two 200 m tracks each) and three dead-end stations at each end; five
// trains, free-slot dispatch: they cross at the loops.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimLoops, "AutoTrains.Sim.PassingLoops.FiveTrains", SimTestFlags)
bool FATSimLoops::RunTest(const FString& Parameters)
{
	FWorld World;
	FNet& Net = World.Net;
	const TArray<int32> Seg1 = Net.Line(INDEX_NONE, 6, 100.f, TEXT("seg1"));
	const int32 LoopA1 = Net.AddTrack(200.f, TEXT("loop1a"));
	const int32 LoopB1 = Net.AddTrack(200.f, TEXT("loop1b"));
	Net.Join(FNet::End(Seg1.Last()), FNet::Start(LoopA1));
	Net.Join(FNet::End(Seg1.Last()), FNet::Start(LoopB1));
	const TArray<int32> Seg2 = Net.Line(FNet::End(LoopA1), 6, 100.f, TEXT("seg2"));
	Net.Join(FNet::End(LoopB1), FNet::Start(Seg2[0]));
	const int32 LoopA2 = Net.AddTrack(200.f, TEXT("loop2a"));
	const int32 LoopB2 = Net.AddTrack(200.f, TEXT("loop2b"));
	Net.Join(FNet::End(Seg2.Last()), FNet::Start(LoopA2));
	Net.Join(FNet::End(Seg2.Last()), FNet::Start(LoopB2));
	const TArray<int32> Seg3 = Net.Line(FNet::End(LoopA2), 6, 100.f, TEXT("seg3"));
	Net.Join(FNet::End(LoopB2), FNet::Start(Seg3[0]));
	const TArray<int32> West = Ladder(World, TEXT("W"), FNet::Start(Seg1[0]), 3, 6);
	const TArray<int32> East = Ladder(World, TEXT("E"), FNet::End(Seg3.Last()), 3, 6);
	Net.Finalize(10.f);
	for (int32 Index = 0; Index < 5; ++Index)
	{
		World.Trains.Add(MakeTrain(FString::Printf(TEXT("T%d"), Index)));
		World.PlaceAt(Index, Index < 3 ? West[Index] : East[Index - 3], Index * 9.0);
	}
	FFreeSlot Free;
	Free.Groups = {West, East};
	World.Dispatch = Free;
	World.DebugTrains = {1, 3};
	World.DebugFrom = 893.0;
	World.DebugTo = 900.0;
	return Finish(*this, World, TEXT("PassingLoops.FiveTrains"), 7200.0, 6);
}

namespace ATSim
{
	// Three 800 m single-track branches meeting at a triangle of 150 m legs, each ending in a ladder of three dead-end
	// stations; Count trains go round the groups (free-slot dispatch, next group first).
	inline void WyeWorld(FWorld& World, int32 Count)
	{
		FNet& Net = World.Net;
		TArray<TArray<int32>> Branches;
		for (const TCHAR* Name : {TEXT("a"), TEXT("b"), TEXT("c")})
		{
			Branches.Add(Net.Line(INDEX_NONE, 8, 100.f, Name));
		}
		const int32 AB = Net.AddTrack(150.f, TEXT("legAB"));
		const int32 BC = Net.AddTrack(150.f, TEXT("legBC"));
		const int32 CA = Net.AddTrack(150.f, TEXT("legCA"));
		Net.Join(FNet::End(Branches[0].Last()), FNet::Start(AB));
		Net.Join(FNet::End(Branches[0].Last()), FNet::End(CA));
		Net.Join(FNet::End(Branches[1].Last()), FNet::End(AB));
		Net.Join(FNet::End(Branches[1].Last()), FNet::Start(BC));
		Net.Join(FNet::End(Branches[2].Last()), FNet::End(BC));
		Net.Join(FNet::End(Branches[2].Last()), FNet::Start(CA));
		TArray<TArray<int32>> Groups;
		for (int32 Branch = 0; Branch < 3; ++Branch)
		{
			Groups.Add(Ladder(World, FString::Printf(TEXT("%c"), TEXT('A') + Branch), FNet::Start(Branches[Branch][0]), 3, 6));
		}
		Net.Finalize(10.f);
		for (int32 Index = 0; Index < Count; ++Index)
		{
			World.Trains.Add(MakeTrain(FString::Printf(TEXT("T%d"), Index)));
			World.PlaceAt(Index, Groups[Index % 3][Index / 3], Index * 6.0);
		}
		FFreeSlot Free;
		Free.Groups = Groups;
		World.Dispatch = Free;
	}
}

// Five trains on the wye.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWyeFive, "AutoTrains.Sim.Wye.FiveTrains", SimTestFlags)
bool FATSimWyeFive::RunTest(const FString& Parameters)
{
	FWorld World;
	WyeWorld(World, 5);
	return Finish(*this, World, TEXT("Wye.FiveTrains"), 7200.0, 20);
}

// Eight trains on nine stations of the wye: near saturation, with trains leaving towards each other on single-track
// branches.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimWyeEight, "AutoTrains.Sim.Wye.EightTrains", SimTestFlags)
bool FATSimWyeEight::RunTest(const FString& Parameters)
{
	FWorld World;
	WyeWorld(World, 8);
	return Finish(*this, World, TEXT("Wye.EightTrains"), 7200.0, 12);
}

// The nine-train ladder with stays of 10 to 120 s, four hours.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimLadderLong, "AutoTrains.Sim.Ladder.NineTrainsRandomStays", SimTestFlags)
bool FATSimLadderLong::RunTest(const FString& Parameters)
{
	FWorld World;
	FNet& Net = World.Net;
	const TArray<int32> Single = Net.Line(INDEX_NONE, 10, 100.f, TEXT("single"));
	const TArray<int32> West = Ladder(World, TEXT("W"), FNet::Start(Single[0]), 5, 6);
	const TArray<int32> East = Ladder(World, TEXT("E"), FNet::End(Single.Last()), 5, 6);
	Net.Finalize(10.f);
	World.DwellMin = 10.0;
	World.DwellMax = 120.0;
	World.Rand.Initialize(99);
	for (int32 Index = 0; Index < 9; ++Index)
	{
		World.Trains.Add(MakeTrain(FString::Printf(TEXT("T%d"), Index)));
		World.PlaceAt(Index, Index < 5 ? West[Index] : East[Index - 5], Index * 7.0);
	}
	FFreeSlot Free;
	Free.Groups = {West, East};
	World.Dispatch = Free;
	return Finish(*this, World, TEXT("Ladder.NineTrainsRandomStays"), 14400.0, 8);
}

namespace ATSim
{
	// A one-way ring of tracks [m], each a platform where bPlatform says so; returns them in order.
	inline TArray<int32> Ring(FNet& Net, const FString& Name, const TArray<float>& Metres, const TArray<bool>& Platforms)
	{
		TArray<int32> Tracks;
		for (int32 Index = 0; Index < Metres.Num(); ++Index)
		{
			Tracks.Add(Net.AddTrack(Metres[Index], FString::Printf(TEXT("%s.%d"), *Name, Index), Platforms.IsValidIndex(Index) && Platforms[Index]));
			if (Index > 0)
			{
				Net.Join(FNet::End(Tracks[Index - 1]), FNet::Start(Tracks[Index]));
			}
		}
		Net.Join(FNet::End(Tracks.Last()), FNet::Start(Tracks[0]));
		return Tracks;
	}

	// Count trains per ring, each with the timetable Stations, spread round it.
	inline void RingTrains(FWorld& World, const FString& Prefix, const TArray<int32>& Stations, int32 Count, double Offset)
	{
		for (int32 Index = 0; Index < Count; ++Index)
		{
			const int32 Slot = World.Trains.Add(MakeTrain(FString::Printf(TEXT("%s%d"), *Prefix, Index), 6, false));
			World.Trains[Slot].TimeTable = Stations;
			World.PlaceAt(Slot, Stations[Index % Stations.Num()], Offset + Index * 25.0);
		}
	}

	// The through stations of a ring: Name1, Name2, ... on the tracks at Indices.
	inline TArray<int32> RingStations(FWorld& World, const FString& Name, const TArray<int32>& Tracks, const TArray<int32>& Indices)
	{
		TArray<int32> Stations;
		for (int32 Each = 0; Each < Indices.Num(); ++Each)
		{
			const int32 Track = Tracks[Indices[Each]];
			Stations.Add(World.AddStation(FString::Printf(TEXT("%s%d"), *Name, Each + 1), {Track}, FNet::End(Track)));
		}
		return Stations;
	}

	// Two one-way rings of 1900 m, each with three through stations, crossing each other at grade twice, Count trains
	// (at most three) on each.
	inline void CrossingWorld(FWorld& World, int32 Count)
	{
		FNet& Net = World.Net;
		const TArray<float> Metres = {100.f, 300.f, 200.f, 300.f, 100.f, 200.f, 100.f, 200.f, 100.f, 300.f};
		const TArray<bool> Platforms = {true, false, false, false, true, false, false, false, true};
		const TArray<int32> A = Ring(Net, TEXT("a"), Metres, Platforms);
		const TArray<int32> B = Ring(Net, TEXT("b"), Metres, Platforms);
		Net.AddCrossing(A[2], 100.f, B[2], 100.f);
		Net.AddCrossing(A[6], 50.f, B[6], 50.f);
		Net.Finalize(10.f);
		RingTrains(World, TEXT("A"), RingStations(World, TEXT("A"), A, {0, 4, 8}), Count, 0.0);
		RingTrains(World, TEXT("B"), RingStations(World, TEXT("B"), B, {0, 4, 8}), Count, 10.0);
		World.Dispatch = TimeTableNext;
	}
}

// Two rings crossing at grade twice, three trains on each.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimCrossing, "AutoTrains.Sim.Crossing.TwoRings", SimTestFlags)
bool FATSimCrossing::RunTest(const FString& Parameters)
{
	FWorld World;
	CrossingWorld(World, 3);
	return Finish(*this, World, TEXT("Crossing.TwoRings"), 3600.0, 12);
}

// A side ring sharing 400 m of a main ring: trains merge onto it at one switch and leave it at another; three on the
// main ring, two on the side ring.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimMerge, "AutoTrains.Sim.Merge.SharedStretch", SimTestFlags)
bool FATSimMerge::RunTest(const FString& Parameters)
{
	FWorld World;
	FNet& Net = World.Net;
	// Main: M1, 300 m, the shared 2 x 200 m, 300 m, M2, 800 m back.
	const int32 M1 = Net.AddTrack(100.f, TEXT("stM1"), true);
	const int32 Main1 = Net.AddTrack(300.f, TEXT("m1"));
	const TArray<int32> Shared = Net.Line(INDEX_NONE, 2, 200.f, TEXT("shared"));
	const int32 Main2 = Net.AddTrack(300.f, TEXT("m2"));
	const int32 M2 = Net.AddTrack(100.f, TEXT("stM2"), true);
	const int32 Main3 = Net.AddTrack(800.f, TEXT("m3"));
	Net.Join(FNet::End(M1), FNet::Start(Main1));
	Net.Join(FNet::End(Main1), FNet::Start(Shared[0]));
	Net.Join(FNet::End(Shared[1]), FNet::Start(Main2));
	Net.Join(FNet::End(Main2), FNet::Start(M2));
	Net.Join(FNet::End(M2), FNet::Start(Main3));
	Net.Join(FNet::End(Main3), FNet::Start(M1));
	// Side: S1, 300 m onto the shared stretch, off it 150 m, S2, 150 m back.
	const int32 S1 = Net.AddTrack(100.f, TEXT("stS1"), true);
	const int32 Side1 = Net.AddTrack(300.f, TEXT("s1"));
	const int32 Side2 = Net.AddTrack(150.f, TEXT("s2"));
	const int32 S2 = Net.AddTrack(100.f, TEXT("stS2"), true);
	const int32 Side3 = Net.AddTrack(150.f, TEXT("s3"));
	Net.Join(FNet::End(S1), FNet::Start(Side1));
	Net.Join(FNet::End(Side1), FNet::Start(Shared[0]));
	Net.Join(FNet::End(Shared[1]), FNet::Start(Side2));
	Net.Join(FNet::End(Side2), FNet::Start(S2));
	Net.Join(FNet::End(S2), FNet::Start(Side3));
	Net.Join(FNet::End(Side3), FNet::Start(S1));
	Net.Finalize(10.f);
	RingTrains(World, TEXT("M"), RingStations(World, TEXT("M"), {M1, M2}, {0, 1}), 2, 0.0);
	RingTrains(World, TEXT("S"), RingStations(World, TEXT("S"), {S1, S2}, {0, 1}), 2, 5.0);
	World.Dispatch = TimeTableNext;
	return Finish(*this, World, TEXT("Merge.SharedStretch"), 3600.0, 12);
}

// Two rings crossing each other twice 60 m apart, in opposite order (one passes crossing 1 first, the other crossing 2),
// so both crossings are one junction group for every train: the 2.1.0 roundabout case, three trains on each.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimRoundabout, "AutoTrains.Sim.Roundabout.CrossedPair", SimTestFlags)
bool FATSimRoundabout::RunTest(const FString& Parameters)
{
	FWorld World;
	FNet& Net = World.Net;
	const TArray<float> Metres = {100.f, 300.f, 200.f, 300.f, 100.f, 300.f, 100.f, 300.f};
	const TArray<bool> Platforms = {true, false, false, false, true, false, true};
	const TArray<int32> A = Ring(Net, TEXT("a"), Metres, Platforms);
	const TArray<int32> B = Ring(Net, TEXT("b"), Metres, Platforms);
	Net.AddCrossing(A[2], 70.f, B[2], 130.f);
	Net.AddCrossing(A[2], 130.f, B[2], 70.f);
	Net.Finalize(10.f);
	RingTrains(World, TEXT("A"), RingStations(World, TEXT("A"), A, {0, 4, 6}), 3, 0.0);
	RingTrains(World, TEXT("B"), RingStations(World, TEXT("B"), B, {0, 4, 6}), 3, 10.0);
	World.Dispatch = TimeTableNext;
	return Finish(*this, World, TEXT("Roundabout.CrossedPair"), 3600.0, 12);
}

namespace ATSim
{
	// A one-way ring of nine 25 m tracks (225 m) with three arms, as small as the IB roundabout: arm K leaves the ring at
	// the end of track 3K and comes back onto it at the start of track 3K+2; each arm is a one-way loop of 200 m out, two
	// 100 m through stations 50 m apart and 200 m back. Trains of five pieces (78.5 m) cover three to four ring tracks.
	// Count trains each way (at most three): forward ones go round the B stations in ring order (one exit on), reverse
	// ones round the A stations the other way (two exits on, past an entry); each starts at its own station.
	inline void SmallRingWorld(FWorld& World, int32 Count)
	{
		FNet& Net = World.Net;
		TArray<float> Metres;
		Metres.Init(25.f, 9);
		const TArray<int32> R = Ring(Net, TEXT("r"), Metres, {});
		TArray<int32> Near;
		TArray<int32> Far;
		for (int32 Arm = 0; Arm < 3; ++Arm)
		{
			const int32 Out = Net.AddTrack(200.f, FString::Printf(TEXT("out%d"), Arm));
			const int32 S1 = Net.AddTrack(100.f, FString::Printf(TEXT("st%da"), Arm), true);
			const int32 Mid = Net.AddTrack(50.f, FString::Printf(TEXT("mid%d"), Arm));
			const int32 S2 = Net.AddTrack(100.f, FString::Printf(TEXT("st%db"), Arm), true);
			const int32 Back = Net.AddTrack(200.f, FString::Printf(TEXT("back%d"), Arm));
			Net.Join(FNet::End(R[3 * Arm]), FNet::Start(Out));
			Net.Join(FNet::End(Out), FNet::Start(S1));
			Net.Join(FNet::End(S1), FNet::Start(Mid));
			Net.Join(FNet::End(Mid), FNet::Start(S2));
			Net.Join(FNet::End(S2), FNet::Start(Back));
			Net.Join(FNet::End(Back), FNet::Start(R[3 * Arm + 2]));
			Near.Add(World.AddStation(FString::Printf(TEXT("A%d"), Arm), {S1}, FNet::End(S1)));
			Far.Add(World.AddStation(FString::Printf(TEXT("B%d"), Arm), {S2}, FNet::End(S2)));
		}
		Net.Finalize(10.f);
		for (int32 Index = 0; Index < Count; ++Index)
		{
			const int32 F = World.Trains.Add(MakeTrain(FString::Printf(TEXT("F%d"), Index), 5, false));
			World.Trains[F].TimeTable = {Far[Index], Far[(Index + 1) % 3], Far[(Index + 2) % 3]};
			World.PlaceAt(F, Far[Index], 5.0 + Index * 7.0);
			const int32 Rv = World.Trains.Add(MakeTrain(FString::Printf(TEXT("R%d"), Index), 5, false));
			World.Trains[Rv].TimeTable = {Near[Index], Near[(Index + 2) % 3], Near[(Index + 1) % 3]};
			World.PlaceAt(Rv, Near[Index], 8.0 + Index * 7.0);
		}
		World.Dispatch = TimeTableNext;
	}
}

// Two trains each way through the small ring.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimSmallRingFour, "AutoTrains.Sim.Roundabout.SmallRingFour", SimTestFlags)
bool FATSimSmallRingFour::RunTest(const FString& Parameters)
{
	FWorld World;
	SmallRingWorld(World, 2);
	return Finish(*this, World, TEXT("Roundabout.SmallRingFour"), 3600.0, 12);
}

// Three trains each way through the small ring: every station taken, so trains wait on the arms for the one ahead.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FATSimSmallRingSix, "AutoTrains.Sim.Roundabout.SmallRingSix", SimTestFlags)
bool FATSimSmallRingSix::RunTest(const FString& Parameters)
{
	FWorld World;
	SmallRingWorld(World, 3);
	return Finish(*this, World, TEXT("Roundabout.SmallRingSix"), 3600.0, 8);
}

#endif
