# Offline traffic simulations

`Source/AutoTrains/Private/Tests/ATSimTests.cpp` runs the real planner (`ATSipp::Run`) every simulated second on
track networks built as plain data, with a simplified game side around it. It needs no game world: it runs in the
editor's automation tests (`sfmod test AutoTrains`, tests `AutoTrains.Sim.*`). Each scenario writes a report to
`SatisfactoryModLoader/Saved/Logs/ATSim/<scenario>.txt`: totals per train, events (plans that failed, with the planner's
trace of why, the bookings at the time), and a timeline every 10 s.

## What is simulated

- **Network** (`FNet`): tracks with lengths, joined end to end; switch joints wherever three or more tracks meet, as
  the game finds them (`Finalize`), each with one fouling distance; stop margins as the game sets them (fouling
  distance + 10 m before a switch, 10 m elsewhere). No crossings, slopes or signals.
- **Stations**: dead-end stations of 16 m pieces; a train stops with its front 1 m short of the end.
- **Trains** (`FTrain`): a body along the tracks (rear track first), length, cruise 72 km/h, acceleration 0.6 m/s².
  Push-pull trains leave a station whichever way the next stop is shorter, as the game picks the locomotive.
- **Planner input** (`PlanCycle`), as `AATTrafficSubsystem::StartPlanCycle` and `FillSippTrain` build it: docked trains
  first by departure (kind Predicted, their next leg known at docking, as `PredictDeparture`), then moving trains by
  leg start, a train behind another on its route after it; the body behind the front track as the tail; trains ahead
  on the route the same way in `First`, a standing one giving `BehindAt`; bookings kept from cycle to cycle; trains
  moved up after a failed plan keep their place for the leg (`Reordered`).
- **Driving** (`Step`): a train goes as far as its plan lets it (up to the first resource it isn't due to enter yet, its
  wait, its stand if the plan failed), never into another train's body or a switch zone another body is in, and enters
  a switch zone only when no other train is on its way up to where its body stands clear (the grant's `GroupClear`),
  except one ahead the same way. Speed is capped by acceleration, cruise and braking: a train slows so that it can stop
  where it must (its wait or stand, its goal, a body or a switch zone it may not enter within braking reach), as
  the game brakes for the plan's stop.
- **Dispatch**: fixed timetables (`TimeTableNext`), or free-slot dispatch (`FFreeSlot`): a train goes to a station of
  the next terminus group that no train heads for and no train's body is on (a train still pulling out would have to
  pass the one sent in), the one that docked earliest first. Optional random
  stays and holds (a train kept docked with no next stop, as Smart Trains keeps one at its consumer).

A scenario fails on a collision, on a moving train without progress for 600 s (a stall), or on a train with fewer legs
than asked, or after 240 s of real time. Only the first 100 failed plans of a scenario are logged with bookings and
the planner's trace.

## Scenarios

| Test | Layout | Trains | Dispatch |
|---|---|---|---|
| Water.OneTrain | the IB water line (2+2 dead ends, 100 m single track) | 1 | Out 1 - In 1 |
| Water.TwoTrainsOwnPairs | water line | 2 | each its own pair |
| Water.TwoTrainsAllFour | water line | 2 | both round all four |
| Water.ThreeTrainsRing | water line | 3 | the same round, offset (the free station walks round) |
| Water.ThreeTrainsRingRandomStays | water line, stays 10-120 s, 4 h | 3 | as above |
| Water.ThreeTrainsFreeSlot | water line | 3 | free slot |
| Water.ThreeTrainsOneHeld | water line, B kept 400 s at each In station | 3 | free slot |
| Water.MixedLengths | water line | 1 short, 2 long | free slot |
| Ladder.NineTrains | 5+5 dead ends on ladders, 1 km single track | 9 | free slot |
| Ladder.NineTrainsRandomStays | as above, stays 10-120 s, 4 h | 9 | free slot |
| PassingLoops.FiveTrains | 1.8 km single track, 2 passing loops, 3+3 dead ends | 5 | free slot |
| Wye.FiveTrains | 3 branches of 800 m, triangle junction, 3 dead ends each | 5 | free slot, round the groups |
| Wye.EightTrains | as above, reported only (near saturation) | 8 | as above |

Not a test: three trains whose timetables swap two stations (A Out 1 - In 1 and B In 1 - Out 1) can't run on one track
with no passing place; no traffic logic can pass them.
