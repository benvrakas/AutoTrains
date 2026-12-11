# Offline traffic simulations

`Source/AutoTrains/Private/Tests/ATSimTests.cpp` runs the real planner (`ATSipp::Run`) every simulated second on
track networks built as plain data, with a simplified game side around it. It needs no game world: it runs in the
editor's automation tests (`sfmod test AutoTrains`, tests `AutoTrains.Sim.*`). Each scenario writes a report to
`SatisfactoryModLoader/Saved/Logs/ATSim/<scenario>.txt`: totals per train, a flow line, events (plans that failed, with
the planner's trace of why, the bookings at the time), and a timeline every 10 s.

The flow line: legs an hour (all trains), handovers (a train onto a switch or crossing zone another train left at most
60 s before) with the gap's median and p90, hard stops (a step that would need more than 1.5 times the brakes: a way
taken back too late; the first 30 are logged as `HARD STOP` with what the train stopped for), grants past a train
clearing in time and misses of those. `FWorld::bClearInTime` off gives the junction gate as it was before 3.4.0, for a
baseline run.

## What is simulated

- **Network** (`FNet`): tracks with lengths, joined end to end; switch joints wherever three or more tracks meet, as
  the game finds them (`Finalize`), each with one fouling distance; stop margins as the game sets them (fouling
  distance + 10 m before a switch, 10 m elsewhere). Crossings at grade (`AddCrossing`): a zone on each of two tracks,
  6 m either side of the crossing point. No slopes or signals.
- **Stations**: dead-end stations of 16 m pieces, or through stations on one-way rings; a train stops with its front
  1 m short of the station track's end.
- **Trains** (`FTrain`): a body along the tracks (rear track first), length, cruise 72 km/h, acceleration 0.6 m/s².
  Push-pull trains leave a station whichever way the next stop is shorter, as the game picks the locomotive.
- **Planner input** (`PlanCycle`), as `AATTrafficSubsystem::StartPlanCycle` and `FillSippTrain` build it: docked trains
  first by departure (kind Predicted, their next leg known at docking, as `PredictDeparture`), then moving trains by
  leg start, a train behind another on its route after it; the body behind the front track as the tail; trains ahead
  on the route the same way in `First`, a standing one giving `BehindAt`; bookings kept from cycle to cycle; trains
  moved up after a failed plan keep their place for the leg (`Reordered`).
- **Driving** (`Step`): a train goes as far as its plan lets it (up to the first resource it isn't due to enter yet, its
  wait, its stand if the plan failed), never into another train's body, and onto a switch or crossing zone only as the
  grant gives a junction group (`JunctionLimit`, the game's `GroupClear`): no other body on its way up to where its own
  body stands clear of the group (except one ahead the same way), and no other body on a switch or crossing zone of the
  group, unless that train is leaving it and is sure to be out in time (`ClearsInTime`, the game's rule with the
  travel the other train was let go as its sure travel; 1.5 s margin for a new grant, none to keep one; a kept one it
  can no longer stop for counts as a miss). Speed is capped by acceleration, cruise and braking: a train slows so that
  it can stop where it must (its wait or stand, its goal, a body or a junction it may not enter within braking reach),
  as the game brakes for the plan's stop.
- **Dispatch**: fixed timetables (`TimeTableNext`), or free-slot dispatch (`FFreeSlot`): a train goes to a station of
  the next terminus group that no train heads for and no train's body is on (a train still pulling out would have to
  pass the one sent in), the one that docked earliest first. Optional random
  stays and holds (a train kept docked with no next stop, as Smart Trains keeps one at its consumer).

A scenario fails on a collision (two bodies on one track, or on the two zones of one crossing), on a moving train without progress for 600 s (a stall), or on a train with fewer legs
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
| Wye.EightTrains | as above (near saturation) | 8 | as above |
| Crossing.TwoRings | two one-way rings of 1.9 km, 3 through stations each, crossing at grade twice | 3 + 3 | timetables |
| Merge.SharedStretch | a side ring sharing 400 m of a main ring (a merge and a diverge switch) | 2 + 2 | timetables |
| Roundabout.CrossedPair | two rings crossing twice 60 m apart in opposite order (one junction group, the 2.1.0 case) | 3 + 3 | timetables |

Not a test: three trains whose timetables swap two stations (A Out 1 - In 1 and B In 1 - Out 1) can't run on one track
with no passing place; no traffic logic can pass them.
