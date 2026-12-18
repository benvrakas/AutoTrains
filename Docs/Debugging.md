# Debugging

## Logs

Since 3.5.0 Auto Trains writes its own log, `Saved/Logs/AutoTrains/AutoTrains.log` next to the game's
(`%LOCALAPPDATA%\FactoryGame\Saved\Logs\` on a client, `FactoryGame/Saved/Logs/` on a dedicated server). Every Auto
Trains line goes there in full. It starts fresh each session; the last sessions' files are `AutoTrains-1.log` to
`AutoTrains-3.log`, and a file is also rolled on at 64 MB, so the four files never hold more than 256 MB. The game's log
(`FactoryGame.log`, filter `LogAutoTrains`) gets only the first line of warnings and errors (with "(more in
AutoTrains.log)" when there is more) and the Display lines:

- startup: `Auto Trains module starting; the full log is in <path>`, `Hooks installed`
- settings, every `/at` command and its result, telemetry started and stopped

`AutoTrains.log` also has, among the rest, `Control hook: <n> calls in 10 s, <us> us each` and the per-minute
`planner:` summaries.

## Traffic

- `Traffic control on|off` when switched; `traffic: <train>: <reason>` whenever the reason a train's claims stop
  changes: `waits for <train>, which holds <track> or a track crossing it, <n> m ahead`, or `no safe place to stop
  beyond <track>: <why>` (the train would stand on a junction, or another train comes the other way over a track).
- `/at traffic status` logs `traffic status:` lines: speed, number of claims, how far the train may drive, how long
  it has waited, and its reason.
- Telemetry columns `traffic_managed`, `authority_m` (distance from the front to where it must be able to stop;
  -1 means to its station), `claims`, `waiting_s`, `blocked_by`.
- Distances from the game's ATC are from the MU master locomotive; the mod corrects them by how far the train's
  front is ahead of it (`FrontAhead`).

### Fixed in 0.5.5 (from the 0.5.4 session log)

- 240 of 241 `over its braking curve` lines said `behind a leader`. Two causes: leaders had no direction, so a
  train coming up behind (or a follower) counted as a leader, and the follower capped itself on track the "leader"
  stood on behind it; and a follower already on its leader's track was capped at the leader's braking distance
  alone, not the gap to its tail, so the cap collapsed whenever the leader slowed. Now only a train ahead going the
  same way is a leader (`IsLeaderOf`), and the cap is the gap to its tail plus its braking distance.
- Mutual `gives up` pairs (each train treating the other as its stopped leader) came from the same directionless
  leaders.
- `goes first ... gives up 0 claims` repeated: the cut didn't remove anything (claims under the holder's own
  vehicles stay). It's logged only when claims are actually given up. A switch spanned by a train's vehicles on
  both sides now counts as occupied, so it can't be preempted at all.
- Going first used to take the other trains' claims before checking the rest of the track the train needed; when
  that check failed, the other trains had lost their claims for nothing and had to stop and reclaim. Preemptions
  are now applied tentatively and rolled back if the check fails.
- A train rerouted back and forth every 5 s between two near-equal routes (`at test1`); reroutes now have a 30 s
  cooldown.
- A train following a moving train the same way (AI Limiter RSC behind Heavy Oil Residue) waited for the leader's
  timing check; with aggressive timing a same-way leader on the route is followed directly, with the moving-block
  cap keeping the distance.

## Telemetry

The Detailed log setting (before 1.3.10 `/at log on`) writes `%LOCALAPPDATA%\FactoryGame\Saved\AutoTrains\telemetry-<time>.csv`: one `# consist` line per
train (name, then its object name), then a row per train every 0.2 s (`train` with commas made spaces, `train_id`
the AFGTrain object name, unique where names repeat). A file that reaches 256 MB is closed and a new one starts
with its own `# consist` lines and header; `time_s` and `odometer_m` carry on across files. The oldest
`telemetry-*.csv` are deleted to keep the folder under 2 GB. `faults.log` moves to `faults-old.log` at 16 MB.


- `speed_kmh`; `game_target_kmh`, the speed the game's driver wanted; `final_target_kmh`, after this mod's control
- `accel_ms2`, from the speed change between samples
- `odometer_m`, distance travelled since the train was first seen
- `goal_distance_m`, the track distance left to the train's goal along its path
- `restrictive_*` and `next_signal_*`, what the game's driver is braking for
- `front_track`/`front_offset_m` and `rear_track`/`rear_offset_m`, where the first and last vehicle are

## How the control works

- The mod hooks `AFGTrain::TickAtc`. After the game computes the train's target speed, the mod lowers it for a speed
  cap or a braking curve to a stop point (70% of the consist's brake deceleration, ending 1 m short).
  `TickSelfDriving_FollowPath` then drives to that target speed with the game's own throttle and brake logic.
- Ignoring signals happens in the same hook: the mod clears the stop aspect from the train's target points that have
  a facing signal, then picks the restrictive point and target speed the way the game does, without those stops.
  Stations (dock points) are untouched. (0.2.0 hooked `FTrainAtcData::RefreshTargetPointsDistanceAndAspect` for
  this, which crashed: the hook's call-through stub for that function was corrupt, likely because it starts with a
  short conditional jump. Don't hook it.)
- Routes are chains of track connections, built by the mod's own shortest-path search and given to the train with
  `FTrainAtcData::SetPath`.

### Fixed before 1.0.0 (from the 0.5.5 session log)

- Deadlock, Rubber SNK and at test 2 each standing on the other's crossing. at test 2 planned with 3.65 m/s2 but
  managed 2.4 at 100 km/h, so it overran its stop at 60 km/h onto a switch set the other way; the game re-pathed it
  across Rubber SNK's claim. Braking is speed dependent (2.4 m/s2 at 100 km/h, 3.5 at 60 km/h for that train) and
  the single running average picked up the low-speed end of every stop. Now braking is measured per 10 m/s band, as
  force (deceleration x consist mass) so loading cargo counts, weaker samples weigh more, and a stop plans with the
  weakest band at or below its speed (75% of the weakest for an unmeasured band above all measured ones). Samples
  need full brake at both ends of the interval, and the interval is the real time since the last update, not the
  nominal 0.25 s (frame hitches inflated the measurement).
- The catch never armed for that train: it only armed with the authority track under the MU master, and on a long
  train the front reaches the stop point first. It now arms whenever the stop point lies before the master's next
  connection, with the stop offset set to put the stop there.
- at test 3 waited ~7 s twice for trains crossing in front with full speed up to its stop point. A train blocked by
  a moving train that will clear (GetBlockerClearSeconds) now caps its speed at the one that reaches the braking
  point as the blocker clears: v = a (sqrt(T^2 + 2D/a) - T).
- Full brakes "behind a leader" at 0 m with the path clear (Circuit Board Gather Train at 121 km/h): crossing
  traffic counted as a leader whenever its route didn't run over the follower's track, so a train queued behind at
  a crossing (Heavy Oil Residue, which had started because Circuit Board was clearing in time) became the leader of
  the train it was waiting for, and the follow cap stopped Circuit Board on the crossing. The same made AI Limiter
  RSC give up its claims and go first again four times a second. Now a train leads another only if it's ahead the
  same way, or the other recorded following it when it claimed (`FollowedTrains`, dropped once nothing is shared);
  two trains never follow each other; and a crossing leader caps the follower at the crossing, without adding the
  leader's braking distance (that only applies to a leader moving on ahead the same way).
- Brake samples up to 12.65 m/s2 against a rating of 2.6 (catches, contact with other trains): a sample now counts
  for at most 1.25x the rating.
- Next session: 12 full brakes in 8 min (from 70), no deadlocks, one pass-through burst. at test 2 and Heavy Oil
  Residue (120) crept up to 9-14 m behind a stopped train with no follow cap, then gave up their claims at speed
  (and at test 2 overlapped AI Limiter RSC: 565 pass-throughs). The train in front had counted the one behind it
  as "clearing in time" (IsClearingInTime didn't check order), so it recorded the follower as its leader, which in
  turn kept the real follower from following. `GetRouteOrder` now decides who is ahead on a shared route; a holder
  behind Self on its own way is never clearing in time, and IsSameWayLeader needs the holder ahead.
- Remaining "behind a leader" brakes: the moving-block cap gave the leader its own (weakest) planning braking
  distance from a 0.25 s old speed, so a leader braking normally (harder at lower speed) shrank the cap faster than
  the follower could follow. The leader's distance now uses its live speed and the strongest braking a sample can
  count for (1.25x rated).
- Two full brakes right after a 57 s pause (the game didn't tick): trains moved past their authority in one step.
  Not a logic bug.
- Next session (15 min): no deadlocks, 22 full brakes, 4 pass-through bursts. Both overlaps were at stations: EBeams
  GTHR Train followed MF Resource Train into Encased Pipe SRC, and Steel Pipe Xtra Steel followed Train into
  Encased Pipe Conk/Steel SNK, while the first train docked. IsSameWayLeader followed a train into its own station,
  and a docked train is unmanaged, so it stopped being anyone's leader: the follow cap vanished and the follower's
  authority already ran to its goal. Now a train isn't followed the same way when its goal track is on the
  follower's route; a train this mod doesn't drive (docked, player driven) standing on claimed track counts as a
  stopped leader (claims dropped from there) and as an obstacle for the follow cap; and the follow cap measures the
  gap to the nearest vehicle of a leader on the follower's path (`Vehicles`), not the leader's snapshot tail.
- The follow cap is now two-level: the speed cap gives a leader moving on ahead its braking distance with the
  strongest braking a sample counts for, and full brake only comes when over the curve with the leader's planning
  braking. The strict cap alone put followers over the curve whenever they followed closer than it allowed.
- Next session (12 min, no telemetry): no deadlocks, no pass-throughs, 11 full brakes. The previous session's
  telemetry shows the "behind a leader" ones aren't a slowly tightening cap: MF Resource Train at 107 km/h had a cap
  of 141 km/h, then a leader appeared ~150 m ahead inside its own claims within one tick. Rerouting isn't it (75
  reroutes, authority never dropped). The full-brake line now names the binding leader, the gap (to its nearest
  vehicle on the path, or to the first track it holds), the leader's braking distance and how long it has been a
  leader (`FollowLeaderSince`), to find where such leaders come from.
- at test 2 (112 m) waited at the roundabout for Adaptive Control Unit GTHR Train A to leave the same platform:
  correct, as the ramp between the junction and the station is ~85 m. But the log said ACU A stood on the ramp track:
  a vehicle within HalfLength + 2 m of a track end counted as on every attached track, and station tracks are exactly
  one vehicle long, so every docked train's ends spilled onto the next track. A vehicle now counts on the next track
  only once it reaches 0.5 m past the end; switches stay covered by the 20 m fouling zone.
- With the new full-brake detail (9 full brakes, 1 pass-through burst in 13 min): every "behind a leader" one had
  "its braking 0 m". (1) The leader's braking distance counted only when its master's track was on the follower's
  route, so a leader turning off the route (its tail still ahead on the follower's path) counted as standing still;
  now every managed leader whose route doesn't run over the follower's route the other way moves away
  (`LeadersMovingAway`). (2) A leader travels no further than its authority (or goal) before it stops, whatever its
  braking, and the catch can stop it there dead; its distance is now capped at that (`GetLeaderTravel`). (3) A leader
  by route order can at the same time be following this train through a crossing (Heavy Oil Residue [Coke Steel] and
  Coated Plates RSC B); its claims there only trail this train, so the held-track fallback skips leaders that follow
  this train and only their vehicles count.
- Cable RSC into AI Limiter RSC: Cable planned with 2.60 m/s2 at 100 km/h but managed 1.2-1.5 there (5-6 below 40
  km/h), and its brakes took about a second to build up. Its 72-108 km/h band had been measured at ~70 km/h. Braking
  is now measured in 2.5 m/s bands; a stop's distance adds up each band's planned deceleration plus 0.75 s of brake
  build-up at the starting speed (`GetStoppingDistance`, inverted by `GetAllowedSpeed`); a band above every measured
  one plans with the highest scaled down in proportion to speed (not below 0.4x rated); a train never measured plans
  with 0.8x rated up to 50 km/h, scaled down in proportion above.
- Forced braking (the user's idea, like vanilla block signals): when a train is over its full-brake curve and the
  deceleration it needs to stop at its stop point exceeds its plan, ApplyAuthority takes the difference off
  `mSimulationData.Velocity` each tick. Brake samples from intervals with forced braking are skipped.
- Settings Top speed (0 = own) and Acceleration (x) in ApplySpeedSettings, after ApplyAuthority: TargetSpeed capped
  at the top speed, or raised to it when the driver runs flat out at the locomotive's own top speed; above that, or
  scaled by the multiplier, speed is added to `mSimulationData.Velocity`. Timing uses the top speed and scaled
  acceleration.
- Acceleration now scales the locomotives themselves (`ApplyLocomotivePower`, every update): the tractive effort curve
  (copied into the component's own curve, keys and tangents scaled), `mMaxTractiveEffort` and `mPowerConsumption`
  (min and max), then `AFGTrain::RecalculateConsistData`. Power draw follows throttle as a share of the scaled
  maximum, so it scales with traction. A locomotive whose `mMaxTractiveEffort` no longer matches what was set is
  taken as reset by the game and captured again. Restored when traffic control goes off, self-driving goes off, or
  the world ends; nothing is saved. Log: `locomotives at xN traction and power draw`.
- Forced braking flapped every tick: it took off just enough to fall under the full-brake curve, switched off, and
  came back the next tick (321 log lines). It now holds, with full brake, until the train's own brakes suffice.
- Remaining full brakes all had "first track it holds, its braking 0 m": a crossing leader the train followed held
  the crossing ahead (its claim) until it had passed it, so the follower braked to stop there although the leader
  clears it long before. A crossing leader is now ignored while it clears the crossing before the follower, at its
  speed now, gets there (`IsCrossingClearedFirst`); if it stops, the stopped-leader rule drops the claims.
- Acceleration x2 applied (tractive effort 2000 -> 4000 kN per train), but measured acceleration rose only x1.5 at
  20-60 km/h, x1.4 at 60-80, x1.2 at 80-100 (resistance is unchanged, but that doesn't explain low speed). Telemetry now
  has `throttle` (master locomotive), `tractive_kN`, `brake_kN`, `resistive_kN`, `gradient_kN` to see whether the
  game's driver holds the throttle back or the force is capped.
- Deadlock Coated Plates RSC Train -> Coated Plates RSC B -> MF Resource Train: MF followed CP Train (same way) over
  the crossing CP B needed to leave its station, CP Train's authority ended just past it (waiting for CP B), so MF
  stopped behind it on the crossing. Most remaining full brakes were the same: a train followed a leader whose
  authority didn't take it past the shared track, the leader stopped, the follower braked hard. Following (same way
  or clearing in time) now needs the leader's authority, or goal, to take its tail past that track or switch
  (`IsClearedPast`).

- Session 2026-10-27 (IsClearedPast build), 50 min: 2 deadlocks, 44 full brakes. 35 of the full brakes were behind a
  crossing leader at 100+ km/h: `IsCrossingClearedFirst` ignored the leader while the follower, at its speed then,
  got there after it, the follower sped up, the test failed and the follower braked to the crossing, then slowed and
  the test passed again (full brake flipping every tick, e.g. Cable RSC behind Coated Plates RSC Train). Now a leader
  clearing the crossing first sets a pace instead (`GetCrossingPaceSpeed`): the follower keeps to the speed that gets
  it there 1 s after the leader has cleared it plus the safety margin, so the test keeps passing.
- Deadlock MF Resource Train <-> AI Limiter RSC ("-287 m ahead", forced braking at 333 m/s2 from 93 km/h): AI
  Limiter's route came back later over a track its tail was on, `ReadTrain` measured the front from that later pass
  (`FrontAhead` 639 m), so its authority fell to 0. `FrontAhead` now only counts route tracks within the train's
  length. `GetAuthorityDistance` finds the authority track at its own path segment, not an earlier pass over it.
- Deadlock Coated Plates RSC Train <-> Coated Plates RSC B: CP B rerouted onto a route that came back over the track
  where CP Train stood waiting for it. A train waiting for the train being routed now costs 100 km
  (`WaitingForSelfPenalty`), so a route through it is only taken if there's no other.
- Top speed 200 km/h had no effect on flat track: the vanilla traction curve is 4000 kN (at x2) up to 50 km/h and
  zero from about 120 km/h, while `mConsistData.MaxSpeed` is 200, so the old speed boost (above MaxSpeed) never ran;
  trains above 120 km/h were all going downhill. The setting now stretches each locomotive's traction curve over
  setting x 1.05 / the speed where it runs out (`GetTractionTop`), scales its power draw by the same factor (traction
  power is force times speed), and raises every vehicle's `mMaxVelocity` to the setting; the game's driver aims for
  the consist's top speed and the setting caps it. Nothing adds speed directly any more.
- Acceleration x2: tractive force is 4000 kN x throttle at low speed, so the scaling applies. The game's driver opens
  the throttle at about 0.2 per second and holds it around 0.5-0.75 while the target is near, which is why measured
  acceleration rose less than x2.
- Pass-through reports now name the trains on the tracks of the last contact. The burst at 04:45:20-30 had no two
  trains on the same track (switch or crossing).
- Session 2026-10-27 05:19: MF Resource Train and AI Limiter RSC were nose to nose on a short bidirectional line
  from load: the save held the deadlock of the previous session (04:20), which never cleared (trains can't back
  out) and was cleared by hand. It formed when AI Limiter rerouted (04:20:22) onto a route running the other way over
  track MF held, its stop, and MF rerouted 2 s later onto one running the other way into AI Limiter's claims; each
  was committed into the line from its own end. Reroute congestion counted another train's claim as 300 m whichever
  way it ran. A new route now costs 100 km per track it runs against another train's held route
  (`HeadOnPenalty`, `FCongestion::HeldExits`); the current route doesn't, so single track with passing loops keeps
  working. The pass-through at 05:29:33-53 (Coated Plates RSC Train / at test 3) was at test 3 driven by hand.
- Same session: forced braking 15 times in 13 min, mostly at 150-180 km/h needing only 1.1-1.5 m/s2, against plans
  of 0.6-0.7 m/s2. Those were the never-measured fallback, 0.8x rated scaled down in proportion above 50 km/h. Measured
  in telemetry, full brake gives 2100-2500 kN at every speed (air brakes, rated force, plus dynamic brakes, about
  2000 kN below 40 km/h and 400-600 above 120) and 2.3-3.4 m/s2 at 120-180 km/h. The rating
  (`MaxBrakeDeceleration`) is the air brakes' force over the consist mass, and the consist mass leaves out cargo
  loaded later: at test 4 braked at 2.4 m/s2 with 2500 kN, about 1050 t, against a consist of 730 t. That, not speed,
  is why loaded trains measured 1.2 m/s2 at 100 km/h earlier. The plan now uses the vehicles' own mass with cargo
  (`FATTrafficTrain::Mass`, also for acceleration and brake samples), and plans an unmeasured band with 0.8x the air
  brakes' force over that mass, at every speed (dynamic brakes are left as margin); above every measured band no
  more than the highest measured. Telemetry has `mass_t` (vehicles with cargo).
- Reinforced Plates Train was forced from 92 km/h to a stop in a second (181 m/s2) while pacing behind Cable RSC
  crossing at 150 km/h: Cable slowed, its clear time (distance / speed now) grew, the pace became too fast and the
  test failed 27 m from the crossing. The pace and following in time (`IsClearingInTime`) now take the latest the
  leader can clear it: slowing evenly to stop at the end of its authority (`GetLatestClearSeconds`), which only
  gets sooner as time passes.
- Session 2026-10-27 06:04 correction: `mass_t` (vehicles with cargo) equals the consist mass for every train, so the
  consist mass does include cargo and the cargo explanation above is wrong; the plan's air-brake share is still
  right (steady full-brake deceleration after 1 s is 2.1-3.2 m/s2 at every speed). The low first samples (0.6-2.0)
  are the brakes building up in the first 0.5 s, which `BrakeLagSeconds` already covers.
- Adaptive Control Unit GTHR Train A waited 31 s at a busy junction: its next safe stop was 590 m (32 tracks) on,
  and Rubber SNK, Coated Plates RSC B and AI Limiter RSC kept claiming parts of that stretch in turn; waiting time
  only ordered the claims within each update. Fair turns: a train that has waited 12 s for another train records the
  tracks and switches to its next safe stop (`UpdateRequest`); trains that have waited less don't claim them, or
  tracks crossing them (`FindRequester`), unless they hold one of them already, or the waiting train waits for or
  follows them. The request lapses after 90 s of waiting, in case it is what holds the train up. Log: `has waited N
  s; other trains leave its way free`, and `lets X through first`.
- at test 2 full brake at 98 km/h behind Cable RSC, which had turned off into its station: Cable's tail overhung a
  switch onto at test 2's branch, a track off Cable's route, whose clear distance was taken as Cable's length plus
  20 m (84 m) against 60 m left to its stop, so Cable "might stop on it". The clear distance of a track off the
  route now comes from the vehicles: the rear of the last one on it past its forward end, or the overhang ending
  (`GetTailClearDistance`).
- Most of the 40 forced brakes were trains driving on the full-brake curve itself: the target was the curve, the
  game's driver brakes slightly behind its target, went 1 m/s over, and got full brake with forced braking needing
  about the planned deceleration. The target now runs 0.5 s ahead of the curve (`TargetLeadSeconds`).
- Session 2026-10-27 06:26, 12 min: no deadlocks, no full brakes over the curve. Fair turns held 18 times (e.g. Heavy
  Oil Residue [Coke Steel] and Circuit Board Gather Train for at test1, Train and at test 2 for Coated Plates RSC
  Train); the longest wait, Coated Plates RSC B 42 s, queued for Coated Plates RSC Train at their shared station.
  Forced braking still came on and off within one stop (at test 3 five times from 67 to 16 km/h, needing 1.4-1.7
  m/s2, its plan): the target followed the full-brake curve, so the game's driver braking gently drifted over it.
  The target now follows a service-brake curve at 0.75 of the planned deceleration (`ServiceBrakeShare`, also for
  pacing behind a clearing blocker); the full-brake curve only decides full brake.
- Pass-through reports named "?": the trains were looked up at the 10 s report, after they had moved. The names are
  now taken at the traffic update after the contact.
- Rerouting is timed instead of priced in metres (the user: optimise everything for time). `ConsiderReroute` times the
  current route and searches the fastest one (`FATRouter::FindFastestRoute`, Dijkstra whose step cost gets the arrival
  time): each track at the train's top speed, plus the wait for other trains on it or on a track crossing it while
  this train would be (`BuildCongestion` gives each one's occupancy in seconds from now: standing until expected to
  move off, moving until its tail is off, its route ahead timed at its speed picking up to its top speed), plus the
  stop cost (braking and accelerating again, `GetRouteSpeed`) up to the wait. A train ahead the same way costs a 2 s
  headway. A train waiting for this one, and for a new route track held the other way, count 100000 s. A reroute
  needs 10% and 10 s.
- Session 2026-10-27 07:01 (time-based rerouting), 34 min: dockings per train-hour 29.3 against 29.6-30.9 before, so
  timing routes didn't change throughput, with 6 reroutes in 34 min against 80-90 per 12 min priced in metres. Mean
  speed off stations fell from 114 to 98 km/h already in the session before, with the 0.75 service-brake target
  (earlier braking into every stop); `ServiceBrakeShare` is now 0.85.
- Five forced stops at 50-130 km/h within 0-10 m ("first track it holds 0-10 m", up to 669 m/s2), e.g. Coated Plates
  RSC B behind at test 3: the two routes shared a switch, not a track. The follow limit's held-track fallback only
  looked at tracks the leader holds, so nothing paced the follower until the leader's vehicle reached the switch and
  overhung onto its track a few metres ahead. The fallback now takes the first switch on the route the leader holds
  too, paced the same way (the leader's clear distance through the switch, from its route or from its vehicles in the
  fouling zone, `GetTailClearDistance` with a joint), stopping before the switch's fouling zone.
- Adaptive Control Unit GTHR Train B stood 25 m before a switch (a valid stop) while Coated Plates RSC B passed at 150
  km/h on the other branch: 82 contacts in 10 s. Near a shallow switch the branches stay closer than a vehicle's
  width well past the fixed 20 m fouling zone. `RebuildConflicts` now measures each switch: for every pair of
  branches leaving it the same way, the distance along them until their centre lines are 5.5 m apart (up to 150 m,
  at least 20 m) (`GetFoulDistance` per connection, `GetJointFoulDistance` per joint). It's used for vehicles fouling a
  switch, stop margins before a switch (fouling zone + 10 m, at least 25 m), clear distances and valid stops. Log:
  `longest fouling zone N m`.
- Review after the 07:01 session: (1) `RevalidateFollowClaims` dropped shared claims the follower could no longer
  stop before (AI Limiter RSC gave up 4 claims behind a stopped at test 3 and was over its curve 11 ms later); it now
  keeps claims up to the first stop beyond its stopping distance, the follow limit holding it behind the leader.
  (2) A same-way leader counts for following only if the gap to its tail plus its travel before it could stop covers
  the follower's stop (`IsSameWayLeader`), as the follow limit then requires: Cable RSC followed Heavy Oil Residue
  [Coke Steel] pulling away from standstill 0 m ahead and was forced to stop. (3) Fair turns also exempt a train that
  a train in the waiting train's way waits for, so that one can clear the way.
- Milestone 2 started (space-time planner, see the plan file): `ATPlanner.cpp`, shadow mode only. Resources are
  tracks (with crossing tracks as conflicts) and switch joints (geometric fouling zones); a pass is the front
  position where a train enters a resource and where its tail has cleared it, timed by a motion profile (legs between
  stops: accelerate at half the tractive acceleration to top speed, brake at the service deceleration; the goal is
  booked open-ended because the dwell is unknown). Update: trains not driven or docked book what they stand on
  open-ended; moving trains book what lies within their stopping distance (committed); then in claim-priority order
  each train is planned: the first conflict (overlap plus the safety margin and 2 s drift) puts a wait at the last
  track end (stop margin short) before the resource so it enters after the booking clears; up to 32 waits.
- A detected deadlock now has every train in the cycle check for another route at once (cooldown reset); routes
  through a train waiting for it count as impassable, so a cycle with an alternative way out can unlock itself.
- Planner shadow: two passes the same way on the same track are compatible when the later one enters and clears a
  headway after the earlier one (following without overtaking); opposite ways, crossings and switches stay
  exclusive.
- Planner step 3 (user, 2026-10-27: a rigid foundation instead of the conditional claim rules; space-time SIPP
  routing, updated continuously; dwell times and timetables are known): shadow mode was never run in game and is
  gone. The planner now drives behind a toggle. Why each piece:
  - The reservation table persists between updates and each train only replaces its own bookings, so a booking is
    never taken by someone else. That keeps the order on every resource consistent with one timeline, which is what
    rules out precedence cycles (deadlocks) and starvation; times may drift, order doesn't.
  - Execution follows booking order, not times: a train enters a track or switch only once every train booked there
    earlier has passed, and nobody stands there (same-way following excepted, kept apart by the follow limit). Late
    or early trains then only wait; they never meet.
  - Docked trains book their predicted departure (timetable next stop, `FRailroadNavigation::FindPathSync` from each
    locomotive, shortest) ahead of moving trains' unheld bookings, so no train queues in a throat the departing
    train needs (the station-throat deadlock risk of 1.0). Stays are learned per train and station.
  - The goal is booked until arrival + expected stay + pulling the train's length out, not open-ended, so others can
  plan through stations.
  - Rerouting uses the same table: time-dependent earliest arrival with waits, comparing both routes with the same
    estimator.

- Planner on by default (user, 2026-10-27); the setting's key is now PlannerControl so saved "off" values of the first
  key don't carry over. Updates slower than 20 ms are logged.
- First planner run (16:49, 6 min): 2.5-3.4 ms per update, no deadlocks, but 118 forced brakings (claims: 74 in 46 min)
  and a 320 m/s2 stop. Cause: a train could book into a gap ahead of another train's booking even after that train was
  granted it or committed to it, flipping the order (Reinforced Plates Train lost a crossing it had been granted to at
  test1 10 m before it). Fix: locked bookings (stood on, held from the last grant, or within the stopping distance):
  nobody books ahead of one, the owner's locked passes aren't re-checked against others' unlocked bookings, and at
  grant time locked bookings go first. The route search treats them the same way.
- Second planner run (17:15, 11 min): 2-3.4 ms per update, no deadlocks, the user saw no emergency stops, but the log
  had 164 forced brakings (11 over 50 m/s2, up to 834) and trains not taking gaps they could have. (1) A booking was
  locked by the owner's stopping distance even where it had no grant, so two trains could be locked onto crossing
  tracks and the one with the earlier time won over the one already granted (Heavy Oil Residue (120) lost a crossing
  8 m before it to at test 3). Now a train is only granted a resource nobody else holds (stands on or was granted),
  apart from following the same way: holding excludes, the bookings only order. A check logs `CHECK FAILED` if two
  trains ever hold conflicting resources. (2) Locks were too broad: everything held from a grant was locked, so no train
  could fit in ahead of a far-off holder. Now only what the owner stands on or couldn't stop short of at service
  braking is locked (1.2 x stopping distance + 1 s + 60 m); what it holds beyond is held: others may fit in ahead and
  the holder then gives it up with ordinary braking. (3) Plans assumed the 200 km/h top speed setting while trains
  average about 92 km/h, so far-off trains looked much closer in time and others held back for them. Plans now use
  each train's cruising speed and acceleration as seen. Wait reasons show the blocking booking's lock and entry time
  and are logged only when the blocker or place changes.
- Cleanup (2026-10-27): the 0.2 control-test commands (`/at speed`, `stopat`, `release`, `signals`, `route`) and what
  only they used (per-train command modes, the route check, `FATRouter::FindRoute`, `GetConnectionAhead`,
  `CompareWithCurrentPath`, `Describe`) are gone; telemetry drops the `command`, `ignore_signals` and
  `stop_remaining_m` columns.
- Third planner run (17:30): followers crept behind trains on open track ("waits for AI Limiter RSC ... locked, clear in
  0 s" with the leader moving away). The tail's bookings behind a train's route had no direction, so following never
  matched there and a follower waited for each track to be left entirely. CollectPasses now walks the tail back from
  the route's first track and books each track and switch with the way it is left. Heavy Oil Residue (120) stood after
  a 45 m/s2 stop (AI Limiter RSC held a track 34 m ahead of it at 167 km/h), its plan failing at 32 waits and
  rerouting between three routes every 20 s: waits are now capped at 64, a route left in the last 2 minutes isn't taken
  again, a train the planner names a blocker for counts as waiting for deadlock detection wherever it stands, and a
  path the game gives a driving train is logged (`got a new path from the game`), the suspected cause of the stop.
- Fourth planner run (17:49): gridlock in the double-roundabout interchange, DEADLOCK cycles (EBeams GTHR Train <->
  AI Limiter RSC; Rubber SNK [conc] -> Cable RSC -> Steel Pipe Xtra Steel), and Coated Plates RSC Train waiting 10 min
  for Adaptive Control Unit GTHR Train B's booking that always said "enters in 34 s". Cause: everything within the
  lock distance (60 m for a standing train) was locked, held or not, and a train's locked passes skip the conflict
  check; so a standing train planned straight through resources it didn't hold, booked what lay beyond far too early,
  and others yielded to those phantom times. Now only what a train stands on, can't stop short of, or holds within
  reach of service braking is locked.
- Deadlocked trains show the game's long-wait warning ("!"): RE'd `AFGTrain::TickSelfDriving_FollowPath` counts
  `mSelfDrivingData.TimeWaitingAtSignal` while `NextRestrictiveSignalAspect` is Stop and the ATC speed is about 0, and
  reports `SDLE_LongWaitAtSignal` past `mLongWaitAtSignalThreshold`; `TickSelfDriving` writes the error every tick, so
  it can't be set directly. `AFGRailroadSubsystem`'s tick runs `TickAtc` (the mod's hook) before `TickSelfDriving`.
  A standing train in a detected cycle gets a Stop restrictive point where it stands and the wait timer at the
  threshold; when the cycle breaks the aspect goes back and the game clears the warning.
- Fifth planner run (18:06): no DEADLOCK logged, yet Steel Pipe Xtra Steel stood 31 m before switch 179 for 7 min
  waiting for Cable RSC ("held, enters in 7 s") and Rubber SNK [conc] ("planned, enters in 35 s"), times that never
  moved, while Cable RSC waited for Steel Pipe Xtra Steel at the same switch (the trio of the earlier deadlock). Waiting
  time reset whenever a train rolled faster than 1 m/s (slowly creeping up to its stop), so the cycle was never
  detected. Now, with the planner, a blocked train slower than 3 m/s counts as waiting. A detected cycle with a member
  that only waits for the booking order gets that member going first for 30 s: its route ahead (stopping distance,
  length and 400 m) is locked, still kept clear of other locked bookings, so the others plan behind it
  (`goes first ... to break the deadlock`). Trains that waited over 60 s are described every 30 s (`planner: WAIT`):
  their booking at the resource, and every booking there with its train's state.
- Sixth planner run (18:24): no DEADLOCK although 8 trains waited 2-5 min; the dumps showed the trains they waited for
  standing at 0 km/h with 7-11 granted tracks and no reason of their own, so no waiting chain closed. (1) MF Resource
  Train lost a track it held at 144 km/h (799 m/s2) to EBeams GTHR Train, whose booking was locked only because it
  couldn't stop short of it, and both ended in switch 9's fouling zone holding each other back by their follow limits.
  A train now keeps what it held from its last grant and has locked; no booking outranks that, only a train standing
  there or holding it. (2) A train held back only by its follow limit now names its leader (`stays behind`), so such
  cycles are detected and shown. (3) Following onto shared track is granted only while the leader moves (3 m/s) or
  isn't blocked: followers granted behind a standing leader held crossings and switches for others while standing.
  The wait dump shows each train's authority, target speed and follow limit.
- The claim system is gone (user, 2026-10-27: "strip it ... keep it in the GitHub history"); the planner is the only
  mode, without its toggle or `/at planner`. Removed: claim extension, valid stops, preemption, fair turns, follow
  revalidation, congestion rerouting and their settings' effects; Aggressive timing now sets the braking shares and the
  waiting weight in the planning order, and the safety margin adds to the bookings' headway. The last claim-system
  build is commit 612b43d.
- Seventh planner run (18:40): trains crept and stopped in turn: at test 2 flipped every update between `stays behind`
  and `waits for ... stands on` its leader 10 m ahead, because following was granted only while the leader moved or
  wasn't blocked, and the leader creeping around those thresholds flipped it. Following the same way is granted again
  whatever the leader does (the follow limit keeps the distance). The deadlock breaker no longer promotes a train whose
  blocker has the resource locked (it stands there or can't avoid it): Rubber SNK [conc] and Cable RSC stood in each
  other's way, Rubber's tail across Cable's path, which only moving one of them by hand can solve.
- Root cause of the repeated deadlocks (eighth run, 18:56): nearly every cycle was a pair on one line, A behind B: B
  "waits for A before track X, 9 m ahead: holds track X / its plan has no slot" and A "stays behind B, 10 m ahead"
  (Rubber SNK [conc]/Cable RSC, Reinforced Plates Train/at test 3, ACU GTHR B/at test 2, Train/Circuit Board Gather
  Train, Coated Plates RSC Train/at test1, at test1/at test 3). The plan times a train's motion ignoring the trains
  ahead of it on its line, so while B had a wait ahead, A's plan reached B's next track first (overtaking it in time),
  A was booked first there, and the following rule let A be granted it behind B: B then waited for A's hold, and A
  for B physically. Fix: along one line the order is fixed. Planning: another train whose front stands on this route,
  the same way, comes first on every booking it has at that point of the route or later (nobody books ahead of it);
  one whose route has this train's front on it before a resource has to pass this train first, so its booking there
  doesn't count. Granting: the same, and a hold by a train behind on the same line doesn't block. Routes are indexed
  (track and switch -> route step) every update.
- Review of rules added for misdiagnosed problems, removed: the deadlock breaker ("goes first", 90 promotions across
  the logs, the same trains every 30 s, none freed: the cycles were the physical overtaking jams, and with the order
  fixed along each line the bookings can't form order-only cycles); not going back to a route left in the last
  2 minutes (Heavy Oil Residue (120) rerouting in circles was a symptom of it being stuck); the log of the game giving a
  driving train a new path (never fired in 10 sessions: wrong guess); waits per plan back to 32 (failures still happened
  at 64).
- Ninth run (19:13): at test1 at 127 km/h was granted past a crossing (500 m) and lost it again every update or two
  (187 m), forced braking each time; Coated Plates RSC B had been granted the crossing track and then had to stop on
  it, waiting for at test1's tail to clear the track it needed next, which at test1 couldn't clear without crossing.
  Track a train holds isn't re-planned, so once something ahead stalled it drove on and stood on the crossing. A
  merge switch held by a stopped train's tail is the same thing. Fix (safe stops): a held-up train's grant ends only
  where it stands clear of every track (and crossing track) and switch zone another train is booked on before the
  train can move on (trains queueing behind it the same way, or that have to pass it first, don't count); otherwise
  it is cut back to the last such place it can still stop at, and the train waits before the junction.
- The safety margin is the whole headway between bookings (user, 2026-10-27): no extra seconds on top.
- Tenth run (19:25, build c2c98d5): hard stops again (Rubber SNK [conc] 455 m/s2 at 147 km/h, Heavy Oil Residue [Coke
  Steel] 369, AI Limiter RSC 52 at 192 km/h), all at the crossing cluster around track 2146621121, each waiting for a
  train that "stands on" a crossing track, and CHECK FAILED every ~20 s. The line-order rule's "behind" test only asked
  whether this train's front lies on the other's route before the resource; where routes share a stretch and then
  cross further on, a crossing train counted as behind, its hold on the crossing was ignored, and both were granted
  it. Now a train is behind only when both routes run over the same tracks from this train's front up to the
  resource.
- Rerouting made conservative (user: prefer the usual, shorter route): a new route must save 30 s and 20%, and is
  kept 60 s. These, the lookahead past the braking distance, the stop distance, the normal braking share and the
  station stay estimate are now Mods menu settings (number settings are one table in ATConfig.cpp).
- After 1.0.0 (telemetry 14:22-14:49, build c2c98d5): with the game wanting >= 60 km/h, the mod held trains below 80%
  of the game's target 70% of the time. (1) Grants reached the stopping distance at the current speed plus length
  plus 100 m, and the speed was capped to stop within that at normal braking: at 200 km/h the cap was about 1% over
  the speed, so the game's driver barely accelerated (AI Limiter RSC at 138 km/h, 529 m granted, capped at 139). Grants
  now reach the stopping distance at the speed the train is heading for (its cruise). (2) Everything held within
  1.2 x the stopping distance + 1 s + 60 m was locked, about 640 m at 150 km/h, so no crossing train could go first
  even when long clear before the fast train arrived. Locked is now only within the full-brake stopping distance plus
  the stop distance; beyond, held track can be gone ahead of, and the holder brakes if it must.
- 1.1.0 (user, after the 1.0.0 log showed 1,026 of 1,127 planned-booking waits were for trains at least 10 s away):
  the timetable comes from a safe-interval search (`PlanSafeIntervals`): stops are the front's position, each route
  track's end short of its stop margin, and the goal; standing at a stop must keep every resource the body covers there
  clear of other bookings (`CollectBlocks`, same rules as the conflict check: locked and line-order trains first,
  trains behind on the line skipped), and each move every resource it touches; labels per (stop, free window) keep the
  earliest arrival. The old greedy loop only repairs what the simplified timing (cruise between stops, a stop loss
  after a wait) missed. Removed as superseded: safe-stop trimming; a train is now granted no further than its plan's
  next wait, which the search only puts where the body stands clear. Kept: line order, locks/holds, the follow
  exception, tail directions, wait dumps and checks.
- Ghosting (beta, user): a deadlock cycle lasting longer than the setting has its trains granted their way regardless,
  follow limit off and pass-through on, until each drives its length + 300 m (2 min at most); `faults.log` gets the
  trains and their reasons. `planner: CROSSING:` logs any train standing on a track crossing one another train holds,
  to find the remaining hard-stop cause.
- 1.0.0 session (20:05-21:15) deadlocks: (1) Steel Pipe Xtra Steel/EBeams GTHR Train and Coated Plates RSC
  Train/ACU GTHR Train A: the rear train, 0 m behind, had been granted (through the follow exception) a track past the
  front one, its own booking there 45+ min away; the front one waited for that hold. 1.1.0 grants only up to the
  plan's next wait, which is behind the front train. (2) AI Limiter RSC standing in merge switch 123 wasn't allowed
  on ("would stand on ... which that train is booked on"): safe-stop trimming counted every future booking when the
  train had no planned departure, including bookings that waited for it. Removed in 1.1.0; SIPP only avoids a
  standing place while another booking there overlaps in time. (3) Cycles dropped out of detection for single updates
  and were logged again each time (708 times) and, in 1.1.0, would have restarted the passing-through timer; a cycle
  seen again within 10 s is now the same deadlock.
- 1.1.0 session (16:52-17:13 local, SMR build): the user saw a train waiting with a clear way ahead. Circuit Board
  Gather Train crept at 1-17 km/h for over a minute (17:11:42 on), its reason alternating between a docked train's
  predicted departure ("booked first ... planned") and its own plan's wait for ACU GTHR Train A, whose plan waited for
  it in turn; the "plan moves off in" times kept growing instead of counting down. `at_mutual.py` (scratchpad): 175
  of 623 consecutive plan waits receded > 2 s. Cause: every train planned around all others' bookings, those of trains
  later in the turn order a whole update old, and the turn order (`GetClaimPriority`: time to clear the next track
  minus waited time) changed every update, so two plans could each wait for the other. Fixed in 1.1.1 with
  prioritized planning: a stable rank (`RankTrains`: ahead on another's route first, else `LegStart`), and
  `EConflictScope::Ranked` skips lower-ranked trains' neither locked nor held bookings (planning and router step cost).
  The one deadlock (Circuit Board/Heavy Oil Residue [Coke Steel], ghosted after 61 s) had both fronts on track
  2146636522; `FrontIndexOn` found each on the other's route at step 0 and so each treated the other as ahead and
  first. It now checks which front is nearer the track's end, as `GetRouteOrder` already did.
- 1.1.1 session (18:09-20:04 local): receding mutual waits mostly gone; 3 deadlocks ghosted. 18:12 was inherited from
  the save: under 1.1.0 at 17:45 Reinforced Plates and MF Resource each drove onto one of two crossings
  (2143118901/2142548751) and needed the other, then sat "waiting for ?" (no cycle seen, no ghosting) for 22 minutes.
  19:47 (MF Resource leaving J-Spires R-Plates SRC, Reinforced Plates heading in, single track 2147407495): once MF's
  grant stopped short of 2147407495 its booking there was unheld, so the higher-ranked Reinforced Plates ignored it,
  planned to drive onto 2147407495 and wait at its end until MF left the track MF stood on, which MF could only leave
  onto 2147407495; both waits receded to 2669 s. Same family: hard stops (~20/h, at 100+ km/h with 0 to -30 m left,
  `at_overrun_why.py`): 20 of 22 "stands on" a crossing track whose other train was late. Fixed in 1.2.0 with
  committed bookings (`MarkCommitted`, respected under every scope). Ghosting trains no longer log CHECK FAILED or
  "can't stop short". Not yet explained: 19:34 four-train cycle of plan waits (Coated Plates RSC Train, Coated Plates
  RSC B, ACU GTHR A, Steel Pipe Xtra Steel), "no plan after 32 waits" repeats for Reinforced Plates and Rubber SNK.
- 1.3.0 test build (0abd703), 2026-10-28 01:19-01:36 local: searches took 0.3-2 ms on a worker (265-2232 states), but
  most reroutes said `no way` for the current route and were applied, up to 61 -> 128 tracks. Causes in the search
  model: the current route was timed greedily (first window at each track, a dead end where a later window with a
  later end would have worked); same-way trains through a switch counted as crossing; trains behind on one line
  (`IsBehind`) were counted and trains ahead on the route didn't go first, unlike `FindConflict`; and the start had
  no body deadline, so a waiting train could be sent onto a route that kept it standing where another train needed
  to pass. 01:21:21 Heavy Oil Residue [Coke Steel], waiting at the end of 2147206932 with a plan, was rerouted that
  way into Heavy Oil Residue (120) [Gunpowder]: deadlock, ghosted after 60 s. Fixed: the current route is searched
  like any other (restricted to its steps), joints get the same-way rule (`Exit`/`Via`), bookings are filtered as in
  `FindConflict`, `Request.Holds` limits the wait at the start (any rank; their `Enter - H - reach / cruise`), a
  train whose plan has a finite arrival keeps its route when the search finds none (`keeps its route` line, once
  per place/train), and `no way` lines say where and why (`FATSearchBlock`).
- 1.3.0 planner (full multi-train SIPP, ATSipp): the per-update PlanTrain/PlanSafeIntervals pair (cruise + stop-loss
  timetable, then up to 32 corrective waits with FProfile) and the separate graph route search were two models that
  disagreed (false "no way", reroute storms, "no plan after 32 waits"). Now one search with the train's own speed
  profile is both: planning cycles run on a worker (`planner: last 60 s: ... N cycles, X ms each on a worker, N
  updates waited for one`), the cycle's table replaces `mBookings` when it lands (Tick), grants stay on the game
  thread. Failures read `no way on past <resource> for <train>`; reroutes `rerouted after ...: <old> -> <new> s to
  its goal, a -> b tracks ... (route search: n states, m ms on a worker)`.
- First ATSipp test (a9d7d4a, 02:43-02:58 local): every train came to a standstill; almost every plan "no way to its
  goal" with no train named, 187 bookings, cycles 2.4 ms. Causes: (1) the search never braked harder than service
  braking, so a train already too fast for its next stop (approaching its station) had no plan, stood for good, and
  its followers (same way, open Clear) failed after it; the old FProfile braked harder where it had to. Moves ending
  within the service stopping distance from the speed now may now brake as hard as needed. (2) A braking train under
  0.5 m/s at a track end too close to stop at had no move; passing speeds go down to a crawl. (3) 8 speed bands let a
  slightly faster state that can't stop prune a slower one that can; now 32. (4) Before the first cycle landed no
  train had a plan, so none was granted anything (forced braking at up to 358 m/s^2): a driven train without a plan
  is now planned at once on the game thread. Failure lines now count the moves left out (out of reach, tail window,
  stay at the goal).
- MT-SIPP paper (Docs/machines-12-00482.pdf, Miao et al. 2024) compared at the request of the sfmod-08 session.
  Station stop conflicts (sec. 5.3, status 1-2) are covered by the existing goal stay check (StayFits: every resource
  under the body, joints' fouling zones included, kept free of every booking in scope from arrival through dwell and
  pull-out) and the tail-clear windows of every wait; the paper's permanent GOALS/CARS lists correspond to stays booked
  open-ended here (trains not driven, failed plans standing for good), which later plans already avoid. Status 3 and
  the paper's priority adjustment (sec. 6, Fig. 11) are new: ATSipp::Run plans the turns again with a failed train
  moved before the train whose booking blocked it, when that booking counted only by planning order
  (`bBlockedByRank`), never before a train ahead on its route nor back before one that went before it this leg
  (`MovedAheadOf`); bounded by the Planning retries setting and half the update interval. The move sticks for the leg
  (LegStart just before the other train's). Logs: `is planned before ... from now on`, `planning retry limit
  reached`, and `N trains moved up after a failed plan` in the 60 s summary. (1.8.0: one move per cycle, applied from
  the next cycle on; no retries, no setting. See "1.8.0".)
- Second standstill (c2b684a, 03:16-03:25 local): every train at a station "no way to its goal (1 states; left out:
  0 ...)". The real cause of both standstills: a train standing with its front at its track's end (trains stand so
  at stations) had no move at all, since passing a track end needed at least 0.5 m/s and speeding up from standstill
  over the last centimetre reaches about 0.08 m/s; trains waiting for it then never moved either. Passing a track
  end is now allowed at any speed reached. The squared-speed slack added for the first standstill was no cause and is
  reverted; harder braking when already too fast, crawling past a track end too close to stop at, 32 speed bands
  and planning a train without a plan at once stay (each closes a real gap).
- 6e1071b session (03:31-03:46 local): Cable RSC waited for AI Limiter RSC at a junction on track 2146916052 vs
  2146621121, a pair from AFGBuildableRailroadTrack::GetOverlappingTracks that never meets (the game counts curves a
  foundation apart as overlapping, as the user confirmed for vanilla blocks). Crossings now need the centre lines
  within JointClearance (sampled every JointFoulStep, 3D); dropped pairs are logged once. Also: the queue-behind stop
  shift of the run merging (QueueAhead) counted same-way trains merely passing the run's last track, pushed the stop
  behind where a follower already was and made plans fail every other cycle ("no way on past switch 130", many tail
  windows missed, cycles up to 78 ms with retries); removed, the same-way rule already lets followers plan to wait at a
  run's end behind the leader.
- Junction slowdowns, real cause (user's idea): ReadTrain counted every track attached at a track end a vehicle
  overhangs as occupied, including switch branches the train doesn't use; an unused branch overlapping the other line
  (a crossover) then held the other train up ("stands on track ..."), and was booked as a tail pass. A vehicle now
  occupies only the track it moves on to: the only one attached, or at a switch the one its route or another of its
  vehicles is on; the joint's fouling zone covers the rest. The clearance measurement (7b8576d) was reverted.
- 1.3.1: station stays from 3600+ logged stays were two values per train, ~15 s (no cargo to move: the stop's
  DockForDuration, default 15 s) and ~27-28 s (a freight platform transfer, mTimeToCompleteLoad/Unload plus docking).
  GetExpectedStay now uses the timetable stop's FTrainDockingRuleSet: load/unload once = transfer stay if cargo moves
  (DockTransfer from the docked cargo platforms' status: Loading/Unloading -> 1, all Complete/Idle -> 0), else the
  duration; IsDurationAndRule takes the larger; fully load/unload and unknown rules use the train's last such stay
  (mDwell) or the setting. The transfer stay is learned globally (mTransferStay, starts at the platforms' time + 2 s).
  Slopes: GetGrade(connection) = rise per cm towards it; brake and acceleration samples have g * grade (front track)
  taken out, GetPlanningDeceleration/GetStoppingDistance/GetAllowedSpeed add g * GradeAhead (300 m), the planner adds
  each run's length-weighted grade to its accel/brake (FATSippGraph::GradeOf), and the catch gets -GradeAhead (the
  game's restrictive grade weakens braking when positive). Watch for "freight platforms move cargo in" and the new
  "(expected ..; load/unload once, cargo moved)" stay lines.
- 1.3.1 session (12:21-12:45 local, 17 trains): station stays predicted within 0.5 s (27.1 s with cargo, 15.0 s
  without); no deadlocks, crossings, pass-throughs or slow updates. Bug: Reinforced Plates Train at 120 km/h lost the
  track 3 m ahead it held from its last grant when its plan failed for a cycle ("its plan has no slot there yet":
  CanEnter refused any resource without a plan entry), and forced braking stopped it at 552 m/s^2. Held resources
  are now kept without a plan slot, like locked ones (only a train standing there or holding it stops it). Open:
  1-15 brief plan failures a minute, ~90% "tail windows missed" (no wait place where the body clears the next
  booking), each gone the next cycle.
- 1.3.1 session (17:37-18:17 local, 18 trains, network being rebuilt): no deadlocks, crossings or pass-throughs.
  Heavy Oil Residue (120) [Gunpowder] stopped at 134-498 m/s^2 three times after "its plan has no slot there yet"
  (fixed in 1.3.2). Nitric Acid RSC sped up from 88 to 99 km/h under forced braking toward a stop 190 m ahead,
  forced braking engaging anew every update: it took off only Needed - the planned braking (1.5 m/s^2), but the
  train's own braking was far less (brakes building up, downhill, fluid cargo). Forced braking now measures what the
  train slowed by itself since its last tick (State.ForcedSpeed) and takes off the rest.
- 1.3.2 additions: traction is learned per speed band as force (TractionForce = acceleration sample + g * grade, times
  mass), planned per band as force / current mass; unmeasured bands use the locomotives' summed CalcTractiveEffort
  at the band's middle speed times the share seen in measured bands (0.5 until any); the planner uses the
  time-equivalent mean acceleration from 0 to cruise. Grade is the body's mean slope: (front car Z - rear car Z) /
  their distance, front = mSimulationData.FirstVehicle (first in the direction of travel); GradeAhead from the rear
  car to the route ~300 m ahead. The planner's per-move slope is half the front's rise plus half the tail's over the
  move, interpolated over track-end heights (FATSippGraph::ZOf) and the cars at the start. Log: "<train> speeds up at
  X m/s2 at A-B km/h (t, slope %)" per first sample in a band. Not handled: a docked train leaving with a locomotive
  at the other end starts its plan with the body's slope reversed for its first train length.
- 1.3.2 test (19:04-19:46 local, 19 trains): a jam from 1 min after load to the end (40 min, ~2000 plan waits a
  minute): Circuit Board Gather Train and Coated Plates RSC B each stood where the other's way led; both plans failed
  "no way to its goal" (tail windows missed) without naming a train, so they waited for "?" - invisible to the
  deadlock detector (no edge), never waiting by WaitingSeconds (needs BlockedBy), never moved up (needs BlockedBy) -
  and eleven trains queued behind them. FGap now records the booking that sets ClearHi (HiBy, bHiByRank) and ClearLo
  (LoBy); a tail window missed or a goal stay that doesn't fit notes that train, so failures name who is in the way.
- Bug report (player, telemetry-20261029-000557.csv in D:\SFMod\Friends logs, not in git): two 32 m push-pull trains, 360 m
  between two dead-end stations on single track with a passing place. One docked and turned back while the other,
  already heading there, had entered the single track: the docked train's goal booking only covered its stay plus a
  forward pull-out, so the approaching train planned in right after it. Both then waited for each other ("Train"
  blocked by "Train"). Fix: a self-driving train with a timetable also books its next leg (ATSipp MakeNextLeg): from
  where its body stands at the goal, Dijkstra by length to the next stop's station track, on through the goal's
  track end or (bCanReverse: a locomotive faces the other way from the master) backwards from the rear car, whichever
  is shorter; planned as a standing EATSippKind::Predicted train from leg 1's arrival (FPlanner with an explicit train
  and time base), departing at arrival + GoalDwell, staying NextDwell at the next station. Booked as Predicted, so
  every train keeps clear of it; planned around Predicted bookings first, else around only locked/held/committed/
  Standing ones (bFixedOnly) so the others yield at their next turn. Not booked when the next stay is unknown. Log:
  "<train>: next leg after its stay at <station> booked, leaving backwards/forwards" on change, and "N next legs
  booked" in the planner summary.
- 1.3.2 sessions (21:02-21:57 local, 19 trains) and the friend's second report (3 push-pull trains, two dead-end
  stations Aix-en-Provence / Hamburg, 3-track passing section, video + telemetry in D:\SFMod\Friends logs): the next
  leg flipped booked / "not booked: no way fits" every cycle (~21000 log lines an hour), e.g. Cable RSC and Crystal
  Oscilator RSC both bound for Blue Crater Rubber A: one cycle Crystal's leg was booked and Cable's plan waited 236 s,
  the next neither was. Cause: next legs were booked as Predicted (everyone yields) while planned around nobody's
  current leg, and skipped when they failed. Grant flips 30/min (1.3.1) -> 224-248/min; time under 12 km/h 7-8% ->
  25-27% of moving time; cycles 70 -> 140-240 ms. The friend's trains still deadlocked at Hamburg. Reverted in 1.3.3
  (a4729bf's source), replaced by the dead-end rule: at a goal whose way on ends without a switch (IsDeadEnd: no
  attachment, a one-way signal, or single attachments to the end), StayFits checks and Build books every resource
  from the last switch on the way (LastSwitchAt, FOpenResource::StartAt) until the train has backed out past it:
  arrival + GoalDwell + RestTime(goal - resource start). Part of the train's own plan, so ranks and priority
  adjustment decide who goes first. Also removed the pre-planner pacing (ClearSeconds: drive at the speed that
  reaches the wait point as the plan moves off): with long plan waits it made trains crawl at 1-8 km/h for minutes
  before the switch where they wait, and each flip applied it anew.
- Audit after the user's rule (revert fixes that weren't the fix), 1.3.3: 1df9278 was the fix for "every train stood
  still" but the cause was 5cd9dfc; of its parts, passes planned down to a crawl within ForcedReach (Slowest = 0 there,
  floored at MinPassSpeed) are reverted (Slowest = what braking reaches, floored at MinPassSpeed); harder braking for
  moves ending within ForcedReach stays (a train inside its service stopping distance has to brake harder; without
  it plans failed outright), as do the 32 speed bands, the rejection counts and planning a new train at once (made
  first-cycle-only in e7d5303). Kept as real fixes: 5cd9dfc, 5682b21, 6264747, e067e4a. c873748 (keep held track
  without a plan slot) and d1673d5 (forced braking counts achieved deceleration) to be re-checked on a 1.3.3 log:
  the 1.3.2 logs had 2560 forced brakes an hour (80 over 20 m/s^2) and 1635 "no slot" lines, mostly from the
  next-leg grant flips.
- 1.3.3 first push-pull test (user's own two 32 m push-pull trains, two dead-end stations, a passing section of one
  long straight and an S-curve bypass): crawling gone (7.7% of moving time under 12 km/h, cycles 45-95 ms), but the
  pair deadlocked: Test 1's plan failed ("no way to its goal") and it stood for good at its furthest stop, front
  locomotive 18 m from switch 254's point, inside that switch's zone (20 m minimum then), the switch Test 2 needed to
  reach the bypass; 0 reroutes for either (IsSearchDue skipped trains whose authority reached the goal, true on a
  360 m line). Changes: fouling zones from a Track clearance setting (default 3 m, was the fixed 5.5 m, with a 20 m
  minimum along every track); the 25 m minimum stop margin before a switch removed (zone + stop distance); crossings
  use the same clearance; bAuthorityToGoal no longer blocks route searches (a pre-planner rule; the planner freezes
  the route up to Commit anyway); a failed plan stands at the furthest stop with no switch joint under the body
  (FurthestClear) before the furthest stop of any kind. Not done: a docked train's departure still uses the game's
  shortest path (the arriving train is expected to reroute around it).
- 1.3.3 second push-pull test: still deadlocked, with the leaving train undocked and standing in its station (Moving),
  0 reroutes. Cause: GetRouteCommit counted a route step as committed unless the train could stop the far end's stop
  margin before its start, even standing; the leaving train stood 8 m before the switch, so the branch after it (and
  any switch's branch within zone + stop distance) was fixed and the route search couldn't change it. Now a standing
  train is committed only to what it holds, and a moving one to what it can't stop short of with the stop margin of
  the switch before the step. A docked-departure route search tried before this (2964257) never ran and is
  reverted.
- 1.3.4 crossing zones (user's report: on a junction a train going straight waited before the whole junction, not
  just before the curve crossing its track; question: can trains use both rings of a double roundabout at once). Before,
  crossing tracks conflicted as whole pieces (mConflicts) and stops were only at track ends. Now each crossing is a zone
  resource (tracks + joints + crossing): on each track, the stretch whose centre line comes within the clearance of the
  other's (sampled every 2 m, padded a step), FATZone / FATSippZone, mZonesOf / Graph.ZonesOf. Tracks conflict only with
  themselves. Planner: a move books the zones the front reaches by its end (the rest on the next move); Expand offers a
  stop StopDistance short of each zone on the run (not on the goal's track); stopped states are told apart by
  position; Build adds zone passes; WaitShort gives where a wait stands short of its track end. Grants: zones in turn
  per claimed track; a zone it can't have ends the grant AuthorityCut before the track end (StopMargin takes it);
  ClaimedCrossings = zones on held tracks before the cut; OccupiedCrossings from vehicle spans; follow limits stop
  before a zone a leader holds; checks and the wait dump name "crossing N". Untested in game.
- 1.3.4 platformless stations (user: a push-pull train's dock was nearly instant; game log of 1.3.3, 2.5 h): the two
  push-pull trains never logged "docked at" or "left", so their docks ended within one update (0.25 s) and TrackDocking
  never saw them; GetExpectedStay still gave the unknown-transfer stay (15-29 s) as GoalDwell, and both trains failed
  "no way to its goal" on nearly every leg, then rerouted 3 -> 7 tracks. Now HasCargoPlatforms walks the station's
  platform chain on both sides (up to the next station, 64 platforms) for an AFGBuildableTrainPlatformCargo; without
  one the stay is the train's last seen stay there (mDwell), else 0. Same log, not addressed yet: two 3-train
  deadlocks ghosted through after 60 s (05:56, 06:09). In the second, Heavy Oil [Coke Steel] stood 7 m behind Coated
  Plates RSC Train but still held its grant to its goal (9 claims, locked "enters in 0 s, clear in 20 s"), so Train
  waited for it on track 2145430117, while Coated Plates waited 80 s for Train at switch 180; the numbers stayed the
  same for minutes. Real cause (telemetry): Coated Plates RSC Train (700 t, 2000 kN traction) was stalled on a climb on
  track 2147329636 from about 05:54 to the end of the session, at full throttle and rolling back and forth to where the
  slope's pull (up to 2223 kN) equals its traction (front about 51 m in). It had come up at about 70 km/h; its authority
  then dropped from 188 m to 34 m (blocked by Steel Pipe Xtra Steel), the throttle was cut on the grade, and when the
  track came back it was too slow to climb on. The planner kept planning it as able to drive ("may drive 351 m, target
  133 km/h"), so trains behind and around it waited on its plan for up to 2534 s, and the deadlock detector (wait
  cycles) never saw it; ghosting through at 05:57 and 06:12 left it on the hill.
- 1.3.4 climbs (fix for the stall above). Planner: FATSippTrain.Climb is the train's full low-speed traction
  (FullTraction: its locomotives' curve at band 0, without the hill help) over its mass; StartClimb is that times the
  hill help limit when it's on, used for moves from where the train stands now. Expand used to floor the acceleration
  on a slope at MinSlopeAccel, so a train could always speed up; now a move is left out (RejectedClimb, in the failure
  log) when, at full traction against the mean body slope over the move, the train would stall before its end, and a
  pass is capped at the speed that leaves it. So no wait is planned where the train couldn't move off again. Grants: a
  route track whose end-to-end slope pulls back with over 90% of FullTraction is a hard climb; the grant runs through a
  hard climb rather than ending on it, and a train held up on one it hasn't reached yet (and can still stop before)
  waits at its foot ("waits before the climb at ..."). Hill help (UpdateHillHelp): a managed self-driving train under
  15 km/h that wants to go faster, with the pull under its body over 90% of FullTraction, gets traction x1.3 the pull
  (at most the setting, default 4), raised but never lowered, until the pull is under 80% of FullTraction; traction
  isn't learned while it lasts. Logs "stalls on a N % climb" / "is over the climb". Untested in game.
- 1.3.5 (1.3.4 log, user: "Nitric Acid RSC is causing a holdup for no reason"): Nitric Acid RSC waited 8 min 11 m
  before crossing 93 because Crystal Oscilator RSC, two trains behind it on the same line (behind Rubber SNK [conc]),
  held crossing 93 (granted with 18 claims, 337 m). IsBehind looked a crossing key up by Key.Track (null), so the
  "holder behind me on the same line" exception never applied to crossings; FillSippTrain's Behind sets left crossings
  out too. Now routes keep CrossingIndexOf (IndexRoute), IsBehind uses it, and Behind adds the crossings on the shared
  stretch. The deadlock detector missed this one (Crystal Oscilator's blocker was a train 337 m ahead). Not done: 29
  CROSSING check warnings in 11 min, mostly pairs following each other at speed (Copper Sheet / Circuit Board Gather
  over crossings 29-41), likely followers the check doesn't exclude.
- 1.3.6 (1.3.5 log, user: "still getting deadlocks that aren't registering as deadlocks"): from 17:22 (log time) to
  the end, 13 trains waited 25-40 min and no DEADLOCK was logged. Root: Rubber SNK [conc] overran crossing 22 while
  braking from 100 km/h without having been granted it ("-60 m to stop"), and stood there for good: 10.5 m of
  authority, full brakes, `waits for ? before crossing 22, 0 m ahead: its plan has no slot there yet` (the 0 m is
  clamped; the zone was behind it). GrantFromPlan checked every crossing zone on the front's track, also zones the
  body had passed; the plan leaves those out (ClearAt <= 0), so a zone it never held had no slot and was refused
  forever. Train stayed behind it, Reinforced Plates waited for Train (on crossing 22), and the rest queued behind.
  Not seen as a deadlock: Rubber had no BlockedBy, so its WaitingSeconds stayed 0 and no chain closed.
  Fix: GrantFromPlan and RefreshClaimedJoints skip zones the whole body has passed (Begin + To + Length <= 0, the
  plan's own rule), so a train also stops holding a crossing it has cleared while its front is still on that track
  (some of the CROSSING "was granted" warnings may be this). WaitingSeconds now counts any held-up standstill, and
  LogDeadlocks reports `STUCK:` (log + faults.log) for a train waiting longer than the deadlock threshold with no
  train to wait for, naming the trains whose wait chain ends at it; they all get the long-wait icon and the root
  looks for another way at once.
- 1.3.6, second round (8a1d56e session, 34 min): no Rubber-style stall (no standstill with an unnamed blocker for 20 s
  in telemetry), but 39 deadlocks (rate as before). 29 of their members: `X: waits for Y before crossing N, ~5 m
  ahead: holds crossing N` with `Y: stays behind X` (56 in the 1.3.5 hour too). IsBehind required the key past
  Self's front track (`*OtherKeyAt <= SelfAt` -> false); a crossing zone can be on that track ahead of the front, so
  the follower got it through the follow exemption and the leader then waited for its own follower. Now crossings on
  Self's front track count (FirstAt = SelfAt), FillSippTrain's Behind sets add the zones of the front track, and the
  crossing double-hold check skips same-line pairs like the track check. IsBehind also returns false when Other
  stands on the key: route indices don't see what the tail stands on, so a route coming back over a crossing let ACU A
  be granted crossing 72 while Steel Pipe Xtra Steel stood on it.
  STUCK fired 17 times on momentary "waits for ?" lines (a failed plan between named blockers) because it used
  WaitingSeconds; it now needs UnnamedWaitSeconds (held up with no named train, without a break) past the threshold.
  CHECK FAILED right after "conflict model rebuilt" (crossing count changed while building) is one update of claims
  under the old crossing numbers; it clears on the next update.
- CROSSING diagnostics (after 706e968): `planner: CROSSING ENTRY:` logs a driven, non-ghosting train coming to stand
  on a crossing zone it doesn't hold (speed, authority, full/forced brake, seconds since the conflict model rebuild,
  last wait reason). The CROSSING warning and crossing CHECK FAILED lines now carry, per train: stands on/holds, each
  route step with the zone (metres from its front, track held or not), its vehicles over the zone, its plan's entry
  time, its claims and grant cut; then route order both ways, IsBehind both ways, FollowedTrains both ways, ranks, and
  the zone's bookings. Read them as: "was granted" with the granter's zone ahead and no IsBehind/follow = a grant
  that ignored the stander; a CROSSING ENTRY at speed with forced brake = an overrun; right after a rebuild = renumbering.
- CROSSING ENTRY results (bb0db24 session, 47 min): no deadlocks, STUCK, CROSSING warnings or CHECK FAILED; longest
  wait in telemetry 37 s. 660 CROSSING ENTRY lines: 644 from the body behind the MU master (no route step, no plan
  slot; the route starts at the master, so only OccupiedCrossings covers those tracks) at full speed, repeating every
  ~0.5 s per crossing, one per 16 m car. Cause: ReadTrain tested zones only on each vehicle's own track (its centre's),
  and the zones were within a car half-length of a track end (0-2 m, 32-34 m on a 34 m track), so cover dropped each
  time a car centre crossed the end: other trains could be granted the crossing in those gaps. Now a vehicle reaching
  past a track end also stands on the next track's zones within its overhang (same next-track rule as Occupied, no
  OverhangTolerance). The other 16 were the update right after a conflict model rebuild (crossings renumbered, 0
  claims); LogCrossingEntries is skipped on that update.
- 4ba0e65 session (2.4 h): 1 CROSSING ENTRY (a rebuild outside UpdateTraffic's own), 0 deadlocks, 1 STUCK (Rubber, 23 s
  at a departure after a 2-state search failure with no cause recorded). CHECK FAILED x2 at 22:37:03: Circuit Board
  Gather held crossing 22 (394 m ahead, plan enters in 48 s, empty BlockedReason) while Train 2 held it 77 m ahead
  (locked, 3 s). GrantFromPlan's zone loop skips zones past PlanWaitAt unchecked, relying on the plan-wait cut that
  follows; but the `End >= Need` break came first, so on the step holding the wait the whole track was claimed and
  RefreshClaimedJoints (no AuthorityCut) added those zones. Same cause behind the worst "over its braking curve" lines
  (AI Limiter 113 km/h allowed 0, MF Resource 99 allowed 0): no cut, so the train ran at speed up to the wait, where
  PlanWaitAt = 0 and the "where it stands" branch left it only the tracks it stood on. Now the plan-wait cut is checked
  before the Need break.
- 1.3.6 (43ccc1b) session, 1 h: worse, not better. Severe braking-curve overruns 7/h (was ~3/h); e.g. Reinforced Plates
  97 km/h with 96 m to its plan's wait, Coated Plates 127 km/h with 63 m. The plan-wait cut now applied on the step
  where the Need break used to end the grant, so waits a plan (made from a snapshot ~1 cycle old, possibly with
  forced-braking reach) put within stopping distance were enforced; before, the train drove on and the next plan
  moved the wait. Also Train 2 and Steel Pipe Xtra Steel planned to wait for each other (plan waits growing ~130 s per
  s, DEADLOCK + STUCK at 23:39:29) until Steel Pipe rerouted 11 s later. 43ccc1b reverted; instead, when the Need break
  ends the grant on a step, the zones past PlanWaitAt are checked with CanEnter there (GrantZones(true)); a refusal
  cuts the grant at that zone. "where it stands" hard stops at speed (Train 2 103 km/h, allowed 0) predate 43ccc1b:
  PlanWaitAt clamps to 0 when the train has already passed its plan's wait point.
- a1647c4 session (46 min): 0 deadlocks/STUCK/CHECK FAILED/CROSSING warnings, longest wait 37-40 s, severe overruns
  3.9/h (pre-1.3.6 level), "where it stands" 12/h, no runaway plan waits. The 3 CROSSING ENTRY lines followed the
  rebuild SetEnabled does when traffic control comes on (not seen by UpdateTraffic's own check), so the entry check is
  now skipped whenever mConflictsBuiltAt changed since the last update (mConflictsSeenAt).
- 1.3.8 (stall with no warning): the 1.3.7 session left running 16 h ended in a 12-train queue, screenshot of a junction
  on a hump; the user: looks gravity related. Head of the queue: AI Limiter RSC (700 t, 2000 kN), never in a WAIT dump
  or STUCK report, only as a booking line: "0 km/h, waited 0 s, 10 claims, may drive 330 m, target 136 km/h" from
  08:44 UTC for 15 h. It came up the climb past switch 66 at 32 km/h, slowed, and stood with its front 30 m before
  switch 101 and its tail on switch 66, 245 m short of what it was waiting for, so no authority stopped it. No
  BlockedReason, so WaitingSeconds stayed 0 and neither the deadlock nor the stuck check saw it; everything behind it
  waited on its bookings ("waits for ?": Rubber SNK [conc]'s failed plan had 3 states, its block noted on moving states
  that aren't the one it stands at). Hill help never logged: it needs the body-chord pull over 90% of traction (26.2 %
  for this train) and the stand was gentler; after a reload the same train moved off at once, reached 14 km/h at
  26.5 % and hill help took it over a 34.4 % chord. NOT known: why it didn't move in the old session. A driver at full
  throttle should have moved it at that pull, and there was no telemetry; the driver (throttle up to 1.00 in telemetry)
  may have idled with a stale target, or the real gradient may exceed the chord (cars aren't evenly loaded; the 1.3.4
  stall also sat at full throttle where gradient equals traction). Fix: UpdateHillHelp also counts a train standing
  (under 2 km/h) that wants 3.6 km/h more for HillStallSeconds as stalled on any slope and raises the help x1.25 each
  time; help ends only once it is also moving or no longer wants to. At HillHelpMax it reports STALLED (log and
  faults.log) with DescribeDrive (throttle, brakes, forces, power, error) and how long ago ApplyAuthority last ran
  (DrivenAt), which tells the two theories apart. Untested in game.
- 1.3.8 (wrong branch): the user saw a train from a single track head onto a double track the wrong way, screenshots of
  a junction with red signals. Session 2026-10-31 19:09 local (log is UTC). MF Resource Train and AI Limiter RSC met
  nose to nose at the joint of tracks 2145780312 and 2147407495 at 02:01:53, both on failed plans ("no way on past ...
  for" each other, each driving up to the end of what it held); deadlock ghosted at 02:03:12. 02:03:19 MF, ghosting at
  90 km/h: `LogRailroad: UpdatePathSegment, failed to find our location along the path, aborting`, then "forced braking
  at 309 m/s2 (-10 m to stop)". MF is then in no WAIT dump, STUCK report or blocker line until 03:29:02: unmanaged, no
  path (bManaged needs one). AI Limiter stood 28 m short of switch 126/128 for 5000 s ("no way to its goal", waits for
  ?), Reinforced Plates beside it; both moved within seconds of MF at 03:29, a few seconds after the user's message:
  probably the user moving MF by hand (not confirmed). That warning always sits next to a train past its stop point:
  7 this session, 1129 in the 15 h gridlock (Adaptive Control Unit GTHR Train B, "-24 m to stop", 2-4 a minute from
  08:48, i.e. after AI Limiter stood at 08:44, so it did not cause that stall).
  RE (AFGTrain::TickSelfDriving_FollowPath, 0xa0b616): each tick, if Atc.CurrentConnection IsFacingSwitch, it takes
  PathPoints[CurrentPathSegment + 1]'s track and, only if CurrentConnection->IsSwitchClear(this), sets the position. On
  not clear it does nothing and the train drives on. IsSwitchClear collects every track of the switch on both sides and
  fails if IsConnectionOccupied(connection, 1200, ignored): another train's vehicle within 12 m of the joint, whichever
  way it moves. SetSwitchPosition just forwards to the switch control, no check. The planner's own limit is the fouling
  zone (track clearance, 3 m by default), and ghosting ignores the switch, so a train can legally reach a switch the
  game won't set: MF reached switch 140 with AI Limiter's body on it, so it stayed set the way AI Limiter came and MF
  ran onto that lane against the signals. Position only matters to a vehicle leaving through the facing connection: a
  branch connection has one attached connection, so a train coming in from a branch ignores it, and vehicles past the
  joint ignore it. Fix: ThrowSwitches sets each facing switch within two updates of driving plus 20 m ahead of the
  train's front, unless HasToLeaveThrough says another train has a vehicle leaving through it or gets there sooner. Such
  a train is ahead on the same line, so following keeps this one behind it and no hold is needed; ghosting past one
  would log WRONG SWITCH. Game logic is left running (same route, same result). WatchLostPath reports LOST for a
  self-driving train without a path for DeadlockWaitSeconds, since these trains were invisible. NOT fixed: how the two
  trains got nose to nose (failed plans each drive up to the end of what they hold, from both ends of a single-track
  section), and a train stranded the wrong way still needs help by hand. The user's temporary signal (placed wrong way
  to split a spline, deleted seconds later, far from here) is unlikely: the track count stayed 4929 from 01:21 to 02:29
  UTC, so no split in the hour before; a wrong-way signal only counts if a 30 s rebuild lands while it stands.
  Untested in game.
- 1.3.9 (SmartTrains session, 2026-11-05 13:07 local, log 19:07+ UTC, ~40 trains, 1.3.8 installed from SMR): the
  SmartTrains session forwarded "trains drive through each other at junctions" with 21 "can't stop short of ...
  booked at the same time" warnings. Those are planning conflicts only: the grant still gives a resource to one train
  at a time, the other brakes hard (forced braking). Real contacts: 19:19:12 (27 sweeps, MF train on track 2146360615,
  Copper Ingot train on 2146357810, crossing 83) and three deadlock pass-throughs of the water shuttles (19:21, 19:29,
  19:32). 19:19: MF stood 11 m before crossing 83 waiting for the Copper Ingot train (booked first, locked, clear in
  7 s), then got target 100 km/h at 19:19:05 while that train had stopped behind a queue with its tail on the
  crossing. CanEnter's "nobody else holds it" loop lets a followed train (GetRouteOrder > 0: its master's track is on
  Self's route, same exit) through without asking which side it occupies the resource from; at a merge its front is
  on Self's route while its rear cars are on the other branch in the joint or crossing zone, and GetFollowLimit's gap
  only counts vehicles on Self's path. Fix: HasVehicleOffRoute; a followed train with a vehicle in the zone on a track
  not on Self's route or under it blocks. Not proven that the 19:19 contact was this (no geometry in the log), but
  it is the only grant path that fits.
  Water shuttles 19:20: train A left Water SRC B for SNK B while B was docked at SNK B about to leave for SRC B, the
  same 10 tracks the other way: no way past each other, so each plan waited for the other's booking ("moves off in
  22719 s" is that, not a stay estimate), deadlock, pass-through. A dispatch problem; SmartTrains can now ask
  ExternalEstimateTravelSeconds / ExternalGetStationQueue / ExternalGetTroubledTrains. Separately, fully load/unload
  stops ignored DockForDuration in GetExpectedStay (B: expected 26.9 s, stayed 120.7 s at its "or 120 s" stop with no
  cargo to move); now max with "and", min with "or".
  User (same day): even before Auto Trains, trains queueing for a station would stand across the oncoming main line
  and deadlock. SIPP waits are allowed wherever the windows fit, tail over a junction included, and trains planned
  later queue behind that. Fix: Move rejects a wait longer than JunctionWaitSeconds (setting, 5 s) at a state whose
  body is on any joint or crossing resource (IsOnJunction: open resources with ClearAt past the stop), except at the
  start; counted as "waits across a junction" in failure lines. Risk: tight back-to-back switches may leave no legal
  waiting place, giving more failed plans; the setting can be raised.
  Hill help: 55 "stands though told to go" were mostly trains at their stop point with a creep target (target 4 km/h,
  throttle 0.00, ~1 m of room). bWants now needs State.Room (room to the stop point as last driven) >= 5 m.
  Untested in game.
- 1.3.9 (head-on pair, SmartTrains log 13:55 local, 20:16 UTC): the two push-pull water trains left opposite ends
  of their shared single track 4 s apart and stood nose to nose, both "waits for ? ... no way to its goal", STUCK at
  20:16:41/45, never DEADLOCK (the cycle needs BlockedBy and the failed plans name nobody: the block is noted on moving
  states the stand state doesn't see). Fix: after planning, a held-up train with no BlockedBy gets the first train with
  a vehicle on its route ahead of its body (or on a switch there) as BlockedBy (FindTrainInWay), so the pair is a
  cycle and gets passed through. Side effect: such waits are no longer "unnamed", so they leave STUCK; a train held by
  a parked train is named but no deadlock (the chain stops at an unmanaged train). Also ExternalCheckLeg for
  SmartTrains to hold a train in its station: a probe turn (Kind 3, bProbe, ranked last, never moved up) planned after
  every self-driving train, with all their bookings in scope and invisible to them; its bookings are replaced by the
  train's own standing/predicted turn next cycle, which comes before the self-driving trains. ExternalGetPlannedArrival
  for docked trains returned the old leg's PlanArrival (0): now PredictedArrival from the predicted-leg result.
- 1.3.10 (Detailed log): a 7-minute session with 38 trains wrote 1205 Auto Trains lines, about 390 "speeds up" and
  390 wait reasons. Those, brake samples, station stays and next legs, timetable changes, leg checks, forced braking,
  switches set for the game, plans finding no way, planning-order moves and non-crossing overlaps are Verbose now;
  the Detailed log setting sets LogAutoTrains to Verbose and starts the telemetry CSV (replacing /at log). Faults,
  hill help, reroutes, full brakes and the 60 s planner summary (which counts failed plans) stay at Log. Non-crossing
  overlaps are only logged at the first rebuild after the setting is on if that pair wasn't seen before.
- 1.4.1 (IB server log 2026-11-06 04:07-04:10 UTC, via the SmartTrains session): Amuminum Ingot RSC docked at
  Encased Unranium Cell RSC 1 for 220 s under "fully unload or 120 s" (the stop rule, into a nearly full platform: so the "or" time
  plus docking runs far past the min(stay, 120 s) estimate; SmartTrains' hold only withholds the next trip).
  Train (job 60, goal that station) stood 38 m before switch 578 with its body on crossing 336: its plans said 3 s, as
  an overdue docked train's departure was Now + OverdueDepartSeconds (1 s) every cycle, under JunctionWaitSeconds.
  Amuminum's way out crossed 336: DEADLOCK 04:09:15, passed through 04:10:36. Same cause: Motor RSC 1 waited 62-92 s
  behind Cable RSC docked 227 s at Grass Fields Crater Conc (Rubber SNK), on its route, and never rerouted (a 1-5 s
  wait never gains RerouteMinGain). Fix: overdue departure = Now + clamp(overdue, 1 s, 600 s). Open: a docked train
  with no predicted leg (SmartTrains writes the next job only as it leaves) books no way out, so a queue can still
  stand in it when the stay ends sooner than the overdue estimate.
- 1.4.1 (same server log, 03:11-04:57 UTC): 3 STALLED and ~40 "stands though told to go" lines, all with throttle 0
  and air or dynamic brake on, mostly on flat track (target 10-16 km/h, 6-16 target points). The 04:29 Train was a member of
  the 3-train deadlock reported a second before ("waits for Motor RSC 1 before the switch ..., 42 m ahead"), so Room
  (authority) passed HillStallRoom while the plan held it. Fix: bWants is false for a braking train (throttle <= 0, any
  brake) with a BlockedReason; a braking train without one gets no stall steps (STALLED still reported once).
  Baseline unchanged: ~1.8 "can't stop short" per minute (190 in 105 min, 39 trains), 7 deadlocks passed through.
- 1.4.1 detailed-log session (server 05:05-05:16 UTC, 45 trains): 0 deadlocks, STUCK, STALLED, LOST or crossing
  entries; 7 "can't stop short". 13 hill help lines: held trains creeping up to their stop in a queue (2 km/h, throttle
  0.04-0.07, flat) or braking down a 7-18 % slope, all with a named blocker in telemetry. bWants now also excludes a held
  train unless the slope pulls over HillStallShare of its traction. Planning cycles 226-497 ms on the worker, 49-99
  updates a minute waited for one. Telemetry rows are keyed by train name, and SmartTrains names repeat (several
  "ST: Nitrogen Gas: Jungle Spires Nitrogen SRC (2100) -> RockPow- Nitrogen SNK"), so rows of same-named trains mix.
- 1.4.2 (server log 06:38-08:13 UTC, AT 1.4.1 / ST 0.6.3): 13 deadlocks, 6 passed through, all at track 2147310803 and
  crossings 167/168 on the way into Aluminum Ingot RSC (13 trips through it in 15 min, at capacity). At 08:09:13 ranks
  29-41 stood nose to tail through switch 52, each "stays behind" the next 10 m ahead. The follow limit stops a train
  behind its leader's nearest vehicle wherever that is; the SIPP junction-wait rule doesn't cover it. Fix: in
  GetFollowLimit, if stopping behind the leader (with its braking when it moves away) would leave the body on a
  switch's fouling zone (GetJointFoulDistance either side of the joint) or a crossing zone ahead of the front, the limit
  is that zone's start, if the train can still stop StopDistance short of it. SmartTrains 0.6.4 adds QueueLimitSeconds
  (rejects trips queueing over 60 s at any stop) and keeps repeats out of queued stations.
- 1.4.3 (server log 16:04-18:07 UTC, AT 1.4.2 / ST 0.6.4, telemetry with train_id): the two push-pull water shuttles
  (both named "Train": BP_Train_C_2146978540 Water SRC A <-> SNK A, BP_Train_C_2147084676 Water SRC B <-> SNK B, 10
  tracks / 245 m legs sharing switch 514 and track 2147100206) stood each other off from 17:50 for 17+ min with no
  DEADLOCK line. One waited "where it stands" for the other (its plans alternated between "no way on past switch 514"
  and a locked booking on 514); the other, 21 m before 514, flapped every update between 2 claims (blocked: "booked
  first on switch 514 (locked)") and 10 claims (authority to its goal, empty BlockedReason), never moving off
  (0-1 km/h, 3 m in 13 min). The empty reason on alternate updates reset WaitingSeconds (waiting_s 0.0/0.3), so it
  never reached DeadlockWaitSeconds and LogDeadlocks never ran the chain or ghosted it through. Fix: a wait ends only
  after WaitEndFreeSeconds (3 s) let go without a break, or moving over PlannerWaitSpeed. Open: why the grant flaps
  (the shuttle that waits where it stands books 514 locked; the other is granted 514 on the updates its plan failed).
  The 16:05-16:08 Copper Sheet RSC 2 / R-Plates deadlock at the climb on track 2145780312 passed through after 60 s.
- 1.4.4 (same server logs): (1) The 16:08 deadlock at the climb (track 2145780312, 38 % with hill help) and the 16:00
  one by Rotor RSC 1 (tracks 2147216935/2144004608) formed the same way. The R-Plates train, docked at the top with its
  leg down booked, kept the Copper train at switch 147 until 16:04:48, when its plan failed on a third train (Iron
  Plate). A failed plan books nothing past where its train stands, so the next cycle the Copper train was granted the
  single stretch and stopped at the foot of the climb (climb wait), face to face. Also 11:01 and 14:17 in faults.log.
  Fix: a failed Moving plan adds bReserve bookings (Enter now, Clear never) on the route's tracks past its stand point
  up to ReserveAheadDistance (1 km), unless a train holds or is locked on one of them the other way. GapAt ignores
  them for the same exit; CanEnter ignores them for the same exit and for trains ranked before the owner (no mutual
  block between two failed trains); HoldsUp and FindCommittedConflict ignore them. (2) Switch 514: both water trains
  stood about 21 m short of it, inside its fouling zone (up to 42 m here: branches under SwitchClearanceMetres apart),
  so each one's joint pass had EnterAt 0 ("entering now"), was Locked, and was booked from now. Fix: standing
  (CollectPasses: Speed < StandingSpeed; SIPP: bStanding) with the front short of the switch point, the joint is
  entered at the switch point; accepted cost: a train through the switch may overlap the standing one's nose.
- 1.4.5 (server run 2026-11-06 21:30-23:34 UTC, AT 1.4.4 / ST 0.6.6): from 23:08:17 the Iron Ingot SRC C train
  (BP_Train_C_2147262886) stood 1 m short of switch 188's point (front on track 2145993630, 2.35 m), and a Coal
  train (BP_Train_C_2147143945) on the other branch 22 m short of it, for 25+ min with 10 trains queued behind. The
  Iron Ingot train's grant flapped every second (about 450 m / 25 claims, then 20-100 m); the last cut came at 32 km/h
  and forced braking stopped it inside the fouling zone. Its vehicle counted as on 188 (OccupiedJoints), so
  CollectPasses kept the joint pass at EnterAt <= 0 and Locked; but SIPP's Output still applied the 1.4.4 standing
  rule (bStanding, front short of the switch point) and put the joint at the switch point, which its failed plan
  never reached, so it booked nothing on 188. The Coal train's plan then took 188 and track 2146765859 first
  (committed), while CanEnter's holder check ("stands on switch 188") kept the Coal train back: the Iron Ingot train
  waited for the Coal train's booking, the Coal train for the Iron Ingot train standing there. The Iron Ingot train
  waited for "?", so no deadlock was found (STUCK warnings only). Fix: the standing rule applies only when the joint
  isn't in Train.Locked. Open: why the grant flapped; a lock on the joint doesn't lock the track after it.
  The water trains cycled normally (switch 514), and there were no head-on deadlocks or LogDeadlocks.
- 1.4.6 (server run 2026-11-07 00:52-01:47 UTC, AT 1.4.5 / ST 0.6.8, Detailed log): the switch 188 standoff was there
  from load to the end (Iron Ingot SRC C train "waits for ? before track 2146765859, 1 m ahead", 9-12 behind it).
  Rank 0 or not, the train had no booking on switch 188: the whole Coal queue booked 188 and 2146765859 from 3 s on.
  Cause: Build makes passes only over Out.Route = RouteTo(Final), and a failed plan's route ends at the step it
  stands on, so the joint after it (in Train.Locked: its vehicle counts as on it) never got a pass or a booking. The
  1.4.5 change (standing rule only when the joint isn't locked) never ran here; it stays, since it keeps a locked
  joint entered now once the plan's route reaches it. The same gap made 1.4.4's reservations a no-op: they took
  passes with Enter never, and a failed plan has none past its stand point (0 "reserved the other way" in 55 min of
  Detailed log, 28 trains). Fix: past a failed plan's route, Build adds the route steps whose joint or track is in
  Train.Locked (contiguous from the stand point) and makes passes there only for locked resources, entered now and
  clear never. The reservations (bReserve, ReserveAheadDistance) are removed. Also this run: 3 DEADLOCK cycles by
  Coated Plates RSC SNK (tracks 2147238907 / 2146785416), passed through.
- 1.4.7 (server run 2026-11-07 from 07:09 UTC, AT 1.4.6 / ST 0.6.8, Detailed log off until 07:14:55): the two water
  push-pull shuttles (BP_Train_C_2146978540 SNK B <-> SRC B, BP_Train_C_2147084676 SNK A <-> SRC A) share only track
  2147100206 and the merge switches at its ends; each has its own platforms. Both stood side by side at the SRC end,
  20 m from the merge (switch 531), after load. 07:13:12 DEADLOCK: rank 14 waited at switch 531 for rank 15's booking
  there (locked, enters in 10 s); rank 15 waited at track 2147100206 for rank 14's earlier planned booking. Rank 15's
  531 booking was locked though it stood 20 m short (SIPP enter time 10 s, so its front wasn't in the zone): the only
  rule left is CollectPasses' "held and within LockedWithin" (its booking on 2147100206 was held). A standing train
  can wait anywhere, so that rule now applies to moving trains only. 07:14:14 the deadlock was passed through with
  both trains ghosting at once: both ran onto 2147100206 together, the far merge switch was set for 2146978540
  (WRONG SWITCH 07:14:26), 2147084676 followed onto SNK B's branch, the game gave it SDLE_StationUnreachable (07:14:48
  LOST), it went unmanaged and 2146978540 waited behind it for good (not a cycle, so never passed through again).
  GhostThrough now ghosts one train per deadlock: the first whose blocker neither stands on nor holds the place it
  waits at (IsWayTaken), else the first. BlockedAt* are reset each grant and set for plan waits, so they're current.
  A new DEADLOCK now also logs each member's WAIT dump and whether its blocker stands on or holds the place.
- 1.4.8 (server run 2026-11-08 from 22:06 UTC, AT 1.4.7 / ST 0.7.5, Detailed log): "ST: Sulfur: Crater Lake Sulfur
  SRC (1200) -> RockPow- Sulfur SNK" stalled at 14 km/h on a 33.4 % climb (22:34:38, hill help x1.49), then stood 1 m
  short of track 2147217081 with "its plan has no slot there yet" (STUCK 22:35:07, a Coal train queued behind). The
  SIPP search uses Train.StartClimb (traction x HillHelpMax) only for the first move from standing (Step < 0, Pos <
  MinMove); every later move on the climb used Train.Climb (own traction), which can't climb 33 %, so every move up
  was a RejectedClimb and the plan failed. Fix: Out.Climb = StartClimb while HillBoost > 1 or the slope under the
  body pulls more than HillStartShare of its own traction (help lasts until over the climb). 22:36:11 a player sat in
  and switched autopilot off; UpdateHillHelp ended the help because bOn needs self-driving, and ApplyLocomotivePower
  applied the boost only to self-driving trains, so at x1.00 (2000 kN against 2240 kN of slope) it rolled back
  through the Coal and an Iron Plate train. Help now ends only over the climb or when switched off, and the boost
  applies whoever drives. Also: "ST: to Depot Sink 1/2" LOST with SDLE_StationUnreachableWithSignals. Disassembly of
  FRailroadGraphAStarFilter::IsTraversalAllowed (PDB public at section 1 + 0xb602f0): allowed if IgnoreSignals, or the
  connection has a facing signal, or it has no trailing signal; block validation isn't checked. So these are
  direction blocks. The LOST report now reruns FindPathSync with IgnoreSignals and lists the trailing-only signals on
  the path.
- 1.4.9: /at where and /at tp, so players can find what the log names (Satisfactory shows no coordinates). Compass:
  DefaultGame.ini [FGMapCompassSettings] mCompassCardinalDirections puts North at (0, -1) and East at (1, 0), so
  bearing = atan2(dx, -dy), and view yaw 0 (+X) is bearing 90. The marker is one per player, found again by its name
  "AT <player>" so it survives restarts without saved state. Its icon is copied from any existing map marker, else
  mDefaultStampIconID (656): the map marker icon IDs live in the cooked icon library, so this is a guess to check in
  game. /at tp uses ACharacter::TeleportTo on the server (encroachment check, 3 m above the place); untested on the
  dedicated server.
- 1.4.10: the Depot Sink 1/2 LOST was not a wrong signal: both depot station platforms were built backwards (the
  user found it, 2026-11-08). Arriving in the station's direction meant driving the main line against a correct
  one-way signal, so the game reported SDLE_StationUnreachableWithSignals and the signals-ignored search named that
  signal. The LOST text now names the backwards-station cause too.
- 1.4.11 (server telemetry-20261109-031621.csv, AT 1.4.9, Detailed log): the user saw trains take far too long to
  start again after waiting at a switch. Telemetry: once a train's blocker clears (blocked_by '?'), it reaches 5 km/h
  in about 1.6 s (median), so starting itself is fine. The delay was before that. The water shuttles (two "Train"s,
  BP_Train_C_2146978540 and _2147084676) stood 8 m before switch 545 at their two SRC platforms for 60+ s, each
  getting authority -1 and throttle ~0.2 for about a second, then authority 20 m again, roughly every planning round.
  The log repeats per round: one "waits for Train before the switch...: booked first on switch 545 (planned, enters
  in 2 s, clear in 9 s)", the other "...: holds switch 545", then "no way on past switch 545". Cause: rule mismatch.
  SIPP GapAt lets a train keep a resource it holds from its last grant (skips bookings unless locked or ahead on the
  route), and a train planned earlier doesn't see a later train's hold, so both plans go. CanEnter kept a held
  resource only if locked or unplanned, otherwise bookings in Enter order decided. So the holder lost the switch at
  grant time, the other then got it, and the next plan saw the roles swapped. Fix: CanEnter skips, for a resource held
  before, bookings that aren't locked and aren't of a train ahead on the route, as GapAt does.
- 1.4.15 (from the SmartTrains session, IB server 2026-11-11 07:12-08:10 UTC, AT 1.4.14 + ST 0.21.1,
  telemetry-20261111-071326.csv): ST parked idle trains on depot sidings by emptying the timetable and calling
  mAtcData.SetPath to a track connection. 27 sent, 2 arrived; the rest moved 21 % of the time with traffic_managed 0
  and the network fell to 11-25 % moving with 11 DEADLOCKs. RE (shipping DLL + PDB, AFGTrain::TickSelfDriving):
  mSelfDrivingData.State picks Idle/FollowPath/Docking/DockingCompleted. TickSelfDriving_Idle: no MU master power ->
  NoPower; timetable null or 0 stops -> NoTimeTable and returns; it goes to FollowPath only when it has a path, and finds
  one only for a timetable stop. So a set path with an empty timetable is never followed from Idle. FollowPath: with a
  timetable that has stops, a path whose Station differs from the stop's is cleared (back to Idle); with no stops it
  is followed as is. At the path's end it keeps following (no station, nothing stops it), so AT has to stop it.
  ExternalDriveTo: AT empties the timetable, routes from GetMultipleUnitMaster()->GetTrackPosition().GetForwardConnection()
  over the search graph (OneWay respected), FATRouter::BuildPath(route, nullptr) + ApplyPath, then
  GotoSelfDrivingState(SDLS_FollowPath) (private, exported; AATTrafficSubsystem is AFGTrain's friend).
  GetAuthorityDistance no longer returns -1 for authority to the goal when the goal is a drive goal, so the train
  stops the stop margin short of it. Planner: GoalDwell = never, no route search. UpdateDrive marks arrival (on the
  goal path, standing, within the stop margin + 10 m) and gives the path again every 5 s if the game dropped it.
- 1.4.16: depot drives worked on the IB server (1.4.15 + ST 0.22.0), e.g. "drive: ST: idle #3945 has arrived at the
  end of track 2147332497 (10 m short)"; the user wants them at the depot signal. UpdateAuthority uses
  GetDriveStopMargin (1 m, plus the foul distance at a switch) instead of GetStopMargin when the authority reaches the
  drive goal; arrival is within that margin + 5 m. The SIPP plan already stops at the goal node with no margin.
- 1.4.17: the user wants the front exactly at the depot signal: DriveGoalStopDistance 0 (foul distance kept at a
  switch). Braking ends within about a metre either way, so the front may stand slightly past the joint.
- 1.4.18 (IB 2026-11-11, AT 1.4.17 + ST 0.22.0, gridlock from ~14:00 UTC; logs in sfmod-b6's scratchpad, handoff from
  sfmod-b6). The WAIT dumps' "waits for ?" was misleading: LogWaitDump runs inside UpdatePlannedTraffic, before
  UpdateTraffic names the train standing in the way (FindTrainInWay), which is why there was never a STUCK report.
  Real chains: Sulfur -> Caterium (plan wait "5 s") -> Nitric Acid (booked first on switch 213, locked, "clear in
  1-2 s" for 5 h) -> Copper/Caterium 10 m ahead of it -> "ST: parked at Southern Forest Nitric Acid In 1" (not
  driven, standing in the station). The Nitric Acid train's plan drove its front to the end of the track the leader
  stood on (same-way following onto a never-clearing booking is allowed in GapAt, and nothing stops a plan inside its
  own front track), so its tail booking on switch 213 cleared in seconds; the Caterium/Sulfur pair kept replanning
  and their cycle came and went (>10 s gaps), so GhostThrough never reached GhostAfterSeconds. Fixes: IsHeldForGood
  (standing within FollowStuckDistance of a leader that is not driven and not docked, or whose plan stands it where it
  is with an open departure) -> MinDepart = never (SIPP Expand returns for a never departure; no route search); the
  grant names that leader when nothing else is named; StayFits notes LoBy (a same-way train at the goal for longer than
  the stay); LogDeadlocks reports BLOCKED (waiting >= DeadlockWaitSeconds for a train that is not driven, not docked,
  not self-driving). The 13:59 Crater Lakes pass-through came from a parked (not driven) train standing on a track the
  coal train couldn't stop short of any more; the collision itself can't be planned away once a train stops being
  driven in the way of a committed one (SmartTrains must not switch autopilot off before arrival).
- 1.5.0 (consolidation, 2026-11-14; from a from-scratch design compared with the code, not from a log). The model:
  ownership = occupied + granted ahead, exclusive (a same-way follower shares behind its leader). Planner input: Locked
  = occupied, front in a zone, or owned while moving (was: also anything unowned within the full-brake distance, and
  held only within that distance + stop distance); Held = owned while standing (releasable: the plan-wait cut in
  GrantFromPlan gives it up; this is what keeps the 1.4.7 merge deadlock away, where a standing train kept a switch
  while waiting for the train that needed it). Why unowned-within-braking was dropped: ApplyAuthority full-brakes and
  force-brakes to the end of authority, so a train never enters what it doesn't own; locking it claimed otherwise and
  produced the "can't stop short ... booked at the same time" conflicts, which 1.4.14 patched with a reorder. Why a
  moving train's whole grant is locked: the grant never let another train into it anyway (physical holder test), so
  plans that fitted in ahead of it were fiction ("moves off in 5 s" for hours). StartPlanCycle stamps current
  ownership onto the copied bookings, so trains planned before the owner see it (was: flags from the last cycle).
  CanEnter: kept if granted before (except behind a train ahead on its route); else earliest booking first; then the
  physical owner test. No locked-vs-locked precedence, no bKeeps. FindCommittedConflict stays as a check only (logs
  CHECK FAILED), its reorder is gone. LogDeadlocks: cycles as before; STUCK and BLOCKED from one root walk. Blocker
  naming (held-behind, FindTrainInWay) moved into GrantFromPlan so WAIT dumps and reports see it. GetRouteOrder is
  FrontIndexOn; ShortestWay serves FindDriveRoute and ExternalEstimateTravelSeconds. Not changed (candidates): the
  follow-leader layer beside the bookings, the planner's track-end-only positions (queues inside a track), and the
  several junction/climb rules.
- 1.6.0 (joint VM runs 1-3, 2026-11-14, IB save of 03:57 UTC; AT 1.5.1 logged both sides of each CHECK FAILED). Of
  168 CHECK FAILED in run 3, 88+ were "same way": the follower's pass on a track it owns entered after the leader but
  cleared before it (leader 0-85 s, follower 15-71 s), i.e. a plan overtaking a train ahead on one track. Cause:
  Expand added no gap check (News) for resources in Train.Locked (tracks, the joint at the node, crossing zones), on
  the idea that what a train owns nobody else has; but the grant lets a same-way follower share the track behind its
  leader, so the leader's booking there was never seen and ClearLo (clear after it) never applied. The exemption also
  stood in for the missing stop inside a track: without it a follower's plan could only wait at the track end before
  the leader's track, and the plan-wait cut would keep it from closing up. The rest were the check's own clash test:
  "other way" flagged any booking clearing after this pass entered even with disjoint windows (0.3-2.8 s vs
  74.7-79.3 s), and "same way" flagged a train going first by more than a headway on a resource it owns.
  Change: owned resources go through GapAt like any other; on a resource the train owns only locked bookings of other
  trains count (a leader sharing it, or one to wait out); both on it when the plan starts: same way = behind it (clear
  after it), another way = no wait helps, not a clash. FATSippTrain.BehindAt (FillSippTrain: GetGapToVehicles to a
  standing train ahead on its route, minus the stop distance) adds one stop move inside a track on the fixed route, so
  plans queue behind a standing leader and the grant's plan-wait cut lands there. FindCommittedConflict now runs GapAt
  on each owned pass of the planned route instead of its own test. Candidate after testing: IsHeldForGood (1.4.18) was
  the stand-in for the missing ClearLo on the front track and may be redundant now.
- 1.6.1 (joint VM runs 4/5, emptied baseline, ST 0.33.3, ~31 trains driving): 1.6.0 vs 1.5.1 cut waiting for traffic
  93 -> 69 train-min and CHECK FAILED 182 -> 0, but full brakes went 23 -> 250 (240 of them <3 s after a failed plan),
  crossing entries 4 -> 10, failed plans 1439 -> 5315. On owned track 1.6.0 let GapAt raise clashes (same-way entry
  inside the headway, another way, a leader's never-clearing booking): a moving train then had no move left, its plan
  stood it "where it stands", and the plan-wait cut took its authority. A failed plan books never-clears, which
  failed the plans behind it in turn. Rule now: what a train owns it may enter; on it only a locked same-way booking
  ahead counts, as ClearLo (clear after it), and only when its clear time is known. The "both on it" case of 1.6.0
  is covered by that and removed. The check reports a ClearLo miss, or a locked booking another way at an overlapping
  time on something the train owns (two trains granted one place).
- 1.6.2 (run 6, AT 1.6.1): full brakes rose further (347 vs 23 in run 4), train-km 1143 -> 1056; most full brakes now
  followed plan waits at a track end for a named train (184 of 347), not failed plans. ClearLo from a moving leader
  on a shared owned track uses that leader's predicted clear time, which slips each cycle; the follower's plan kept
  placing a wait at a track end it could only reach by forced braking, and the plan-wait cut enforced it. 1.5.1 left
  moving leaders to the follow layer (GetFollowLimit, smooth braking to the leader's vehicles), which drove better.
  The case that needed the rule is a leader standing on the shared track (run 3: docked 0-85 s). Rule now: on owned
  track only a locked same-way booking of a train that stands (FATSippTrain.bStanding) with a known clear time gives
  ClearLo. Runs 4-6 for reference: deadlock reports 19 / 6 / 2, waiting for traffic 92.7 / 68.8 / 77.9 train-min;
  run-to-run noise is not measured yet.
- 1.6.3 (run 7, AT 1.6.2): full brakes back to normal (21), but waiting for traffic 250 train-min (run 4: 93),
  train-km 922, 9 STUCK reports. One top-ranked train (#3945) stood before crossing 281 for most of the run with up to 16
  behind it; #6341 stood in the queue to No Man's Land Sulfur In 1, 10 m behind the train ahead, with its body on
  crossing 281 (booked locked "clear in 10 s" for 300+ s). The 1.6.0 BehindAt stop didn't avoid switches and crossings
  as following does (GetFollowLimit's JunctionBefore). Now one GetJunctionUnder serves both: BehindAt moves back to
  before the first switch fouling zone or crossing zone the body would stand on.
- 1.6.3 result (joint VM runs 8-10, emptied baseline, ST 0.33.3; series notes in D:\SFMod\TestEnv\JOINT-RUNS-2026-11-14.md):
  run 8 repeated run 4 (both 1.5.1) to measure noise: train-km within ~2 %, waiting for traffic ~+-20 %, deadlock
  report lines 19 vs 3. 1.6.3 (runs 9, 10) vs 1.5.1 (runs 4, 8): train-km 1226/1210 vs 1143/1166, waiting for traffic
  26.2/43.3 vs 92.7/63.6 train-min, full brakes 34/31 vs 23/37, crossing entries 2/3 vs 4/5, deadlock lines 1/0 vs
  19/3, failed plans 844/1079 vs 1439/1377. Left for the grant: CHECK FAILED "given to it too, another way" (a switch
  or crossing owned ahead while another train is on it another way, overlaps from a fraction of a second to ~25 s) and
  "was granted crossing ... while ... holds it" for two trains on one line where one route loops back over the crossing.
- 1.6.5 (run 11, AT 1.6.4 detail): the "given to it too, another way" CHECK cases were merges and same-route queues:
  e.g. #3558 holding switch 75 at 14 km/h while #3233 (on it, holding it, 3 km/h) had merged ahead onto #3558's line;
  CanEnter lets a follower share a switch or crossing with a train ahead on its route when none of the leader's
  vehicles there is off the follower's route (IsFollowed + HasVehicleOffRoute), and following keeps them apart. The
  check now skips bookings of trains in FATSippTrain.First (the same "ahead on its route" test as IsFollowed).
- 1.6.6: IndexRoute keeps a place's first index on the route (FindOrAdd), but ApplyPlan filled PlanTrackEnter /
  PlanJointEnter / PlanCrossingEnter with TMap::Add, so on a route over the same place twice the grant read the later
  pass's time (and its locked flag) for the near one; an open near pass was skipped, letting a far one stand in. Seen
  in this save: run 9's crossing 320 on Steel Ingot's route at step 14 after passing it; run 11's 20-min gridlock had
  #4534 waiting before crossing 329 with its booking there "missing" and its body on crossing 320, with every plan
  behind it failing at crossing 320. Now the first pass per place wins, open or not (unproven as the gridlock's cause).
- 1.6.7 (runs 11 and 14 jammed, 9/10/12/13 didn't): both jams start at one train stuck 20+ min before a switch or
  crossing nobody books ("its plan has no slot there yet", booking "missing"), its plan failing "no way to its
  goal" with no blocker and no rejected moves, up to 27 trains behind it, not a cycle. Run 14: switch 553 before track
  2136230838, after another train passed through it at 23:28 UTC. The 2136... tracks are in the network copy (trains
  drive them in every run). The failure line now says which case it is (MinDepart never from IsHeldForGood, route past
  the network copy, search limit, or the route step it got no further than).
- 1.6.8 (run 15, AT 1.6.7): the jam's root was starved, not blocked: its plan failed every few seconds behind a different
  train at track 2146731141 (Heavy Oil, Stator, Sulfur, two Caterium trains) while it stood before crossing 314; "moved
  up after a failed plan" stayed 0 (since 1.5.0 only blocks by plan rank reorder, and owners' locked bookings aren't
  by rank). The WAIT dump listed only crossing 314 (where the grant stops), so the bookings at the plan's failure place
  were never logged; FATTrafficTrain.PlanBlocked* keeps that place and LogWaitDump lists its bookings too.
- 1.6.9 (run 17, AT 1.6.8 + ST 0.34.1): the jam was a stable 3-train cycle 01:27-01:37 UTC: Copper (-> Southern Forest
  Alclad) waits for Heavy Oil (grant), Heavy Oil for Sulfur #3826 (grant), #3826 for Copper only in its plan ("no way
  on past crossing 326 for Copper", alternating with "no way to its goal: no move on from route step -1" and tail
  windows missed). The grant called #3826 "waits for ?: its plan has no slot there yet" because PlanWaitFor came only
  from Result.WaitFor, so LogDeadlocks saw a STUCK root, never the cycle, and no pass-through came. PlanWaitFor now
  falls back to Result.BlockedBy for a failed plan, and keeps the last one named while the plan keeps failing with
  none. Runs 11/14/15 likely the same (roots "no slot there yet", nobody named).
- 1.7.0 (runs 18-20, AT 1.6.9 + ST 0.34.1, emptied baseline): with JunctionWaitSeconds 5 the crossing cluster 314-331
  jammed in 4 of 5 runs (cycles visible since 1.6.9 but forming and dissolving faster than GhostAfterSeconds); with 0
  (VM config only) runs 19 and 20 didn't jam (waiting 30 / 99 train-min; run 20 had 12 deadlock reports, 8 passed through). The 1.3.9 rule allowed waits up to JunctionWaitSeconds with the body on
  a joint's fouling zone or a crossing zone, measured by plan times that slip each cycle, so trains stood on junctions
  for minutes. Now: no wait at all there (Leave > Earliest with IsOnJunction is rejected; as before not at the start
  state, where the train already stands). The setting is gone.

## 1.7.1: Mods menu settings on a dedicated server

SML configurations are per machine and never replicate. A client's Mods menu writes the client's own
`Configs/AutoTrains.cfg`; the dedicated server reads only its own, so before 1.7.1 every Mods menu change made while
connected to a server was silently ignored (seen on the IB server: top speed and acceleration did nothing).
`AATClientSettingsSubsystem` (SpawnOnClient) reads the local values every 0.5 s and, 2 s after the last edit, sends the
changed keys through `UATRemoteCallObject::Server_SetSettings`. The server checks the sender with
`AATChatCommand::MayChangeWorld` (same rule as `/at set`), writes each with `UATConfig::Write` and broadcasts the result.
Same pattern as Better Movement's `UBMRemoteCallObject`. The client only snapshots on join, so values that differ from
the server's are not pushed until the admin changes them. Log lines: `Settings: sending N Mods menu changes` (client),
`Settings: Mods menu of <player>: <key> <value>: <result>` (server).

## 1.7.2: held for good, but a switch before the leader

IB 2026-11-16 20:31-20:58 UTC (AT 1.7.0): a Silica/HOR/Rubber train to No Man's Land Heavy Oil Residue Out 1 stood 13 m
before switch 103 (track 2144913005 behind it, 2144913006 next) for 25 min with Coal and Sulfur trains queued behind.
A train ST had parked at the one-platform station "Turbofuel- Sulfur SNK" stood with its tail on 2144913006 (same spot
reported 2026-11-12). The double main line next to it was free. Its plan read "no slot there yet", arrival unknown, and
no reroute was logged after 20:25 (the 20:25 one put it on the station route while the station was still free).
`IsHeldForGood` found the parked train within `FollowStuckDistance` and said held: that sets `MinDepart` to never and
`bSearch` to false, so the train neither moved nor searched. Now a facing switch (route step exit with more than one
connection) between the front and the leader means not held; the search then finds the way round (a plan that never
arrives takes any route found). Route searches that find nothing for a failed/never plan are now logged (Verbose,
30 s per train): before, the log couldn't show whether a search ran.

## 1.7.3: blame the train in the way for good

Same IB jam as 1.7.2: the BLOCKED report of the train before switch 103 named a different far-away train each minute
("parked at Grass Fields AI Limiter Out 1", "to Grass Fields Crystal Oscillator Out 1", ...). Switch 103 splits the
main line from the station branch, so every main-line train books it; the branch is too short to stand in between
(junction rule), so the only move on runs into the parked train's track (booking that never clears). Both `GapAt`
(several clashing bookings on one resource) and `NoteBlock` (several resources of one move) kept the last booking
checked, so a passing main-line train got the blame. `GapAt` now blames the clash with the latest retry, and
`NoteBlock` keeps a never-clearing block (`IsNever(Retry)`) over later ones. A failed plan's `WaitFor`/`BlockedBy`,
`PlanWaitFor` and so the deadlock walk now name the parked train.

## 1.7.5: reach behind a train that stands for good

VM pair 14 emptied (ST 0.36.3, AT 1.7.3, 2026-11-17, first DEADLOCK 15:32:03 UTC, never cleared, 29 of 36 trains
standing by the end). Cycle at Grass Fields Copper Ingot Out 1: F (Copper Ingot to Dune Desert Circuit Board In 1)
stood 6 m before crossing 345 with a failed plan from 15:29; E stood 10 m behind F, C 10 m behind E with its tail on
track 2136180593. C's locked booking there read "clear in 2 s": `IsHeldForGood` only counted a leader whose wait was
within `StandHereDistance` (1 m) of its front, so F (6 m) wasn't stuck, E and C planned as if they could move (the
same-way rule in `GapAt` lets a follower enter a standing leader's resources a headway after it), and their tails
"cleared" what they stood on. D and then B planned past crossing 345 onto 2136180593 on that, stood behind C with B
across crossing 345, and F could never get its slot there. The 1.7.2 switch exception had the same effect whenever a
switch lay in the gap: `MinDepart` back to now, so the plan on the current route ran through the leader.

Now: `GetStandRoom` says how far a standing train still gets when it stands for good (0 not driven; its plan's wait
distance when that plan has no departure, any distance). `FillSippTrain` sets `HeldAt` = gap to such a train ahead on
the route + its room (the least over such trains), `HeldBy`
its slot. In `FPlanner::Move` a move on the current route whose end (or
the point where it turns off the route) lies past `max(HeldAt, ForcedReach)` is left out and noted as blocked for
good by `HeldBy`; states carry `bOffRoute` so a searched way that turns off before the reach goes on freely. The plan
then stands short of the reach for good (bookings never clear), its `WaitFor` is the leader, and the next train back
sees it as standing for good in turn. `MinDepart` is now always now for driven trains, searches are no longer
switched off for held trains (a capped search with no turn-off ends in a few states), and the switch exception and
`StandHereDistance` are gone. `IsHeldForGood` (naming only) is gap + room under `FollowStuckDistance`.

## 1.8.0: priority adjustment across cycles; a failed standing train stays

IB log 2026-11-22 23:47 to 2026-11-23 22:20 UTC (AT 1.7.6 + SmartTrains 0.36.7, 40 trains). A gridlock started at
20:29:35 UTC with 3 trains, grew to 17 (cycle report 22:00:00) and 33 standing trains (waits up to 5,564 s), and
never cleared; the server was restarted at 22:20. GhostThrough at 22:01:00 freed one train, but most edges of the
cycle were plan waits ("its plan has no slot there yet", "neither stands on nor holds the place"), so the same
cycle was reported again 38 s later.

Cause: `RetrySeconds = UpdateIntervalSeconds * 0.5` (0.125 s) against cycles of 260-1,030 ms (hourly means). The
retry check ran after the first full pass, so the budget was always spent: 2,569 "planning retry limit reached", 2,319
with 0 retries. At the limit the reorder was dropped (`RetryLimited` only logged), so the next cycle had the same
order and the same failure; the failed train stood for good at its furthest stop and later plans went around that.
About 35 plans failed per minute in normal running.

1.8.0:
- `ATSipp::Run` plans the turns once. The first failed train that may move up (the same rules as before:
  `bBlockedByRank`, not before a train in its `First` set or one between, not back before one in `MovedAheadOf`)
  is added to `Reordered`; `ApplyPlanCycle` sets its `LegStart` just before the other's, so `RankTrains` plans it
  first from the next cycle on. One move per cycle; `MaxRetries`, `RetrySeconds`, `RetryLimited` and the
  PlanRetries setting are gone. The move is logged (`is planned before ... from now on`, now at Log level).
- `FPlanner::Plan`: a failed plan of a standing train stands at state 0 (where it is) when `StandsClear`: no switch
  or crossing under the body (`bFrontOnJunction` from `GetJunctionUnder(Train, State, 0)` on the game thread, joint
  and crossing resources in `Tail`). Otherwise as before: the furthest stop clear of switches and crossings, else the
  furthest stop. A moving train keeps the old rule (it can't stop at once, and its failures are often for one cycle).

Watch on the next runs: `planner: ... is planned before`, `trains moved up after a failed plan` in the summary, the
failed count, DEADLOCK and `passed through` lines, waits over 300 s in WAIT dumps.

## 3.5.10: the safeguard's clock counts only a hold-up by a train on the move

IB server, 2026-12-18 03:20 to 05:55 UTC (AT 3.5.8, 88 trains, about 64 driving): 1,469 `PASSED THROUGH` lines, 450 to
620 an hour, as on 2026-12-10 (about 600). In 908 of 1,049 the passing train's own plan reached its goal. Planner cycles
took 1,351 ms each on IB (`planner: last 60 s`).

- `PassHeldTrains` skips a blocker that is docked, standing or driving off, but `StandGo` (when the count starts) was set
  once, when the train first stood. A train queued behind a docked train (held in place, "planned as standing until it
  isn't", so no planned departure) had its count run the whole time the other was docked; when that one pulled out and
  crossed the junction slowly, the queued train was already past the limit and passed through it at once. Example:
  `#9337` behind `#0686` docked 27 s at Rocky Desert Quartz Crystal In 1, passed through it 10 s after it left ("after
  standing 31 s, 31 s past its plan").
- 128 of the 688 passes naming a blocker came within the passing train's stand of its blocker leaving a station.
- Now the count starts again at every update where the blocker is docked, standing or driving off (`StandGo` is at least
  now), so it measures only time held up by a train on the move that isn't driving off ahead.

## 3.5.6 to 3.5.8: no pass-through behind a leader driving off

ModTestKit scenario Trains/st_issue8b_shared_two_consumers on the D: server (AT 3.5.5, SmartTrains 0.92.5, 2026-12-17,
log kept in TestEnv/reports/Trains/st_issue8b_shared_two_consumers-20261217-023733-logs): five `PASSED THROUGH` lines
in 10 minutes, all the same pair at one place. A 2-car train queued behind a 6-car train docked at a 2-platform
station. When the 6-car train left, it stood a few seconds with `its plan has no slot there yet` and then pulled out
slowly. The 2-car train's plan had it move off 2 s after the leader, so it stood 5 s past its plan and passed through
the leader driving away from it.

- `PassHeldTrains` also skips a train whose blocker drives off with a vehicle on its path ahead
  (`GetGapToVehicles` >= 0) and isn't coming towards it (`GetRouteOrder` not -1). A passing train only keeps its
  distance behind a moving train ahead (3.1.0), so the pass gained nothing and logged a violation. A leader that stalls drops below `PassMovingSpeed` and counts as standing: the queue rule and
  `LogDeadlocks` handle it as before.
- 3.5.6 tested `LeadersMovingAway` instead, which holds only leaders sharing a track this train was granted. A train
  refused short of the leader's track shares none, so the rerun still had 3 such passes at the station. 3.5.7 used
  the route order, which is 0 here: the queued train's route ends at that station and the leaving train's lead
  locomotive is already past its end (5 passes in the rerun). 3.5.8 tests the vehicles on the path.
- Not changed, worth a look: `TrackDocking` drops a train's predicted departure plan when it undocks, so 31 of 33
  departures in that run logged `no slot there yet` at the undock. Corrected later: that wait lasts until the next
  cycle (about 4 a second, 70 ms each) and is never logged again for the train; the "0-7 s" came from 5 s samples
  and doesn't measure it. Within 4 s of undocking, departing trains then logged plan waits (`its plan moves off in
  2 s`, 8 of 33 in #8b) and crossings booked first by another train. Those may be plain traffic, or the order change
  below; 3.5.9 measures them.
- The order change at undock: a docked train's predicted departure is planned before every moving train
  (`StartPlanCycle`, turn kind 1 before 2); once undocked it is a moving train whose leg starts now, so `RankTrains`
  plans it after every train already on the move. If 3.5.9's departure lines name such trains, that is the fix to
  make.

Result on 3.5.8 (same scenarios, 2026-12-17 06:41-07:20 CST): st_issue8b 1 pass (was 4-5), st_issue8 2 (was 3),
loop_busy 0; all three PASS. What's left: a pass during the first minutes, before SmartTrains manages the trains
(`Two 1` behind `Six 2`, plan fails), and one wait for a junction group whose holder, just undocked, had `no slot
there yet`. That holder had undocked within the same cycle (see the correction above).

3.5.9 adds the measure: `planner: departures, last 60 s: N trains pulled out; stood after undocking median, p90,
longest`, and `planner: <train> pulled out of <station> N s after undocking; last held by: <reason>` for any that
stood a second or more.

Watch: `PASSED THROUGH` lines naming a train ahead on the same route (should be none), and trains queued behind a
departing train standing longer than before.

## 3.5.5: new track taken into the conflict model as soon as a route uses it

Found by the Trains session's ModTestKit scenario on the D: server (AT 3.5.4, clean mod set): a script built a
one-way oval with 2 stations and 2 trains within a second and turned self-driving on. Both trains stood 20+ s
(self-driving error LongWaitAtSignal, then "STUCK ... has waited 20 s with no train to wait for"); the planner said
"no way to its goal: its route runs past the network copy". The conflict model (and with it the planner's network
copy) was rebuilt only 30 s later, when the TrackRefreshSeconds fingerprint check came round; then both trains ran.

`mConflictsStale` was meant to be set when a lookup found the model out of date, but only the clearance setting set
it. `FillSippTrain` now sets it when a route step's exit is a live connection the copy lacks, so the
ConflictRebuildMinSeconds-gated rebuild runs on the next update. A null exit (track dismantled) doesn't set it, so a
stale route can't make it rebuild every 2 s; the fingerprint check still covers dismantling. Tracks without both
connections are left out of the copy, but no route runs through those, so the flag can't stay set for good.

D: result (Trains session, same oval, 3.5.5, two runs): "conflict model rebuilt: 28 tracks" came 0.26 s and 0.27 s
after the first "runs past the network copy"; no STUCK warning, no self-driving error. Scenario
Trains/loop_freight_frozen passed: 4 docks per train in 4 min.

## 3.5.4: two trains derailed on a world load; pass-through on from the first frame

IB on 3.5.3 (since the 04:37 UTC 12-13 start): the user saw "Train Derailed" in the roundabout. Two trains, #4849
(Silica, Copper Ingot, Caterium Ingot, Circuit Board) and #4590 (Heavy Oil Residue at the time), were reported
DERAILED "not driven at 0 km/h on no track" at 04:38:28 UTC 12-13 and again at the 00:02 UTC 12-14 session reboot.
"No track" means no earlier update had seen them: they were already derailed at the first update after the world
loaded. Nothing logged a derailment while trains ran (faults logs since 12-11). In the 18 h between, both stood in
the ring with SDLE_NoPower, not driven, and the trains behind waited on them (IDLE 67,233 s at 23:29 UTC).

At the 04:25 UTC shutdown (3.5.1-era build) #4849 and #4590 were in a deadlock with each other and being passed
through, i.e. inside each other. Trains in the game collide and can derail (`AFGRailroadVehicle::OnCollided`,
`isDerailed`). Auto Trains lets trains through each other with a hook on `SweepRailroadPositions`, but `GPhaseThrough`
was false from `EndPlay` until the subsystem's first `Tick` ran `ApplySettings`. Trains that tick before that in the
first frame, and move, collide. On D: the jammed save never derailed: all its stacked trains stood still at load.

Change: `BeginPlay` reads the settings and sets `GPhaseThrough`, so trains pass through each other from the first
frame. A derailment first seen at load is now logged as "already derailed when traffic control first saw it". Derailed
trains stay derailed; a player re-rails them by hand.

## 3.5.3: trains lapping the roundabout; switches held for trains that never move

A/B on the D: server with the jammed IB save and "Unjam when the world loads" on (as IB has it), 40 minutes each:
3.5.1 (01:18-02:00 UTC 12-13) and 3.5.2 (02:06-02:47). Neither cleared the ring: 3.5.1 had 48-69 trains standing there,
3.5.2 42-57, with the oldest standing since a minute after load in both. 3.5.2 removed the unnamed waits (14,219 "waits
for ?" lines in 3.5.1, 137 in 3.5.2) and its safeguard fired all through the run (DEADLOCK 1,319, PASSED THROUGH 327,
about 40 a minute), yet trains didn't leave. The world-load unjam (60 s) ended with 24 (3.5.1) and 25 (3.5.2) trains
still inside another: a 71-train stack can't come apart in 60 s.

Why passed-through trains didn't leave: the last two minutes of telemetry show the trains that moved driving round the
ring's eight-piece loop (2146535794, 795, 808, 809, 802, 803, 798, 799) at 73 km/h, up to 12 laps in 115 s (3.5.1: four
trains, 7-12 laps; 3.5.2: eight trains, 2-12 laps). Each passed its exit with the switch set for a stacked train
(WRONG SWITCH at the ends of 2146535794, 795 and 802, 177 times in 3.5.2, 145 in 3.5.1, logged once per train and
switch). `HasToLeaveThrough` held a switch for any train with a vehicle on the track before it whose route goes through
it, moving or not; a train stacked there for good held its exit for good, and every train that got moving went round
again.

Change: a train whose front hasn't reached a switch holds it only while it moves (at least the hill stand speed) and
its front is nearer the switch than the other train's. A train across the joint (a vehicle on the track before it and
on, or routed onto, a track after it) still holds it. A standing train gets its switch set when it moves again, like
any train ahead of a switch.

Result on D: (same save and setting, 03:08-03:49 UTC 12-13): trains standing in the ring fell from 35 (ten minutes
in) to 7 at the end, no train lapped it, and ST dockings were 216 (3.5.1: 78, 3.5.2: 81; 76 in the busiest ten
minutes). Left: four trains on 2146535808 stood the whole run, inside each other since the 60 s load unjam ended
(34 ended "still inside another train"). WRONG SWITCH rose to 376, mostly in the first 20 minutes and at the ring's
three exits, with no LOST path; trains now reach the switches far more often.

## 3.5.2: the unjam that refilled the ring; the waits 3.5.1 still left unnamed

Tests of 3.5.1 on the D: server with the jammed IB save (`jam-ib-2026-12-12.sav`, 22:58 UTC), 40 minutes each on 3.5.0
and 3.5.1, no unjam: neither cleared the ring (3.5.0: 37-65 trains standing there; 3.5.1: 26-64). The save was already
physically stacked: in the last telemetry sample 71 trains had their fronts on the ring, up to 23 on one 12 m piece
within a few metres of each other. Trains don't collide in the game, so only Auto Trains keeps them apart, and a
stack never comes apart by planning: each train's booking where it stands is locked and in every other's way.

Where the stack came from (the IB FactoryGame.log since 21:34 UTC): `/at unjam 600` at 21:36:58 ended at 21:47:03,
and 35 trains ended their phasing "still inside another train" (411 unjam ghosts ended then). Every train in the ring
at 22:54 had stood for about 3,980 s, so since 21:48:20, a minute after the window: the unjam refilled the ring. Unjam
phased every held-up train until the window's end (`GhostLeft` unlimited), so for ten minutes held-up trains drove on
through whatever stood ahead, and queues (the ring's exits) piled up inside each other. From 22:10 to the restart at
00:02 UTC there was not one DEADLOCK, STUCK, IDLE or pass-through line, with about 6,000 CHECK FAILED lines every 10
minutes: the train the others queued behind waited "for ?" with its departure moving away (241,577 s at 22:54), so
the stall walk saw no ring, and 3.5.0 had no rule for it. The world-load unjam at 00:02 (60 s) ended with 32 trains
inside another.

The "?" was still there in 3.5.1 (11,151 such lines in the 3.5.1 run): it came from the departure floor of
`SearchLeavingLater`, not from `Move`'s next-window path that 3.5.1 named. A standing train that can't wait where a move
doesn't fit searches again leaving at the first time a move found would fit (`NoteLater`); that floor is the wait
where it stands, and it named nobody. The heads' floors rose together (4,481/4,501/4,448 s at 00:37 UTC, 9,941/9,943/
9,940 s two minutes later).

Changes:
- `NoteLater` keeps the train whose booking set the later departure (`LaterBy`), the search keeps it with the floor
  (`DepartBy`), and the first move's wait names it. Waits behind each other now form a ring the deadlock safeguard
  sees.
- Unjam phases a held-up train like any pass-through: on until it has driven its length and 300 m and is clear of
  other trains and junctions (or 2 minutes, then at most 1 more while not clear), not until the window ends; while the
  window lasts, a train held up again phases again. The end line reads "has passed through what was in its way
  (unjam)".
- Whether a passing train is still inside another is checked in the world (vehicle centres closer along the way than
  their half lengths together, and less than 2 m apart across it), not by track piece: on the ring's 12 m pieces a
  16 m vehicle's centre is often on another piece than the vehicle it overlaps.
- The sims gained a small roundabout (`Roundabout.SmallRingFour`/`SmallRingSix`: a 225 m one-way ring of 25 m pieces,
  three arms with two through stations each, 78.5 m trains); both flowed on 3.5.1 already (129 and 146 legs an hour).

## 3.5.1: a roundabout that filled and stayed full; the WAIT log flood

The IB server on 3.5.0 + SmartTrains 0.92.0, 2026-12-11 21:18 UTC to 12-12 22:58 UTC (88 trains). The first four hours
were healthy (DEADLOCK 4-56 lines an hour, CHECK FAILED about 20 an hour). From 12-12 00:57 UTC one roundabout filled
and never cleared: ring tracks 2146535794-809 (built together), switches 564/565/569/572/573/575, crossings 381/383,
exits onto tracks 2146487009, 2146504586 and 2146521055. At 21:29 UTC 71 trains stood, about 60 of them in or at the
ring, the oldest for 72,173 s; most were held in place ("plan none, held in place") behind the train ahead. The three
switches 565/569/575 had 53,000 of the day's 69,700 CHECK FAILED lines. `/at unjam 600` (21:36 UTC) emptied the ring;
it was full again an hour after the window ended.

What held the ring: the trains at the head of each queue stood with their fronts in the exit switches' zones (their
passes there locked) and waited "for ? at the end of track 2146487009". Their plans' departure moved away about 70
times faster than the clock (738 s at 01:15 UTC, 537,303 s at 21:36): two standing trains whose locked bookings are
each in the other's way each planned into "the window after" the other's booking, every cycle, so each pushed the
other later. The SIPP wait that came from that path (`Move`: the tail can't clear before the next booking, so leave
for the window after it) named no train (`Cause` was set only by `GapAt` and the early-clear check), so:

- the wait read "waits for ?", the stall walk saw no chain past it, and the head was logged as STUCK (no train to wait
  for), which only asks for a reroute;
- the deadlock safeguard passes through only a ring of named waits or a train held by a parked or idle one, so nothing
  ever moved the heads, and the held trains behind them (booked where they stand until never) stayed.

Changes:
- `Move` names the train whose booking a next-window wait is behind (`NextBy`, the gap's `HiBy`), so two heads waiting
  on each other are a ring the deadlock detector sees and the safeguard passes one through (as any other deadlock).
- A STUCK head (no train named) whose plan departure moves away by at least half the time watched over a minute
  (`RecedeWatchSeconds`, `RecedeShare`) passes through what is in its way like a train held by an idle one:
  `traffic: STUCK PASSED THROUGH` with the departure when first seen and now. A fixed far departure (a docked train
  leaving later) comes closer as time passes and doesn't count.
- The wait dump (`planner: WAIT`, every 30 s for every train waiting over 60 s) wrote each train's place with every
  booking there and a description of each owner: about 5,000 lines (5 MB) a minute in this jam, so the 256 MB of
  AutoTrains.log held 30 minutes and the jam's start was only in FactoryGame.log. A train is now described again only
  when what it waits for changes or after 5 minutes, and a place lists at most 12 bookings ("N bookings, the first
  12"). STUCKPLAN lines (up to 178 KB each) list at most 12 other bookings per place.
- The conflict model was rebuilt every 30 s on the game thread (median 33 ms, max 74 ms; 88 rebuilds in 48 min on an
  unchanged network). It is now rebuilt only when a cheap fingerprint of the network (each track and what its ends
  connect to) changes, or when a lookup finds it out of date (`mConflictsStale`, as before).
- `/at unjam <seconds>`: a time that isn't a number is refused with the usage; one outside 10-600 s is said and moved
  into range (before, `/at unjam two` quietly ran 10 s).

What to watch next on IB: `STUCK PASSED THROUGH` and `DEADLOCK PASSED THROUGH` lines at the ring tracks above, whether
held trains there ever stand for more than a few minutes, and whether STUCK heads with "moves off in" growing still
appear (they shouldn't: either they are named now or the safeguard moves them).

## 3.5.0: server cost, the CROSSING log storm, gridlock after 3.4.0, own log file

IB server, 2026-12-11 08:30 to 09:20 UTC (AT 3.4.1, 88 trains, about 64 driving), measured with TickProfiler: the server
ran 9.2 Hz against 30, game-thread bound (about 1,000 ms of work a second). `ATTrafficSubsystem` 61 ms/s (worst frame
467 ms, the first plan at load), `ATControlSubsystem` 6.5 ms/s (telemetry), and the control hook (`AfterTickAtc`, inside
`BP_RailroadSubsystem_C`'s 26.8 ms/s) 5.5 to 24.5 ms/s by its own `Control hook` line. Auto Trains is about 8 % of the
server's frame: at zero cost the server would run about 10 Hz instead of 9.2.

**Where the game-thread time went** (from the code; the per-section line below measures it from now on):

- The overlap checks after the grants built `NameOf(A) + "|" + NameOf(B)` for every driving train against every train,
  every update (about 5,700 pairs and 11,000 train-name look-ups, each an FText to FString and a hash of a long name).
- `CanEnter` asked every train whether it holds the track, switch or crossing zone (`HoldsTrack` walks the claims), for
  every resource of every grant: about 40 resources x 88 trains x 64 trains an update. `UpdateFollowLeaders` and
  `FindVehicleWithin` did the same over all trains.
- Every route was indexed again every update (`IndexRoute`), whether it had changed or not.
- Per train per tick, `GetFollowLimit` walked the path from the start for every route step (`GetJunctionUnder` calling
  `GetDistanceToTrackStart`), and walked the whole route against each crossing or merging leader's claims.
- `UpdateFollowLeaders` compared a leader's whole route with this train's whole route, step by step.
- Telemetry (on with Detailed log) joined and wrote its rows on the game thread every 2 s.

**Changes (same decisions, fewer look-ups):**

- Holder index (`IndexHolders`, `AddHolders`, `GetHolders`): built once an update from every train's occupied and
  claimed tracks, switches and crossing zones, and the trains with a vehicle on each track; a train's new claims are
  added after its grant, so the index holds every train that may hold a resource (more than do: `HoldsTrack`,
  `HoldsJoint`, `HoldsCrossing` still decide). `CanEnter`, `UpdateFollowLeaders`, `FindVehicleWithin` and the overlap
  checks look at those trains only, in `mTrains` order (`FATTrafficTrain::Order`), so every decision and its tie-break
  is the one the pass over all trains made.
- Routes are indexed when read and only when their tracks or exits changed (`RouteHash`, `RouteHashSteps`; all again
  when the conflict model is renumbered). `RouteExitsOf` (which ends of each track the route leaves through) answers
  "does the leader come the other way over this route".
- `GetJunctionUnder` walks the path once (first time each track comes up, as `GetDistanceToTrackStart` has it).
  `GetFollowLimit` finds the first route step a merging or crossing leader holds anything at from the route's indexes.
- Train names are worked out once a frame for all trains (`ATTrainName`).
- Telemetry rows are joined and written on a worker (`mTelemetryPipe`, in order); the file size is counted, not asked.
- Per-minute line `planner: game thread, last 60 s, ms per second: reading trains, applying plans, grants, checks,
  starting a cycle, after the planner`; the control hook keeps its `Control hook` line.
- Not moved to workers: the grants read live trains and set their authority every update, and once indexed the checks
  cost microseconds; copying the state to a worker would cost more than the work.

**The CROSSING log storm** (09:09 to 09:10 UTC: 105,634 `planner: CROSSING` warnings, an 820 MB log in two minutes,
`ATTrafficSubsystem` at 200 to 416 ms/s): after a DEADLOCK, trains passing through stood on each other's crossing zones.
The CROSSING check didn't skip trains passing through (CHECK FAILED and CROSSING ENTRY do), and its once-a-pair memory
was emptied whenever it passed 500 keys (2,320 then), so every pair was logged again four times a second with its
multi-line details. Now both checks (`CheckConflicts`) skip trains passing through and log each kind, pair and place once,
then at most once a minute while it lasts, with how often it was seen since (`IsConflictLogDue`, forgotten 10 min after
its last line).

**Gridlock after 3.4.0.** From 3.3.0 to 3.4.x the IB logs went from about 24 DEADLOCK lines an hour to about 900, and CHECK
FAILED from 36 to about 1,200 (Trains session's count). In this log:

- The deadlock cycles' members were mostly trains held in place with no plan ("its plan has no slot there yet") and
  trains whose plan waits behind them ("moves off in an unknown time"). 3.4.0 stopped `PassHeldTrains` from counting
  such trains (held in place, or not planned yet). In 3.3.0 that rule passed them through after 5 s when what held them
  moved on or nothing did, about 570 times an hour; without it the jams stood until they formed a cycle. The 3.4.0
  change is reverted: they count from their stand again. Held in place by a train ahead the same way that moves no
  longer happens (`FindStandingWithin`, 3.4.0), so the passes through moving leaders that change was after don't
  return.
- A train queued behind a train nobody drives (parked, self-driving off) that stood on a station's track was never
  passed: `IsUndriven` and `IsIdle` left out trains in a station ("a stop on purpose"). Not docked and not driven, it
  never leaves; it now holds the queue like any other (BLOCKED or IDLE, then PASSED THROUGH after the safeguard's wait).
  Such a train can be any player's parked train, with or without SmartTrains.
- CHECK FAILED was mostly two trains both standing on one track or switch ("now this one: on it, holds it ... that one:
  on it, holds it"): bodies left inside each other when a pass-through ended (including the unjam window at load
  ending for every train at once). A pass-through now ends only once the train's body is clear of junctions and of
  every other train's body (`EndPassThroughs`), or `GhostClearSeconds` (60 s) past its limit.
- `CLEAR IN TIME MISSED` (3 in this log): two came at the moment the unjam window ended, from tracks held during the
  pass-through, and one from a standing train counted as past stopping short because the zone was on its committed route
  step. A miss now needs a grant made under clear in time at the last update (`ClearingTrains`, `WasClearing`) and a
  train that can't stop short of the zone (`GetStoppingDistance` at its speed against the distance there).

**Derailments** (the user's 2026-12-11 ~09:10 UTC near No Man's Land HOR Out 2, phase-through on, no line): a train
that derailed since the last update is logged as `traffic: DERAILED:` and in `faults.log`, with where its vehicles were,
its speed, whether it was passing through or in an unjam window, the trains passing through each other in the last 10
s, and the switches set within 12 m of another train in the last 60 s ("which the game wouldn't").

**Watch:** the `planner: game thread` line (before: about 15 ms an update, 3 to 4 updates a second), TickProfiler's
`ATTrafficSubsystem` and `ATControlSubsystem`, the `Control hook` line, PASSED THROUGH, DEADLOCK and CHECK FAILED lines
an hour, `CLEAR IN TIME MISSED` (none), `DERAILED`.

## 3.4.0: junction flow: the grant follows the plan, junctions given from reachable speed, clear in time

IB server log of 2026-12-10, 22:18 to 00:01 UTC (AT 3.3.0, ST 0.69.x, 86 trains, about 62 driving): 1,113
`PASSED THROUGH` lines, about 650 an hour. Cause by what the passing train waited on:

| Waited on | Pass-throughs |
|---|---|
| "its plan has no slot there yet", its plan "reaches its goal" | 399 |
| its plan's wait, which kept slipping | 178 |
| "holds" (mostly a crossing or switch in the same junction group) | 135 |
| "stands on" | 59 |
| "booked first" | 56 |
| "on its way on before it can stand clear of the junction" | 50 |

"Reaches its goal" was also what the line printed for a train with no plan at all. The 399 were trains held in place
(1.18.0, `FindPhysicalHold`): planned as standing for good, so the grant gave them nothing ("no slot"). Of them 254
waited at a switch, 141 on plain track behind a leader, 32 inside a junction group, 11 at a crossing; median 18 m from
it, standing a median 6 s. 1,555 "is held where it stands by" lines in the same log. Two faults:

- A standing train was held in place by any train within 30 m ahead on plain track, a leader already driving away
  included, and in a junction by any vehicle on its way up to where it stands clear, a leader through it included unless
  that leader went 3 m/s or more with every vehicle on this train's route. Each such train got its plan back only one to
  two planning cycles (1.1 to 2.2 s) after the leader had moved on, so queues started slowly, one train at a time.
- `PassHeldTrains` measured "5 s past its plan" from when the train came to a stand, plan or not. A train held in place
  by a train crossing in front of it, which moves, was passed through it after 5 s: the safeguard firing on an ordinary
  wait, about 230 an hour.

Further causes, from the waits' reasons and the plan file `at-junction-flow.md` (user plans folder):

- Inside a junction group the grant ignored bookings (2.1.0). Two trains whose routes cross inside a group were ordered
  by who was granted first, not by the plan; the other stood at "crossing 55 in the same junction group: holds crossing
  55" with its plan saying go.
- `JunctionReach` came from cruise speed, so a standing train held every junction group within its stopping distance
  from cruise (about a kilometre at 120 km/h) from the moment its plan let it go.
- A booking counted until the next cycle landed: 1.1 to 2.2 s after its train had passed (88 % of "booked first" waits
  were on locked bookings, 53 % of those already past their planned clear).
- A train could go onto a switch or crossing only once the other train's rear was physically out, then started from a
  stand 13 m back (0.44 m/s² median from a stand): the junction stood idle 8 to 10 s per handover.

**Changes:**

- **Held in place**: a train ahead on the route the same way that moves (50 cm/s or more) holds nobody behind it in
  place (`FindStandingWithin`); the plan puts the follower behind it and the follow limit keeps the distance. A leader
  through a junction (`IsLeaderThrough`) is any managed train ahead the same way that moves and is sure to travel far
  enough that its rear clears the group (`GetSureTravel`), with no speed floor; one still coming on from another track
  is out of the switch it comes on by in time (clear in time, below).
- **Pass-through**: a train held in place, or with no plan yet, has no plan to be past: `StandGo` starts only once its
  plan is in.
- **Plan order inside a junction group** (`CanEnter`, bOrder false): an earlier booking of another train counts again,
  unless that train waits on this one (its `BlockedBy`, followed up to 4 trains): two trains each booked first on a
  different zone of one group would otherwise refuse each other for good, the 2.1.0 deadlock. Not where the train can't
  stop short any more.
- **Passed bookings**: a booking whose owner is driven, doesn't hold the resource and no longer has it on its route
  ahead doesn't count (`HasPassed`), from the moment the rear is out.
- **Junctions given from reachable speed**: `JunctionReach` from the speed the train can reach within 10 s at its
  locomotives' full traction (`JunctionReachSeconds`), at most cruise; a train at cruise is unchanged. The driver's
  target stays well above the speed it has, so a train getting going isn't throttled by the shorter grant.
- **Clear in time** (`GetLeaveDistance`, `GetSureTravel`, `GetEarliestArrival`, `ClearsInTime`): a switch zone, crossing
  zone or track another train still has a vehicle on is given when that train is leaving it (its front past the zone's
  start) and is sure to be out before this one can get there:
  - D: how far its front travels until its rear is out (route as far as the front has come, then the body walked back
    over the tracks it stands on; + 1 m for overhangs).
  - G: how far it is sure to travel: to its authority's end less its stop margin (its goal when that is where its
    authority ends), and no further than its own leaders let it with their strongest braking, less the stop distance.
  - Latest clear L, braking no harder than evenly to a stop at G from its speed v: `(2G/v)(1 - sqrt(1 - D/G))`. Not when
    G < D or v < 1 m/s.
  - Earliest arrival E of this train's front at the zone's start: 1.5 times its locomotives' full traction from its
    speed (a slope down or the hill help adds to traction), up to its top speed.
  - Given when L + 1.5 s <= E (`ClearMarginSeconds`); kept while L <= E. The leaving train goes into `FollowedTrains`, so
    the follow limit keeps this train able to stop behind its vehicles on its path, and the overlap checks allow the
    shared resource.
  - The booking of a train leaving the resource is left to this check, not to booking order.
  - `FindJunctionBlocker` passes over a train with a vehicle on the way that leaves it for good in time
    (`LeavesWayInTime`: its route doesn't come back onto the way within reach, and its rear is off every track and
    switch zone of it before this train reaches its nearest vehicle). `FindPhysicalHold` uses it too.
  - **Guard**: re-checked every update with the leaving train's state then. Not sure any more while this train can still
    stop: the grant ends before the zone. Not sure any more once it can't: `traffic: CLEAR IN TIME MISSED:` warning and
    it passes through (`GhostThrough`). Each such line is a bug to report.
- **Planner, junction groups** (`ATSipp.cpp`, `Move`): what the front enters inside a group must be free from when the
  front gets there, no longer from when the group was entered. Before, a train still leaving a zone further in the
  group kept the follower's plan at the group's entry until it was out, so the plan never let a train go that the grant
  could give in time. The train still never waits inside a group, and the grant still checks every zone.

**Simulations** (Docs/Simulations.md; the sim drives by its own `JunctionLimit`, the same clear-in-time rule, and runs
the real planner; the held-in-place, booking and pass-through changes are grant-side and not simulated). All 16 pass,
no collisions or stalls, 0 misses. Against a baseline run of the same sims with the rule off and the old group gaps:

| Scenario | Legs an hour (baseline) | Handover gap median (baseline) | Grants past a train clearing in time |
|---|---|---|---|
| Crossing.TwoRings | 240 (240) | 4.5 s (7.5 s) | 81 |
| Roundabout.CrossedPair | 251 (251) | 15.5 s (15.5 s) | 34 |
| Merge.SharedStretch | 147 (148) | 24.5 s (23.0 s) | 0 |
| Wye.FiveTrains | 80.5 (82.0) | 20.0 s (19.5 s) | 21 |
| Wye.EightTrains | 65.5 (67.0) | 11.5 s (11.5 s) | 7 |

The crossing handover gap falls by 3 s; legs an hour don't change, as the sims' legs are bound by stations and single
track, not by the junction. The sim's hard stops (a step braking harder than 1.5 times the brake) are there in the
baseline as well (Wye.FiveTrains 215 against 164 now): almost all are the sim's driver braking for a plan's wait or a
failed plan's stand moved closer by a new plan, a few for a junction the sim's gate doesn't give.

**Measured** (per-minute line `planner: junction flow, last 60 s:`): handovers (a train onto a switch or crossing zone
another train left at most 60 s before) with the gap median and p90, the speed onto it and how many had stood within
20 s before; held-in-place spells that ended (median, p90); booking checks passed over as their train had passed;
refusals keeping the plan's order inside groups and orders given up for a train waiting on this one; grants past a
train clearing in time; misses.

Watch on the next runs: `PASSED THROUGH` (far below 650 an hour), `CLEAR IN TIME MISSED` (none), CROSSING ENTRY,
CHECK FAILED and DEADLOCK lines (no rise), the handover gap, trains slowing before junctions they are then given
(3.1.0), and forced or full brakes.

## 3.3.0: push-pull, found with the offline simulations (Docs/Simulations.md)

The IB water line (two dead-end stations at each end of a 100 m single track, 96 m push-pull trains) deadlocked with two
trains on manual timetables. The simulation reproduced it (and a three-train version) within seconds. Causes, in the
order found:

- **A wait where the train stands read as no wait.** `FATSippResult::WaitStep` is -1 for "where it stands", which is
  also `INDEX_NONE` ("no wait"). The planner kept looking for a wait after one at the start (so a later wait replaced
  it) and `ApplyPlan` read `WaitStep != INDEX_NONE` as "waits". A plan "wait in the platform until B has passed, then
  go" was driven as "go": the grants then held the train only at the first booking in its way, often its approach right
  before the switch, out of the platform and in the other train's way. `bWaits` now says whether the plan waits.
- **A switch zone entered a move early.** A switch's fouling zone begins before the switch, so the move ending at the
  switch has entered it, but its bookings are checked on the next move as "entered before the move", where no wait and
  no later departure was tried: the plan failed. A train leaving its platform failed this way whenever another train was
  due at the switch, stood for good in its platform, and the other planned as if it would never leave. Now a standing
  train asks for a departure late enough to enter that zone after the booking (`NoteLater` from the busy branch).
- **Tails cleared at top speed.** Past a move's end the planner counted on reaching top speed at once to clear what the
  tail still held; a train pulling out of a platform at walking pace looked able to clear the switch before another
  train came, set off, and found out one cycle later, already rolling. Now it speeds up from the move's end speed
  (`TimeFrom`). A resource that can't be cleared before the next booking asks for the window after that booking
  (`NoteWindowAfter`, and the next window for one entered on the move).
- **No stop for a train just rolling off.** A train rolling at its start past the regular stop point (fouling distance
  + 10 m before the switch) had no stop short of the switch: the planner now offers one as soon as its brakes allow,
  short of the first switch or crossing zone it hasn't entered.
- **Trains on a train's route go first.** A docked train plans before moving trains and ignored their uncommitted
  moves; when its goal was the platform a moving train was just leaving, it booked the single track that train needed
  to get out, and neither could plan. Trains holding (locked) part of a train's route, its goal included, now count as
  going first wherever they meet it (`RouteHolders`).

With these the water line runs with one, two (own pairs or all four stations) and three trains (a shared round, so the
free station walks round; or free-slot dispatch; with random stays for 4 h, a train held 400 s at its stop, or mixed
lengths): no stalls; three trains take even turns (128 legs each in 4 h). The 9-train ladder (5+5 dead ends, 1 km
single track) runs too.

- **Braking reach against a train planned first.** A train that can't stop short of a track at service braking counts
  it as its own and ignores other trains' moves there (1.10.0), yet the planner lets it stop there by braking harder.
  At a passing loop the eastbound train planned "stop in the loop" (braking harder), the westbound one planned round
  that and set off; a second later the westbound train was rolling (no longer standing), so the eastbound one ignored
  it again by reach and carried on onto the single track: head-on. Bookings of a train planned before this one in the
  cycle are no longer ignored by reach (`PlansBefore`). With it the passing-loop layout runs (5 trains, 12 legs each in
  2 h, no stalls).

- **The wye's first deadlock was the simulation's.** The sim braked instantly, so a train reached its wait point at
  cruise speed; the planner then (rightly) found it couldn't stop short of the switch, and the failed plan's stand
  drove it onto the branch another train was coming out of. The sim now brakes for every place it must stop (as the
  game brakes for the plan's stop), and its free-slot dispatch sends a train only to a station no train's body is in
  (sending one to a station whose train is still pulling out onto the same single line makes them swap past each
  other). With these the 8-train wye runs (16-17 legs each in 2 h).
- **The slowest pass merged with faster ones.** Search states that pass a track end are merged by speed band (1/32 of
  top speed, 0.6 m/s at 72 km/h), keeping the one that arrives first. A train braking for a wait 6 m ahead passed the
  track end before it at 3.6 m/s (full traction) and at 3.1 m/s (full braking); the two shared a band, the faster one
  stayed, and from it the wait was out of braking reach. The plan failed, the train was moved ahead of the one it
  waited for, and both drove onto single-track branches the other needed. The slowest pass is the one that keeps every
  stop in braking reach, so it is now never merged with faster ones (`FState::bBraking` in `KeyOf`).

`FATSippTrain::bTrace` (tests only) makes the search note the moves it left out and why (`FATSippResult::Trace`).

## 3.2.0: queue behind a standing train inside a junction group; station stops never passed through

IB server 2026-12-08 01:55 CST, Titan Forest Aluminum Ingot In 1: the station's branch leaves the main line at a
switch, meets a second approach 31 m on, and splits to the In and Out stations 45 m after that; the In and Out
branches foul each other for 26 m, and 57 m of track lead to the platforms. A 5-car train (80 m) waiting for a docked
3-car train had 63 m between that foul end and the docked train's rear, so it could never stand clear of the group:
GroupClear and FindPhysicalHold held it before the first switch, on the main line, for 70 s.

- `GetQueueStand`: a train standing (below `StandingSpeed`) or docked, with every vehicle on the waiting train's route,
  gives a stand point its stop distance behind it. It is used only if no other train (bookings, `mBookings`, any time)
  has a switch or crossing zone the waiting body would cover there (`QueueCoverReach` bounds the walk). Then
  `FindJunctionBlocker` with `OutStandAt` returns no blocker: `GroupClear` gives the group up to the stand point, and
  `FindPhysicalHold` holds the train only once it stands within `Close` of it. Only the first train in the way counts
  (no moving leaders followed before it).
- The planner agrees: `StandRefusal` (ATSipp.cpp) refused every stand on a switch or crossing zone. A stand on a
  switch's fouling zone is now refused only if another train's route runs over a track the body stands on
  (`OnRouteOf`, trains going to the same goal excepted) or another train has it booked; crossing zones are still
  refused. The stand ranking already prefers a stop in nobody's way, so the queue behind the docked train (on the
  station's approach) now beats a stop on the main line.
- The trade: a switch it stands on is closed to others until it moves on; a train planned over it later plans round
  the standing booking. Before, the main line was closed instead.
- `IsUndriven` and `IsIdle` skip trains with a vehicle on a platform track (`GetIsOwnedByPlatform`): a train standing
  in a station is at a stop on purpose (Smart Trains 0.67.0 keeps a train waiting at its consumer undocked, autopilot
  off). `StoppedSeconds` no longer counts docked time; IDLE reports came from it at the moment a train undocked.

Watch: trains standing with their rear on a switch behind a docked train (expected now), `booked first on` waits at
switches of station approaches, PASSED THROUGH lines naming a train in a station (should be none).

## 3.1.0: keep moving: held-up trains pass through; following through junctions; junctions given late

The user's decision (2026-12-08), for the beta: trains still plan as if they can't pass through each other, but a
train the plan has gone wrong for should keep moving rather than stand, with a warning in the log. Until now only a
deadlock ring (after `GhostAfterSeconds`, 60 s) or a train stuck behind one that won't move was passed through.

Evidence for the other two changes, IB server log of 2026-12-08 (AT 3.0.1, ST 0.65.x), counted from the waits'
reasons: "on its way on before it can stand clear of the junction" (the junction-group rule) 1,632 lines; "booked
first" 1,024; "holds" ~1,038. Most junction groups span under 500 m. The user saw trains wait for a faster train on
the main line where they could have merged between two trains, or turned across a gap.

**Pass-through rule** (`PassHeldTrains`, after each update's wait bookkeeping, before `LogDeadlocks`):
- `StandGo`: when a managed, undocked train comes to a stand, the time its plan had it move off from there: the
  plan's departure if its first wait is within 50 m of its front (`PassPlanWaitReach`) and still ahead, else now.
  Reset when it moves.
- A train held up (a blocked reason) that has stood `PassAfterSeconds` (5 s, setting) and is `PassAfterSeconds` past
  `StandGo` passes through (`GhostThrough` on itself, the usual length + 300 m and clear of junctions), with a
  `traffic: PASSED THROUGH:` warning naming the train in its way, how long it stood, how far past its plan and its
  plan's state.
- Not when the train in its way stands (slower than 1 m/s) or is docked: that is a queue, and the train at its head
  goes first (it passes, leaves its station, or is a ring or a stall `LogDeadlocks` passes after the same 5 s). A
  train queued for its station therefore never passes the train docked there.
- A planned wait isn't passed: a train standing at the wait its plan made waits until its plan's departure + 5 s.
  If the plan keeps moving that departure, `StandGo` keeps the first one: the slip counts.
- Rings and stalls (`LogDeadlocks`) use the same setting instead of 60 s. `/at unjam` and Unjam at start are
  unchanged; nothing passes on its own during an unjam window.
- A train passing through now keeps its distance behind a moving train ahead (as in an unjam window before) and
  passes only standing ones, so it doesn't run through a train going its way.

**Following through a junction** (`FindJunctionBlocker`, `IsLeaderThrough`; SIPP `GapAt`):
- The junction-group rule (1.17.0) kept a train out of a group while any vehicle was on its path up to where it
  stands clear of the group, a train ahead going the same way included. Now a managed train ahead on its route,
  moving at 3 m/s or more, with every vehicle on this train's route, whose rear may drive (its last authority) past
  the group end plus the stop distance, is followed instead (up to 4 in a row); it goes into `FollowedTrains`, so
  the overlap check allows the shared group. The follow limit keeps the distance. `FindPhysicalHold` uses the same
  test, so a standing train isn't planned as held for good behind a leader already driving through.
- In the plan, a booking in a junction group the same way counts as followed (`bSameWay`) when it is held,
  committed or locked and its owner isn't standing: the leader is already on its way through. Other same-way
  bookings in a group still have to be gone first, as before.

**Junctions given late** (`GrantFromPlan`, `JunctionReach`):
- A switch or crossing zone is granted only within the train's stopping distance from the speed it heads for, plus
  2 s at that speed, plus the stop distance; tracks are still granted to `Need`. A grant ending at a switch not yet
  in reach ends at the track before it; at a crossing zone, the stop distance short of it (`AuthorityCut`), with no
  blocked reason.
- Not for a junction inside a group already given, one held from the last grant, or one it can't stop short of.
- Before, a fast train held every junction up to its braking distance + its length + the 100 m lookahead, so a train
  crossing or turning in was refused ("holds") even where its plan had found the gap.

Watch on the next runs: `PASSED THROUGH:` lines (how many an hour, which trains and places; many at one place point
at a planning error there), `has passed through what was in its way`, CROSSING ENTRY warnings (should not rise),
waits with "on its way on before it can stand clear" and "holds" (should fall), and trains slowing before junctions
they are later given (the grant comes 2 s before braking would start).

## 3.0.0: one rule for where a train may stand for good

IB server, 2026-12-05 20:42-21:44 UTC (AT 2.2.0 + SmartTrains 0.63.1, 69 trains, no players):
- 49 DEADLOCK ring episodes in 51 minutes, of 2 to 14 trains, about 45 safeguard pass-throughs an hour.
- 45 of the 49 included a train standing at a platform's stop point, undocked, with a failed plan. In 64 of 67 such
  cases SmartTrains had logged that train leaving that same station: it had finished there and never pulled out.
- "It stands where it is" was the outcome of a failed plan 3,154 times in the hour.
- The run before (AT 2.1.1, 40 h) had 93 % of its 2,864 ring reports with the blocking lock on a platform track.
- The analysis and its scripts: the plan file `network-flow.md` (outside the repo), from the server logs, the
  telemetry and the 12-05 autosave's track graph.

Example, the Nitrogen pair (14:52 CST), on the loop Rocky Desert Nitrogen Gas Out 1 -> No Man's Land Nitrogen Gas In 1:
1. #0030 left No Man's Land at 14:52:05; #0062 left Rocky Desert at 14:52:23. Each one's next stop was the platform
   the other stood in.
2. Neither plan could reach its goal, the other's platform being booked for good.
3. Each stood "where it is": in the platform it had just left, booked for good ("locked committed").
4. This went on for 20 minutes and pulled in up to 13 more trains.

Either could have driven toward its goal and waited near it, freeing its own platform for the other.

Why the old rules let this happen. Each of the stand rules since 1.8.0 fixed one shape of ring (1.8.0, 1.11/1.12,
1.15, 1.16, 2.0, 2.1, 2.2):
- 1.8.0: a failed standing train stays where it is if that is clear of junctions.
- 1.16.0 (`NoStand`): only a failed train's own way on is kept free, not its goal.
- 2.2.0 (`OnRouteOf`): counts a train whose route passes this one's goal as "going where it goes", and in a swap the
  other train's route starts at that goal.

The rule now (`FPlanner::Plan`, `WaitChain`, `FindStand`, `OnRouteOfAny`). It comes from deadlock avoidance in
AGV and railway practice: a train may stand for good only where its body is on the route of no train it waits for,
directly or through others.
- **Wait chain:** `FATSippCycle::WaitsFor` holds, per train, the trains it waits for: its plan's wait, the train
  that held up its failed plan, the train it stands behind. The game thread fills it from last cycle's
  `PlanWaitFor`, `BlockedBy` and `HeldInPlaceBy` (`FATSippTrain::WaitsFor`), and `Run` replaces each train's entry
  with its new plan's at its turn. The chain is everything reachable from the failed train, starting from this
  plan's blocker, its `HeldBy` and its last entry.
- **Where it stands:** a failed plan takes the furthest stopped state of its search where `CanStandAt` lets it (no
  junction under it, nobody booked there after it arrives) and `OnRouteOfAny` finds no chain member's route over its
  body.
  - Routes come from `RouteOn`, which counts from each train's front; for a docked train that is its next leg.
  - The body's tracks come from `ForEachBodyTrack`. The search's first state enters no track, so the plain
    `ForEachOpen` saw nothing under a train that stands where it is. That meant 2.2.0's `OnRouteOf(0)` always found
    "here" free, including a platform another train was heading for. `ForEachBodyTrack` adds the front track and the
    tail.
  - A chain member ahead of it on its route (`First`) doesn't count on its own front track, so same-way queues stay
    allowed. Its route further on does count.
  - Among those places it prefers the furthest one also off the route of every train going elsewhere (2.2.0's
    `OnRouteOf`, now only a preference).
  - So a train that finished at a platform another train in its chain is heading for pulls out, and a train blocked
    far ahead drives on to the last place it may stand, as at a chain signal.
- **No such place in reach:** it stands as before (furthest stop clear of junctions, where it is, furthest stop,
  furthest state), and `StandOnRouteOf` names the chain member whose route it is on.
  - If every member of a ring is in that state, the ring is the layout's: "traffic: LAYOUT DEADLOCK" names the
    tracks each member stands on (two trains facing each other on a single track with no passing place).
  - The safeguard passes as before.
- **StandKind:**
  - 1: allowed and in nobody's way.
  - 2: allowed, but on the route of a train going elsewhere.
  - 3 to 6: no allowed place in reach. These are counted in the minute summary as "with no stop off the routes of
    the trains they wait for in reach".
- **Removed:**
  - `NoStand`, `FATSippTrain::bNoPlan` and the "on the way out of a train with no plan" route-search count. A failed
    train's way on is covered by the chain rule for stands for good. Timed waits there are bookings its next plan
    goes round.
  - 1.8.0's "a failed standing train stays".
  - `FurthestFree`.

Tests (`Source/AutoTrains/Private/Tests/ATSippTests.cpp`, `sfmod test AutoTrains`), small networks as plain data
through `ATSipp::Run`:
- the station swap: the first train drives on to the track before the other's platform, and the other then plans
  through;
- a same-way queue: the follower stands right behind the leader;
- two trains head on on a single track: both report no allowed place, naming the other.

Watch on the IB server:
- DEADLOCK rings and pass-throughs per hour (were about 45);
- "stands where it is, with no stop off the routes..." lines;
- LAYOUT DEADLOCK lines (each names a place for a siding);
- the planner's cycle time.

## 2.2.0: a train that stands for good stands off the routes of trains going elsewhere

IB server, 2026-12-04 04:21:51 UTC (AT 2.1.1, ST 0.58.1): a ring of 7 trains at the Swamp aluminium stations,
reconstructed from the save (track graph, switches, stations and train positions; telemetry for the time of the ring).
The two stations sit beside a double-track line. Swamp Aluminum Ingot Out 1 is entered from the northbound track and
its exit loops onto the southbound track; Swamp Aluminum Casing Out 1 is entered from the southbound track and its
exit joins the northbound track. Neither has room to wait off the main line (55 m approach, 80 m trains).

- The Copper Ingot, Aluminum Ingot train stood in Aluminum Ingot Out 1, its way out behind the Steel Pipe train on
  the southbound track.
- The Steel Pipe train, passing through, stood behind the Aluminum Casing, Rubber train.
- That train waited on the southbound track to enter Aluminum Casing Out 1, where the Nitrogen Gas, Aluminum Casing
  train stood, whose way out ran behind the Copper Ingot, Caterium Ingot, Plastic train on the northbound track.
- That train, also passing through, stood behind two trains waiting on the northbound track for Aluminum Ingot Out 1.

Each station's queue stood on the other station's way out, and two through trains were caught in them.

How the queue got there: "no way on past <station track> for <train in the station>; it stands at its furthest stop
in nobody's way". A failed plan stands the train at its furthest stop where `CanStandAt` lets it, and `CanStandAt`
leaves out trains behind it the same way (1.16.0): they would only follow it. That holds for a train that goes where
it goes. A through train behind it, whose route leaves its route before the station, is held up for nothing it needs.

Now (`FPlanner::Plan`, `OnRouteOf`, `FATSippCycle::RouteOn`): a train that stands for good first takes a stop where
`CanStandAt` lets it and where no other train's route runs, except trains whose route passes its goal (they go where
it goes, so what holds it up holds them up too) and trains ahead of it on its route. Routes count from each train's
front, however far off. Such a train stops before it joins the shared line instead of in the queue on it. With no such
stop in reach (it is on the shared line already), it stands as before, at its furthest stop in nobody's way. That is
StandKind 6: logged "... but on the route of a train that goes elsewhere (<train>)" and counted in the minute summary
as "on the route of a train going elsewhere". Waits in a plan that reaches its goal are not changed; they are timed and
the trains behind plan around them.

Watch: the new count in the minute summary, and DEADLOCK rings at stations beside main lines.

## 2.1.2: STOP BACK only when not ready to dock; the cause was SmartTrains

The cause of 2.1.1's trains standing past their dock point was SmartTrains (fixed in its 0.58.2): a loop given seconds
after a train left its consumer, still holding some of that cargo, started at that consumer ("its consumer comes
first"), and a delivery of leftovers could go to the consumer it had just left. In the IB log of 2026-12-03 23:38 UTC:
"left Desert Canyon AI Limiter In 1 after 27 s", 4 s later "WRITE ... [Desert Canyon AI Limiter In 1, ...]". The
2.1.1 search missed those WRITE lines.

STOP BACK also fired on every two-stop train docking normally: at dock start the game moves the current stop on, to the
station it left last. It now needs `TDS_None` (not ready to dock).

## 2.1.1: trains standing past their dock point; STOP BACK and PAST ITS DOCK lines

IB server, 2026-12-03 (AT 2.1.0): 7 trains stood for hours inside a station, not docked, plan "reaches its goal",
nothing in their way. Telemetry: each stood 2 to 6 m past the stop point (the game's restrictive point a Dock 2 to 6 m
ahead, where docking trains stop at 8.0 m, `DOCK_STOP_OFFSET`), game target speed 0, brakes on. The game sets ready to
dock only within `DOCK_DISTANCE` of the stop point, `AFGTrain::Dock` needs ready to dock, and nothing backs a train up,
so such a train stands for good. The three caught in telemetry got there the same way: docked normally, undocked,
started off towards the next stop and, 3.5 to 4.5 s later at 10 to 13 km/h, the timetable's next stop was the station
they had just left again (2 stops, 1 stop and 4 stops). No mod logged a timetable write then (SmartTrains WRITE, Freight
Car Control rules); one of them happened before SmartTrains had started after a load. The cause is not known yet.

`TrackNextStop` watches each train's current stop: "traffic: STOP BACK" (Warning) when it turns to the station the
train left less than 5 minutes ago while not docked, with the old and new stop, seconds since leaving, speed, docking
state; every other change of the next stop is a Verbose line. "traffic: PAST ITS DOCK" (Warning, once per standstill)
when a self-driving train has stood 30 s with its dock nearer than the stop point less the docking window.

The deadlock safeguard's pass-through for a train held by one that won't move (2.1.0) logged its own line and then also
"DEADLOCK PASSED THROUGH ... deadlock of 1 trains (a bug to report)"; `GhostThrough(..., bReport = false)` leaves the
second out.

## 2.1.0: booking order only at a junction group's entry; idle trains in the way

IB server, 2026-12-03 (AT 2.0.0, ST 0.57.0): 27 trains stood the whole day. Two causes.

Junction groups (1.17.0) granted a group only when every resource in it, as far as the train's body clears it, was
free and booked for this train first. Two trains entering one roundabout from different sides were each booked first
on a different crossing of the group, so each refused the other ("crossing 51 in the same junction group: booked
first") and neither went. Booking order now decides only at the group's entry (`CanEnter(..., bOrder)`: true for the
first joint, track and zone of the group, false for the rest); further in, only whether the resource is free right
then counts, as at a path signal.

The deadlock detector reported only rings of trains that wait on each other (STUCK) and trains no one drives (BLOCKED).
A train that SmartTrains drives but that stood still with no plan or no path (self-driving on, not docked, not
waiting on anything, under 1 m/s for `DeadlockWaitSeconds`) was neither, so the 46 trains queued behind ST's stalled
delivery at Train Station 142 showed as a long wait chain and nothing else. Such a train now ends a chain as IDLE:
"traffic: IDLE: ..." with `DescribeStanding` (self-driving on or off, driven by AT or not, the game's self-driving
error, timetable stops and next station, the game's path and AT's route in tracks, plan state, held by, blocked
reason, passing through). With the safeguard on, once the chain has stood `GhostAfterSeconds` the train behind passes
through it ("traffic: BLOCKED PASSED THROUGH" / "IDLE PASSED THROUGH"), as for trains no one drives.

Every 300 s each train that has stood that long, not docked, gets a line "traffic: STANDING <train> for N s on
<track>: <DescribeStanding>", then a count. A train that stands for good is then explained in the log without guessing.

## 2.0.0: bookings are short-range reservations

Since 1.7 the planner grew one rule per jam (1.8 to 1.19): standing places, junction groups, held trains, priority
moves. 1.2 and 1.3 ran the same planner with about 39 trains, at most 16 of them moving at once; with 68 trains
moving all the time, every train booking its whole route to its goal (often kilometres it reaches only minutes
later) left no room between bookings, and trains planned one at a time in a fixed order blocked each other through
those far bookings (booking rings: "its plan has no slot there yet; that train neither stands on nor holds the
place").

What proven systems do instead (OpenTTD path-based signals, Factorio chain signals, the Flatland railway challenge,
rolling-horizon MAPF such as RHCR): a train reserves only up to its next safe waiting place and replans as it goes.
Now a plan books for the other trains only what its front enters up to the train's horizon
(`FATSippTrain::Horizon`, `GetBookingHorizon`): the first track end at least its stopping distance from its cruise
speed, its length and `LookaheadMetres` ahead where its whole body stands clear of every switch and crossing zone and
on no track that another train's route, or a docked train's next leg, runs the other way (`mRouteExits`, a direction
lock for single track). Locked, held and committed passes are always booked. Past the horizon its route is planned as
before, but only as its own guide: it is planned again every cycle, and nobody plans around it. Without such a place
on its route (a dead-end station's spur, used both ways) it books its whole route, as before.

SIPP still times the moves within the horizon (slowing to meet a junction as it clears), the junction groups
(1.17.0) and held trains (1.18.0) keep the grants and the planner in step, and the safeguard and `/at unjam` stay.

## 1.19.0: /at unjam is a time window

The user (2026-12-03): unjam should let trains pass for a time, not a distance, with a bias to keep them spread out.
`/at unjam [seconds]` (60 by default, 10 to 600) opens a window (`mUnjamUntil`, `UpdateUnjam` every update): every
train phases through every other (`GGhosting`), and each managed train held up in it (as in 1.18.0's `UnjamAll`), also
one held up later in the window, passes through (`GhostUntil` = the window's end, `GhostLeft` unlimited,
`bUnjamGhost`). A passing train in the window still keeps its follow distance behind a moving train ahead
(`GetFollowLimit`, ignored only when that train stands, below 1 m/s), and trains not held up drive by their plans, so
the network doesn't empty into one queue. The safeguard's pass-through (`GhostThrough`) still goes a train length plus
`GhostExtraDistance` and, since 1.18.1 (not released alone), on until no switch or crossing zone is under the train.

## 1.18.1: a pass-through ends clear of every junction

On the IB server two `/at unjam` (2026-12-03 05:54 and 05:55 UTC) sent 94 trains through each other; minutes later a
long train stood wrapped around a roundabout, across its switches, with every entry blocked and its exit queued. A
pass-through (`GhostThrough`, `UnjamAll`) ended after the train's length plus `GhostExtraDistance` wherever the train
was. Now it goes on until no switch zone or crossing zone is under the train (`OccupiedJoints`, `OccupiedCrossings`),
still within `GhostMaxSeconds`.

## 1.18.0: one source of truth for held trains; /at unjam

The IB server on 1.17.0 (2026-12-01 03:46 to 12-03 05:17 UTC): deadlock rings 0.2/h (from 7.1/h), no pass-throughs,
failed plans 1.7 % (from 5.0 %), but from 12-03 00:05 UTC 33 of 68 trains stood in chains for hours, ending at 7
trains whose plans said "go in 20 to 50 s" while the grant held them ("may drive 0 m", 18,662 s). The junction check
held a train 56,011 times in 23 h. No ring, so no deadlock and no pass-through.

Cause: the planner booked a held train's plan (it moves on in 20 s) and every train behind or across it planned on that
promise, while the grant, going by vehicles, kept it where it was. The planner and the grant disagreed about trains
the grant holds.

Now (`FindPhysicalHold`, `StartPlanCycle`): as a cycle begins, a standing self-driving train is *held in place* when a
vehicle of another train is on its way on up to where its body would stand clear of the junction group it waits at
(within the stop distance plus `FollowStuckDistance` of its front), or within that distance ahead on plain track. A
held train gets a standing turn, booked where it stands until never, like a train nobody drives; it has no plan of its
own (its plan slots are cleared, so its grant gives it nothing new) and waits for what holds it (`PlanWaitFor`, so a
ring of held trains is a deadlock the detector sees). Trains behind it count it as standing for good
(`GetStandRoom` 0). The next cycle after nothing holds it, it is planned as usual. The minute summary says how many
trains are held where they stand.

With 1.17.0's junction groups this is one rule for both layers: a train enters a junction only when the way on to
where it stands clear is free in the bookings (planner) and of vehicles (grant), and a train that can't move is
booked as not moving.

`/at unjam` (host or server admin, `UnjamAll`): every self-driving train that is held up (waiting for a train, held in
place, or with a failed plan), not docked, passes through the trains in its way for a train length and
`GhostExtraDistance`, as `GhostThrough` does for one train of a deadlock after `GhostAfterSeconds`. Logged as
`traffic: UNJAM`.

## 1.17.0: junction groups, as at a path signal

The IB server, 2026-11-28 05:40 to 11-30 18:50 UTC (AT 1.16.0, ST 0.55.8): 113 deadlock rings, most of three trains, at
a few junction clusters (the Swamp aluminium stations: switches 324 and 333 and the switch before track 2146390197).
About a quarter of the waits named a train standing on or holding a switch or crossing; another quarter were rings of
bookings ("its plan has no slot there yet; that train neither stands on nor holds the place"). The user's screenshot
showed the same: a train left in a roundabout waiting for its exit, and a train turning into a station across the
other line, both stopped on a junction.

Cause in the core: a plan entered a junction on the strength of what others' bookings said would happen (a docked
train's estimated departure, a train ahead moving on), and SIPP takes bookings as certain. When one slipped, a train
already past the point it could stop short of the junction stopped on it. 1.16.0's `CanStandAt` only governs where a
plan chooses to wait; it can't help a plan that was right when the train entered and went wrong after.

The rule now, in both layers:
- **Planner** (`FPlanner::Move`): the first switch or crossing zone the front enters on a move begins a junction
  group; it lasts until the whole body is clear of every zone entered on the way (zones starting before the body has
  cleared the last one join it, so close junctions are one group). Everything the front enters within the group is
  checked by `GapAt` from the moment the group was entered (`FState::GroupFrom`, `GroupUntil`), and strictly: a train
  the same way isn't followed into the group, it has to be gone like any other (`bStrict`). A move that can't have the
  group from its entry leaves later from where the train may wait before it; inside a group no later departure helps.
- **Grants** (`GrantFromPlan`): a train that can still stop short of a switch or crossing zone is given it only when
  no vehicle of any train is on its path up to where its body stands clear of the group (`GetGroupEnd`,
  `FindVehicleWithin`, plus the stop distance), and every track, switch and crossing zone of the group can be given
  now; then it is given the whole group, past the usual look-ahead if need be (`GroupTo`). This is the guard against
  predictions that slip: a docked train still there, a train ahead that stopped.

Throughput cost: a train following another through a junction waits until the one ahead is a train length past the
group's last zone, as behind a path signal. On plain track nothing changes.

Not done: a train already left on a junction (from before, or by the safeguard) gets out as before; no plan to the
nearest place it may stand was added, as driving a train somewhere off its timetable needs the drive used for depot
signals, which empties the timetable and would fight SmartTrains.

## 1.16.1: why a route search finds nothing

The IB server on 1.16.0 (2026-11-25 20:48 to 2026-11-28 04:22 UTC): 101 deadlocks passed through, 227 reroutes, and
254,121 Verbose "searched for another route to its goal ... none found" lines. Trains in a jam do search (every
`RouteSearchStuckSeconds` once their plan fails, and a failed plan takes any route that reaches the goal), but find
nothing, most searches after a few hundred states (a few at the 50,000 state limit of a route search). The user saw
the first train of a jam not take another way out it had. Unproven lead: a route search may wait only where the
train first stands or where it may stand (`CanStandAt`: off junctions, where no other train is booked, off the way
out of a train with no plan, 1.16.0's `NoStand`). In a jam most trains have no plan, so their ways out cover much of
the network, and a detour that needs one wait (say before merging back) finds no place for it. Not every case fits:
in the 20:58 jam the train passed through stood behind the tail of the train ahead on its own track and had no
physical way out.

The "none found" line now ends with why (`FPlanner::FindRoute` fills `FATSippResult::Search*`): the booking that ended
the attempt that got furthest ("got furthest up to <train>'s booking on <resource>"), "stopped at its state limit",
and the waits refused by `CanStandAt`, counted by rule (`StandRefusal`: junction, booked, no plan, with the last
planless train). Read it for the first trains of the next jams: many "on the way out of a train with no plan" points
at `NoStand` blocking detours.

## 1.16.0: no train stands on another train's way on; the safeguard passes the core of a jam

**Seen (IB server, 2026-11-25 08:04-08:20 UTC, 1.15.1 + SmartTrains 0.53.2):** about 37 trains stood. At its core
two trains locked each other: "Copper Ingot, Caterium Ingot, Rubber" stood at its furthest stop clear of switches and
crossings, on track 2146688756 with its body over 2146621770, which was the docked "Rubber: Blue Crater Rubber Out 1"
train's way out, while that train's way on ran over the first one ("no way on past track 2144778170 for ..." and
"no way on past track 2146621770 for ..." for 754 s; every 30 s both looked for another route, none found). Trains
queued on the Rubber train's way out then joined the ring.

**Cause:** a failed plan stands the train at its furthest stop clear of switches and crossings (`Plan`, `Note`). A
train whose own plan failed, or a docked train whose departure found no way, books nothing ahead of itself, so that
stop could be its way out. The 1.11.0 attempt (count every planned slot) was too broad and was reverted with 1.12.0.
1.15.0's `WaitsClear` had the same blind spot. STUCKPLAN counts rose with the traffic (SmartTrains' load-once stops and
whole-network timetable rewrites at load and on the first join), not with 1.15's planner changes: 374 of 408 stuck
trains stood, where the in-reach rule doesn't apply, and 402 of 407 named blockers counted whatever the order.

**Rule (one check, `CanStandAt`):** a train may stand (wait, or stand for good after a failed plan) only where its body
is clear of every switch and crossing, no other train is booked on what it stands on after it gets there, and none
of it is on the way on of a train without a plan (`FATSippTrain::bNoPlan`: a driven train whose last plan failed, or
a docked one whose departure found no way). That way on (`FATSippCycle::NoStand`, filled at the start of `Run`) runs
from its front along its route through the first switch or crossing ahead and on until its whole body could stand
clear (at most 2 km). It is not a booking: other trains still pass through it in their gaps. Trains following the
same way and trains ahead the same way don't count. `CanStandAt` replaces `WaitsClear` (1.15.0's extra waits) and the
junction test in `Note`; a train already standing on another's way moves on to a stop where it may stand when it can
reach one. With none in reach it stays where it is if that is clear of junctions (StandKind 5, counted as "left
standing on another train's way" in the minute summary).

**Safeguard:** a ring is keyed by its trains, not their names (SmartTrains renames trains), and timed from when its
longest-waiting member first joined any ring (`InDeadlockSince`), so members coming and going don't restart the 60 s.
It passes the core of the jam: a member whose way is taken by a train standing there. Before, it passed the first
member whose way was free, which was a train queued behind the lock three times out of four, and the queue refilled
within 37 s.

**Not done:** the in-reach rule (1.15.0) could apply only to track entered before a plan's first stop; that was found
by reading the code, with no case in the logs.

## 1.15.0: waits where nobody is in the way; in-reach ownership in the plan; UI

Pair O (ST 0.50.1 + AT 1.14.0, 2026-11-24): no deadlocks, but 15-17 of 38 trains stood on the line for the second
half of both runs. They queued behind trains docked "until full" at shared supplier platforms (SmartTrains' stop
rule, changed in SmartTrains 0.51.0 to load once), not because of the planner. The planner's own faults in O: 17 / 28
failed plans naming no train, 12-17 forced braking episodes.

- `FPlanner::WaitsClear(Index)`: a stopped state may wait (`bCanWait`) also after the train has stood (`bHasStood`)
  when its body there is off every switch and crossing (`IsOnJunction`) and no other train's booking on what the body
  stands on (`ForEachOpen` resources) clears after the state's arrival, followers (`IsBehind`) aside. 1.9.0's rings came
  from waits out on the line that others needed later; a wait on track nobody else is booked on can't be in a ring.
- `GapAt(..., bInReach)`: for a new resource the train enters before `ForcedReach` (its braking distance at its speed
  now), a booking counts only if it is the same way, locked or first (`bFirst`), held, committed, a Standing booking
  or its owner stands. This is the grant rule of 1.10.0 in the plan, so a moving train's plan no longer fails on a
  planned slot it can't stop short of; the slot's owner plans around it from the next round. Pair O's forced braking
  came from such failed plans (e.g. 01:32:33 UTC: "over its braking curve (105 km/h, allowed 46, 48 m to go): full
  brake" right after "no way on past switch 583 for ...").
- Failed plans of moving trains with `StandStep < 0` and only motion rejections (`RejectedMotion`, the new first stop
  closer than its braking allows; seen after SmartTrains rewrote a timetable mid-drive) are counted as `too close to a
  new stop to stop` in the minute summary, not as failures naming no train: no booking is involved.

Watch: failed plans per minute, failures naming no train, `forced braking` lines, `planner: ... WAIT` dumps with waits
"before track ..." out on the line (should only be where nobody else is booked), DEADLOCK and pass-through lines.

UI: Docs/UI.md.

## 1.14.0: core trim; standing-train search names its blocker; deadlock pass-through back as a safeguard

Pair N (ST 0.43.0 + AT 1.13.3): STUCKPLAN reports were almost all standing trains, mostly "held up by no train named";
in the emptied half 298 of 353 of those were searches stopped at the 200000-state limit (`PlanSearchLimit`) before
any departure was found. The search was plain Dijkstra over (step, speed band, window) states by arrival time;
since 1.9.0 a standing train may wait only at its start, but the search still branched over every speed band at
every decision point of the whole route, and a failed search's blocker was that of the stand state (the start),
which no move from the start had noted. With no blocker the priority adjustment (`bBlockedByRank`) never fired.

Rules this keeps: every train has a plan or names the booking that stops it; a search that runs out of room with
none named is a fault, counted and logged.

`FPlanner` changes (ATSipp.cpp):
- A* on the route: the queue key is arrival plus `TimeLeft` (front to the end of the route's last step at the train's
  top speed `Top`, which bounds every move's peak, so the estimate never overstates and the first goal popped is still
  the earliest arrival). Searches over the whole network (`bFree`, rerouting) keep the plain arrival.
- `SearchLeavingLater` is the departure-time search: each pass searches from one departure floor (the start may still
  take the next windows of the way on), and a failed pass's `LaterDepart` (the earliest later departure at which a move
  that didn't fit would fit) is the next floor, up to `DepartPasses` (4). A standing train's pass gets a quarter of
  the state limit (`StateBudget`), so every departure gets tried; a moving train's single pass gets all of it; a
  route search over the whole network gets a quarter (`RouteSearchShare`).
- The best attempt: after each failed pass, the furthest state (by route step) that noted a blocking booking. A plan
  that finds no way reports that booking (`BlockedBy`, `BlockedAt`, `bBlockedByRank`), so priority adjustment can put
  the train before the one in its way. With none named and the limit reached, `FATSippResult::bOutOfRoom`.
- The `no way` line says "the search ran out of room (N states over its departures) with no train named"; STUCKPLAN
  says "out of room"; the minute summary has "N failed plans naming no train (M out of room)".

Deadlock pass-through (restored from 1.8.0, `GhostThrough`; memory: a beta safeguard, not a stopgap): on by default
(`GhostDeadlocks`), after `GhostAfterSeconds` (60) of the same deadlock ring one train, the first whose way isn't
taken by the train it waits for, drives on through the others (granted its way ahead whatever else is there, no
follow limit, phase-through on) until it has driven its length plus 300 m or for 120 s. Each time a Warning
`DEADLOCK PASSED THROUGH` lists every train of the ring with its track, wait, what it waits for and its plan's failure,
also appended to `Saved/AutoTrains/faults.log`. Each firing is a bug to fix in the planning.

Trimmed: the Top speed and Acceleration settings (they rescaled the locomotives' traction curve and top speed:
`ApplyLocomotivePower` now only scales traction for hill help; `ApplySpeedSettings`, `GetTractionTop` and the speed
stretch are gone); Aggressive timing (the brake shares are fixed at its default 0.95 / 0.8). These Mods menu numbers
are now constants (`ATTuning` in ATTrafficSubsystem.h, or the accessors there): stop distance 10 m, normal braking 85 %,
reroute minimum share 20 % and hold 60 s, route search when late 15 s and while stuck 1 s, track refresh 30 s,
deadlock wait 20 s, slope lookahead 300 m, hill help most 4x and stall 4 s. Kept as settings: traffic control,
rerouting and its minimum time saved, phase-through, deadlock pass-through and its time, hill help on/off, detailed
log, safety margin, lookahead, track clearance, station stay estimate, route search interval, plan search limit and
update interval. The functions SmartTrains calls (`External*`) are unchanged.

## 1.13.3: STUCKPLAN report

Emptied-half standstills in pairs G, J and M (2026-11-24) start the same way: the unmanaged "Train" (Dune Desert
Rubber In 1 <-> Blue Crater Rubber Out 1, next leg 284 tracks / 6582 m) leaves Dune Desert Rubber In 1 and within 3 s
its plan fails ("no move on from route step -1", 138-142 tail windows missed), "waits for ? before track 2147192345,
0 m ahead: its plan has no slot there yet", and never gets a plan again; its route searches hit the 200000-state
limit every 30 s. The priority adjustment never moved it up, and the log didn't say why. `ApplyPlan` now logs
`STUCKPLAN` once a minute for a train whose plans have failed for over `StuckPlanSeconds` (60 s): its rank, whether it
stands, the tail windows missed, the train named as holding it up with its kind and rank and why it isn't moved up
before it, and for up to 12 resources it is locked on, every other booking there (kind, rank, enter and clear from now,
locked / held / committed).

## 1.13.2: 1.13.x reverted

Pair L (ST 0.43.0 + AT 1.13.1): Red Jungle Encased Uranium Cell In 1 "isn't closed in (over 256 tracks without its
route)", and no goal anywhere was found to be a balloon loop, so `FindStem` (a bounded search per driving train per
cycle on the game thread) only cost time. Sources back to 1.12.1. The deadlocks at that station stopped with
SmartTrains 0.43.0 (pairs K and L: none as is, against 7 of the 9 as-is runs before): park drives no longer dock and
leave at once, and parked trains there are no longer moved out and back (several of those deadlocks involved a drive
to park, e.g. pair H's "to Red Jungle Encased Uranium Cell Out 1"). Pairs K and L: as is 190 / 187, emptied 266 / 266.

## 1.13.1: why a goal is or isn't a balloon loop

Pair K (ST 0.43.0 + AT 1.13.0, 2026-11-24): as is 190 car unloads, emptied 266, no deadlock and no wait >= 300 s in
either half, but not one `whose only way out runs back over its way in` line: `FindStem` never found a balloon, so the
result owes nothing to 1.13.0. `FindStem` now says why (`OutWhy`), logged once per goal station and finding (Log, not
Verbose) for a route of over 20 tracks: "the way on past it isn't closed in (over 256 tracks without its route)", "...
is closed in (N tracks) but doesn't lead back onto its route the other way", or "a balloon loop: ...".

## 1.13.0: a balloon loop's stem is held like a dead end's

Red Jungle Encased Uranium Cell In 1 (deadlocks in pairs C, E, F, G, H, I, all as is): trains come in over a single
track (2145911014 / 2145900466, then 2145909247 and switch 640), go round through the station and leave over
2147008015 back onto the same single track. Every way out of the station runs back over the way in, like a dead end
that is left forwards. A dead end was already held from its last switch on until the train has backed out
(`IsDeadEnd`, `StayFits`, `Build`); a balloon loop wasn't, so a train heading in was planned onto the stem while one in
the station would leave over it (1.12.0's general way-out booking failed: too broad, and it stopped at the station's
own split).

`FindStem` (game thread, each cycle for each driving train with a goal): from the goal connection, driving on without
using the route's tracks, at most `MaxLoopTracks` (256) tracks: if that closes in and gets back onto a route track the
other way (left through the connection the route entered it by), the goal is on a balloon loop; the nearest such
track is where it rejoins the stem (`LoopOut`: the distance from the goal to there). The stem: that route step and
back along the route up to the first switch it can turn off at backwards, with the switches between and the crossing
zones (`FATSippTrain::Stem`). `StayFits` then also needs every stem resource under the plan free until
`StemClear` (arrival + stay + driving `LoopOut` plus back to that resource plus its length from standstill), and
`Build` holds the stem passes that long with no exit/via, so the booking isn't one the same way: a train following it
in would meet it head-on, so it waits before the stem. The `drives to ..., whose only way out runs back over its way
in` line logs each such goal once.

## 1.12.1: 1.12.0 reverted; planning as in 1.10.0

Pair I (ST 0.42.0 + AT 1.12.0, 2026-11-24 14:12-15:25 UTC): as is 162 car unloads, emptied 220 (H: 183 / 248, F:
169 / 271); emptied failed plans per minute 80.4 (F 29.6), 214 waits >= 300 s and 4 deadlock logs in the emptied half
(F: none); as is 6 deadlock logs, again at Red Jungle Encased Uranium Cell In 1 (14:42 UTC). Way outs were found 1611
/ 2399 times (each graph rebuild re-finds them all). Two faults: booking every driving train's way out as
`EATSippKind::Predicted` (hard for every train, from minutes ahead with an unplanned start time) made many more plans
fail; and at Red Jungle the station track's own end splits, so the way out was one track (towards a known next stop)
or none, never the single track 2145911014 beyond the merge. The sources are back to 1.10.0 (`FindWayOut`,
`AddWayOut`, `bWayOut`, `WayOut` removed); only the stand kind in the `no way` line stays.

## 1.12.0: a driving train's way out of its station is booked with its arrival; 1.11.x reverted

Pairs G (1.11.0) and H (1.11.1) both deadlocked at Red Jungle Encased Uranium Cell In 1 again (G 12:12 UTC, H 13:41
UTC). Pair H emptied 248 car unloads (F: 271) with failed plans per minute up from 29.6 to 48.8 and full brakes from 20
to 43; as is 183 (F: 169; its deadlock came late in the run). Pair G at 12:11:41: "Sulfur, Silica" already stood on
the single track (216 m before switch 640) when "Copper Ingot" docked at 12:11:38 and its next leg was predicted. That
station's trains leave over the track the others arrive on (out through 2147008015 onto 2145911014 / 2145900466, in
over the same track and 2145909247, switch 640). The way out was booked only from docking (`PredictDeparture`), too late:
the arriving train was planned onto it while the other was still driving in. Pair H: the leaving train's next stop
was a drive to park chosen at the end of its stay (SmartTrains 0.42.0), so not even a next stop was known while it
drove in. Where a failed plan stands was never the cause; `FurthestFree` and `FGap::FixedHi` are removed (the stand
kind stays in the `no way` line: where it is, furthest stop clear of switches and crossings, furthest stop, as far as
it gets).

`FindWayOut` (game thread, cached per goal connection, next stop and network copy): from the goal connection the
train's front leaves the station track through, the tracks driving on up to and including the first whose far end
splits (`Attached` > 1), where a train coming the other way could pass it; at most `MaxWayOutTracks` (64). That far
the way is the same whatever the next stop, so it is booked with none known too. Only where the goal's own end splits
does the next stop (`ShortestWay`) pick the branch; with none known, nothing is booked. The `way out of ... tracks
booked after its stay` line logs each new one. `FPlanner::AddWayOut` adds it to a plan that reaches its goal: passes
timed from the arrival plus `GoalDwell`, pulling away from standstill (`RestTime`), with `bWayOut`; their bookings are
`EATSippKind::Predicted`, so every train plans around them (in every train's scope, never by rank), as around a docked
train's next leg; `ApplyPlan` grants nothing from them (`Step` INDEX_NONE). Not covered: a train that leaves its station
backwards (push-pull reversing), whose way out is booked forward.

## 1.11.1: only bookings that stay put keep a failed plan's stand back

Test server pair G (ST 0.42.0 + AT 1.11.0, 2026-11-24 12:39 UTC): emptied half 112 car unloads (F: 271), trains standing
with a trip grew from 7 to 36, 4 deadlock logs, planner cycles from 0.5 to 2.9 s; WAIT lines "its plan has no slot
there yet" 787 (F: 2), "no way" lines with "stands at its furthest stop no train planned before it needs later" 592.
1.11.0 counted every booking in scope, so also the plan slots of moving trains planned first, which are planned again
every cycle and would plan around the stand. In traffic nearly every stop ahead has such a slot later, so failed
trains stood far back, short of what they could reach, and held up the trains behind them ("no slot" there).

`FGap::FixedHi` is `ClearHi` counting only bookings that aren't by rank (`bByRank`: a moving train's plan slot, not
held or committed): a docked train's predicted leg, standing trains, held, committed and locked bookings. `FurthestFree`
uses it. The Red Jungle case of pair F (a docked train's predicted way out) is still covered.

## 1.11.0: a failed plan stands only where no train planned before it is booked later

Test server pairs C, E and F (as-is halves, 2026-11-24): each ended in a two-train deadlock at Red Jungle Encased Uranium
Cell In 1. Pair F, 10:54 UTC: "Copper Ingot" docked there at 10:54:16 with a next leg through switch 640, predicted and
booked from its departure on ("booked first on switch 640 ... clear in 28 s"). "Sulfur, Silica", bound for the same
station, stood 208 m before that switch. Its plans failed ("no way to its goal: no move on from route step 1..3"), and a
failed plan stood at `FurthestClear`: the furthest stop clear of every switch and crossing, no matter whether a train
planned before it needed that place later. So it drove up 170 m to the end of track 2145909247, onto the docked train's
way out, and booked that from now to never. "Copper Ingot" then had "no slot" on track 2147008015 while "Sulfur, Silica"
stood on 2145911014; neither moved again.

A failed plan's search state ignores the end of its window (`FGap::ClearHi`, the next booking in scope): the window
says how long the train may stay there, but a failed plan stays for good. `Note` now also keeps `FurthestFree`, the
furthest stop clear of switches and crossings where every resource under the body has an open-ended window (no train
planned before it, nor a docked train's predicted leg, nor a committed or locked booking is there later). `Plan` stands
there first, then at `FurthestClear`, `FurthestStopped` and `FurthestAny` as before. The `no way` line says which:
"it stands at its furthest stop no train planned before it needs later", "... which a train planned before it needs
later" (`FurthestClear`, a place that may still deadlock) and so on (`FATSippResult::StandKind`).

## 1.10.0: the track a moving train can't stop short of is granted without a plan slot

Test server pair D (ST 0.40.0 + AT 1.9.0, 2026-11-24 08:46 UTC, emptied half): 7 s after the map loaded, SmartTrains
gave a new job to a train driving at 110 km/h ("idle at Dune Desert Computer Out 1"). Its new route left the old one at
the next switch; `GrantFromPlan` granted nothing past what it held, since the planner had no slot for the new route
yet (`CanEnter`: "its plan has no slot there yet"), and the train was force-braked at 435 m/s2 to a stand inside the
junction, nose to nose with "Rotor, Crystal Oscillator, Copper Ingot". Without the 1.8.0 pass-through that stayed; trains
waiting with "no slot" grew from 2 to 30 over the half hour (906 such WAIT lines against 10 in pair C), car unloads fell
from 265 to 158, and the planner cycle grew to 4 s.

`CanEnter` now takes `bCommitted`: the route steps up to `GetRouteCommit` (those it can't stop short of at its speed now,
the same steps the planner treats as committed) are entered without a plan slot. Others' bookings, grants and standing
trains still refuse them, so a train that would run into another still brakes as hard as it must. The 2 s grace for
"the game has no path for it" (`NoPathGraceSeconds`) covers the moment before the game has the new path at all; this
covers the moment after, before the planner has a slot on it.

## 1.9.0: a train waits only where it first stands; no deadlock pass-through

VM pair 18 (ST 0.37.0 + AT 1.8.0, 2026-11-24 UTC, emptied half): from about 00:58 trains queued around Dune Desert
Rubber In 1 and Blue Crater Rubber Out 1/2 (a vanilla shuttle "Train" works the same stations); by the end 19 trains
stood with waits of 600-940 s, mostly "waits for ? before track ...: its plan has no slot there yet", and the planning
cycle grew from 0.6 s to 3.5 s. 1.8.0's priority adjustment ran (22 moves) and plans rarely failed, so this was not a
failure cascade but waits planned out on the line: every plan could stop at any stop state on its way and wait there
(`bCanWait = State.bStopped`), and when the times they waited for slipped, the waiting trains held each other's way.

1.9.0:
- `FState::bHasStood`: the train stood still at an earlier state of the plan. `Move` lets a state wait only if it is
  stopped and `!bHasStood`: the start of a standing train, or the first stop of a moving one. Later stops depart at
  once (no wait). `KeyOf` includes the flag so dominance doesn't drop a state that may still wait.
- `SearchLeavingLater`: for a standing train, a move further on that doesn't fit and may not wait (a gap with a known
  retry, a tail clear before `ClearLo`, a goal stay behind a train ahead) notes the departure from the start that would
  make it fit (`NoteLater`, `DepartOf`); with no plan found, the search runs again with `DepartFloor` there, up to
  `DepartPasses` (4) times. Route searches use the same.
- GhostThrough and its settings are removed (1.8.0's notes; in pair 18 it never fired, as each cycle's members kept
  changing).

Watch: WAIT dumps (waits should be at stations or where trains stand, not "before track ... no slot there yet" out on
the line), the planner's ms per cycle, failed plans per minute, DEADLOCK.
